"""Gazebo-only enemy truth adapter, with conservative 2-D line of sight.

This is a reproducible simulation sensor, not an image detector. It never reads
hardware topics. Enemy and own odometry must come from Gazebo's world truth.
"""
import math
import time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from rmoss_interfaces.msg import GimbalCmd
from sentry_decision_interfaces.msg import EnemyObservation
from tf2_ros import Buffer, TransformListener, TransformException


def line_clear(start, end, grid, resolution, origin):
    # Static 2-D occupancy is intentionally conservative around raised obstacles.
    n=max(1,math.ceil(math.dist(start,end)/(resolution*.5)))
    h,w=grid.shape
    for i in range(n+1):
        f=i/n
        x=math.floor((start[0]+f*(end[0]-start[0])-origin[0])/resolution)
        y=math.floor((start[1]+f*(end[1]-start[1])-origin[1])/resolution)
        if not 0<=x<w or not 0<=y<h or grid[y,x]<0 or grid[y,x]>=50:
            return False
    return True


class SimulationEnemy(Node):
    def __init__(self,**kwargs):
        super().__init__('simulation_enemy',**kwargs)
        for key,value in {'enemy_namespace':'blue_standard_robot1','range':6.0,
                          'aim_tolerance':0.06,'truth_timeout':0.3,'target_height':0.25}.items():
            self.declare_parameter(key,value)
        if not self.get_parameter('use_sim_time').value:
            raise ValueError('simulation_enemy requires use_sim_time=true')
        self.own=self.enemy=None
        self.own_time=self.enemy_time=None
        self.grid=None
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.observation=self.create_publisher(EnemyObservation,'decision/enemy_observation',10)
        self.aim=self.create_publisher(GimbalCmd,'robot_base/gimbal_cmd',10)
        self.create_subscription(Odometry,'chassis_odometry_gt',self.on_own,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/'+self.get_parameter('enemy_namespace').value+'/chassis_odometry_gt',self.on_enemy,qos_profile_sensor_data)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,'map',self.on_map,qos)
        self.wall_clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05,self.tick,clock=self.wall_clock)
        self.get_logger().info('Gazebo enemy truth sensor enabled: range + static-map occlusion, 360 degree acquisition')

    def valid_odom(self,msg):
        age=(self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds*1e-9
        p=msg.pose.pose.position
        return 0<=age<=self.get_parameter('truth_timeout').value and all(math.isfinite(v) for v in (p.x,p.y,p.z))

    def on_own(self,msg):
        if self.valid_odom(msg):self.own=msg.pose.pose.position;self.own_time=time.monotonic()

    def on_enemy(self,msg):
        if self.valid_odom(msg):self.enemy=msg.pose.pose.position;self.enemy_time=time.monotonic()

    def on_map(self,msg):
        q=msg.info.origin.orientation
        if msg.header.frame_id!='map' or abs(q.x)+abs(q.y)+abs(q.z)>1e-6 or msg.info.resolution<=0:
            self.grid=None;return
        self.grid=np.array(msg.data).reshape(msg.info.height,msg.info.width)
        self.resolution=msg.info.resolution
        self.origin=(msg.info.origin.position.x,msg.info.origin.position.y)

    def tick(self):
        msg=EnemyObservation();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='map'
        now=time.monotonic();timeout=self.get_parameter('truth_timeout').value
        fresh=lambda t:t is not None and 0<=now-t<=timeout
        if fresh(self.own_time) and fresh(self.enemy_time) and self.grid is not None:
            a=(self.own.x,self.own.y);b=(self.enemy.x,self.enemy.y)
            msg.detected=math.dist(a,b)<=self.get_parameter('range').value and line_clear(a,b,self.grid,self.resolution,self.origin)
            msg.confidence=1.0 if msg.detected else 0.0
            if msg.detected:
                try:
                    # Aim from actual gimbal rotation, not a fabricated aligned flag.
                    mount=self.buffer.lookup_transform('map','gimbal_yaw_odom',Time())
                    barrel=self.buffer.lookup_transform('map','speed_monitor',Time())
                    ages=[(self.get_clock().now()-Time.from_msg(t.header.stamp)).nanoseconds*1e-9 for t in (mount,barrel)]
                    if not all(0<=a<=timeout for a in ages):raise ValueError('stale gimbal TF')
                    p=mount.transform.translation;q=mount.transform.rotation
                    rot=Rotation.from_quat([q.x,q.y,q.z,q.w])
                    delta=np.array([self.enemy.x-p.x,self.enemy.y-p.y,
                                    self.enemy.z+self.get_parameter('target_height').value-p.z-.16])
                    local=rot.inv().apply(delta)
                    cmd=GimbalCmd();cmd.yaw_type=cmd.ABSOLUTE_ANGLE;cmd.pitch_type=cmd.ABSOLUTE_ANGLE
                    cmd.position.yaw=math.atan2(local[1],local[0])
                    cmd.position.pitch=-math.atan2(local[2],math.hypot(local[0],local[1]))
                    self.aim.publish(cmd)
                    q=barrel.transform.rotation
                    direction=Rotation.from_quat([q.x,q.y,q.z,q.w]).apply([1.,0.,0.])
                    bp=barrel.transform.translation
                    delta=np.array([self.enemy.x-bp.x,self.enemy.y-bp.y,
                                    self.enemy.z+self.get_parameter('target_height').value-bp.z])
                    delta=delta/np.linalg.norm(delta)
                    error=math.acos(float(np.clip(np.dot(direction,delta),-1.,1.)))
                    msg.aim_aligned=error<=self.get_parameter('aim_tolerance').value
                except (TransformException,ValueError,ZeroDivisionError):
                    msg.aim_aligned=False
        self.observation.publish(msg)


def main(args=None):
    rclpy.init(args=args);node=SimulationEnemy()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
