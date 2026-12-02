"""Gazebo-only map localization, synchronized to the LIO odometry timestamp.

Keeps the existing sensor / terrain pipeline while removing scan-registration
ambiguity from decision and controller simulation tests. Never use on hardware.
"""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, TransformBroadcaster, TransformException


def matrix(translation, quaternion):
    out=np.eye(4)
    out[:3,:3]=Rotation.from_quat(quaternion).as_matrix()
    out[:3,3]=translation
    return out


class SimulationLocalization(Node):
    def __init__(self):
        super().__init__('simulation_localization')
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.broadcaster=TransformBroadcaster(self)
        self.history=deque(maxlen=5000)
        self.last_stamp=0
        self.create_subscription(Odometry,'chassis_odometry_gt',self.on_gt,100)
        self.create_timer(.02,self.tick)
        self.get_logger().info('Gazebo ground-truth map localization enabled (simulation only)')
    def on_gt(self,msg):
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        q=msg.pose.pose.orientation
        p=msg.pose.pose.position
        self.history.append((stamp,np.array([p.x,p.y,p.z]),np.array([q.x,q.y,q.z,q.w])))
    def tick(self):
        if len(self.history)<2:return
        try: odom=self.buffer.lookup_transform('odom','base_footprint',Time())
        except TransformException:return
        stamp=Time.from_msg(odom.header.stamp).nanoseconds
        if stamp<=self.last_stamp or not self.history[0][0]<=stamp<=self.history[-1][0]:return
        before=self.history[0];after=None
        for sample in self.history:
            if sample[0]>=stamp:
                after=sample;break
            before=sample
        if after is None:return
        fraction=(stamp-before[0])/max(1,after[0]-before[0])
        position=before[1]+fraction*(after[1]-before[1])
        rotation=Slerp([0.0,1.0],Rotation.from_quat([before[2],after[2]]))([fraction])[0]
        # GT pose is at chassis; the fixed base_to_chassis joint is 0.076 m.
        position=position-rotation.apply([0.0,0.0,0.076])
        world_base=matrix(position,rotation.as_quat())
        t=odom.transform.translation;q=odom.transform.rotation
        odom_base=matrix([t.x,t.y,t.z],[q.x,q.y,q.z,q.w])
        correction=world_base@np.linalg.inv(odom_base)
        msg=TransformStamped();msg.header.stamp=odom.header.stamp
        msg.header.frame_id='map';msg.child_frame_id='odom'
        msg.transform.translation.x=float(correction[0,3]);msg.transform.translation.y=float(correction[1,3]);msg.transform.translation.z=float(correction[2,3])
        q=Rotation.from_matrix(correction[:3,:3]).as_quat()
        msg.transform.rotation.x=float(q[0]);msg.transform.rotation.y=float(q[1]);msg.transform.rotation.z=float(q[2]);msg.transform.rotation.w=float(q[3])
        self.broadcaster.sendTransform(msg);self.last_stamp=stamp


def main(args=None):
    rclpy.init(args=args);node=SimulationLocalization()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
