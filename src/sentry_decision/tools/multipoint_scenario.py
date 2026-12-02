#!/usr/bin/env python3
"""Real NavigateToPose regression. Run with navigation_mode:=manual in an isolated ROS domain."""
import argparse
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from rclpy.time import Time
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry, Path as NavPath
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener

class Test(Node):
    def __init__(self, args):
        super().__init__('multipoint_regression', parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.args=args
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.client=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.gt=None;self.odom=None;self.commands={};self.maps={};self.plan=[];self.samples=[];self.results=[]
        self.create_subscription(Odometry,'chassis_odometry_gt',lambda m:setattr(self,'gt',m),10)
        self.create_subscription(Odometry,'odometry',lambda m:setattr(self,'odom',m),10)
        self.create_subscription(NavPath,'plan',lambda m:setattr(self,'plan',[[p.pose.position.x,p.pose.position.y] for p in m.poses]),1)
        for topic in ['cmd_vel','cmd_vel_nav2_result','cmd_vel_decision_input']:
            self.create_subscription(Twist,topic,lambda m,k=topic:self.commands.update({k:[m.linear.x,m.linear.y,m.angular.z]}),10)
        for kind in ['local','global']:
            self.create_subscription(Costmap,f'{kind}_costmap/costmap_raw',lambda m,k=kind:self.maps.update({k:m}),1)
        self.started=time.monotonic();self.last_sample=0;self.goal=None
    def pose(self,frame):
        try:
            t=self.buffer.lookup_transform('map',frame,Time());q=t.transform.rotation
            return [t.transform.translation.x,t.transform.translation.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),(self.get_clock().now().nanoseconds-Time.from_msg(t.header.stamp).nanoseconds)*1e-9]
        except Exception:return None
    @staticmethod
    def odom_pose(m):
        if not m:return None
        q=m.pose.pose.orientation
        return [m.pose.pose.position.x,m.pose.pose.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
    def pump(self):
        rclpy.spin_once(self,timeout_sec=.02)
        now=time.monotonic()
        if now-self.last_sample>.2:
            self.last_sample=now
            self.samples.append(dict(elapsed=round(now-self.started,3),goal=self.goal,map_pose=self.pose('base_footprint'),fake_pose=self.pose('gimbal_yaw_fake'),gt=self.odom_pose(self.gt),odom=self.odom_pose(self.odom),commands=dict(self.commands)))
    def wait(self,predicate,timeout):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            self.pump()
            if predicate():return True
        return False
    def save(self):
        p=Path(self.args.output);p.parent.mkdir(parents=True,exist_ok=True)
        p.write_text(json.dumps(dict(passed=len(self.results)==len(self.args.points) and all(r['passed'] for r in self.results),results=self.results,samples=self.samples),indent=2))
        for kind,m in self.maps.items():
            p.with_name(p.stem+'_'+kind+'_costmap.json').write_text(json.dumps(dict(resolution=m.metadata.resolution,width=m.metadata.size_x,height=m.metadata.size_y,origin=[m.metadata.origin.position.x,m.metadata.origin.position.y],data=list(m.data),plan=self.plan)))
    def run(self):
        assert self.wait(lambda:self.pose('base_footprint') is not None and self.gt and self.client.server_is_ready(),90),'Stack not ready'
        print('READY '+str(self.samples[-1]),flush=True)
        for point in self.args.points:
            self.goal=point;start=time.monotonic();goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.pose.position.x=float(point[0]);goal.pose.pose.position.y=float(point[1]);goal.pose.pose.orientation.w=1.
            print('GOAL '+str(point),flush=True)
            future=self.client.send_goal_async(goal)
            assert self.wait(future.done,10),'send timeout'
            handle=future.result();assert handle.accepted,'goal rejected'
            result=handle.get_result_async()
            completed=self.wait(result.done,self.args.timeout)
            status=result.result().status if completed else -1
            if not completed:
                cancel=handle.cancel_goal_async();self.wait(cancel.done,5);self.wait(result.done,10)
            self.wait(lambda:all(abs(v)<.01 for v in self.commands.get('cmd_vel',[1])),2)
            pose=self.pose('base_footprint');gt=self.odom_pose(self.gt)
            error=math.dist(point,pose[:2]) if pose else None;gt_error=math.dist(point,gt[:2]) if gt else None
            record=dict(target=point,status=status,elapsed=round(time.monotonic()-start,2),map_error=error,gt_error=gt_error,map_pose=pose,gt=gt,passed=status==4 and error is not None and error<=.2 and gt_error is not None and gt_error<=.3)
            self.results.append(record);self.save();print('RESULT '+json.dumps(record),flush=True)
            if not record['passed']:raise RuntimeError('Goal failed; diagnostics saved')
        self.goal=None;self.save()

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',default='/tmp/multipoint_result.json');p.add_argument('--points',type=json.loads,default=[[3,3],[2,3],[3,2.8],[5,5],[7,5],[7,10],[5,10],[5,12],[7,12],[4,12],[4,8],[4,5],[2,5],[3,2]]);p.add_argument('--timeout',type=float,default=120)
    args,ros=p.parse_known_args();rclpy.init(args=ros);node=Test(args)
    try:node.run()
    finally:node.save();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
