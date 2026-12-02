#!/usr/bin/env python3
import json,time,math,argparse
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry,Path as NavPath
from geometry_msgs.msg import Twist
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
parser=argparse.ArgumentParser(description='Visible Gazebo navigation verification: requires true position arrival.')
parser.add_argument('--x',type=float,required=True);parser.add_argument('--y',type=float,required=True);parser.add_argument('--label',required=True);parser.add_argument('--timeout',type=float,default=90.)
args,ros=parser.parse_known_args();rclpy.init(args=ros);n=Node('visible_tunnel_run',parameter_overrides=[Parameter('use_sim_time',value=True)]);s={};b=Buffer();l=TransformListener(b,n);trace=[]
def gt(m):
 p=m.pose.pose.position;v=m.twist.twist.linear;q=m.pose.pose.orientation;s.update(gt=[p.x,p.y,p.z],speed=math.hypot(v.x,v.y),orientation=[q.x,q.y,q.z,q.w])
n.create_subscription(Odometry,'chassis_odometry_gt',gt,10)
n.create_subscription(Twist,'cmd_vel',lambda m:s.update(cmd=[m.linear.x,m.linear.y,m.angular.z]),10)
n.create_subscription(NavPath,'plan',lambda m:s.update(plan=[[p.pose.position.x,p.pose.position.y] for p in m.poses]),1)
c=ActionClient(n,NavigateToPose,'navigate_to_pose')
def pump(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
def wait(f,sec=15):
 end=time.monotonic()+sec
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.05)
 return f.result() if f.done() else None
assert c.wait_for_server(timeout_sec=15)
pump(2);print('START',json.dumps(s),flush=True)
# Keep Gazebo and RViz open; coordinates are map-frame goals.
x,y=args.x,args.y
g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=x;g.pose.pose.position.y=y;g.pose.pose.orientation.w=1.
h=wait(c.send_goal_async(g));assert h and h.accepted
f=h.get_result_async();begin=time.monotonic();last=0;stuck=False;anchor=None
while not f.done() and time.monotonic()-begin<args.timeout:
 rclpy.spin_once(n,timeout_sec=.05);elapsed=time.monotonic()-begin
 if elapsed-last>=1:
  last=elapsed;v=dict(elapsed=elapsed,**s)
  try:
   t=b.lookup_transform('map','base_footprint',Time());p=t.transform.translation;v['map_base']=[p.x,p.y,p.z]
  except Exception:pass
  trace.append(v)
  if int(elapsed)%5==0:print('PROGRESS',json.dumps({k:v[k] for k in ['elapsed','gt','speed','cmd','map_base'] if k in v}),flush=True)
  # End sustained physical contact rather than pushing for the full timeout.
  if s.get('speed',1)<.015 and math.hypot(*s.get('cmd',[0,0])[:2])>.06:
   if anchor is None:anchor=elapsed
   if elapsed-anchor>12:stuck=True;break
  else:anchor=None
status=f.result().status if f.done() else 'physical_stall' if stuck else 'timeout'
if not f.done():wait(h.cancel_goal_async());pump(1)
distance=math.dist(s['gt'][:2],(x,y))
result=dict(goal=[x,y],status=status,passed=status==4 and distance<=.2,final=s,gt_distance=distance,trace=trace)
folder=Path('log/visible_tunnel');folder.mkdir(exist_ok=True);(folder/(args.label+'.json')).write_text(json.dumps(result,indent=2));print('RESULT',json.dumps({k:v for k,v in result.items() if k not in ['trace','final']}),flush=True)
n.destroy_node();rclpy.shutdown()
