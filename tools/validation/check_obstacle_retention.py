ROOT = __import__('pathlib').Path(__file__).resolve().parents[2]
import json,time,math
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from nav2_msgs.msg import Costmap
from sensor_msgs.msg import PointCloud2,PointField
from sensor_msgs_py.point_cloud2 import create_cloud
from std_msgs.msg import Header
rclpy.init();n=Node('passage_obstacle_test');maps={}
for kind in ['global','local']:n.create_subscription(Costmap,f'/{kind}_costmap/costmap_raw',lambda m,k=kind:maps.update({k:m}),1)
pub=n.create_publisher(PointCloud2,'/terrain_input',10)
def pump(sec,points=None):
 end=time.monotonic()+sec;fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(['x','y','z','intensity'])]
 while time.monotonic()<end:
  if points is not None:pub.publish(create_cloud(Header(frame_id='map',stamp=n.get_clock().now().to_msg()),fields,points))
  rclpy.spin_once(n,timeout_sec=.05)
def cost(kind,x,y):
 if kind=='local':x=math.cos(.03)*x-math.sin(.03)*.2
 m=maps[kind];a=int((x-m.metadata.origin.position.x)/m.metadata.resolution);b=int((y-m.metadata.origin.position.y)/m.metadata.resolution);return m.data[b*m.metadata.size_x+a]
rows=[]
for line in Path(ROOT/'src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/rmuc_2027_traversability.grid').read_text().splitlines()[1:]:
 a=line.split();ix,iy,costv=map(int,a[:3]);g,lo,hi=map(float,a[3:]);x=(ix+.5)*.05;y=(iy+.5)*.05
 rows.append((x,y,g,.4))
 if lo<=hi:rows.extend([(x,y,lo,.4),(x,y,hi,.4)])
centers=[(13.15,13.5),(14.85,1.5)]
pump(4);assert len(maps)==2,maps.keys();pump(3,rows)
base={k:[cost(k,*xy) for xy in centers] for k in maps};print('CAD surfaces',base,flush=True)
# Real vertical obstacle above the annotated road / below the tunnel ceiling.
injection=list(rows)
for x,y in centers:
 for dx in [-.025,0,.025]:
  for dy in [-.025,0,.025]:
   grid=min(rows,key=lambda p:(p[0]-(x+dx))**2+(p[1]-(y+dy))**2)
   injection.append((x+dx,y+dy,grid[2]+.12,.4))
pump(3,injection);blocked={k:[cost(k,*xy) for xy in centers] for k in maps};print('Added obstacles',blocked,flush=True)
pump(3,rows);restored={k:[cost(k,*xy) for xy in centers] for k in maps};print('Removed obstacles',restored,flush=True)
result=dict(baseline=base,blocked=blocked,restored=restored,passed=all(all(v<253 for v in base[k]) and all(v==254 for v in blocked[k]) and all(v<253 for v in restored[k]) for k in maps))
Path(ROOT/'log/passage_port_obstacle_retention.json').write_text(json.dumps(result,indent=2));assert result['passed'],result
n.destroy_node();rclpy.shutdown()
