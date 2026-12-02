ROOT = __import__('pathlib').Path(__file__).resolve().parents[2]
import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess
import tempfile
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from pathlib import Path

def generate_launch_description():
 p=ROOT/'src/mpc_controller/src/core/controller/mpc_controller/config/nav2_params_rmuc_2027.yaml';base=yaml.safe_load(p.read_text());nodes=[];managed=[]
 nodes.append(Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x','11.8','--y','13.5','--z','0','--frame-id','map','--child-frame-id','base_footprint']))
 # Tilted odom frame exercises full XYZ transformation in terrain filtering.
 nodes.append(Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--x','0','--y','0','--z','0.2','--pitch','0.03','--frame-id','map','--child-frame-id','odom']))
 nodes.append(Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--frame-id','map','--child-frame-id','front_mid360']))
 nodes.append(Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{'use_sim_time':False,'yaml_filename':str(ROOT/'src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2027.yaml')}]));managed.append('map_server')
 for kind in ['global','local']:
  name=kind+'_costmap';params=base['local_costmap' if kind=='local' else 'global_costmap']['local_costmap' if kind=='local' else 'global_costmap']['ros__parameters'];params.update(use_sim_time=False,global_frame='odom' if kind=='local' else 'map',robot_base_frame='base_footprint',update_frequency=10.,publish_frequency=10.,always_send_full_costmap=True,rolling_window=False,width=28,height=15,origin_x=0.,origin_y=0.)
  for plugin in ['tunnel_layer','intensity_voxel_layer','inflation_layer']:params[plugin]['annotation_file']=str(ROOT/'src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/rmuc_2027_traversability.grid')
  
  if kind=='reference':params['inflation_layer']['plugin']='nav2_costmap_2d::InflationLayer'
  source='terrain_map' if kind=='local' else 'terrain_map_ext';params['static_layer']['map_topic']='/map';params['intensity_voxel_layer'][source].update(topic='/terrain_input',sensor_frame='front_mid360',obstacle_max_range=100.,obstacle_min_range=0.)
  f=tempfile.NamedTemporaryFile(mode='w',suffix='.yaml',delete=False);yaml.safe_dump({'/**':{'ros__parameters':params}},f);f.close();nodes.append(ExecuteProcess(cmd=[str(ROOT/'build/passage_costmap_check/costmap'),name,'--ros-args','--params-file',f.name]));managed.append(name+'/'+name)
 nodes.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager',parameters=[{'autostart':True,'use_sim_time':False,'node_names':managed,'bond_timeout':0.0}]))
 return LaunchDescription(nodes)
