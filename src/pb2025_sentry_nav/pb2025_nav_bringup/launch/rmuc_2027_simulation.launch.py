"""2027 simulation wrapper for the migrated MPC and passage costmap."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    defaults={'robot_profile':'low_profile_test','navigation_mode':'manual','use_rviz':'True'}
    return LaunchDescription([
        *(DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sentry_decision'),'launch','mpc_simulation.launch.py')),
            launch_arguments={k:LaunchConfiguration(k) for k in defaults}.items())])
