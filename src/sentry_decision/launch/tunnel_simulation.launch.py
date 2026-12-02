"""Visible 2027 tunnel inspection; use low_profile_test for the restored roof."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('sentry_decision')
    defaults = {
        'use_rviz': 'True',
        'gz_extra_args': '-r',
        'robot_profile': 'example',
        'spawn_config': os.path.join(share, 'config', 'tunnel_spawn_test.yaml'),
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mpc_simulation.launch.py')),
            launch_arguments={
                'navigation_mode': 'manual',
                **{key: LaunchConfiguration(key) for key in defaults},
            }.items()),
    ])
