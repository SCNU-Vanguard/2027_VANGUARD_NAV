"""Launch the existing Gazebo/Nav2 simulation with the MPC controller."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    controller = get_package_share_directory('mpc_controller')
    simulator = get_package_share_directory('rmu_gazebo_simulator')
    navigation = get_package_share_directory('pb2025_nav_bringup')
    world = LaunchConfiguration('world')
    params = [os.path.join(controller, 'config', 'nav2_params'),
              PythonExpression(["'_rmuc_2027' if '", world,
                                "' == 'rmuc_2027' else ''"]), '.yaml']
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='rmuc_2027'),
        DeclareLaunchArgument('use_rviz', default_value='True'),
        DeclareLaunchArgument('start_simulator', default_value='True'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                simulator, 'launch', 'bringup_sim.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_simulator')),
            launch_arguments={'world': world, 'gz_extra_args': '-r',
                              'cmd_vel_in_chassis_frame': PythonExpression([
                                  "'true' if '", world, "' == 'rmuc_2027' else 'false'"])}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                navigation, 'launch', 'rmuc_2027_navigation.launch.py')),
            launch_arguments={
                'world': world, 'params_file': params,
                'use_rviz': LaunchConfiguration('use_rviz'),
                'use_sim_time': 'True', 'slam': 'False',
            }.items()),
    ])
