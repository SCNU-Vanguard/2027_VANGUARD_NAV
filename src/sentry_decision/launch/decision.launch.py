"""Start decision and final velocity gate; connect cmd_vel_decision_input explicitly."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('sentry_decision')
    defaults = {
        'namespace': 'red_standard_robot1', 'use_sim_time': 'false',
        'strategy_file': os.path.join(share, 'config', 'strategy_rmuc_2027_patrol.yaml'),
        'require_localization': 'true', 'legacy_adapter': 'false', 'simulation_fire': 'false',
        'pose_timeout': '0.5',
        'legacy_input_topic': '/simulator/from_sentry', 'legacy_output_topic': '/posture_number',
    }
    arg = lambda key: LaunchConfiguration(key)
    common = {'use_sim_time': ParameterValue(arg('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
        Node(package='sentry_decision', executable='decision_node', namespace=arg('namespace'),
             output='screen', parameters=[common, {'strategy_file': arg('strategy_file'),
                 'require_localization': ParameterValue(arg('require_localization'), value_type=bool),
                 'pose_timeout': ParameterValue(arg('pose_timeout'), value_type=float),
                 'simulation_fire': ParameterValue(arg('simulation_fire'), value_type=bool)}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        Node(package='sentry_decision', executable='velocity_gate', namespace=arg('namespace'),
             output='screen', parameters=[common]),
        Node(package='sentry_decision', executable='legacy_adapter', namespace=arg('namespace'),
             condition=IfCondition(arg('legacy_adapter')), output='screen',
             parameters=[common, {'input_topic': arg('legacy_input_topic'),
                                  'output_topic': arg('legacy_output_topic')}]),
    ])
