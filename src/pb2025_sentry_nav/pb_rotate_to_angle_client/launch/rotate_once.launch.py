"""单次旋转用的小 launch：带上目标角度跑一次就退出。

    ros2 launch pb_rotate_to_angle_client rotate_once.launch.py target_angle_deg:=90.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    target_angle = LaunchConfiguration('target_angle_deg')

    return LaunchDescription([
        DeclareLaunchArgument(
            'target_angle_deg', default_value='90.0',
            description='目标角度 [deg]，0 指向 map +x，顺时针为正'),
        DeclareLaunchArgument(
            'telec_rate', default_value='10.0',
            description='telec 心跳频率 [Hz]，必须高于 2 Hz（视觉端 500 ms 超时）'),
        Node(
            package='pb_rotate_to_angle_client',
            executable='rotate_angle_client',
            name='rotate_angle_client',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'target_angle_deg': ParameterValue(target_angle, value_type=float),
                'telec_rate': ParameterValue(
                    LaunchConfiguration('telec_rate'), value_type=float),
            }],
        ),
    ])
