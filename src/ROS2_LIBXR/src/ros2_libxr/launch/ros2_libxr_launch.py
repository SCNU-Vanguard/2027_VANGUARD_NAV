import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 只有显式传了值的参数才覆盖 yaml，避免 launch 里的默认值把
# config/ros2_libxr.yaml 的改动悄悄盖掉（空串 = 不覆盖）。
OVERRIDABLE_ARGS = (
    'serial_device',
    'vy_sign',
    'w_sign',
    'publish_gimbal_tf',
    'gimbal_pub_rate_hz',
)


def _spawn_node(context):
    overrides = {}
    for name in OVERRIDABLE_ARGS:
        value = LaunchConfiguration(name).perform(context).strip()
        if value != '':
            overrides[name] = value

    return [
        Node(
            package='ros2_libxr',
            executable='ros2_libxr_node',
            name='rm_serial_driver',
            output='both',
            emulate_tty=True,
            parameters=[
                LaunchConfiguration('params_file').perform(context),
                overrides,
            ],
        )
    ]


def generate_launch_description():
    share_dir = get_package_share_directory('ros2_libxr')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(share_dir, 'config', 'ros2_libxr.yaml'),
            description='串口话题桥参数文件',
        ),
        DeclareLaunchArgument(
            'serial_device',
            default_value='',
            description='串口设备路径；留空则沿用 yaml（按 serial_vid/serial_pid 查找）',
        ),
        DeclareLaunchArgument(
            'vy_sign',
            default_value='',
            description='vy = vy_sign * linear.y，-1 与 auto_aim_debug 一致；留空沿用 yaml',
        ),
        DeclareLaunchArgument(
            'w_sign',
            default_value='',
            description='w = w_sign * angular.z；留空沿用 yaml',
        ),
        DeclareLaunchArgument(
            'publish_gimbal_tf',
            default_value='',
            description='是否直接发 chassis→gimbal_yaw 的 TF；'
                        '用 robot_state_publisher 时设 false；留空沿用 yaml',
        ),
        DeclareLaunchArgument(
            'gimbal_pub_rate_hz',
            default_value='',
            description='云台 TF / joint_states 发布频率；留空沿用 yaml',
        ),
        OpaqueFunction(function=_spawn_node),
    ])
