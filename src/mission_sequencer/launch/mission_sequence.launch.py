"""启动 mission_sequencer，把目标点 / 角度 / 云台标志都摊成 launch 参数。

仿真（机器人在 red_standard_robot1 命名空间下）::

    ros2 launch mission_sequencer mission_sequence.launch.py \
        namespace:=red_standard_robot1 use_sim_time:=true

实车（launch 默认在根命名空间）::

    ros2 launch mission_sequencer mission_sequence.launch.py

任务节点是一次性的：六步走完（或任一步失败）后退出，launch 随之结束。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# name, default, launch 参数类型, 说明
# 类型必须给准：数值参数如果按字符串塞进去，rclpy 会报参数类型不匹配。
ARGS = [
    ('use_sim_time', 'false', bool, '仿真置 true（跟 nav2 保持一致）'),
    ('frame_id', 'map', str, '目标点坐标系'),
    ('waypoint1_x', '-1.78', float, '目标点 1 的 x [m]'),
    ('waypoint1_y', '2.07', float, '目标点 1 的 y [m]'),
    ('waypoint1_yaw_deg', '0.0', float, '目标点 1 的机头朝向 [deg]'),
    ('waypoint2_x', '-1.78', float, '目标点 2 的 x [m]'),
    ('waypoint2_y', '3.87', float, '目标点 2 的 y [m]'),
    ('waypoint2_yaw_deg', '90.0', float, '目标点 2 的机头朝向 [deg]'),
    ('rotate_delta_deg', '90.0', float, '顺时针转多少度（正 = 顺时针/向右）'),
    ('rotate_absolute_rad', '', str, '填数值则直接用作绝对角，忽略 rotate_delta_deg'),
    ('wait_before_rotate', '3.0', float, '发完 telec=1 后等多久再转向 [s]'),
    ('telec_burst_count', '5', int, '到点时连发几帧'),
    ('telec_rate', '20.0', float, '连发频率 [Hz]'),
    ('telec_topic', '/gimbal_telec_state', str, '云台伸缩标志话题'),
    ('base_frame', 'base_footprint', str, '算当前角用的车体帧（仿真常是 gimbal_yaw_fake）'),
    ('server_timeout', '30.0', float, '等动作服务器出现的超时 [s]'),
    ('goal_timeout', '300.0', float, '单段导航等结果超时 [s]'),
    ('rotate_timeout', '60.0', float, '转向动作等结果超时 [s]'),
    # 到达兜底：waypoint_follower 迟迟不收尾时，靠 TF 位置自己判到达
    ('arrive_fallback', 'true', bool, '启用 TF 到达兜底'),
    ('arrive_radius', '0.0', float, '到达半径 [m]，0 = 自动读 nav2 的 xy_goal_tolerance，负数关闭兜底'),
    ('arrive_radius_auto', 'true', bool, '自动读 controller_server 的 general_goal_checker.xy_goal_tolerance'),
    ('controller_node', 'controller_server', str, '读参数用的 nav2 控制器节点名（自动拼命名空间）'),
    ('arrive_hold', '1.0', float, '需要在该半径内持续多久 [s]'),
    ('feedback_watchdog', '8.0', float, 'goal 接受后多久无反馈就判"无人执行" [s]'),
    ('feedback_watchdog_grace', '30.0', float, '无反馈但 TF 仍在靠近时额外等的时长 [s]'),
]


def generate_launch_description():
    declared = [
        DeclareLaunchArgument('namespace', default_value='',
                              description='机器人命名空间；仿真为 red_standard_robot1，实车留空'),
    ] + [
        DeclareLaunchArgument(name, default_value=default, description=desc)
        for name, default, _type, desc in ARGS
    ]

    params = {
        name: ParameterValue(LaunchConfiguration(name), value_type=ptype)
        for name, _default, ptype, _desc in ARGS
    }

    node = Node(
        package='mission_sequencer',
        executable='mission_sequencer',
        name='mission_sequencer',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        emulate_tty=True,
        parameters=[params],
        on_exit=Shutdown(),
    )

    return LaunchDescription(declared + [node])
