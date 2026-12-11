"""启动 waypoint_mission_sender：把硬编码的航点整批发给 nav2 的 waypoint_follower。

仿真（机器人默认在 red_standard_robot1 命名空间下）：
    ros2 launch waypoint_mission_sender waypoint_mission.launch.py \
        namespace:=red_standard_robot1 use_sim_time:=true

实车（launch 默认在根命名空间）：
    ros2 launch waypoint_mission_sender waypoint_mission.launch.py

任务节点是一次性的：所有点走完（或失败）后退出，launch 随之结束。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    frame_id = LaunchConfiguration("frame_id")
    send_delay = LaunchConfiguration("send_delay")
    max_retries = LaunchConfiguration("max_retries")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="机器人命名空间；仿真为 red_standard_robot1，实车留空",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="仿真置 true（跟 nav2 的 use_sim_time 保持一致）",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="map",
                description="目标点坐标系，应与 nav2 global_costmap 的 global_frame 一致",
            ),
            DeclareLaunchArgument(
                "send_delay",
                default_value="1.0",
                description="启动后等多少秒再发 goal（等 nav2 激活）",
            ),
            DeclareLaunchArgument(
                "max_retries",
                default_value="1",
                description="有 missed 点时最多重发几轮",
            ),
            Node(
                package="waypoint_mission_sender",
                executable="waypoint_mission_sender",
                name="waypoint_mission_sender",
                namespace=namespace,
                output="screen",
                emulate_tty=True,
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "frame_id": frame_id,
                        "send_delay": send_delay,
                        "max_retries": max_retries,
                    }
                ],
                on_exit=Shutdown(),
            ),
        ]
    )
