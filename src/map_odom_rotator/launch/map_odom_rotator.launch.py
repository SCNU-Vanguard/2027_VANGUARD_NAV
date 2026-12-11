#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_odom_rotator 的 launch。

用法：
    ros2 launch map_odom_rotator map_odom_rotator.launch.py
    ros2 launch map_odom_rotator map_odom_rotator.launch.py step_deg:=0.5 publish_rate:=100.0
    ros2 launch map_odom_rotator map_odom_rotator.launch.py use_sim_time:=true

注意：ros2 launch 默认不转发终端 stdin，键盘可能收不到。
      想要键盘生效，推荐直接 `ros2 run map_odom_rotator map_odom_rotator`；
      用 launch 时改用话题触发：
          ros2 topic pub --once /map_odom_rotator/key std_msgs/String "{data: q}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('step_deg', default_value='1.0',
                              description='每次按键旋转的角度（度）'),
        DeclareLaunchArgument('publish_rate', default_value='50.0',
                              description='map->odom 重发频率（Hz）'),
        DeclareLaunchArgument('initial_offset_deg', default_value='180.0',
                              description='启动时的初始累计偏角（度），默认 180'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('follow_external', default_value='true',
                              description='是否跟随外部发布的 map->odom 作为基准'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]

    node = Node(
        package='map_odom_rotator',
        executable='map_odom_rotator',
        name='map_odom_rotator',
        output='screen',
        emulate_tty=True,  # 让 print/日志带颜色，也更容易继承终端
        parameters=[{
            'step_deg': LaunchConfiguration('step_deg'),
            'publish_rate': LaunchConfiguration('publish_rate'),
            'initial_offset_deg': LaunchConfiguration('initial_offset_deg'),
            'map_frame': LaunchConfiguration('map_frame'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'follow_external': LaunchConfiguration('follow_external'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    return LaunchDescription(args + [node])
