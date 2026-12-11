#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_pose_printer 的 launch。

用法：
    ros2 launch map_pose_printer print_map_pose.launch.py
    ros2 launch map_pose_printer print_map_pose.launch.py rate:=20.0
    ros2 launch map_pose_printer print_map_pose.launch.py base_frame:=base_link newline:=true
    ros2 launch map_pose_printer print_map_pose.launch.py use_sim_time:=true

注意：ros2 launch 默认不给节点分配终端，stdout.isatty() 为假，
      所以这里的 newline 默认给 true，输出就是逐行追加，方便配合 tee/日志看。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('map_frame', default_value='map',
                              description='父坐标系'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint',
                              description='子坐标系'),
        DeclareLaunchArgument('rate', default_value='10.0',
                              description='输出频率 Hz'),
        DeclareLaunchArgument('timeout', default_value='0.05',
                              description='每次 TF 查询超时秒数'),
        DeclareLaunchArgument('newline', default_value='true',
                              description='每帧换行输出'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='仿真时置 true'),
    ]

    node = Node(
        package='map_pose_printer',
        executable='print_map_pose',
        name='map_pose_printer',
        output='screen',
        # 不开 emulate_tty：本节点不读 stdin，也不靠颜色区分，
        # 强制 pty 在容器/无 /dev/pts 的环境里会直接报 "out of pty devices"。
        # 输出按行 flush（print(flush=True)），不带 tty 也不会丢日志。
        parameters=[{
            'map_frame': LaunchConfiguration('map_frame'),
            'base_frame': LaunchConfiguration('base_frame'),
            'rate': LaunchConfiguration('rate'),
            'timeout': LaunchConfiguration('timeout'),
            'newline': LaunchConfiguration('newline'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
    )

    return LaunchDescription(args + [node])
