#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""实时打印 map -> base_footprint 的相对位姿。

输出：位置 x/y/z（米，3 位小数）+ yaw（角度制，1 位小数）。
每帧输出一行；在终端里运行时原地刷新同一行（不带换行），重定向到文件时自动改成逐行输出。

用法：
    ros2 run map_pose_printer print_map_pose
    ros2 run map_pose_printer print_map_pose --ros-args -p rate:=20.0
    ros2 run map_pose_printer print_map_pose --ros-args -p map_frame:=map -p base_frame:=base_link
    ros2 run map_pose_printer print_map_pose --lines        # 强制每帧换行
    ros2 launch map_pose_printer print_map_pose.launch.py rate:=20.0

参数（ROS 参数优先；命令行短选项只用来补默认值，两者可混用）：
    map_frame   父坐标系，默认 map
    base_frame  子坐标系，默认 base_footprint
    rate        输出频率 Hz，默认 10.0
    timeout     每次 TF 查询超时秒数，默认 0.05
    newline     每帧换行输出，默认 false（stdout 非终端时自动为 true）

优先级：`--ros-args -p rate:=20.0` / launch 参数 > `-r 20` 短选项 > 内置默认值。
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time as RosTime
from rclpy.duration import Duration
from rclpy.utilities import remove_ros_args
from tf2_ros import (Buffer, TransformListener, LookupException,
                     ConnectivityException, ExtrapolationException)

DEFAULT_MAP_FRAME = 'map'
DEFAULT_BASE_FRAME = 'base_footprint'
DEFAULT_RATE = 10.0
DEFAULT_TIMEOUT = 0.05


def yaw_from_quat(q) -> float:
    """四元数 -> yaw（弧度）。仅取绕 Z 轴的偏航角，范围 (-pi, pi]。"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def legacy_arg_parser() -> argparse.ArgumentParser:
    """解析 `ros2 run` 转发下来的非 ROS 参数，作为 ROS 参数的默认值。"""
    parser = argparse.ArgumentParser(
        prog='print_map_pose',
        description='实时输出 map -> base_footprint 的相对位置与 yaw',
        add_help=False)
    parser.add_argument('--map', '-m', dest='map_frame',
                        help='父坐标系（等价于 -p map_frame:=...）')
    parser.add_argument('--base', '-b', dest='base_frame',
                        help='子坐标系（等价于 -p base_frame:=...）')
    parser.add_argument('--rate', '-r', type=float,
                        help='输出频率 Hz（等价于 -p rate:=...）')
    parser.add_argument('--timeout', type=float,
                        help='每次 TF 查询超时秒数（等价于 -p timeout:=...）')
    parser.add_argument('--lines', action='store_true', default=None,
                        help='每帧输出新行（等价于 -p newline:=true）')
    return parser


class MapPosePrinter(Node):
    """定时查询 map->base 的 TF 并打印位置与偏航角。"""

    def __init__(self, defaults: dict):
        super().__init__('map_pose_printer')

        # declare_parameter 的第二个位置参数只是默认值：CLI 的 -p / launch 传参
        # 会覆盖它，所以「ROS 参数优先于短选项」这一层优先级是自动成立的。
        self.map_frame = str(self.declare_parameter(
            'map_frame', defaults.get('map_frame', DEFAULT_MAP_FRAME)).value)
        self.base_frame = str(self.declare_parameter(
            'base_frame', defaults.get('base_frame', DEFAULT_BASE_FRAME)).value)
        rate = float(self.declare_parameter(
            'rate', defaults.get('rate', DEFAULT_RATE)).value)
        timeout = float(self.declare_parameter(
            'timeout', defaults.get('timeout', DEFAULT_TIMEOUT)).value)
        newline_param = bool(self.declare_parameter(
            'newline', defaults.get('newline', False)).value)

        if rate <= 0.0:
            self.get_logger().error(f'rate={rate} 非法（必须大于 0），回退到 {DEFAULT_RATE} Hz')
            rate = DEFAULT_RATE
        if timeout <= 0.0:
            timeout = DEFAULT_TIMEOUT

        self.rate = rate
        self.timeout = Duration(seconds=timeout)
        # 重定向到文件时 \r 刷新没有意义，自动退化成逐行输出
        self.newline = newline_param or (not sys.stdout.isatty())
        self.missing_since = None
        self.warned = False

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.timer = self.create_timer(1.0 / self.rate, self.tick)

        self.get_logger().info(
            f'监听 {self.map_frame} -> {self.base_frame}，{self.rate:.0f} Hz，Ctrl-C 退出')

    def tick(self) -> None:
        """定时器回调：查一次 TF，拿到就打印，拿不到就低频提示一次。"""
        try:
            tf = self.buffer.lookup_transform(
                self.map_frame, self.base_frame, RosTime(), self.timeout)
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            # TF 还没就绪：低频提示一次，不刷屏
            self._warn_missing(e)
            return

        if self.missing_since is not None:
            self.get_logger().info('TF 已就绪')
            self.missing_since = None
            self.warned = False

        t = tf.transform.translation
        yaw_deg = math.degrees(yaw_from_quat(tf.transform.rotation))

        line = (f'{self.map_frame}->{self.base_frame}  '
                f'pos=({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) m  '
                f'yaw={yaw_deg:.1f} deg')

        if self.newline:
            print(line, flush=True)
        else:
            # \r 原地刷新；清掉尾部残留字符
            sys.stdout.write('\r' + line + ' ' * 4)
            sys.stdout.flush()

    def _warn_missing(self, exc: Exception) -> None:
        """TF 缺失时的提示，同一段缺失期只提示一次。"""
        if self.missing_since is None:
            self.missing_since = time.time()
        if self.warned or time.time() - self.missing_since <= 3.0:
            return
        self.warned = True
        msg = f'等待 {self.map_frame} -> {self.base_frame} 的 TF'
        # ConnectivityException 说明链断了，多半是定位没起来
        if isinstance(exc, ConnectivityException):
            msg += '（TF 链不连通：检查定位/地图是否已加载）'
        elif isinstance(exc, LookupException):
            msg += '（帧不存在：检查 map_frame/base_frame 参数是否正确）'
        self.get_logger().warn(msg)


def main() -> None:
    """入口：解析参数、起节点、跑到 Ctrl-C。"""
    legacy_args, _unknown = legacy_arg_parser().parse_known_args(
        remove_ros_args(sys.argv)[1:])

    defaults = {}
    if legacy_args.map_frame:
        defaults['map_frame'] = legacy_args.map_frame
    if legacy_args.base_frame:
        defaults['base_frame'] = legacy_args.base_frame
    if legacy_args.rate is not None:
        defaults['rate'] = legacy_args.rate
    if legacy_args.timeout is not None:
        defaults['timeout'] = legacy_args.timeout
    if legacy_args.lines is not None:
        defaults['newline'] = legacy_args.lines

    rclpy.init()
    node = MapPosePrinter(defaults)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if not node.newline:
            sys.stdout.write('\n')
            sys.stdout.flush()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
