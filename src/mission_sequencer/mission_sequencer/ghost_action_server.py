#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""回归用：一个"抢答但不执行"的幽灵动作服务器。

它注册在同名动作 ``follow_waypoints`` 上、accept 一切 goal，但**从不调用**
``handle_accepted_callback`` 里的 ``execute()``，所以没人真正跑这个 goal。

用途：复现"到达目标点后卡住、只刷『导航中：正在前往第 N 个点』"的问题——
同名动作存在两个服务器时，rclpy 客户端只会采用**第一个**响应、丢弃其余的；
一旦第一个响应来自这个幽灵，客户端拿到的 goal handle 永远等不到 result。

用法::

    ros2 run mission_sequencer ghost_action_server --ros-args \
        -p action:=/follow_waypoints -p node_name:=ghost_follow

预期：mission_sequencer 在 ``feedback_watchdog`` 秒后判定"goal 无人执行"并报错退出，
而不是继续傻等到 ``goal_timeout``（默认 300 s）。
"""

import sys

import rclpy
from nav2_msgs.action import FollowWaypoints
from pb_rotate_to_angle.action import RotateToAngle
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node


class GhostActionServer(Node):

    def __init__(self):
        super().__init__('ghost_action_server')
        action = self.declare_parameter('action', '/follow_waypoints').value
        node_name = self.declare_parameter('node_name', 'ghost_follow').value
        kind = self.declare_parameter('type', 'waypoints').value

        # 换个名字，避免和真服务器同名互相 replace
        self._node = Node(node_name)
        action_type = FollowWaypoints if kind == 'waypoints' else RotateToAngle

        self._server = ActionServer(
            self._node, action_type, action,
            execute_callback=self._never_called,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            handle_accepted_callback=self._swallow,   # 关键：不 execute()
        )
        self.get_logger().warn(
            f'ghost 服务器已上线：{node_name} 抢答 {action}（{kind}），但从不执行 goal')

    def _swallow(self, goal_handle):
        self.get_logger().warn(f'抢答了 goal {bytes(goal_handle.goal_id.uuid)[:4].hex()}，丢弃不执行')

    def _never_called(self, goal_handle):
        return FollowWaypoints.Result()


def main(argv=None):
    rclpy.init(args=argv)
    node = None
    executor = None
    try:
        node = GhostActionServer()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.add_node(node._node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
