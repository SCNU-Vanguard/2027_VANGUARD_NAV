#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fake_mission_stack —— 不启 nav2 也能把 mission_sequencer 跑通的最小替身。

它提供：

* ``follow_waypoints`` 动作服务器（nav2_msgs/FollowWaypoints）：收下目标点，
  等 ``travel_time`` 秒后返回成功、``missed_waypoints=[]``，并把收到的点位打印出来；
* ``rotate_to_angle`` 动作服务器（pb_rotate_to_angle/RotateToAngle）：收下目标角，
  等 ``rotate_time`` 秒后返回 ``success=True``，途中发几次 feedback；
* 静态 TF ``map -> base_footprint``（yaw 由 ``base_yaw_rad`` 决定），让
  mission_sequencer 能算出"当前角"；
* ``/gimbal_telec_state`` 的订阅者：记录下来，退出时按顺序打印（用于核对 5×1 / 5×0）。

用法（两个终端）::

    # 终端 1：替身
    ros2 run mission_sequencer fake_mission_stack --ros-args \\
        -p base_yaw_rad:=0.3 -p lifetime:=30.0

    # 终端 2：真正的任务脚本
    ros2 run mission_sequencer mission_sequencer --ros-args \\
        -p wait_before_rotate:=0.5 -p server_timeout:=5.0

这只是**离线干跑**工具：不验证导航/SLAM/串口，只验证动作名、话题名、参数、
调用顺序和收尾逻辑对不对。
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters
from nav2_msgs.action import FollowWaypoints
from pb_rotate_to_angle.action import RotateToAngle
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import UInt8
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class FakeMissionStack(Node):

    def __init__(self):
        super().__init__('fake_mission_stack')
        self.declare_parameter('travel_time', 0.4)
        # 模拟真实"到点前的静默"：车还在路上、离目标还远时，waypoint_follower
        # **不发任何反馈**（它只在切换航点时发）。这段时间里 TF 位置还不在目标点附近。
        self.declare_parameter('approach_silence', 0.0)
        # 模拟 nav2：提供一个 controller_server 的 get_parameters 服务，
        # 返回 general_goal_checker.xy_goal_tolerance，用来验证自动读取兜底半径。
        self.declare_parameter('expose_goal_tolerance', True)
        self.declare_parameter('xy_goal_tolerance', 0.15)
        # 复现"到达后卡住"：模拟 waypoint_follower 收尾卡死——车"到位"了，
        # 但 execute 一直不返回结果，只持续刷同一帧反馈。
        self.declare_parameter('stick_after_arrive', False)
        self.declare_parameter('rotate_time', 0.4)
        self.declare_parameter('base_yaw_rad', 0.3)
        self.declare_parameter('lifetime', 30.0)

        self.travel_time = float(self.get_parameter('travel_time').value)
        self.approach_silence = float(self.get_parameter('approach_silence').value)
        self.stick = bool(self.get_parameter('stick_after_arrive').value)
        self.rotate_time = float(self.get_parameter('rotate_time').value)
        base_yaw = float(self.get_parameter('base_yaw_rad').value)
        self.lifetime = float(self.get_parameter('lifetime').value)

        self._telec = []          # (t, value)
        self._waypoints = []      # [(x, y, yaw_deg)]
        self._rotate_goals = []   # [target_rad]
        self._start = time.monotonic()
        self._reported = False

        self._base_yaw = base_yaw
        self._base_xy = (0.0, 0.0)
        self._tf = StaticTransformBroadcaster(self)
        self._dyn_tf = TransformBroadcaster(self)
        self._publish_static_tf(base_yaw)
        # 每 50 ms 刷一次动态 TF（静态广播无法改位置，"卡住"模式需要把车挪到点上）
        self.create_timer(0.05, self._publish_dynamic_tf)

        self.create_subscription(UInt8, '/gimbal_telec_state', self._on_telec, 20)

        self._follow_server = ActionServer(
            self, FollowWaypoints, 'follow_waypoints',
            execute_callback=self._execute_follow,
            goal_callback=lambda _goal: GoalResponse.ACCEPT,
            handle_accepted_callback=self._on_follow_accepted,
        )
        self._rotate_server = ActionServer(
            self, RotateToAngle, 'rotate_to_angle',
            execute_callback=self._execute_rotate,
            goal_callback=self._on_rotate_goal,
            handle_accepted_callback=self._on_rotate_accepted,
            cancel_callback=lambda _h: CancelResponse.ACCEPT,
        )

        if self.get_parameter('expose_goal_tolerance').value:
            self._param_srv = self.create_service(
                GetParameters, 'controller_server/get_parameters',
                self._on_get_parameters)
            self.get_logger().info(
                '模拟 controller_server：general_goal_checker.xy_goal_tolerance = '
                f'{self.get_parameter("xy_goal_tolerance").value}')

        self.create_timer(0.5, self._check_lifetime)
        self.get_logger().info(
            'fake stack ready | follow_waypoints + rotate_to_angle | map->base_footprint '
            f'yaw={base_yaw:.3f} | lifetime={self.lifetime:.0f}s')

    # -------------------------------------------------- controller_server 参数

    def _on_get_parameters(self, request, response):
        values = []
        for name in request.names:
            if name in ('general_goal_checker.xy_goal_tolerance', 'xy_goal_tolerance'):
                values.append(ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(self.get_parameter('xy_goal_tolerance').value)))
            else:
                values.append(ParameterValue(type=ParameterType.PARAMETER_NOT_SET))
        response.values = values
        return response

    # ------------------------------------------------------------ 静态 TF

    def _publish_position(self, x, y):
        """把 base_footprint 挪到 (x, y)，用于"卡住"模式模拟车已到位。"""
        self._base_xy = (x, y)

    def _publish_dynamic_tf(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = self._base_xy[0]
        tf.transform.translation.y = self._base_xy[1]
        tf.transform.rotation.z = math.sin(self._base_yaw * 0.5)
        tf.transform.rotation.w = math.cos(self._base_yaw * 0.5)
        self._dyn_tf.sendTransform(tf)

    def _publish_static_tf(self, yaw):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'base_footprint'
        tf.transform.rotation.z = math.sin(yaw * 0.5)
        tf.transform.rotation.w = math.cos(yaw * 0.5)
        self._tf.sendTransform(tf)

    # --------------------------------------------------------- follow_waypoints

    def _on_follow_accepted(self, goal_handle):
        for pose in goal_handle.request.poses:
            q = pose.pose.orientation
            yaw = 2.0 * math.atan2(q.z, q.w)
            xyz = (round(pose.pose.position.x, 3), round(pose.pose.position.y, 3),
                   round(math.degrees(yaw), 1))
            self._waypoints.append(xyz)
            self.get_logger().info(
                f'[follow] 收到目标点 ({xyz[0]:.2f}, {xyz[1]:.2f}, yaw {xyz[2]:.1f}°) '
                f'frame={pose.header.frame_id}')
        goal_handle.execute()

    def _execute_follow(self, goal_handle):
        # 同步回调 + time.sleep：MultiThreadedExecutor 下这条线程被占用，
        # 其它回调照常跑，干跑足够用，也避免了 rclpy 里没有 asyncio loop 的坑。
        for i in range(len(goal_handle.request.poses)):
            fb = FollowWaypoints.Feedback()
            fb.current_waypoint = i
            goal_handle.publish_feedback(fb)
            self.get_logger().info(f'[follow] 发反馈 current_waypoint={i}（之后可能长时间静默）')

            if self.approach_silence > 0.0:
                # 在路上但不发反馈、位置也不在目标点附近：考验看门狗"别误判"
                time.sleep(self.approach_silence)

            time.sleep(self.travel_time)

        pose = goal_handle.request.poses[-1].pose.position
        self._publish_position(pose.x, pose.y)

        if self.stick:
            # 复现"车到位但 execute 不收尾"：result 永远不来，反馈也不再发（真实
            # nav2 到点后确实可能长时间不反馈）。靠 mission_sequencer 的 TF 兜底继续。
            self.get_logger().warn(
                f'[follow] 进入"卡住"模式：已到 ({pose.x:.2f}, {pose.y:.2f})，'
                '但不返回 result、也不再发反馈')
            while time.monotonic() - self._start < self.lifetime:
                time.sleep(1.0)
            return FollowWaypoints.Result()

        goal_handle.succeed()
        result = FollowWaypoints.Result()
        return result

    # --------------------------------------------------------- rotate_to_angle

    def _on_rotate_goal(self, goal):
        if not math.isfinite(goal.target_angle_rad):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_rotate_accepted(self, goal_handle):
        self._rotate_goals.append(round(goal_handle.request.target_angle_rad, 4))
        self.get_logger().info(
            f'[rotate] 收到目标角 {goal_handle.request.target_angle_rad:+.4f} rad '
            f'({math.degrees(goal_handle.request.target_angle_rad):+.1f}°)')
        goal_handle.execute()

    def _execute_rotate(self, goal_handle):
        target = goal_handle.request.target_angle_rad
        steps = max(1, int(self.rotate_time / 0.1))
        for i in range(steps):
            fb = RotateToAngle.Feedback()
            fb.target_angle_rad = target
            fb.current_angle_rad = target * (i + 1) / steps
            fb.error_rad = target - fb.current_angle_rad
            goal_handle.publish_feedback(fb)
            time.sleep(0.1)
        goal_handle.succeed()
        result = RotateToAngle.Result()
        result.success = True
        result.timed_out = False
        result.target_angle_rad = target
        result.final_angle_rad = target
        result.residual_error_rad = 0.0
        result.message = 'fake rotate done'
        return result

    # ---------------------------------------------------------------- telec

    def _on_telec(self, msg):
        self._telec.append((round(time.monotonic() - self._start, 2), int(msg.data)))
        self.get_logger().info(f'[telec] 收到 {int(msg.data)}')

    # ------------------------------------------------------------ 生命周期

    def _check_lifetime(self):
        if time.monotonic() - self._start >= self.lifetime:
            self._report()
            self._reported = True
            self.destroy_node()
            rclpy.shutdown()

    def _report(self):
        if self._reported:
            return
        self._reported = True
        print('\n================ 报告 ================')
        print(f'目标点（按顺序）：{self._waypoints}')
        print(f'转向目标（rad）：{self._rotate_goals}')
        values = [v for _t, v in self._telec]
        print(f'telec 共 {len(values)} 帧：{values}')
        print('=====================================')


def main(argv=None):
    rclpy.init(args=argv)
    node = None
    executor = None
    try:
        node = FakeMissionStack()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None and rclpy.ok():
            node._report()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
