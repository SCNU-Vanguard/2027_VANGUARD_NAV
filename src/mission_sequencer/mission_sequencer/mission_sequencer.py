#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mission_sequencer —— 一条固定的比赛动作序列（一次性脚本，跑完退出）。

时序::

    ┌─ 1. follow_waypoints  ──► 目标点 1（nav2 waypoint_follower）
    │
    ├─ 2. /gimbal_telec_state 连发 5 帧 1（默认 20 Hz）
    │
    ├─ 3. 等 3 s
    │
    ├─ 4. /rotate_to_angle  ──► 顺时针（向右）转 90°，等动作结束
    │
    ├─ 5. follow_waypoints  ──► 目标点 2
    │
    └─ 6. /gimbal_telec_state 连发 5 帧 0 ──► 退出（0 = 成功，1 = 有环节失败）

角度约定（跟 ``pb_rotate_to_angle`` 一致）：单位弧度，``0`` 指向 map 的 ``+x``，
**顺时针为正**。动作端要的是**绝对角**，所以"顺时针转 90°"默认按
``目标 = 当前角 + π/2`` 现算（当前角由 ``map -> base_footprint`` 的 TF 取，
再取负号换到"顺时针为正"的约定）；想直接给绝对角就设 ``rotate_absolute_rad``。

用法::

    # 仿真（机器人在 red_standard_robot1 命名空间下）
    ros2 run mission_sequencer mission_sequencer --ros-args \
        -r __ns:=/red_standard_robot1 -p use_sim_time:=true

    # 或者用 launch（顺带把参数都摊开）
    ros2 launch mission_sequencer mission_sequence.launch.py \
        namespace:=red_standard_robot1 use_sim_time:=true

参数全在下面 ``_declare()`` 里，也可以用 ``-p 名字:=值`` 临时改。

注意：Humble 的 ``RcutilsLogger`` 不支持 ``%`` 占位符 + 位置参数，
本文件里所有日志都是先用 f-string 拼好再传的。
"""

import math
import sys
import time

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from pb_rotate_to_angle.action import RotateToAngle
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient, get_action_server_names_and_types_by_node
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import UInt8

from mission_sequencer.actions import send_goal_and_wait, spin_for, spin_until


def wrap_radians(angle):
    """把角度折到 [-π, π)；动作端自己也会折，但发之前折一下日志更好看。"""
    return math.atan2(math.sin(angle), math.cos(angle))


class MissionSequencer(Node):
    """按固定时序跑完整条任务；``run()`` 返回 True 表示全部环节成功。"""

    def __init__(self):
        super().__init__('mission_sequencer')
        self._declare()

        # ---- 动作客户端：用相对名，跟随节点命名空间（仿真在 red_standard_robot1 下）----
        self._follow_client = ActionClient(self, FollowWaypoints, self.follow_action)
        self._rotate_client = ActionClient(self, RotateToAngle, self.rotate_action)

        # ---- 云台伸缩标志：跨命名空间的全局话题，所以默认带前导斜杠 ----
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE
        self._telec_pub = self.create_publisher(UInt8, self.telec_topic, qos)

        # ---- TF：只在"相对转角"模式用来算当前角 ----
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._last_follow_log = 0.0
        self._last_rotate_log = 0.0
        self._last_telec_tick = 0.0
        self._follow_goal_seq = 0

    # ------------------------------------------------------------------ 参数

    def _declare(self):
        d = self.declare_parameter

        # 目标点（换成你的坐标即可）
        d('waypoint1_x', -1.85)
        d('waypoint1_y', 2.07)
        d('waypoint1_yaw_deg', 0.0)
        d('waypoint2_x', 1.85)
        d('waypoint2_y', -1.90)
        d('waypoint2_yaw_deg', 90.0)

        # 导航
        d('frame_id', 'map')
        d('follow_action', 'follow_waypoints')
        d('goal_timeout', 300.0)      # 单段导航最长等多久 [s]
        d('server_timeout', 30.0)     # 等动作服务器出现的最长时间 [s]
        # goal 被接受后，多久一帧反馈都没收到就判定"没人执行"（重复服务器抢答）
        d('feedback_watchdog', 8.0)
        # TF 已经显示"在目标点附近"时，看门狗还可以额外等多久（给最后几米/对准留时间）
        d('feedback_watchdog_grace', 30.0)
        # 到达的 TF 兜底：waypoint_follower 迟迟不收尾时，靠位置自己判到达
        d('arrive_fallback', True)
        # 到达半径。默认 0 = 自动跟随 nav2 的 xy_goal_tolerance：
        #   仿真 nav2_params.yaml 是 0.15，实车是 0.02，写死任何一个都不合适。
        #   填正数则强制使用该值；<=0 且自动读取失败时才关闭兜底。
        d('arrive_radius', 0.0)
        d('arrive_hold', 1.0)      # 需要在这个半径内持续多久 [s]
        # 自动读 nav2 的 goal checker 参数（读不到就走默认 0.15）
        d('arrive_radius_auto', True)
        d('controller_node', 'controller_server')   # 读参数的节点（自动拼上命名空间）
        d('arrive_radius_fallback', 0.15)           # 读不到 nav2 参数时用这个

        # 云台伸缩标志
        d('telec_topic', '/gimbal_telec_state')
        d('telec_value_arrive', 1)    # 到点 1 后发什么
        d('telec_value_finish', 0)    # 到点 2 后发什么
        d('telec_burst_count', 5)
        d('telec_rate', 20.0)
        d('telec_hold_during_rotate', False)  # 见 README「关于 1 的持续发送」

        # 转向
        d('rotate_action', 'rotate_to_angle')
        d('wait_before_rotate', 3.0)
        d('rotate_delta_deg', 90.0)   # 正 = 顺时针（向右）
        # 空串 = 不指定，按"当前角 + rotate_delta_deg"算；填数值则直接当作绝对角
        d('rotate_absolute_rad', '')
        d('rotate_timeout', 60.0)
        d('map_frame', 'map')
        d('base_frame', 'base_footprint')
        d('tf_timeout', 5.0)

        # 通信鲁棒性
        d('response_timeout', 5.0)
        d('max_send_attempts', 5)

        g = self.get_parameter
        self.frame_id = g('frame_id').value
        self.follow_action = g('follow_action').value
        self.goal_timeout = float(g('goal_timeout').value)
        self.server_timeout = float(g('server_timeout').value)
        self.feedback_watchdog = max(0.0, float(g('feedback_watchdog').value))
        self.feedback_watchdog_grace = max(
            self.feedback_watchdog, float(g('feedback_watchdog_grace').value))
        self.arrive_fallback = bool(g('arrive_fallback').value)
        self.arrive_radius_param = float(g('arrive_radius').value)
        self.arrive_radius_auto = bool(g('arrive_radius_auto').value)
        self.controller_node = g('controller_node').value
        self.arrive_radius_fallback = float(g('arrive_radius_fallback').value)
        self._arrive_radius_resolved = None
        # 先给个占位值，真正生效前会调 _resolve_arrive_radius()
        self.arrive_radius = (self.arrive_radius_param if self.arrive_radius_param > 0.0
                              else self.arrive_radius_fallback)
        self.arrive_hold = max(0.0, float(g('arrive_hold').value))

        self.telec_topic = g('telec_topic').value
        self.telec_value_arrive = int(g('telec_value_arrive').value)
        self.telec_value_finish = int(g('telec_value_finish').value)
        self.telec_burst_count = max(1, int(g('telec_burst_count').value))
        self.telec_rate = max(1.0, float(g('telec_rate').value))
        self.telec_hold = bool(g('telec_hold_during_rotate').value)

        self.rotate_action = g('rotate_action').value
        self.wait_before_rotate = max(0.0, float(g('wait_before_rotate').value))
        self.rotate_delta_deg = float(g('rotate_delta_deg').value)
        self.rotate_absolute_raw = self._parse_optional_float(g('rotate_absolute_rad').value)
        self.rotate_timeout = float(g('rotate_timeout').value)
        self.map_frame = g('map_frame').value
        self.base_frame = g('base_frame').value
        self.tf_timeout = max(0.1, float(g('tf_timeout').value))

        self.response_timeout = max(0.2, float(g('response_timeout').value))
        self.max_send_attempts = max(1, int(g('max_send_attempts').value))

        self.waypoint1 = (
            float(g('waypoint1_x').value), float(g('waypoint1_y').value),
            float(g('waypoint1_yaw_deg').value))
        self.waypoint2 = (
            float(g('waypoint2_x').value), float(g('waypoint2_y').value),
            float(g('waypoint2_yaw_deg').value))

    @staticmethod
    def _parse_optional_float(raw):
        """空串 / nan / 非法值 -> nan（表示"没指定"）。

        这个参数故意声明成 string：从 launch 或 ``-p`` 传数值时，字符串型参数不会
        因为类型不匹配被 rclcpp 拒掉，解析交给我们自己做。
        """
        if raw is None:
            return float('nan')
        text = str(raw).strip()
        if not text:
            return float('nan')
        try:
            return float(text)
        except ValueError:
            return float('nan')

    # ------------------------------------------------------------- 主流程

    def run(self):
        """返回 True = 六个环节全部成功。任何一环失败都立刻结束，不再往下走。"""
        self._resolve_arrive_radius()
        self._log_plan()

        self.get_logger().info('=== [1/6] 前往目标点 1 ===')
        if not self._goto('目标点1', self.waypoint1):
            return False

        self.get_logger().info(
            f'=== [2/6] {self.telec_topic} -> {self.telec_value_arrive}'
            f'（{self.telec_burst_count} 帧）===')
        self._publish_telec_burst(self.telec_value_arrive)

        self.get_logger().info(f'=== [3/6] 等待 {self.wait_before_rotate:.1f} s ===')
        spin_for(self, self.wait_before_rotate)
        if not rclpy.ok():
            return False

        self.get_logger().info(
            f'=== [4/6] 调 {self.rotate_action} 顺时针转 {self.rotate_delta_deg:.1f}° ===')
        if not self._rotate():
            return False

        self.get_logger().info('=== [5/6] 前往目标点 2 ===')
        if not self._goto('目标点2', self.waypoint2):
            return False

        self.get_logger().info(
            f'=== [6/6] {self.telec_topic} -> {self.telec_value_finish}'
            f'（{self.telec_burst_count} 帧）===')
        self._publish_telec_burst(self.telec_value_finish)
        return True

    def _log_plan(self):
        x1, y1, yaw1 = self.waypoint1
        x2, y2, yaw2 = self.waypoint2
        mode = '固定绝对角' if math.isfinite(self.rotate_absolute_raw) else '当前角 + 增量'
        self.get_logger().info(f'任务计划（坐标系 {self.frame_id}）：')
        self.get_logger().info(f'  目标点1  x={x1:6.2f} y={y1:6.2f} yaw={yaw1:6.1f}°')
        self.get_logger().info(
            f'  然后    {self.telec_topic} -> {self.telec_value_arrive}'
            f' × {self.telec_burst_count} 帧 @ {self.telec_rate:.0f} Hz')
        self.get_logger().info(
            f'  等 {self.wait_before_rotate:.1f} s -> {self.rotate_action}'
            f' 顺时针 {self.rotate_delta_deg:.1f}°（{mode}）')
        if self.arrive_fallback and self.arrive_radius > 0.0:
            self.get_logger().info(
                f'  到达兜底 {self.arrive_radius:.3f} m / 停稳 {self.arrive_hold:.1f} s'
                '（nav2 不收尾时按位置判到达）')
        self.get_logger().info(f'  目标点2  x={x2:6.2f} y={y2:6.2f} yaw={yaw2:6.1f}°')
        self.get_logger().info(
            f'  最后    {self.telec_topic} -> {self.telec_value_finish}'
            f' × {self.telec_burst_count} 帧')

    # ------------------------------------------------------------- 环节实现

    def _goto(self, label, waypoint):
        """把单个目标点包成一个 FollowWaypoints goal 发出去，等到点为止。

        到达判据有两路，谁先满足就算到：

        1. 动作正常返回 ``SUCCEEDED`` 且 ``missed_waypoints`` 为空；
        2. **TF 兜底**：``map -> base_footprint`` 的位置已经在目标点
           ``arrive_radius`` 以内并稳定 ``arrive_hold`` 秒。
           这条路专门对付"车已经站到位、但 waypoint_follower 迟迟不收尾"的情况——
           实测它的 execute 要等底层 ``NavigateToPose`` 返回才会 succeed，若 BT 收尾
           卡住（代价地图还在更新、controller 没退出），就会一直刷同一帧反馈。
           原实现里这就表现为"到达后卡住，只有『导航中：正在前往第 N 个点』在刷"。

        TF 兜底命中后会把 goal 取消掉，免得后面 cron 再触发一次导航，并继续往下走。
        """
        self.get_logger().info(f'-> {label}: 发送目标点 ({waypoint[0]:.2f}, {waypoint[1]:.2f})')
        if not self._follow_client.wait_for_server(timeout_sec=self.server_timeout):
            self.get_logger().error(
                f'等不到 {self.follow_action} 动作服务器（{self.server_timeout:.0f} s）。'
                '逐项排查：')
            self.get_logger().error('  1) nav2 起了没：ros2 node list | grep waypoint_follower')
            self.get_logger().error(
                '  2) 名字对不对：ros2 action list | grep follow_waypoints'
                '（仿真默认带 /red_standard_robot1 前缀，用 -r __ns:=/red_standard_robot1 '
                '或 launch 的 namespace 参数对齐）')
            self.get_logger().error(
                '  3) 生命周期 active 没：ros2 lifecycle get <ns>/waypoint_follower')
            return False

        goal = FollowWaypoints.Goal()
        goal.poses = [self._make_pose(waypoint, label)]

        self._follow_goal_seq += 1
        goal_seq = self._follow_goal_seq
        self._last_follow_log = 0.0

        # TF 兜底的"停留计时"从发 goal 之后才开始，避免"本来就在目标点附近"被瞬间判到。
        arrived_since = {'t': None}

        def _arrive_fallback():
            """返回 True = 已按 TF 判为到达。也在 tick 里跑，所以不会卡住日志。"""
            return self._arrived_by_tf(label, waypoint, arrived_since)

        status, result, error, arrived_by_tf = send_goal_and_wait(
            self, self._follow_client, goal,
            action_label=f'{self.follow_action}（{label}）',
            action_name=f'/{self.follow_action}',
            feedback_cb=lambda msg, seq=goal_seq: self._on_follow_feedback(msg, label, seq),
            response_timeout=self.response_timeout,
            goal_timeout=self.goal_timeout,
            feedback_watchdog=self.feedback_watchdog,
            feedback_watchdog_grace=self.feedback_watchdog_grace,
            success_probe=_arrive_fallback if self.arrive_fallback else None,
            max_attempts=self.max_send_attempts,
        )

        if arrived_by_tf:
            self.get_logger().warn(
                f'{label}: 动作还没返回结果，但 TF 显示已在目标点 '
                f'{self.arrive_radius:.2f} m 内并停稳 {self.arrive_hold:.1f} s，'
                '按到达处理并继续（如频繁出现，说明 waypoint_follower 收尾卡住）')
            self.get_logger().info(
                f'{label}: 已到达 ({waypoint[0]:.2f}, {waypoint[1]:.2f})')
            return True

        if error:
            self.get_logger().error(error)
            return False

        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                f'{label}: 未成功结束（status={status}：4=成功 5=取消 6=中止），'
                '车可能还停在半路')
            return False

        missed = list(getattr(result, 'missed_waypoints', [])) if result is not None else []
        if missed:
            self.get_logger().error(f'{label}: 有 {len(missed)} 个点没到达（missed={missed}）')
            return False

        self.get_logger().info(f'{label}: 已到达 ({waypoint[0]:.2f}, {waypoint[1]:.2f})')
        return True

    def _arrived_by_tf(self, label, waypoint, arrived_since):
        """TF 兜底判据：位置进入 ``arrive_radius`` 且持续 ``arrive_hold`` 秒。"""
        if self.arrive_radius <= 0.0 or self.arrive_hold < 0.0:
            return False
        pose = self._current_pose()
        if pose is None:
            return False
        dist = math.hypot(pose[0] - waypoint[0], pose[1] - waypoint[1])
        now = time.monotonic()
        if dist > self.arrive_radius:
            arrived_since['t'] = None
            return False
        if arrived_since['t'] is None:
            arrived_since['t'] = now
            self.get_logger().info(
                f'{label}: 位置已进入 {self.arrive_radius:.2f} m（距目标 {dist:.2f} m），'
                f'稳定 {self.arrive_hold:.1f} s 后判到达')
            return False
        if now - arrived_since['t'] >= self.arrive_hold:
            self.get_logger().info(f'{label}: TF 确认到达（距目标 {dist:.2f} m）')
            return True
        return False

    def _resolve_arrive_radius(self):
        """确认到达兜底半径：优先显式参数，其次读 nav2 的 xy_goal_tolerance。

        为什么不用一个写死的默认值：本工程两份 nav2 参数差别很大——
            仿真 config/simulation/nav2_params.yaml  xy_goal_tolerance = 0.15
            实车 config/reality/nav2_params.yaml     xy_goal_tolerance = 0.02
        写死 0.2 比仿真门槛还宽（车离目标 19 cm 就判"到了"），写死 0.02 在仿真里又太严
        （TF 噪声会让兜底永远不触发）。所以直接问 nav2 要这个值，兜底判据与 nav2
        的"到点"门槛保持一致；只在 nav2 该说到了却不收尾时补位，而不是提前抢答。

        读取失败（nav2 没起 / 参数名改了）时退回 arrive_radius_fallback。
        """
        if self.arrive_radius_param > 0.0:
            self.arrive_radius = self.arrive_radius_param
            self.get_logger().info(
                f'到达兜底半径 = {self.arrive_radius:.3f} m（参数 arrive_radius 指定）')
            return

        if not self.arrive_radius_auto:
            self.arrive_radius = 0.0
            self.get_logger().info('到达兜底已关闭（arrive_radius<=0 且 arrive_radius_auto=false）')
            return

        value = self._read_nav2_goal_tolerance()
        if value is not None and value > 0.0:
            # 略放宽一点做安全余量：TF 有延迟、停车会轻微漂移
            self.arrive_radius = value
            self.get_logger().info(
                f'到达兜底半径 = {self.arrive_radius:.3f} m'
                f'（自动读取 {self._controller_full_name()} 的 general_goal_checker.'
                'xy_goal_tolerance）')
            return

        self.arrive_radius = self.arrive_radius_fallback
        self.get_logger().warn(
            f'读不到 {self._controller_full_name()} 的 general_goal_checker.xy_goal_tolerance，'
            f'回退到 {self.arrive_radius:.3f} m（可用 -p arrive_radius:=... 强制指定）')

    def _controller_full_name(self):
        name = self.controller_node.lstrip('/')
        ns = self.get_namespace().strip('/')
        return f'/{ns}/{name}' if ns else f'/{name}'

    def _read_nav2_goal_tolerance(self):
        """向 controller_server 的 parameter 服务要 xy_goal_tolerance，取不到返回 None。"""
        full = self._controller_full_name()
        service = f'{full}/get_parameters'
        client = self.create_client(GetParameters, service)
        try:
            if not client.wait_for_service(timeout_sec=self.tf_timeout):
                self.get_logger().debug(f'没有 {service} 服务（{full} 没起？）')
                return None

            request = GetParameters.Request()
            request.names = ['general_goal_checker.xy_goal_tolerance']
            future = client.call_async(request)
            if not spin_until(self, future, self.tf_timeout):
                self.get_logger().debug(f'{service} 调用超时')
                return None
            response = future.result()
            if not response or not response.values:
                return None
            param = response.values[0]
            # type 0 = NOT_SET（参数名不存在，常见于换了 goal checker 插件）
            if param.type == 0 or not math.isfinite(param.double_value) \
                    or param.double_value <= 0.0:
                return None
            return param.double_value
        except Exception as exc:  # noqa: BLE001 - 读参数失败不该让任务挂掉
            self.get_logger().debug(f'读 {service} 失败: {exc}')
            return None
        finally:
            self.destroy_client(client)

    def _check_single_server(self, action_name, action_type_name):
        """一个动作只能有**一个**服务器，否则客户端会"只认第一个响应、丢弃其余的"。

        典型翻车：导航 launch 起了一份 waypoint_follower，别处（ROS2_LIBXR、另开的终端、
        上一次没退干净的进程）又起了一份。这时 send_goal 的响应可能被那份**没在跑**的
        抢答——客户端以为目标被接受，于是永远等不到 result，日志里只剩
        "导航中：正在前往第 N 个点"在刷，流程不往下走。
        客户端在这种情况下会打印 "Ignoring unexpected goal response"。

        rclpy 只提供"按节点查动作"的 graph 接口，没有"数某个动作有几个 server"的直接方法，
        所以这里按节点名扫一遍算数量；扫不到就只提示、不拦截。
        """
        full = action_name if action_name.startswith('/') else f'/{action_name}'
        try:
            servers = self._count_action_servers(full, action_type_name)
        except Exception:  # noqa: BLE001 - graph 查询失败不该影响任务
            return
        if servers is None:
            return
        if servers > 1:
            self.get_logger().error(
                f'{full} 上有 {servers} 个动作服务器，一个动作只允许 1 个。'
                '客户端只认第一个响应，其余丢弃，很容易就此卡死。'
                '排查：ros2 node list 看是否有两个 waypoint_follower / '
                'rotate_to_angle_server；ps -ef | grep -E "waypoint_follower|nav2|libxr"')
        elif servers == 0:
            self.get_logger().warn(f'{full} 暂时没在 graph 里出现（可能还没发现）')

    def _count_action_servers(self, full_name, action_type_name):
        """按 graph 里的节点逐个查它提供的 action，统计名字匹配的 server 数量。

        返回 None 表示查不到（不支持/出错），调用方据此跳过检查。
        """
        count = 0
        for node_name in self.get_node_names_and_namespaces():
            name, namespace = node_name
            try:
                pairs = get_action_server_names_and_types_by_node(self, name, namespace)
            except Exception:  # noqa: BLE001 - 节点刚好退出时 rcl 会抛
                continue
            for action, types in pairs:
                if action == full_name and action_type_name in types:
                    count += 1
        return count

    def _on_follow_feedback(self, msg, label, goal_seq):
        """waypoint_follower 在收尾阶段会**持续刷同一帧**反馈。

        真实 nav2 里，车到达后 waypoint_follower 还要跑 BT 的收尾（清零速度、算结果），
        这段时间反馈照发不误；如果这段时间里再叠加别的断点（例如转向前刚好要等
        NavigateToPose 结束），就会看起来像"到了但一直刷导航中"。
        所以这里不再拿反馈当到达判据，只做限频日志，并明确带上目标点标签和序号，
        避免把"目标点 2 的反馈"误读成"又回到第 1 个点"。
        """
        now = time.monotonic()
        if now - self._last_follow_log < 1.0:
            return
        self._last_follow_log = now
        self.get_logger().info(
            f'[{label} #{goal_seq}] 导航中：正在前往第 '
            f'{msg.feedback.current_waypoint + 1} 个点（反馈）')

    def _make_pose(self, waypoint, label):
        x, y, yaw_deg = waypoint
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        yaw = math.radians(yaw_deg)
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = math.sin(yaw * 0.5)
        pose.pose.orientation.w = math.cos(yaw * 0.5)
        self.get_logger().debug(f'{label}: 位姿 ({x:.2f}, {y:.2f}, yaw {yaw_deg:.1f}°)')
        return pose

    def _rotate(self):
        """调 rotate_to_angle 转到位；转完立刻往下走，不改 telec（除非开了心跳）。"""
        target_rad, how = self._resolve_rotate_target()
        if target_rad is None:
            return False
        self.get_logger().info(f'转向目标：{target_rad:.4f} rad（{how}）')

        if not self._rotate_client.wait_for_server(timeout_sec=self.server_timeout):
            self.get_logger().error(
                f'等不到 {self.rotate_action} 动作服务器（{self.server_timeout:.0f} s）。'
                '检查 nav2 是否带 use_rotate_to_angle，或 ros2 action list | grep rotate')
            return False

        goal = RotateToAngle.Goal()
        goal.target_angle_rad = float(target_rad)

        self._check_single_server(self.rotate_action, 'pb_rotate_to_angle/action/RotateToAngle')
        self._last_rotate_log = 0.0
        status, result, error, probe_hit = send_goal_and_wait(
            self, self._rotate_client, goal,
            action_label=self.rotate_action,
            action_name=f'/{self.rotate_action}',
            feedback_cb=self._on_rotate_feedback,
            tick=self._telec_tick if self.telec_hold else None,
            response_timeout=self.response_timeout,
            goal_timeout=self.rotate_timeout,
            feedback_watchdog=self.feedback_watchdog,
            max_attempts=self.max_send_attempts,
        )
        if probe_hit:   # 转向没有 probe，理论上不会走到这里
            self.get_logger().warn('转向被判提前完成（异常路径），按成功继续')
            return True

        if error:
            self.get_logger().error(error)
            return False

        if result is not None:
            self.get_logger().info(
                f'转向结束：status={status} success={result.success} '
                f'timed_out={result.timed_out} 最终={result.final_angle_rad:.4f} rad '
                f'残差={result.residual_error_rad:.4f} rad msg="{result.message}"')

        ok = status == GoalStatus.STATUS_SUCCEEDED and result is not None and result.success
        if not ok:
            self.get_logger().error('转向没成功，按失败处理（不继续跑目标点 2）')
            return False
        self.get_logger().info('转向完成')
        return True

    def _on_rotate_feedback(self, msg):
        now = time.monotonic()
        if now - self._last_rotate_log < 0.5:
            return
        self._last_rotate_log = now
        fb = msg.feedback
        self.get_logger().info(
            f'转动中：当前 {fb.current_angle_rad:.3f} rad | '
            f'误差 {fb.error_rad:.3f} rad | 累计云台 {fb.commanded_gimbal_yaw_rad:.3f} rad')

    def _resolve_rotate_target(self):
        """返回 ``(target_rad, 说明)``；拿不到当前角时 target 为 None。"""
        if math.isfinite(self.rotate_absolute_raw):
            return wrap_radians(self.rotate_absolute_raw), '参数 rotate_absolute_rad 指定'

        current = self._current_angle()
        if current is None:
            self.get_logger().error(
                f'拿不到 {self.map_frame} -> {self.base_frame} 的 TF，无法按'
                f'"当前角 + {self.rotate_delta_deg:.1f}°"算目标；给 rotate_absolute_rad '
                '一个绝对角，或修好 TF（仿真里 base_frame 常是 gimbal_yaw_fake）')
            return None, ''

        delta = math.radians(self.rotate_delta_deg)
        target = wrap_radians(current + delta)
        return target, f'当前 {current:+.4f} rad + {self.rotate_delta_deg:+.1f}°'

    def _current_pose(self):
        """取 ``map -> base_footprint`` 的 (x, y)；拿不到返回 None（不阻塞）。"""
        try:
            tf = self._tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except tf2_ros.TransformException:
            return None
        t = tf.transform.translation
        return t.x, t.y

    def _current_angle(self):
        """动作端约定的"角度"= ``-yaw(map -> base)``，顺时针为正。"""
        deadline = time.monotonic() + self.tf_timeout
        while rclpy.ok():
            try:
                tf = self._tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
                q = tf.transform.rotation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.get_logger().info(
                    f'当前 yaw(map)={yaw:.4f} rad -> 动作约定角 {-yaw:.4f} rad')
                return wrap_radians(-yaw)
            except tf2_ros.TransformException:
                if time.monotonic() >= deadline:
                    return None
                spin_for(self, 0.05)
        return None

    # --------------------------------------------------------------- 工具

    def _publish_telec_burst(self, value):
        """按 telec_rate 连发 count 帧；不一次性怼出去，避免被下游丢帧。"""
        period = 1.0 / self.telec_rate
        msg = UInt8()
        msg.data = int(value)
        for i in range(self.telec_burst_count):
            self._telec_pub.publish(msg)
            self.get_logger().debug(
                f'已发 {self.telec_topic}={value}（{i + 1}/{self.telec_burst_count}）')
            if i + 1 < self.telec_burst_count:
                spin_for(self, period)
        self.get_logger().info(
            f'已发 {self.telec_burst_count} 帧 {self.telec_topic}={value}'
            f'（{self.telec_rate:.0f} Hz）')

    def _telec_tick(self):
        """telec_hold_during_rotate=True 时，转向期间按 telec_rate 补心跳。"""
        now = time.monotonic()
        if now - self._last_telec_tick < 1.0 / self.telec_rate:
            return
        self._last_telec_tick = now
        msg = UInt8()
        msg.data = self.telec_value_arrive
        self._telec_pub.publish(msg)


def main(argv=None):
    rclpy.init(args=argv)
    node = None
    ok = False
    try:
        node = MissionSequencer()
        ok = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        ok = False
    finally:
        if node is not None and rclpy.ok():
            if ok:
                node.get_logger().info('整条任务完成，退出')
            else:
                node.get_logger().error('任务未完成（中途失败或被 Ctrl-C 打断），退出')
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    # 退出码方便外面脚本 / launch 判断：0 = 全流程成功，1 = 有环节失败
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
