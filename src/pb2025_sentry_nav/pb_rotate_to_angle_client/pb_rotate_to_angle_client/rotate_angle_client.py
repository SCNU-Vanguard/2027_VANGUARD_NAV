#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按角度旋转底盘的交互式客户端，带 ``/gimbal_telec_state`` 握手。

一次旋转的完整时序::

    telec=1 心跳 ──────────────────────────────────────────┐
    (10 Hz)                                                │
        │        等动作服务器 + arm_delay                    │
        ├──────────────► send_goal /rotate_to_angle         │
        │                      │                             │
        │                      ├─ 成功 / 超时 / 取消 / 拒绝    │
        │                      ▼                             │
        └────────── 保持 hold_before_zero 秒 ────────────────┘
                               │
                               ▼
                    连发 zero_burst 帧 0 → 空闲

为什么 1 必须持续发：视觉端（``sentry_debug_mpc_ros``）把 ``/gimbal_telec_state``
当作**带超时的心跳**处理，超过 500 ms 收不到就按 0 处理；而只有该标志为 1 时，
它才会把 ``/gimbal_angle_cmd`` 累加出来的大 yaw 下发给下位机，为 0 时下发 0。
所以动作执行期间必须保持心跳，并且结束时不能立刻断掉（最后一帧增量还没下发完
就把标志切 0，下位机会收到一个 0 角度），因此留 ``hold_before_zero`` 的缓冲。

``send_goal`` 会重发：动作服务器刚起时，本机可能还没发现它，这时 ``send_goal_async``
发出去的请求会被 DDS 直接丢掉且不会有任何报错（``server_is_ready()`` 在 humble 上
也不可靠，服务器不存在时仍可能返回 True）。所以没收到 goal 响应就按
``response_timeout`` 重发，最多 ``max_send_attempts`` 次。

用法::

    # 交互模式（终端里一行一个角度）
    ros2 run pb_rotate_to_angle_client rotate_angle_client

    # 单次模式（跑完自动退出）
    ros2 run pb_rotate_to_angle_client rotate_angle_client --ros-args \
        -p target_angle_deg:=90.0

角度约定与 ``pb_rotate_to_angle`` 一致：单位度，0° 指向 map 的 +x 轴，
**顺时针（向右）为正**。
"""

import math
import sys
import threading
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt8

from pb_rotate_to_angle.action import RotateToAngle


class RotateAngleClient(Node):
    """发 telec 心跳 → 调动作 → 收尾清零的小状态机。"""

    IDLE = 'idle'
    ARMING = 'arming'      # telec 已置 1，等动作服务器就绪
    RUNNING = 'running'    # goal 已发出
    HOLDING = 'holding'    # goal 已结束，telec 仍为 1 的缓冲期
    CLOSED = 'closed'      # 正在退出，持续发 0

    def __init__(self):
        super().__init__('rotate_angle_client')

        self.declare_parameter('target_angle_deg', math.nan)
        self.declare_parameter('action_name', 'rotate_to_angle')
        self.declare_parameter('telec_topic', '/gimbal_telec_state')
        self.declare_parameter('telec_rate', 10.0)
        self.declare_parameter('arm_delay', 2.0)
        self.declare_parameter('hold_before_zero', 2.0)
        self.declare_parameter('zero_burst', 5)
        self.declare_parameter('response_timeout', 1.5)
        self.declare_parameter('max_send_attempts', 8)
        self.declare_parameter('job_timeout', 30.0)
        self.declare_parameter('linger_on_exit', 0.3)
        self.declare_parameter('feedback_period', 0.5)

        get = self.get_parameter
        self._target_param = float(get('target_angle_deg').value)
        self._action_name = str(get('action_name').value)
        telec_topic = str(get('telec_topic').value)
        rate = max(1.0, float(get('telec_rate').value))
        self._arm_delay = max(0.0, float(get('arm_delay').value))
        self._hold = max(0.0, float(get('hold_before_zero').value))
        self._zero_burst = max(1, int(get('zero_burst').value))
        self._response_timeout = max(0.2, float(get('response_timeout').value))
        self._max_send_attempts = max(1, int(get('max_send_attempts').value))
        self._job_timeout = max(1.0, float(get('job_timeout').value))
        self._linger = max(0.0, float(get('linger_on_exit').value))
        self._fb_period = max(0.0, float(get('feedback_period').value))

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.VOLATILE
        self._telec_pub = self.create_publisher(UInt8, telec_topic, qos)
        self._client = ActionClient(self, RotateToAngle, self._action_name)

        # 输入线程只往 deque 里塞角度，状态机在定时器里消费，避免跨线程回调
        self._pending = deque()
        self._quit_requested = False
        self._cancel_requested = False
        self._stdin_stop = threading.Event()
        self._stdin_thread = None

        self._state = self.IDLE
        self._oneshot = False
        self.exit_requested = False
        self._target = math.nan
        self._goal_handle = None
        self._send_attempt = 0
        self._arm_start = 0.0
        self._send_time = 0.0
        self._hold_until = 0.0
        self._deadline = 0.0
        self._exit_at = 0.0
        self._zero_left = 0
        self._last_fb_log = 0.0

        self._timer = self.create_timer(1.0 / rate, self._on_tick)

        self.get_logger().info(
            f'ready | action=/{self._action_name} | telec={telec_topic} @ {rate:.0f} Hz | '
            f'arm={self._arm_delay:.2f}s hold={self._hold:.2f}s')

    # ------------------------------------------------------------------ 启动

    def start(self) -> bool:
        """决定走单次模式还是交互模式。返回 False 表示无法启动。"""
        if not math.isnan(self._target_param):
            if not math.isfinite(self._target_param):
                self.get_logger().error('target_angle_deg 不是有限数')
                return False
            self._oneshot = True
            self._pending.append(self._target_param)
            self.get_logger().info(f'单次模式: 目标 {self._target_param:+.1f} deg')
            return True

        if not sys.stdin or not sys.stdin.isatty():
            self.get_logger().error(
                '未指定 target_angle_deg，且标准输入不是终端：'
                '请用 -p target_angle_deg:=90.0 或直接 ros2 run 在终端里交互')
            return False

        self._stdin_thread = threading.Thread(
            target=self._stdin_loop, name='stdin', daemon=True)
        self._stdin_thread.start()
        self.get_logger().info('交互模式: 输入角度后回车；c=取消当前动作, q=退出')
        return True

    # -------------------------------------------------------------- 状态机

    def _on_tick(self):
        state = self._state
        if state == self.IDLE:
            self._tick_idle()
        elif state == self.ARMING:
            self._tick_arming()
        elif state == self.RUNNING:
            self._tick_running()
        elif state == self.HOLDING:
            self._tick_holding()
        elif state == self.CLOSED:
            self._tick_closed()

    def _tick_idle(self):
        if self._zero_left > 0:
            self._publish_telec(0)
            self._zero_left -= 1
        if self._quit_requested:
            if self._pending:
                self.get_logger().warn(
                    f'退出：丢弃 {len(self._pending)} 个已排队但未执行的目标')
                self._pending.clear()
            self._begin_exit()
            return
        if self._pending:
            self._begin(self._pending.popleft())

    def _tick_arming(self):
        self._publish_telec(1)
        if self._now() - self._arm_start < self._arm_delay:
            return
        self._send_goal()

    def _tick_running(self):
        self._publish_telec(1)
        now = self._now()

        # 目标还没被接受：以响应超时判活。
        # 注意：humble 上 rclpy 的 server_is_ready() 在服务器并不存在时也可能返回 True，
        # 不能拿它当"发出去就一定有人收"的判据。真正可靠的信号只有"收到 goal 响应"，
        # 所以这里不回退到服务器检测，而是直接重发（见 max_send_attempts）。
        if self._goal_handle is None:
            if now - self._send_time <= self._response_timeout:
                return
            if self._send_attempt < self._max_send_attempts:
                self._send_goal()
                return
            self._finish(
                False,
                f"动作服务器 '/{self._action_name}' 连续 {self._max_send_attempts} 次在 "
                f'{self._response_timeout:.1f}s 内没有响应'
                '（节点没起？名字对不上？用 ros2 action list 确认）')
            return

        if self._cancel_requested:
            self._cancel_requested = False
            self.get_logger().warn('收到取消请求，正在取消当前目标')
            self._goal_handle.cancel_goal_async()
            self._deadline = now + 3.0   # 等 cancel 结果，别再触发 job_timeout
            return

        if now > self._deadline:
            self.get_logger().error(
                f'超过 job_timeout ({self._job_timeout:.1f}s)，强制取消')
            self._goal_handle.cancel_goal_async()
            self._finish(False, 'job_timeout 超时，已请求取消')

    def _tick_holding(self):
        self._publish_telec(1)
        if self._now() >= self._hold_until:
            self._release()

    def _tick_closed(self):
        self._publish_telec(0)
        if self._now() >= self._exit_at:
            if not self.exit_requested:
                self.get_logger().info('已发送 0，退出')
            self.exit_requested = True   # 由 main 的循环收尾，不在回调里 shutdown

    # ------------------------------------------------------------ 动作流程

    def _begin(self, angle: float):
        self._target = float(angle)
        self._state = self.ARMING
        self._arm_start = self._now()
        self._goal_handle = None
        self._send_attempt = 0
        self._zero_left = 0
        self._cancel_requested = False
        self._publish_telec(1)
        self.get_logger().info(
            f'目标 {self._target:+.1f} deg -> telec=1，等待动作服务器')

    def _send_goal(self):
        goal = RotateToAngle.Goal()
        goal.target_angle_deg = float(self._target)

        self._send_attempt += 1
        attempt = self._send_attempt

        self._state = self.RUNNING
        self._send_time = self._now()
        self._deadline = math.inf        # 目标被接受后才开始计时
        self._last_fb_log = 0.0

        if attempt == 1:
            self.get_logger().info(
                f'发送目标 {self._target:+.1f} deg 到 /{self._action_name}')
        else:
            # 上一帧请求多半是在动作服务器被本机发现之前发出去的，DDS 直接丢了
            self.get_logger().warn(
                f'没收到响应，第 {attempt}/{self._max_send_attempts} 次重发目标 '
                f'{self._target:+.1f} deg')

        future = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        future.add_done_callback(lambda f, a=attempt: self._on_goal_response(f, a))

    def _on_goal_response(self, future, attempt):
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001 - 失败原因需要原样报出来
            self._finish(False, f'发送目标失败: {exc}')
            return

        # 迟到的响应：这次尝试已经被后一次重发取代，别让它抢走当前状态
        if attempt != self._send_attempt:
            if goal_handle is not None and goal_handle.accepted:
                goal_handle.cancel_goal_async()
                self.get_logger().warn(
                    f'第 {attempt} 次请求的响应迟到了（已被第 {self._send_attempt} 次取代），'
                    '已请求取消这次迟到的目标')
            return

        if goal_handle is None or not goal_handle.accepted:
            self._finish(False, '目标被动作服务器拒绝')
            return

        # 已经放弃这次目标（比如等响应超时后才被接受）：立刻撤掉，别让车动
        if self._state != self.RUNNING:
            goal_handle.cancel_goal_async()
            self.get_logger().warn('迟到的目标已被接受，但本次任务已超时放弃，已请求取消')
            return

        self._goal_handle = goal_handle
        self._deadline = self._now() + self._job_timeout
        self.get_logger().info('目标已接受，开始转动')
        goal_handle.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        try:
            wrapped = future.result()
        except Exception as exc:  # noqa: BLE001
            self._finish(False, f'获取结果失败: {exc}')
            return

        result = wrapped.result
        status = wrapped.status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self._finish(bool(result.success), '到位' if result.success else '未在容差内',
                         result=result, status=status)
        elif status == GoalStatus.STATUS_CANCELED:
            self._finish(False, '被取消', result=result, status=status)
        elif status == GoalStatus.STATUS_ABORTED:
            reason = '超时未到位' if result.timed_out else '动作中止'
            self._finish(False, reason, result=result, status=status)
        else:
            self._finish(False, f'未知结束状态 {status}', result=result, status=status)

    def _on_feedback(self, msg):
        now = self._now()
        if now - self._last_fb_log < self._fb_period:
            return
        self._last_fb_log = now
        fb = msg.feedback
        self.get_logger().info(
            f'转动中: 当前 {fb.current_angle_deg:+.1f} deg | '
            f'误差 {fb.error_deg:+.1f} deg | 累计云台 {fb.commanded_gimbal_deg:+.1f} deg')

    # --------------------------------------------------------------- 收尾

    def _finish(self, ok: bool, reason: str, result=None, status=None):
        """动作结束（或根本没发出去）后统一入口：进入保持期，稍后再发 0。"""
        if self._state not in (self.ARMING, self.RUNNING):
            return

        self._state = self.HOLDING
        self._hold_until = self._now() + self._hold

        if result is not None:
            self.get_logger().info(
                f'动作结束 status={status} success={result.success} '
                f'timed_out={result.timed_out} final={result.final_angle_deg:+.1f} deg '
                f'residual={result.residual_error_deg:+.1f} deg msg="{result.message}"')

        if ok:
            self.get_logger().info(
                f'到位，保持 telec=1 {self._hold:.2f}s 后发 0')
        else:
            self.get_logger().warn(
                f'未成功: {reason}；保持 telec=1 {self._hold:.2f}s 后发 0')

    def _release(self):
        """保持期结束：发 0 的突发帧，回到空闲或退出。"""
        self._state = self.IDLE
        self._goal_handle = None
        self._publish_telec(0)
        self._zero_left = self._zero_burst - 1
        self.get_logger().info('telec -> 0')

        if self._oneshot:
            self._begin_exit()

    def _begin_exit(self):
        self._state = self.CLOSED
        self._zero_left = 0
        self._exit_at = self._now() + self._linger
        self._publish_telec(0)

    def safe_stop(self):
        """最后一道保险：取消在跑的目标并补发 0（Ctrl+C 时也走这里）。"""
        self._stdin_stop.set()
        try:
            if self._state == self.RUNNING and self._goal_handle is not None:
                self._goal_handle.cancel_goal_async()
        except Exception:  # noqa: BLE001 - 退出路径不抛异常
            pass
        if rclpy.ok():
            for _ in range(3):
                self._publish_telec(0)

    # -------------------------------------------------------------- 工具

    def _publish_telec(self, value: int):
        if not rclpy.ok():
            return
        msg = UInt8()
        msg.data = int(value)
        self._telec_pub.publish(msg)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _stdin_loop(self):
        while not self._stdin_stop.is_set():
            try:
                raw = input('\n目标角度 [deg] (0=map+x, 顺时针为正, c=取消, q=退出) > ')
            except (EOFError, KeyboardInterrupt):
                self._quit_requested = True
                return

            text = raw.strip().replace(',', ' ')
            if not text:
                continue

            low = text.lower()
            if low in ('q', 'quit', 'exit'):
                self._quit_requested = True
                return
            if low in ('c', 'cancel'):
                self._cancel_requested = True
                continue

            for token in text.split():
                try:
                    value = float(token)
                except ValueError:
                    print(f'  忽略非法输入: {token!r}')
                    continue
                if not math.isfinite(value):
                    print('  角度必须是有限数值')
                    continue
                self._pending.append(value)
                print(f'  已排队: {value:+.1f} deg')


def main(argv=None):
    rclpy.init(args=argv)
    node = None
    try:
        node = RotateAngleClient()
        if not node.start():
            return
        # 自己转循环：退出由状态机置标志，而不是在回调里调 rclpy.shutdown()
        while rclpy.ok() and not node.exit_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.safe_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv)
