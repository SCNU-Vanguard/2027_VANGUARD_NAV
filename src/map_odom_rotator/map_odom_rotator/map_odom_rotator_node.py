#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""map_odom_rotator —— 用键盘微调 map->odom 的偏航角。

按键（循环检测，按一次走一步）：
    q   逆时针（yaw 增大）转 step_deg 度，默认 1°
    e   顺时针（yaw 减小）转 step_deg 度，默认 1°
    r   复位到启动时的初始偏角（默认 180°）
    Ctrl-C / Ctrl-D  退出

角度→弧度换算由节点内部完成（math.radians），用户只跟「度」打交道。

工作方式：
    1. 从 /tf（或启动时 tf2 buffer 里的现存变换）里取一份「外部基准」map->odom，
       这份基准由定位/静态发布者提供（例如 small_gicp、slam_toolbox、static_transform_publisher）。
    2. 以 publish_rate 的频率把「基准 ⊕ 累计偏角」重新发布到 /tf，
       即 T_new = Rz(offset) * T_base，平移保持不变、只叠一个绕 map 系 z 轴的旋转。
    3. 因为偏角永远叠在「外部基准」上、而不是叠在自己上一次的输出上，所以不会累积漂移，
       外部定位更新时也能自动跟随。

注意：一个 frame 只能有一个父节点，map->odom 这条边只能有一个发布者。
      如果它已经被 static_transform_publisher（静态 TF）占用，本节点发的动态 TF 会被
      静态缓存盖掉、转不动。节点启动时会检测并打印告警，请先停掉那个静态发布者。
"""

from __future__ import annotations

import math
import os
import select
import sys
import termios
import threading
import time
import tty

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

# 停止静态 map->odom 发布者的提示命令（本工作空间的 localization_launch.py 会起一个）
_STATIC_HINT = (
    '检测到 map->odom 正由静态 TF 发布者提供（/tf_static）。'
    'tf2 的静态缓存会盖掉本节点发的动态 TF，导致按键转不动。\n'
    '请先停掉它，例如：\n'
    '    pkill -f "static_transform_publisher.*--child-frame-id odom"\n'
    '或把 launch 里 static_transform_publisher_map2odom 那个 Node 注释掉后重新 launch。'
)


# --------------------------------------------------------------------------- #
# 四元数工具
# --------------------------------------------------------------------------- #
def quat_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    """Hamilton 积 a * b（先施加 b，再施加 a）。"""
    return Quaternion(
        x=a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        y=a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        z=a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        w=a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    )


def yaw_to_quat(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


def quat_to_yaw(q: Quaternion) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_pi(angle: float) -> float:
    """把角度折到 [-pi, pi)，避免累计值无限增大。"""
    return math.atan2(math.sin(angle), math.cos(angle))


# --------------------------------------------------------------------------- #
# 终端原始按键读取（阻塞在主线程之外的一个线程里）
# --------------------------------------------------------------------------- #
class KeyboardReader:
    """把终端切到 cbreak 模式，逐字符回调；非 TTY 时静默退出。"""

    def __init__(self, on_key, logger):
        self._on_key = on_key
        self._logger = logger
        self._stop = threading.Event()
        self._thread = None

    def start(self) -> bool:
        try:
            fd = sys.stdin.fileno()
            if not sys.stdin.isatty():
                raise OSError('stdin 不是 TTY')
            termios.tcgetattr(fd)
        except (OSError, ValueError, termios.error) as exc:
            self._logger.warning(
                f'键盘输入不可用（{exc}），请改用话题触发：'
                'ros2 topic pub --once /map_odom_rotator/key std_msgs/String "{data: q}"')
            return False
        self._thread = threading.Thread(target=self._run, name='keyboard', daemon=True)
        self._thread.start()
        return True

    def _run(self) -> None:
        fd = sys.stdin.fileno()
        old_attr = termios.tcgetattr(fd)
        try:
            # cbreak：逐字符读，但保留 ISIG，Ctrl-C 仍然能发 SIGINT
            tty.setcbreak(fd)
            while not self._stop.is_set():
                readable, _, _ = select.select([fd], [], [], 0.1)
                if not readable:
                    continue
                # 关键：直接对 fd 做 os.read，绕开 sys.stdin 的 Python 层缓冲。
                # 用 sys.stdin.read(1) 时它会把后面的按键先吞进自己的缓冲区，
                # 而 select 只看内核 fd，于是连按时只有第一个字符会被处理。
                raw = os.read(fd, 1)
                if not raw:          # 终端被关闭
                    break
                self._on_key(raw.decode('utf-8', 'ignore'))
        except (OSError, ValueError) as exc:
            self._logger.warning(f'键盘读取线程退出：{exc}')
        finally:
            try:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_attr)
            except (OSError, ValueError, termios.error):
                pass

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=0.5)


# --------------------------------------------------------------------------- #
# 节点
# --------------------------------------------------------------------------- #
class MapOdomRotator(Node):

    def __init__(self):
        super().__init__('map_odom_rotator')

        # ---- 参数 ----
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('step_deg', 1.0)          # 每次按键转多少「度」
        self.declare_parameter('publish_rate', 50.0)     # 重发 map->odom 的频率 [Hz]
        self.declare_parameter('initial_offset_deg', 180.0)  # 启动即预置 180°
        self.declare_parameter('follow_external', True)  # 是否跟随外部 map->odom 基准
        self.declare_parameter('startup_timeout', 3.0)   # 等待外部基准的时长 [s]

        self._map_frame = self.get_parameter('map_frame').value
        self._odom_frame = self.get_parameter('odom_frame').value
        step_deg = float(self.get_parameter('step_deg').value)
        self._publish_rate = float(self.get_parameter('publish_rate').value)
        self._follow_external = bool(self.get_parameter('follow_external').value)
        self._startup_timeout = float(self.get_parameter('startup_timeout').value)

        # 关键：角度 -> 弧度，只在这里换算一次
        self._step_rad = math.radians(step_deg)
        # 初始偏角，默认 180°；r 键复位到这个值
        self._initial_offset = wrap_pi(
            math.radians(float(self.get_parameter('initial_offset_deg').value)))
        self._offset = self._initial_offset

        # ---- 状态 ----
        self._lock = threading.Lock()
        self._base: TransformStamped | None = None   # 外部基准 map->odom
        self._has_external = False
        self._last_pub_stamp = None                  # 用来区分「自己发的」和「别人发的」
        self._static_source = False
        self._warned_clock = False
        self._warned_static_at = 0.0

        # ---- TF 基础设施 ----
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._broadcaster = TransformBroadcaster(self)

        # 直接订阅 /tf：用来抓「别人发的」map->odom 当基准（用 stamp 过滤掉自己的回环消息）
        self.create_subscription(TFMessage, '/tf', self._on_tf, 100)
        # 订阅 /tf_static：只为了检测冲突并告警
        static_qos = QoSProfile(
            depth=10,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(TFMessage, '/tf_static', self._on_tf_static, static_qos)

        # 监控 & 远程触发
        self._offset_pub = self.create_publisher(
            Float64, '~/offset_deg',
            QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '~/key', self._on_key_msg, 10)

        self._publish_offset()
        self._seed_base()

        self._keyboard = KeyboardReader(self.handle_key, self.get_logger())
        keyboard_ok = self._keyboard.start()

        period = 1.0 / max(self._publish_rate, 1.0)
        self._timer = self.create_timer(period, self._on_timer)
        # 1 Hz 补发一次累计偏角，方便 ros2 topic echo / rviz 实时监控
        self._offset_timer = self.create_timer(1.0, self._publish_offset)

        self.get_logger().info(
            '\n================ map_odom_rotator 已就绪 ================\n'
            f'  {self._map_frame} -> {self._odom_frame}   '
            f'每步 {step_deg:.3f}° ({self._step_rad:.6f} rad)   '
            f'发布频率 {self._publish_rate:.1f} Hz\n'
            f'  q = 逆时针 +{step_deg:.3f}°    e = 顺时针 -{step_deg:.3f}°    '
            f'r = 复位到 {math.degrees(self._initial_offset):+.1f}°    Ctrl-C = 退出\n'
            f'  键盘输入：{"已启用" if keyboard_ok else "不可用（改用 /map_odom_rotator/key 话题）"}\n'
            '========================================================')

    # ------------------------------------------------------------------ #
    # 基准位姿
    # ------------------------------------------------------------------ #
    def _seed_base(self) -> None:
        """启动时先拿一份现存 map->odom 当基准；没有就用单位变换起步。"""
        # 用单调时钟而不是 ROS 时钟：use_sim_time 下 /clock 可能还没来，now() 是 0
        deadline = time.monotonic() + self._startup_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            # 这里还在构造函数里，executor 没跑，必须手动 spin_once
            # 才能让 TransformListener 把 /tf 灌进 buffer
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                tf = self._buffer.lookup_transform(
                    self._map_frame, self._odom_frame, rclpy.time.Time())
            except Exception:  # noqa: BLE001 - 各种 tf2 异常都当作「还没有」
                continue
            with self._lock:
                self._base = tf
            self._has_external = True
            self.get_logger().info(
                '已锁定外部基准 map->odom: '
                f'x={tf.transform.translation.x:.3f} y={tf.transform.translation.y:.3f} '
                f'yaw={math.degrees(quat_to_yaw(tf.transform.rotation)):.3f}°')
            return

        # 没人发 map->odom：自己从单位变换开始
        seed = TransformStamped()
        seed.header.frame_id = self._map_frame
        seed.child_frame_id = self._odom_frame
        seed.transform.rotation.w = 1.0
        with self._lock:
            self._base = seed
        self.get_logger().warn(
            '启动时没找到已存在的 map->odom，将以单位变换为基准开始发布。')

    # ------------------------------------------------------------------ #
    # 回调
    # ------------------------------------------------------------------ #
    def _on_tf(self, msg: TFMessage) -> None:
        """抓外部发布的 map->odom 作为基准（跳过自己发的那条）。"""
        if not self._follow_external:
            return
        for tr in msg.transforms:
            if tr.header.frame_id != self._map_frame or tr.child_frame_id != self._odom_frame:
                continue
            if self._last_pub_stamp is not None and tr.header.stamp == self._last_pub_stamp:
                continue  # 自己广播的回环消息
            with self._lock:
                self._base = tr
            if not self._has_external:
                # 启动时没人发 map->odom（用的是单位变换），现在定位起来了，开始跟随
                self._has_external = True
                self.get_logger().info('已开始跟随外部发布的 map->odom 基准')
            return

    def _on_tf_static(self, msg: TFMessage) -> None:
        """检测「静态 map->odom」这种会吃掉我们动态 TF 的冲突。"""
        for tr in msg.transforms:
            if tr.header.frame_id == self._map_frame and tr.child_frame_id == self._odom_frame:
                if not self._static_source:
                    self._static_source = True
                    self._warned_static_at = time.monotonic()
                    self.get_logger().error(_STATIC_HINT)
                return

    def _on_key_msg(self, msg: String) -> None:
        for ch in msg.data.strip():
            self.handle_key(ch)

    # ------------------------------------------------------------------ #
    # 按键处理
    # ------------------------------------------------------------------ #
    def handle_key(self, key: str) -> None:
        if key in ('q', 'Q'):
            self._bump(+1.0)          # 逆时针：yaw 增大
        elif key in ('e', 'E'):
            self._bump(-1.0)          # 顺时针：yaw 减小
        elif key in ('r', 'R'):
            self._reset()
        elif key in ('\x03', '\x04', 'x', 'X'):  # Ctrl-C / Ctrl-D / x
            self.get_logger().info('收到退出按键，正在关闭节点')
            rclpy.shutdown()  # 从键盘线程安全地让 spin() 返回

    def _bump(self, sign: float) -> None:
        with self._lock:
            self._offset = wrap_pi(self._offset + sign * self._step_rad)
            offset = self._offset
        self._publish_offset()
        direction = '逆时针 +' if sign > 0 else '顺时针 -'
        self.get_logger().info(
            f'map->odom 偏航 {direction}{math.degrees(self._step_rad):.3f}°  '
            f'=>  累计偏角 {math.degrees(offset):+.3f}° ({offset:+.6f} rad)')

    def _reset(self) -> None:
        """r 键：回到启动时的初始偏角（默认 180°），而不是归零。"""
        with self._lock:
            self._offset = self._initial_offset
        self._publish_offset()
        self.get_logger().info(
            f'累计偏角已复位到初始值 {math.degrees(self._initial_offset):+.3f}°')

    def _publish_offset(self) -> None:
        msg = Float64()
        with self._lock:
            msg.data = math.degrees(self._offset)
        self._offset_pub.publish(msg)

    # ------------------------------------------------------------------ #
    # 定时发布 map->odom
    # ------------------------------------------------------------------ #
    def _on_timer(self) -> None:
        with self._lock:
            base = self._base
            offset = self._offset
        if base is None:
            return

        now = self.get_clock().now()
        if now.nanoseconds == 0:
            # use_sim_time 打开但 /clock 还没来，此时发 stamp=0 会污染 TF 树
            if not self._warned_clock:
                self._warned_clock = True
                self.get_logger().warn('/clock 尚未发布（use_sim_time=true?），暂缓广播 map->odom')
            return

        if self._static_source:
            # 每 5 s 提醒一次，别刷屏
            if time.monotonic() - self._warned_static_at > 5.0:
                self._warned_static_at = time.monotonic()
                self.get_logger().error(_STATIC_HINT)

        out = TransformStamped()
        out.header.stamp = now.to_msg()
        out.header.frame_id = self._map_frame
        out.child_frame_id = self._odom_frame
        # 平移保持基准不变，只在前面叠一个绕 map 系 z 轴的旋转：T_new = Rz(offset) * T_base
        out.transform.translation = base.transform.translation
        out.transform.rotation = quat_multiply(
            yaw_to_quat(offset), base.transform.rotation)

        self._broadcaster.sendTransform(out)
        self._last_pub_stamp = out.header.stamp

    # ------------------------------------------------------------------ #
    def shutdown(self) -> None:
        self._keyboard.stop()


def main(args=None):
    rclpy.init(args=args)
    node = MapOdomRotator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
