"""Optional adapter: external rm_serial_driver_nav_msgs is deliberately not mandatory."""

import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sentry_decision_interfaces.msg import DecisionCommand, MatchState

from .config import number


def field(msg, *names):
    for name in names:
        if hasattr(msg, name):
            value = float(getattr(msg, name))
            if math.isfinite(value) and value.is_integer() and 0 <= value <= 65535:
                return int(value)
    raise ValueError(f'Missing or invalid field: {names}')


class LegacyAdapter(Node):
    def __init__(self):
        super().__init__('sentry_legacy_adapter')
        try:
            from rm_serial_driver_nav_msgs.msg import FromDecision, FromSentry
        except ImportError as exc:
            raise RuntimeError('Legacy adapter requires external rm_serial_driver_nav_msgs') from exc
        self.output_type = FromDecision
        for key, default in {'input_topic': '/simulator/from_sentry',
                             'output_topic': '/posture_number', 'command_timeout': 0.5}.items():
            self.declare_parameter(key, default)
        number(self.get_parameter('command_timeout').value, 'command_timeout', positive=True)
        self.match_pub = self.create_publisher(MatchState, 'decision/match_state', 10)
        self.legacy_pub = self.create_publisher(FromDecision, self.get_parameter('output_topic').value, 10)
        self.create_subscription(FromSentry, self.get_parameter('input_topic').value, self.on_input, 10)
        self.create_subscription(DecisionCommand, 'decision/command', self.on_command, 10)
        self.last_command = None
        self.last_command_time = None
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.1, self.tick, clock=self.wall_clock)

    def on_input(self, msg):
        try:
            output = MatchState()
            output.is_play = field(msg, 'is_play', 'isPlay')
            output.mode = field(msg, 'mode')
            output.own_hp = field(msg, 'own_hp', 'ownHp')
            output.bullet_allowance = field(msg, 'allowance', 'bullet_allowance')
            output.outpost_hp = field(msg, 'outpost_hp', 'outpost_HP')
            output.header.stamp = self.get_clock().now().to_msg()
            self.match_pub.publish(output)
        except (ValueError, TypeError, OverflowError, AssertionError) as exc:
            self.get_logger().error(f'Ignoring incomplete referee input: {exc}')

    def on_command(self, msg):
        self.last_command = msg
        self.last_command_time = time.monotonic()

    def tick(self):
        output = self.output_type()
        fresh = (self.last_command_time is not None and time.monotonic() - self.last_command_time
                 <= self.get_parameter('command_timeout').value)
        command = self.last_command if fresh else None
        output.posture = command.posture if command else 3
        output.spin_flag = int(command.spin) if command else 0
        output.scan = int(command.scan) if command else 0
        output.terrain_flag = int(command.terrain) if command else 0
        self.legacy_pub.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LegacyAdapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.last_command_time = None
            node.tick()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
