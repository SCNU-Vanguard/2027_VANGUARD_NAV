"""Sole final cmd_vel publisher in the integrated sentry launch."""

import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sentry_decision_interfaces.msg import DecisionCommand

from .config import number
from .gate import VelocityGate


class VelocityGateNode(Node):
    def __init__(self, **kwargs):
        super().__init__('sentry_velocity_gate', **kwargs)
        self.declare_parameter('manual_mode', False)
        self.manual_mode = self.get_parameter('manual_mode').value
        for key, default in {'input_topic': 'cmd_vel_decision_input', 'output_topic': 'cmd_vel',
                             'command_topic': 'decision/command', 'command_timeout': 0.5,
                             'velocity_timeout': 0.3, 'publish_rate': 50.0}.items():
            self.declare_parameter(key, default)
        p = lambda key: self.get_parameter(key).value
        for key in ('command_timeout', 'velocity_timeout', 'publish_rate'):
            number(p(key), key, positive=True)
        if self.resolve_topic_name(p('input_topic')) == self.resolve_topic_name(p('output_topic')):
            raise ValueError('Velocity gate input and output topics must differ')
        self.gate = VelocityGate(p('command_timeout'), p('velocity_timeout'))
        self.pub = self.create_publisher(Twist, p('output_topic'), 1)
        self.create_subscription(Twist, p('input_topic'), self.on_velocity, 1)
        self.create_subscription(DecisionCommand, p('command_topic'), self.on_command, 1)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / p('publish_rate'), self.tick, clock=self.wall_clock)

    def on_command(self, msg):
        if self.manual_mode:
            return
        self.gate.command(msg.navigation_enabled, msg.speed_multiplier, time.monotonic())

    def on_velocity(self, msg):
        if self.manual_mode:
            self.gate.command(True, 1.0, time.monotonic())
        self.gate.input((msg.linear.x, msg.linear.y, msg.linear.z,
                         msg.angular.x, msg.angular.y, msg.angular.z), time.monotonic())

    def tick(self):
        if self.manual_mode:
            self.gate.command(True, 1.0, time.monotonic())
        values = self.gate.output(time.monotonic())
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.linear.z = values[:3]
        msg.angular.x, msg.angular.y, msg.angular.z = values[3:]
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VelocityGateNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.pub.publish(Twist())
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
