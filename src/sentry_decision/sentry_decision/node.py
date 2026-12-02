"""ROS adapter for referee state, localization trust, TF and Nav2."""

from dataclasses import replace
import json
import math
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import Odometry, Path
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from std_msgs.msg import Int32
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from sentry_decision_interfaces.msg import DecisionCommand, MatchState, EnemyObservation

from .config import load_strategy, number
from .core import DecisionEngine, Match
from .navigation import GoalManager
from .geometry import path_inside


class DecisionNode(Node):
    def __init__(self, **kwargs):
        super().__init__('sentry_decision', **kwargs)
        defaults = {
            'strategy_file': '', 'map_frame': 'map', 'base_frame': 'base_footprint',
            'action_name': 'navigate_through_poses', 'match_topic': 'decision/match_state',
            'localization_topic': 'backend_node/localization_state',
            'command_topic': 'decision/command', 'status_topic': 'decision/status',
            'tick_period': 0.1, 'match_timeout': 1.0, 'localization_timeout': 1.0,
            'pose_timeout': 0.5, 'require_localization': True,
            'retry_delay': 2.0, 'max_attempts': 3, 'operation_timeout': 5.0,
            'goal_timeout': 180.0,
            'enemy_topic': 'decision/enemy_observation',
            'odom_topic': 'odometry', 'plan_topic': 'plan',
            'simulation_fire': False,
        }
        for key, default in defaults.items():
            self.declare_parameter(key, default)
        self.p = {key: self.get_parameter(key).value for key in defaults}
        for key in ('tick_period', 'match_timeout', 'localization_timeout', 'pose_timeout',
                    'retry_delay', 'operation_timeout', 'goal_timeout'):
            number(self.p[key], key, positive=True)
        if self.p['max_attempts'] < 1:
            raise ValueError('max_attempts must be positive')
        self.engine = DecisionEngine(load_strategy(self.p['strategy_file']))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.command_pub = self.create_publisher(DecisionCommand, self.p['command_topic'], 10)
        self.status_pub = self.create_publisher(String, self.p['status_topic'], 10)
        self.fire_request_pub = self.create_publisher(Bool, 'decision/simulation_fire_request', 10)
        # Simulation output is enabled only by the Gazebo launch and use_sim_time.
        self.simulation_fire = self.p['simulation_fire'] and self.get_parameter('use_sim_time').value
        self.shoot_pub = self.create_publisher(Int32, 'decision/gazebo_shoot', 10) if self.simulation_fire else None
        self.last_fire = -float('inf')
        self.plan = None
        self.plan_time = None
        self.plan_goal = None
        self.last_tf_stamp = self.last_enemy_stamp = self.last_odom_stamp = 0
        self.create_subscription(EnemyObservation, self.p['enemy_topic'], self.on_enemy, 10)
        self.create_subscription(Odometry, self.p['odom_topic'], self.on_motion, qos_profile_sensor_data)
        self.create_subscription(Path, self.p['plan_topic'], self.on_plan, 10)
        self.create_subscription(MatchState, self.p['match_topic'], self.on_match, 10)
        state_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, self.p['localization_topic'], self.on_localization, state_qos)
        self.client = ActionClient(self, NavigateThroughPoses, self.p['action_name'])
        self.goals = GoalManager(
            self.client, self.make_goal, self.on_success, time.monotonic,
            retry_delay=self.p['retry_delay'], max_attempts=self.p['max_attempts'],
            operation_timeout=self.p['operation_timeout'], goal_timeout=self.p['goal_timeout'])
        self.create_service(Trigger, 'decision/reset_navigation', self.reset_navigation)
        self.last_status = None
        # Deadline checks must keep running even if /clock stops.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(self.p['tick_period'], self.tick, clock=self.wall_clock)

    def on_match(self, msg):
        self.engine.update_match(Match(msg.is_play, msg.mode, msg.own_hp,
                                      msg.bullet_allowance, msg.outpost_hp), time.monotonic())

    def on_enemy(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds-stamp)*1e-9
        if not 0 <= age <= self.engine.t['enemy_timeout'] or stamp <= self.last_enemy_stamp:
            return
        self.last_enemy_stamp = stamp
        self.engine.update_enemy(msg.detected, msg.aim_aligned, msg.confidence, time.monotonic())

    def on_motion(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        age = (self.get_clock().now().nanoseconds-stamp)*1e-9
        if 0 <= age <= self.engine.t['odom_timeout'] and stamp > self.last_odom_stamp:
            self.last_odom_stamp = stamp
            v = msg.twist.twist
            self.engine.update_motion(math.hypot(v.linear.x,v.linear.y), abs(v.angular.z), time.monotonic())

    def on_plan(self, msg):
        age = (self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds*1e-9
        if msg.header.frame_id != self.p['map_frame'] or not 0 <= age <= self.engine.t['patrol_plan_timeout']:
            return
        self.plan = [(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        self.plan_time = time.monotonic()

    def patrol_path_valid(self, target, now):
        if not self.engine.fresh(self.plan_time,now,self.engine.t['patrol_plan_timeout']):
            return False
        if not self.plan or math.dist(self.plan[-1],self.engine.cfg['points'][target][:2]) > self.engine.t['arrival_radius']:
            return False
        if not self.engine.pose or math.dist(self.plan[0],self.engine.pose) > 0.5:
            return False
        return path_inside([self.engine.pose]+self.plan,self.engine.cfg['patrol']['polygon'],
                           self.engine.cfg['patrol']['boundary_margin'])

    def on_localization(self, msg):
        fields = dict(part.split('=', 1) for part in msg.data.split(';') if '=' in part)
        trusted = (fields.get('pose_trusted') == 'true'
                   and fields.get('status') in ('NORMAL', 'OBS_DEGRADED'))
        self.engine.update_localization(trusted, time.monotonic())

    def update_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.p['map_frame'], self.p['base_frame'], Time())
            stamp = Time.from_msg(tf.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            if stamp.nanoseconds > 0 and 0 <= age <= self.p['pose_timeout']:
                if stamp.nanoseconds != self.last_tf_stamp:
                    self.last_tf_stamp = stamp.nanoseconds
                    self.engine.update_pose(tf.transform.translation.x, tf.transform.translation.y,
                                            time.monotonic())
            else:
                self.engine.pose_time = None
        except TransformException:
            self.engine.pose_time = None

    def make_goal(self, key):
        _, target = key
        x, y, yaw = self.engine.cfg['points'][target]
        pose = PoseStamped()
        pose.header.frame_id = self.p['map_frame']
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        goal = NavigateThroughPoses.Goal()
        goal.poses = [pose]
        return goal

    def on_success(self, phase, target):
        self.update_pose()
        now = time.monotonic()
        if not self.engine.fresh(self.engine.pose_time, now, self.p['pose_timeout']):
            return False
        if not self.engine.fresh(self.engine.match_time, now, self.p['match_timeout']):
            return False
        if self.engine.match.is_play != 4:
            return False
        if self.p['require_localization'] and (
                not self.engine.trusted or not self.engine.fresh(
                    self.engine.localization_time, now, self.p['localization_timeout'])):
            return False
        return self.engine.reached(phase, target)

    def reset_navigation(self, request, response):
        response.success = self.goals.reset()
        response.message = 'reset' if response.success else 'Wait for the current goal to terminate'
        return response

    def tick(self):
        self.update_pose()
        now = time.monotonic()
        self.engine.nav_idle = self.goals.job is None and not self.goals.fault
        output = self.engine.step(
            now, self.p['match_timeout'], self.p['localization_timeout'],
            self.p['pose_timeout'], self.p['require_localization'])
        desired = (output.phase, output.target) if output.navigation_enabled and output.target else None
        if self.goals.completed == desired and desired and not self.engine.at(output.target):
            self.goals.completed = None
            self.goals.attempts = 0
        if desired != self.plan_goal:
            self.plan = self.plan_time = None
            self.plan_goal = desired
        self.goals.tick(desired)
        enabled = output.navigation_enabled and self.goals.active
        if enabled and output.phase == 'PATROL' and not self.patrol_path_valid(output.target, now):
            enabled = False
            output = replace(output, reason='patrol_path_missing_stale_or_outside_fence')
        if self.goals.fault:
            output = replace(output, reason=self.goals.fault, posture=3, spin=False, scan=False)
        command = DecisionCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = self.p['map_frame']
        command.phase, command.reason = output.phase, output.reason
        command.target = output.target or ''
        command.navigation_enabled = enabled
        command.speed_multiplier = float(output.speed_multiplier if enabled else 0.0)
        command.posture, command.spin, command.scan = output.posture, output.spin, output.scan
        command.terrain = output.terrain
        self.command_pub.publish(command)
        # Request is diagnostic; only this explicitly enabled Gazebo publisher emits pellets.
        fire = output.fire and self.goals.job is None and not self.goals.fault
        self.fire_request_pub.publish(Bool(data=fire))
        if fire and self.shoot_pub is not None and now-self.last_fire >= self.engine.t['fire_period']:
            self.shoot_pub.publish(Int32(data=1))
            self.last_fire = now
        status = {
            'phase': output.phase, 'reason': output.reason, 'target': command.target,
            'navigation_enabled': enabled, 'outbound_index': self.engine.outbound_index,
            'return_index': self.engine.return_index, 'return_route': self.engine.return_route,
            'patrol_index': self.engine.patrol_index, 'fire_requested': fire,
            'simulation_fire_enabled': self.simulation_fire, 'bt_status': self.engine.tree.status.value,
            'attempts': self.goals.attempts, 'navigation_fault': self.goals.fault,
            'navigation_detail': self.goals.last_error, 'trace': self.engine.trace,
        }
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
        summary = (output.phase, output.reason, command.target, self.goals.fault)
        if summary != self.last_status:
            self.get_logger().info(json.dumps(status, ensure_ascii=False))
            self.last_status = summary


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DecisionNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.goals.tick(None)
            node.command_pub.publish(DecisionCommand())
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
