"""Opt-in DDS/TF/Nav2 integration test, isolated from Gazebo and real chassis topics."""

import os
from pathlib import Path
import threading
import time

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('SENTRY_ROS_TEST') != '1',
                                reason='Source ROS and install, then set SENTRY_ROS_TEST=1')


def test_manual_gate_accepts_navigation_and_stops_on_velocity_timeout():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import Twist
    from sentry_decision_interfaces.msg import DecisionCommand
    from sentry_decision.velocity_gate import VelocityGateNode
    rclpy.init(args=['--ros-args', '-r', '__ns:=/manual_gate_test'])
    gate = VelocityGateNode(parameter_overrides=[Parameter('manual_mode', value=True)])
    harness = Node('manual_gate_harness')
    pub = harness.create_publisher(Twist, 'cmd_vel_decision_input', 1)
    stop = harness.create_publisher(DecisionCommand, 'decision/command', 1)
    values = []
    harness.create_subscription(Twist, 'cmd_vel', lambda m: values.append(m.linear.x), 10)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(gate)
    executor.add_node(harness)
    def pump(seconds, publish=False):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if publish:
                msg = Twist()
                msg.linear.x = 0.2
                pub.publish(msg)
                stop.publish(DecisionCommand())
            executor.spin_once(timeout_sec=0.01)
    try:
        pump(0.6, publish=True)
        assert any(abs(v - 0.2) < 1e-6 for v in values)
        pump(0.5)
        assert values[-1] == 0.0
        values.clear()
        pump(0.1)
        assert all(v == 0.0 for v in values)
    finally:
        executor.shutdown()
        gate.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()


def test_referee_tf_action_and_final_velocity_gate():
    import rclpy
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import TransformStamped, Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool
    from sentry_decision_interfaces.msg import EnemyObservation
    from nav2_msgs.action import NavigateThroughPoses
    from std_msgs.msg import String
    from tf2_ros import TransformBroadcaster
    from sentry_decision_interfaces.msg import DecisionCommand, MatchState
    from sentry_decision.node import DecisionNode
    from sentry_decision.velocity_gate import VelocityGateNode

    rclpy.init(args=['--ros-args', '-r', '__ns:=/sentry_decision_test',
                     '-r', '/tf:=/sentry_decision_test/tf',
                     '-r', '/tf_static:=/sentry_decision_test/tf_static'])
    harness = Node('test_harness')
    remapped = Node('fake_vel_transform', cli_args=[
        '--ros-args', '-r', 'fake_vel_transform:cmd_vel:=cmd_vel_decision_input'])
    remapped_pub = remapped.create_publisher(Twist, 'cmd_vel', 1)
    assert remapped_pub.topic_name == '/sentry_decision_test/cmd_vel_decision_input'
    remapped.destroy_node()
    strategy = str(Path(__file__).resolve().parents[1] / 'config' / 'strategy.yaml')
    decision = DecisionNode(parameter_overrides=[Parameter('strategy_file', value=strategy)])
    gate = VelocityGateNode()
    state = {'play': 4, 'hp': 400, 'ammo': 300, 'trusted': True,
             'pose': (0.0, 0.0), 'publish_match': True, 'publish_tf': True,
             'succeed': False, 'goals': [], 'cancelled': 0, 'command': None,
             'velocity': None, 'enemy': False, 'aligned': False, 'moving': False, 'fire': False}
    enemy_pub = harness.create_publisher(EnemyObservation,'decision/enemy_observation',10)
    odom_pub = harness.create_publisher(Odometry,'odometry',10)
    harness.create_subscription(Bool,'decision/simulation_fire_request',lambda m:state.update(fire=m.data),10)
    match_pub = harness.create_publisher(MatchState, 'decision/match_state', 10)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    loc_pub = harness.create_publisher(String, 'backend_node/localization_state', qos)
    vel_pub = harness.create_publisher(Twist, 'cmd_vel_decision_input', 10)
    broadcaster = TransformBroadcaster(harness)
    harness.create_subscription(DecisionCommand, 'decision/command',
                                lambda msg: state.update(command=msg), 10)
    harness.create_subscription(Twist, 'cmd_vel', lambda msg: state.update(velocity=msg), 10)

    def publish():
        enemy=EnemyObservation()
        enemy.header.stamp=harness.get_clock().now().to_msg()
        enemy.detected=state['enemy'];enemy.aim_aligned=state['aligned'];enemy.confidence=1.
        enemy_pub.publish(enemy)
        odom=Odometry();odom.header.stamp=harness.get_clock().now().to_msg()
        odom.twist.twist.linear.x=.2 if state['moving'] else 0.
        odom_pub.publish(odom)
        if state['publish_match']:
            msg = MatchState(is_play=state['play'], own_hp=state['hp'],
                             bullet_allowance=state['ammo'], outpost_hp=1500)
            match_pub.publish(msg)
        loc_pub.publish(String(data='status=NORMAL;pose_trusted=' +
                               ('true' if state['trusted'] else 'false')))
        if state['publish_tf']:
            tf = TransformStamped()
            tf.header.frame_id, tf.child_frame_id = 'map', 'base_footprint'
            tf.header.stamp = harness.get_clock().now().to_msg()
            tf.transform.translation.x, tf.transform.translation.y = state['pose']
            tf.transform.rotation.w = 1.0
            broadcaster.sendTransform(tf)
        vel = Twist()
        vel.linear.x = 1.0
        vel_pub.publish(vel)

    def execute(handle):
        state['goals'].append(handle.request.poses[0].pose.position)
        deadline = time.monotonic() + 20
        while rclpy.ok() and time.monotonic() < deadline:
            if handle.is_cancel_requested:
                state['cancelled'] += 1
                handle.canceled()
                return NavigateThroughPoses.Result()
            if state['succeed']:
                state['succeed'] = False
                handle.succeed()
                return NavigateThroughPoses.Result()
            time.sleep(0.02)
        handle.abort()
        return NavigateThroughPoses.Result()

    server = ActionServer(harness, NavigateThroughPoses, 'navigate_through_poses', execute,
                          cancel_callback=lambda handle: CancelResponse.ACCEPT,
                          callback_group=ReentrantCallbackGroup())
    harness.create_timer(0.04, publish)
    executor = MultiThreadedExecutor(num_threads=4)
    for node in (harness, decision, gate):
        executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    def wait(predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.02)
        raise AssertionError(f'Timed out; latest state: {state}')

    try:
        wait(lambda: state['velocity'] is not None and state['velocity'].linear.x > 0.6)
        assert state['command'].target == 'west_lower'
        count = len(state['goals'])
        time.sleep(0.3)
        assert len(state['goals']) == count  # No 1 Hz cancel/resend loop.

        state.update(enemy=True,aligned=True,moving=True)
        wait(lambda: state['command'].phase=='ENGAGE')
        wait(lambda: state['velocity'].linear.x==0.0)
        assert not state['fire']
        state['moving']=False
        wait(lambda: state['fire'])
        assert state['cancelled']>=1
        state['aligned']=False
        wait(lambda: not state['fire'])
        state['enemy']=False
        wait(lambda: state['command'].target=='west_lower' and state['command'].navigation_enabled)
        state['trusted'] = False
        wait(lambda: state['command'].phase == 'SAFE_HOLD')
        wait(lambda: state['velocity'].linear.x == 0.0 and state['cancelled'] >= 1)
        state.update(trusted=True, hp=100)
        wait(lambda: state['command'].target == 'supply' and state['command'].navigation_enabled)
        state['pose'] = (3.,2.)
        time.sleep(0.2)
        state['succeed'] = True
        wait(lambda: state['command'].reason == 'waiting_for_hp_and_ammo')
        wait(lambda: state['velocity'].linear.x == 0.0 and state['cancelled'] >= 1)
        state.update(hp=400, ammo=300)
        wait(lambda: state['command'].target == 'west_lower' and state['command'].navigation_enabled)

        # Physically reach the first outbound point; Nav2 success advances exactly once.
        state['pose'] = (7.,5.)
        time.sleep(0.2)
        state['succeed'] = True
        wait(lambda: state['command'].target == 'west_upper' and state['command'].navigation_enabled)
        wait(lambda: abs(state['velocity'].linear.x - 1.0) < 1e-6)

        state['publish_tf'] = False
        wait(lambda: state['command'].reason == 'map_pose_missing_or_stale')
        wait(lambda: state['velocity'].linear.x == 0.0)
        state['publish_tf'] = True
        wait(lambda: state['command'].navigation_enabled)
        # Kill decision heartbeats while keeping raw velocity alive: the gate must stop.
        wait(lambda: state['velocity'].linear.x > 0)
        executor.remove_node(decision)
        wait(lambda: state['velocity'].linear.x == 0.0)
        executor.add_node(decision)
        wait(lambda: state['velocity'].linear.x > 0)
        state['publish_match'] = False
        wait(lambda: state['command'].reason == 'match_missing_or_stale')
        wait(lambda: state['velocity'].linear.x == 0.0)
        state.update(publish_match=True, play=0)
        wait(lambda: state['command'].phase == 'WAIT')
    finally:
        state['play'] = 0
        time.sleep(0.2)
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        server.destroy()
        for node in (gate, decision, harness):
            node.destroy_node()
        rclpy.shutdown()


def test_simulation_truth_sensor_aims_only_with_visible_fresh_enemy():
    import numpy as np
    import rclpy
    from rclpy.parameter import Parameter
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sentry_decision.simulation_enemy import SimulationEnemy
    from rclpy.time import Time
    from std_msgs.msg import Header
    rclpy.init(args=['--ros-args','-r','__ns:=/truth_sensor_test'])
    node=SimulationEnemy(parameter_overrides=[Parameter('use_sim_time',value=True)])
    try:
        now=Time(seconds=5.)
        # Inject a progressing ROS time while checking wall-clock reception deadlines.
        node.get_clock().set_ros_time_override(now)
        node.get_clock()._set_ros_time_is_active(True)
        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=100;grid.info.height=100
        grid.info.resolution=.1;grid.info.origin.orientation.w=1.;grid.data=[0]*10000
        node.on_map(grid)
        own=Odometry();own.header.stamp=now.to_msg();own.pose.pose.position.x=1.;own.pose.pose.position.y=1.
        enemy=Odometry();enemy.header.stamp=now.to_msg();enemy.pose.pose.position.x=2.;enemy.pose.pose.position.y=1.
        node.on_own(own);node.on_enemy(enemy)
        mount=TransformStamped();mount.header.frame_id='map';mount.child_frame_id='gimbal_yaw_odom'
        mount.header.stamp=now.to_msg();mount.transform.translation.x=1.;mount.transform.translation.y=1.
        mount.transform.translation.z=.09;mount.transform.rotation.w=1.
        barrel=TransformStamped();barrel.header=mount.header;barrel.child_frame_id='speed_monitor'
        barrel.transform.translation.x=1.;barrel.transform.translation.y=1.;barrel.transform.translation.z=.25;barrel.transform.rotation.w=1.
        node.buffer.set_transform(mount,'test');node.buffer.set_transform(barrel,'test')
        outputs=[];aims=[]
        node.observation=type('Pub',(),{'publish':lambda _,m:outputs.append(m)})()
        node.aim=type('Pub',(),{'publish':lambda _,m:aims.append(m)})()
        node.tick()
        assert outputs[-1].detected and outputs[-1].aim_aligned and aims
        assert abs(aims[-1].position.yaw)<1e-6
        node.grid[10,15]=100
        node.tick();assert not outputs[-1].detected
        node.grid[10,15]=0;node.enemy_time-=1.
        node.tick();assert not outputs[-1].detected
    finally:
        node.destroy_node();rclpy.shutdown()
