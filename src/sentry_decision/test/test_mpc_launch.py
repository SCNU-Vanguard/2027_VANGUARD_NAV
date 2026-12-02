"""Check current-workspace integration before starting Gazebo."""
import importlib.util
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


@pytest.mark.parametrize("value, expected", [("true", True), ("True", True), ("false", False), ("False", False)])
def test_navigation_conditions_accept_ros_boolean_values(value, expected):
    from launch import LaunchContext
    from launch.conditions import UnlessCondition
    from launch.substitutions import LaunchConfiguration
    context = LaunchContext()
    context.launch_configurations["mode"] = value
    assert UnlessCondition(LaunchConfiguration("mode")).evaluate(context) is (not expected)
    base = Path(os.environ.get('SENTRY_RUNTIME_ROOT', str(Path(__file__).resolve().parents[3]))) / 'src' / "pb2025_sentry_nav" / "pb2025_nav_bringup" / "launch"
    for name in ("navigation_rmuc_2027.launch.py", "localization_rmuc_2027.launch.py", "bringup_rmuc_2027.launch.py"):
        source = (base / name).read_text()
        assert "IfCondition(PythonExpression([\"not \"" not in source


def test_waypoint_tree_uses_current_robot_frame():
    tree = ET.parse(Path(__file__).resolve().parents[1] /
                    'behavior_trees' / 'navigate_through_poses.xml')
    remove = tree.find('.//RemovePassedGoals')
    assert remove.attrib['robot_base_frame'] == 'base_footprint'
    assert float(remove.attrib['radius']) <= 0.05
    assert tree.find('.//BackUp') is None
    assert tree.find('.//Wait') is not None


@pytest.mark.skipif(os.environ.get('SENTRY_ROS_TEST') != '1', reason='Requires sourced ROS')
@pytest.mark.parametrize('mode, profile', [('decision', 'example'), ('manual', 'example'), ('manual', 'low_profile_test')])
def test_mpc_launch_routes_navigation_through_gate_and_disables_joystick(mode, profile):
    from launch import LaunchContext
    from launch.actions import OpaqueFunction, DeclareLaunchArgument
    from launch_ros.actions import SetRemap
    import yaml
    path = Path(__file__).resolve().parents[1] / 'launch' / 'mpc_simulation.launch.py'
    spec = importlib.util.spec_from_file_location('mpc_decision_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations['navigation_mode'] = mode
    context.launch_configurations['robot_profile'] = profile
    setup = next(a for a in description.entities if isinstance(a, OpaqueFunction))
    expanded = setup.execute(context)
    group, decision, localization = expanded[0], expanded[1], expanded[-1]
    entities = group.get_sub_entities()
    remap = next(a for a in entities if isinstance(a, SetRemap))
    navigation = next(a for a in entities if hasattr(a, 'launch_arguments'))
    assert isinstance(remap, SetRemap)
    args = dict(navigation.launch_arguments)
    assert args['use_joy'] == 'False'
    assert args['world'] == 'rmuc_2027'
    config = yaml.safe_load(Path(args['params_file'].perform(context)).read_text())
    assert config['controller_server']['ros__parameters']['FollowPath'][
        'plugin'] == 'rmp::controller::MPCController'
    controller = config['controller_server']['ros__parameters']['FollowPath']
    # Grid-cell endpoint error must fit inside the mission's 0.12 m radius.
    goal_tolerance = config['controller_server']['ros__parameters'][
        'general_goal_checker']['xy_goal_tolerance']
    assert goal_tolerance + 2 ** 0.5 * .025 < .12
    if mode == 'decision':
        assert dict(decision.launch_arguments)['pose_timeout'] == '1.5'
    if profile == 'low_profile_test':
        progress = config['controller_server']['ros__parameters']['progress_checker']
        assert progress['required_movement_radius'] < .25
        assert progress['movement_time_allowance'] == 20.0
        assert controller['max_linear_velocity'] == .4
        assert controller['tunnel_bounds'] == [11.5, 15.5, 13.1, 13.9, 13.5, 16.5, 1.1, 1.9]
        assert controller['tunnel_speed'] == .25
    else:
        assert 'tunnel_bounds' not in controller
        assert controller['max_linear_velocity'] == 1.2
    assert config['fake_vel_transform']['ros__parameters'][
        'local_plan_topic'] == 'FollowPath/local_plan'
    assert config['fake_vel_transform']['ros__parameters']['input_in_robot_frame'] is True
    assert config['sensor_scan_generation']['ros__parameters']['robot_base_frame'] == 'base_footprint'
    assert config['small_gicp_relocalization']['ros__parameters']['publish_tf'] is False
    from launch_ros.actions import Node
    assert isinstance(localization, Node)
    for kind in ('local', 'global'):
        assert config[kind+'_costmap'][kind+'_costmap']['ros__parameters'][
            'robot_base_frame'] == 'base_footprint'
    if mode == 'manual':
        assert not hasattr(decision, 'launch_arguments')
    bt_path = config['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml']
    assert Path(bt_path).is_file()


def test_tunnel_layer_keeps_original_map_and_obstacle_order():
    import hashlib
    import yaml
    root = Path(os.environ.get('SENTRY_RUNTIME_ROOT', str(Path(__file__).resolve().parents[3])))
    image = root / 'src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2027.pgm'
    assert hashlib.sha256(image.read_bytes()).hexdigest() == '48da965625b840853e319e16c7a373b8676c8816512697d24932ce704c5fcb2c'
    config = yaml.safe_load((root / 'src/mpc_controller/src/core/controller/mpc_controller/config/nav2_params_rmuc_2027.yaml').read_text())
    for kind in ('local', 'global'):
        params = config[kind+'_costmap'][kind+'_costmap']['ros__parameters']
        assert params['plugins'] == ['static_layer', 'tunnel_layer', 'intensity_voxel_layer', 'inflation_layer']
        assert params['tunnel_layer']['enabled'] is True
        assert params['tunnel_layer']['annotation_file'] == '<traversability_annotation>'
        assert params['intensity_voxel_layer']['annotation_file'] == '<traversability_annotation>'
        assert params['tunnel_layer']['bounds'] == [12.65, 13.60, 13.15, 13.80]
        assert params['inflation_layer']['inflation_radius'] == .7
        assert params['inflation_layer']['plugin'] == 'pb_nav2_costmap_2d::PassageInflationLayer'
        assert params['inflation_layer']['annotation_file'] == '<traversability_annotation>'
        assert params['inflation_layer']['passage_base_cost'] == 5
        assert params['inflation_layer']['passage_inflation_radius'] == .28
        assert params['inflation_layer']['passage_cost_scaling_factor'] == 12.0
        assert params['inflation_layer']['approach_bounds'] == [11.5, 14.8, 13.15, 13.8, 13.2, 16.5, 1.2, 1.85]
        assert 'traversable_surfaces' not in params['intensity_voxel_layer']


def test_tunnel_annotation_covers_real_lidar_returns_on_both_roof_edges():
    # These points blocked the north tunnel in the real Gazebo scan. Its
    # vertical roof fascia is inside a cell whose centre is outside the roof.
    import math
    root = Path(os.environ.get('SENTRY_RUNTIME_ROOT', str(Path(__file__).resolve().parents[3])))
    path = root / 'src/pb2025_sentry_nav/pb2025_nav_bringup/config/simulation/rmuc_2027_traversability.grid'
    cells = {}
    for line in path.read_text().splitlines()[1:]:
        x, y, cost, ground, low, high = map(float, line.split())
        cells[int(x), int(y)] = ground, low, high
    points = [(12.8751, 13.7633, .1389), (12.886, 13.5627, .1495),
              (12.8806, 13.1634, .1586), (12.8835, 13.3631, .1511),
              # South reverse scan: fascia fell just across the cell boundary.
              (14.7449255, 1.5179025, .17680606),
              (14.747834, 1.7539369, .19607218)]
    for x, y, z in points + [(28-x, 15-y, z) for x, y, z in points]:
        ground, low, high = cells[math.floor(x/.05), math.floor(y/.05)]
        assert low <= high and low-.02 <= z <= high+.02
        # A real obstacle 12 cm above the floor must not match the roof.
        assert ground+.12 < low-.02
    assert (math.floor(12.88/.05), math.floor(13.0/.05)) not in cells
