"""Current workspace: 2027 Gazebo + MPC Nav2 + Vanguard strategy and velocity gate."""
import os
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap, Node
from nav2_common.launch import RewrittenYaml
from sentry_decision.config import load_strategy


def generate_launch_description():
    share = get_package_share_directory('sentry_decision')
    nav = get_package_share_directory('pb2025_nav_bringup')
    mpc = get_package_share_directory('mpc_controller')
    sim = get_package_share_directory('rmu_gazebo_simulator')
    defaults = {
        'namespace': 'red_standard_robot1', 'use_sim_time': 'True',
        'use_composition': 'True', 'use_rviz': 'True', 'start_simulator': 'True',
        # Keep physics and rendering sensors running, show navigation in RViz.
        # A second Gazebo 3D viewport competes with lidar rendering on this iGPU.
        'gz_extra_args': '-r -s',
        'sensor_profile': 'balanced',
        'robot_profile': 'example',
        'spawn_config': os.path.join(sim, 'config', 'gz_world.yaml'),
        'navigation_mode': 'decision',
        'localization_source': 'ground_truth',
        'strategy_file': os.path.join(share, 'config', 'strategy_rmuc_2027_patrol.yaml'),
        'params_file': os.path.join(mpc, 'config', 'nav2_params_rmuc_2027.yaml'),
        # Simulation localization does not publish Z-loc trust messages.
        # Fresh map->base TF is still required by the decision node.
        'require_localization': 'false', 'legacy_adapter': 'false', 'simulation_fire': 'true', 'enemy_truth': 'true',
        'enemy_namespace': 'blue_standard_robot1',
    }

    def setup(context):
        args = {key: LaunchConfiguration(key).perform(context) for key in defaults}
        if args['navigation_mode'] not in ('decision', 'manual'):
            raise ValueError('navigation_mode must be decision or manual')
        if args['localization_source'] not in ('ground_truth', 'lio'):
            raise ValueError('localization_source must be ground_truth or lio')
        cfg = load_strategy(args['strategy_file'])
        # Humble RewrittenYaml only replaces existing fields; seed this absent field first.
        with open(args['params_file'], encoding='utf-8') as stream:
            nav_config = yaml.safe_load(stream)
        if args['robot_profile'] == 'low_profile_test':
            # Only the temporary low robot is dimensioned for the restored roof.
            controller = nav_config['controller_server']['ros__parameters']['FollowPath']
            controller.update(
                max_linear_velocity=0.4, min_linear_velocity=-0.4,
                min_startup_speed=0.15, min_turning_vel=0.2, min_geo_v=0.15,
                dynamic_v_offset=0.2, min_lookahead_dist=0.3, max_lookahead_dist=0.6,
                # Align on the open east apron before the reverse approach
                # reaches the lower wall; normal MPC otherwise cuts this corner.
                tunnel_bounds=[11.5, 15.5, 13.1, 13.9, 13.5, 16.5, 1.1, 1.9],
                tunnel_speed=0.25)
            # A 25 cm patrol leg cannot satisfy the former 50 cm progress
            # threshold. Check smaller physical advances on the slow chassis.
            nav_config['controller_server']['ros__parameters']['progress_checker'].update(
                required_movement_radius=0.10, movement_time_allowance=20.0)
        nav_config['fake_vel_transform']['ros__parameters']['local_plan_topic'] = 'FollowPath/local_plan'
        nav_config['small_gicp_relocalization']['ros__parameters']['publish_tf'] = args['localization_source'] == 'lio'
        with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as seeded:
            yaml.safe_dump(nav_config, seeded, sort_keys=False)
        params = RewrittenYaml(
            source_file=seeded.name, convert_types=True,
            param_rewrites={
                # Theta* ends at a grid-cell centre (up to 3.54 cm from the
                # requested pose). Leave room for that offset and TF delay.
                'xy_goal_tolerance': str(min(0.075, cfg['thresholds']['arrival_radius'] * 0.625)),
                'default_nav_through_poses_bt_xml': os.path.join(
                    share, 'behavior_trees', 'navigate_through_poses.xml'),
            })
        navigation = {key: args[key] for key in (
            'namespace', 'use_sim_time', 'use_composition', 'use_rviz')}
        for key in ('use_sim_time', 'use_composition', 'use_rviz'):
            navigation[key] = str(args[key].lower() == 'true')
        navigation.update(world='rmuc_2027', slam='False', use_joy='False', params_file=params)
        decision = {key: args[key] for key in (
            'namespace', 'use_sim_time', 'strategy_file', 'require_localization', 'legacy_adapter', 'simulation_fire')}
        # Visible Gazebo can run below real time; LIO-synchronized TF then has
        # wall-clock gaps above 0.5 s. Keep the normal deadline for real LIO.
        decision['pose_timeout'] = '1.5' if args['localization_source'] == 'ground_truth' else '0.5'
        actions = [
            GroupAction([
                SetRemap(src='fake_vel_transform:cmd_vel', dst='cmd_vel_decision_input'),
                IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                    nav, 'launch', 'rmuc_2027_navigation.launch.py')),
                    launch_arguments=navigation.items()),
            ]),
        ]
        if args['navigation_mode'] == 'decision':
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
                share, 'launch', 'decision.launch.py')), launch_arguments=decision.items()))
        else:
            actions.append(Node(package='sentry_decision', executable='velocity_gate',
                namespace=args['namespace'], output='screen', parameters=[{
                    'use_sim_time': args['use_sim_time'].lower() == 'true', 'manual_mode': True}]))
        if args['navigation_mode'] == 'decision' and args['enemy_truth'].lower() == 'true':
            actions.append(Node(package='sentry_decision', executable='simulation_enemy',
                namespace=args['namespace'], output='screen',
                parameters=[{'use_sim_time': True, 'enemy_namespace': args['enemy_namespace']}],
                remappings=[('/tf','tf'),('/tf_static','tf_static')]))
        if args['navigation_mode'] == 'decision' and args['simulation_fire'].lower() == 'true':
            shoot = '/'+args['namespace']+'/small_shooter/shoot'
            actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge',
                name='decision_gazebo_shoot_bridge',
                arguments=[shoot+'@std_msgs/msg/Int32]ignition.msgs.Int32'],
                remappings=[(shoot,'/'+args['namespace']+'/decision/gazebo_shoot')]))
        if args['localization_source'] == 'ground_truth':
            actions.append(Node(package='sentry_decision', executable='simulation_localization',
                namespace=args['namespace'], output='screen', parameters=[{'use_sim_time': True}],
                remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]))
        return actions

    return LaunchDescription([
        *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
        # This entry runs every simulator and navigation process on this machine.
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sim, 'launch', 'bringup_sim.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_simulator')),
            launch_arguments={'world': 'rmuc_2027',
                              'cmd_vel_in_chassis_frame': 'true',
                              'sensor_profile': LaunchConfiguration('sensor_profile'),
                              'robot_profile': LaunchConfiguration('robot_profile'),
                              'spawn_config': LaunchConfiguration('spawn_config'),
                              'gz_extra_args': LaunchConfiguration('gz_extra_args')}.items()),
        OpaqueFunction(function=setup),
    ])
