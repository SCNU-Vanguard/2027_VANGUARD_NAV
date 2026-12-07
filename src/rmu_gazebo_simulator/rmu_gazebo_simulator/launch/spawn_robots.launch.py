# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString
from sdformat_tools.urdf_generator import UrdfGenerator
from xmacro.xmacro4sdf import XMLMacro4sdf


def low_profile_test_robot(sdf):
    """Separate temporary test geometry; never edits the example robot assets."""
    model = sdf.find("model")
    model.find("joint[@name='gimbal_yaw_odom_joint']/pose").text = "0 0 0.04 0 0 0"
    model.find("joint[@name='gimbal_pitch_odom_joint']/pose").text = "0 0 0.025 0 0 0"
    model.find("joint[@name='gimbal_yaw_joint']/pose").text = "0 0 -0.025 0 0 0"
    model.find("joint[@name='gimbal_pitch_joint']/pose").text = "0 0 0.025 0 0 0"
    model.find("joint[@name='front_livox_joint']/pose").text = "0.12 0 0.105 0.5235987756 0 1.5707963268"
    model.find("joint[@name='front_rplidar_a2_joint']/pose").text = "-0.12 0 0.10 0 0 0"
    model.find("joint[@name='light_indicator_joint']/pose").text = "-0.207 0 0.06 0 0 0"
    camera = model.find("joint[@name='front_industrial_camera_joint']")
    camera.find("parent").text = "chassis"
    camera.find("pose").set("relative_to", "chassis")
    camera.find("pose").text = "0.13 0 0.105 0 0 0"
    chassis = model.find("link[@name='chassis']")
    chassis.remove(chassis.find("collision[@name='chassis_projectile_container_collision']"))
    visual = chassis.find("visual[@name='chassis_visual']")
    visual.remove(visual.find('geometry'))
    box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
    ET.SubElement(box, 'size').text = '0.36 0.24 0.13'
    ET.SubElement(visual, 'pose').text = '0 0 0.045 0 0 0'
    material = ET.SubElement(visual, 'material')
    ET.SubElement(material, 'ambient').text = '1 0.5 0.05 1'
    ET.SubElement(material, 'diffuse').text = '1 0.5 0.05 1'
    # Replace tall upper assemblies in BOTH visuals and physical collisions.
    for name, size in [('gimbal_yaw', '0.08 0.08 0.035'),
                       ('gimbal_pitch', '0.10 0.07 0.03'),
                       ('speed_monitor', '0.035 0.035 0.025')]:
        link = model.find(f"link[@name='{name}']")
        for element in list(link):
            if element.tag in ('visual', 'collision', 'inertial'):
                link.remove(element)
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = '0.1'
        inertia = ET.SubElement(inertial, 'inertia')
        for axis in ('ixx', 'iyy', 'izz'):
            ET.SubElement(inertia, axis).text = '0.0001'
        for axis in ('ixy', 'ixz', 'iyz'):
            ET.SubElement(inertia, axis).text = '0'
        for kind in ('visual', 'collision'):
            element = ET.SubElement(link, kind, name='low_test_body')
            box = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = size
            if kind == 'visual':
                material = ET.SubElement(element, 'material')
                ET.SubElement(material, 'ambient').text = '1 0.5 0.05 1'
                ET.SubElement(material, 'diffuse').text = '1 0.5 0.05 1'
    # The temporary robot is for navigation, with no simulated firing assembly.
    for plugin in list(model.findall('plugin')):
        if plugin.get('filename') in ('ProjectileShooter', 'LightBarController'):
            model.remove(plugin)


def launch_setup(context):
    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")
    pkg_pb2025_robot_description = get_package_share_directory(
        "pb2025_robot_description"
    )

    robot_xmacro_path = os.path.join(
        pkg_pb2025_robot_description,
        "resource",
        "xmacro",
        "simulation_robot.sdf.xmacro",
    )
    bridge_config = os.path.join(pkg_simulator, "config", "ros_gz_bridge.yaml")
    robot_config = os.path.join(pkg_simulator, "config", "base_params.yaml")

    # Get spawn robot init pose
    gz_world_path = LaunchConfiguration("spawn_config").perform(context)
    with open(gz_world_path) as file:
        config = yaml.safe_load(file)
        selected_world = LaunchConfiguration("world").perform(context)
        robots = config["robots"].get(selected_world)
        if not robots:
            raise ValueError(f"No robot spawn configuration for world {selected_world!r}")

    xmacro = XMLMacro4sdf()
    xmacro.set_xml_file(robot_xmacro_path)

    robot_profile = LaunchConfiguration("robot_profile").perform(context)
    if robot_profile not in ('example', 'low_profile_test'):
        raise ValueError('robot_profile must be example or low_profile_test')
    if selected_world == "rmuc_2027":
        sensor_profile = LaunchConfiguration("sensor_profile").perform(context)
        if sensor_profile not in ("balanced", "full"):
            raise ValueError("sensor_profile must be balanced or full")

    ld = LaunchDescription()

    for robot in robots:
        # Generate SDF from xmacro
        xmacro.generate({"global_initial_color": robot["color"]})
        robot_xml = xmacro.to_string()
        if robot_profile == 'low_profile_test' or selected_world == "rmuc_2027":
            sdf = ET.fromstring(robot_xml)
        if robot_profile == 'low_profile_test':
            low_profile_test_robot(sdf)
            print('LOW PROFILE TEST ROBOT: temporary geometry, not the real sentry model')
        if selected_world == "rmuc_2027":
            drive = sdf.find(".//plugin[@name='ignition::gazebo::systems::MecanumDrive2']")
            ET.SubElement(drive, "linear_velocity_p").text = "500"
            ET.SubElement(drive, "linear_velocity_i").text = "100"
            if sensor_profile == "balanced":
                # Navigation uses the lidars. Keep their sampling and rate intact;
                # reduce only the preview camera and GUI sensor overlays.
                for sensor in sdf.findall(".//sensor"):
                    visualize = sensor.find("visualize")
                    if visualize is not None:
                        visualize.text = "false"
                    if sensor.get("type") == "camera":
                        sensor.find("update_rate").text = "10"
                        sensor.find("camera/image/width").text = "640"
                        sensor.find("camera/image/height").text = "360"
        if robot_profile == 'low_profile_test' or selected_world == "rmuc_2027":
            robot_xml = ET.tostring(sdf, encoding="unicode")

        # Generate URDF from SDF
        urdf_generator = UrdfGenerator()
        urdf_generator.parse_from_sdf_string(robot_xml)
        robot_urdf_xml = urdf_generator.to_string()

        # replace the <robot_name> in the bridge config file
        aft_replace_ros_bridge_params = ReplaceString(
            source_file=bridge_config,
            replacements={"<robot_name>": robot["name"]},
        )

        spawn_robot = Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-string",
                robot_xml,
                "-name",
                robot["name"],
                "-allow_renaming",
                "true",
                "-x",
                robot["x_pose"],
                "-y",
                robot["y_pose"],
                "-z",
                robot["z_pose"],
                "-Y",
                robot["yaw"],
            ],
        )

        robot_base = Node(
            package="rmoss_gz_base",
            executable="rmua19_robot_base",
            namespace=robot["name"],
            parameters=[robot_config, {"robot_name": robot["name"],
                "chassis_controller.cmd_vel_in_chassis_frame":
                    LaunchConfiguration("cmd_vel_in_chassis_frame").perform(context).lower() == "true"}],
        )

        robot_state_publisher = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=robot["name"],
            remappings=remappings,
            parameters=[
                {
                    "use_sim_time": True,
                    "robot_description": robot_urdf_xml,
                }
            ],
        )

        robot_ign_bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            namespace=robot["name"],
            parameters=[{"config_file": aft_replace_ros_bridge_params}],
        )

        # Execute service call after spawning robots
        # https://gazebosim.org/api/gazebo/6.9/levels.html#Runtime-performers
        set_performer_service = ExecuteProcess(
            cmd=[
                "ign",
                "service",
                "-s",
                "/world/default/level/set_performer",
                "--reqtype",
                "ignition.msgs.StringMsg",
                "--reptype",
                "ignition.msgs.Boolean",
                "--timeout",
                "2000",
                "--req",
                f'data: "{robot["name"]}"',
            ],
            output="screen",
        )

        ld.add_action(spawn_robot)
        ld.add_action(robot_base)
        ld.add_action(robot_state_publisher)
        ld.add_action(robot_ign_bridge)
        ld.add_action(set_performer_service)

    return list(ld.entities)


def generate_launch_description():
    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")
    with open(os.path.join(pkg_simulator, "config", "gz_world.yaml")) as file:
        default_world = yaml.safe_load(file)["world"]
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("cmd_vel_in_chassis_frame", default_value="false"),
        DeclareLaunchArgument("sensor_profile", default_value="balanced"),
        DeclareLaunchArgument("robot_profile", default_value="example"),
        DeclareLaunchArgument("spawn_config", default_value=os.path.join(pkg_simulator, "config", "gz_world.yaml")),
        OpaqueFunction(function=launch_setup),
    ])
