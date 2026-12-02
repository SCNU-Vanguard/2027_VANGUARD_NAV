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

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_simulator = get_package_share_directory("rmu_gazebo_simulator")

    gz_world_path = os.path.join(pkg_simulator, "config", "gz_world.yaml")
    with open(gz_world_path) as file:
        config = yaml.safe_load(file)
        selected_world = config.get("world")

    world = LaunchConfiguration("world")
    world_sdf_path = PathJoinSubstitution([
        pkg_simulator, "resource", "worlds", [world, TextSubstitution(text="_world.sdf")]
    ])
    ign_config_path = PathJoinSubstitution([
        pkg_simulator, "resource", "ign",
        PythonExpression(["'gui_rmuc_2027.config' if '", world, "' == 'rmuc_2027' else 'gui.config'"])
    ])

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_simulator, "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "world_sdf_path": world_sdf_path,
            "ign_config_path": ign_config_path,
        }.items(),
    )

    spawn_robots_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_simulator, "launch", "spawn_robots.launch.py")
        ),
        launch_arguments={
            "gz_world_path": gz_world_path,
            "world": world,
            "cmd_vel_in_chassis_frame": LaunchConfiguration("cmd_vel_in_chassis_frame"),
            "spawn_config": LaunchConfiguration("spawn_config"),
            "sensor_profile": LaunchConfiguration("sensor_profile"),
            "robot_profile": LaunchConfiguration("robot_profile"),
        }.items(),
    )

    referee_system_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_simulator, "launch", "referee_system.launch.py")
        )
    )

    ld = LaunchDescription()

    ld.add_action(DeclareLaunchArgument("world", default_value=selected_world))
    ld.add_action(DeclareLaunchArgument("cmd_vel_in_chassis_frame", default_value="false"))
    ld.add_action(DeclareLaunchArgument("sensor_profile", default_value="balanced"))
    ld.add_action(DeclareLaunchArgument("robot_profile", default_value="example"))
    ld.add_action(DeclareLaunchArgument("spawn_config", default_value=gz_world_path))
    ld.add_action(gazebo_launch)
    ld.add_action(spawn_robots_launch)
    ld.add_action(referee_system_launch)

    return ld
