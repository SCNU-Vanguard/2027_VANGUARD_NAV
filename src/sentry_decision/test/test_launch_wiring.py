"""Validate ROS launch expansion without starting the navigation stack."""

import importlib.util
import os
from pathlib import Path

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('SENTRY_ROS_TEST') != '1',
                                reason='Requires sourced ROS environment')


def test_node_specific_remap_applies_to_standalone_and_composable_nodes():
    from launch import LaunchContext
    from launch_ros.actions import Node, SetRemap
    from launch_ros.actions.load_composable_nodes import get_composable_node_load_request
    from launch_ros.descriptions import ComposableNode
    context = LaunchContext()
    SetRemap(src='fake_vel_transform:cmd_vel', dst='cmd_vel_decision_input').execute(context)
    standalone = Node(package='fake_vel_transform', executable='fake_vel_transform_node',
                      name='fake_vel_transform')
    standalone._perform_substitutions(context)
    assert ('fake_vel_transform:cmd_vel', 'cmd_vel_decision_input') in standalone.expanded_remapping_rules
    component = ComposableNode(package='fake_vel_transform',
                               plugin='fake_vel_transform::FakeVelTransform', name='fake_vel_transform')
    request = get_composable_node_load_request(component, context)
    assert 'fake_vel_transform:cmd_vel:=cmd_vel_decision_input' in request.remap_rules

