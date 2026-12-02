"""Verify startup configuration without launching a node or opening hardware."""

import importlib.util
import os
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault('ROS_LOG_DIR', '/tmp/arm6_unit_test_logs')

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest

from arm6_ros2.config import DEFAULTS


@pytest.mark.parametrize('compatibility_config', [False, True])
def test_launch_uses_measured_mapping_and_preserves_serial_overrides(monkeypatch, compatibility_config):
    package = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('arm6_launch', package/'launch/arm6.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    monkeypatch.setattr(launch, 'get_package_share_directory', lambda name: str(package))
    monkeypatch.setattr(launch, 'Node', lambda **options: SimpleNamespace(**options))
    context = LaunchContext()
    for action in launch.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['config'] == str(package/'config/arm6_calibration.yaml')
    if compatibility_config:
        context.launch_configurations['config'] = str(package/'config/arm6.yaml')
    context.launch_configurations.update(device='/test/no-hardware', baud_rate='57600')
    node, = launch.launch_nodes(context)
    assert node.parameters == [{**DEFAULTS, 'device': '/test/no-hardware', 'baud_rate': 57600}]
