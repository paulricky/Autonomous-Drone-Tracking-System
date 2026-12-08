"""Camera-free pilot receiver using the authoritative Cleanflight serial adapter."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robotics_bringup.hardware_config import validate_device


def start(context):
    config = Path(LaunchConfiguration('config').perform(context))
    data = yaml.safe_load(config.read_text())
    adapter = data['cleanflight_adapter']['ros__parameters']
    receiver = data['operator_receiver']['ros__parameters']
    if adapter.get('simulation_mode') is not False:
        raise ValueError('manual physical launch requires simulation_mode: false')
    validate_device(adapter['serial_device'], '/dev/serial')
    key = Path(receiver['key_file'])
    if not key.is_file() or key.stat().st_mode & 0o077 or len(key.read_bytes().strip()) < 32:
        raise ValueError('configure an owner-only shared operator key (>=32 bytes)')
    if not Path(adapter['commissioning_file']).is_file():
        raise ValueError('capture Cleanflight inventory and complete receiver/stabilization/failsafe evidence')
    parameters = [str(config), {'operating_mode': 'manual_stabilized'}]
    return [
        Node(package='robotics_core', executable='cleanflight_adapter_node', parameters=parameters, output='screen'),
        Node(package='robotics_core', executable='operator_receiver_node', parameters=parameters, output='screen'),
        Node(package='robotics_core', executable='onboard_health_node', parameters=[str(config), {'require_ups': False}], output='screen'),
    ]


def generate_launch_description():
    default = str(Path(get_package_share_directory('robotics_bringup')) / 'config/manual_stabilized.yaml')
    return LaunchDescription([DeclareLaunchArgument('config', default_value=default), OpaqueFunction(function=start)])
