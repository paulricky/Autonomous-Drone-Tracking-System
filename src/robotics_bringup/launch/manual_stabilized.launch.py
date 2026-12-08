"""Camera-free pilot receiver using the authoritative Cleanflight serial adapter."""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent, LogInfo
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robotics_bringup.hardware_config import validate_device


def notify_supervisor(event):
    # Private, inherited process-lifecycle pipe; no flight commands or persisted evidence.
    descriptor = os.environ.get('ROBOTICS_LIFECYCLE_FD')
    if descriptor is not None:
        os.write(int(descriptor), event)


def component_exited(event, context, name):
    if context.is_shutdown:
        return []
    initialization_failed = name == 'cleanflight_adapter_node' and event.returncode == 2
    notify_supervisor(b'I' if initialization_failed else b'F')
    reason = f'{name} exited ({event.returncode}); ' + (
        'initialization failed before actuator output; correct the reported configuration error'
        if initialization_failed else 'component failure; controller feedback and recovery remain authoritative')
    return [LogInfo(msg='ERROR: '+reason), EmitEvent(event=Shutdown(reason=reason))]


def start(context):
    try:
        return launch_manual(context)
    except Exception:
        # This function has not returned any Node actions, so no writer has started.
        notify_supervisor(b'I')
        raise


def launch_manual(context):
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
    output_enabled = adapter.get('hardware_output_enabled', False)
    verification = adapter.get('propeller_free_verification', False)
    if type(output_enabled) is not bool or type(verification) is not bool:
        raise ValueError('hardware_output_enabled and propeller_free_verification must be booleans')
    # Freeze output permissions from this validated snapshot, even if the host edits YAML later.
    parameters = [str(config), {'operating_mode': 'manual_stabilized',
                               'hardware_output_enabled': output_enabled,
                               'propeller_free_verification': verification}]
    if not output_enabled:
        notify_supervisor(b'R')
    nodes = [
        Node(package='robotics_core', executable='cleanflight_adapter_node', parameters=parameters, output='screen'),
        Node(package='robotics_core', executable='operator_receiver_node', parameters=parameters, output='screen'),
        Node(package='robotics_core', executable='onboard_health_node', parameters=[str(config), {'require_ups': False}], output='screen'),
    ]
    handlers = [RegisterEventHandler(OnProcessExit(
        target_action=node, on_exit=lambda event, context, name=name: component_exited(event, context, name)))
        for node, name in zip(nodes, ('cleanflight_adapter_node', 'operator_receiver_node', 'onboard_health_node'))]
    return [*nodes, *handlers]


def generate_launch_description():
    default = str(Path(get_package_share_directory('robotics_bringup')) / 'config/manual_stabilized.yaml')
    return LaunchDescription([DeclareLaunchArgument('config', default_value=default), OpaqueFunction(function=start)])
