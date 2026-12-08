"""Full Pi application with an explicitly fictitious MSP/PTY plant and stereo renderer."""
from pathlib import Path
import json
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    config = Path(LaunchConfiguration('config').perform(context))
    data = yaml.safe_load(config.read_text())
    adapter = data['cleanflight_adapter']['ros__parameters']
    profile = json.loads(Path(adapter['commissioning_file']).read_text())
    if adapter.get('simulation_mode') is not True or adapter.get('hardware_output_enabled') is not False:
        raise ValueError('simulation requires an explicit simulated profile with hardware output disabled')
    if data['stereo_perception']['ros__parameters'].get('mode') != 'synthetic':
        raise ValueError('simulation must render synthetic camera measurements')
    plant = ExecuteProcess(cmd=['python3', '-m', 'robotics_tools.simulation.cleanflight_mock',
        '--device-link', adapter['serial_device'], '--profile', adapter['commissioning_file']], output='screen')
    return [plant,
        Node(package='stereo_perception', executable='perception_node', parameters=[str(config)], output='screen'),
        Node(package='robotics_core', executable='cleanflight_adapter_node', parameters=[str(config)], output='screen'),
        Node(package='robotics_core', executable='onboard_health_node', parameters=[str(config)], output='screen'),
        Node(package='robotics_core', executable='physical_navigation_node', parameters=[str(config),
             {'ground_contact_clearance_m': profile['control']['ground_height'],
              'ground_contact_tolerance_m': profile['control']['ground_tolerance']}], output='screen'),
        Node(package='robotics_core', executable='operator_receiver_node', parameters=[str(config)], output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config'), OpaqueFunction(function=start)])
