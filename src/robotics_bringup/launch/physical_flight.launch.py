"""Single onboard application; Cleanflight stabilizes, the Pi owns autonomy."""
import json
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, LogInfo
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robotics_bringup.hardware_config import validate, validate_device, validate_stereo_baseline


def start(context):
    config = Path(LaunchConfiguration("config").perform(context))
    data = yaml.safe_load(config.read_text())
    deployment = data["deployment"]["ros__parameters"]
    backend = deployment.get("controller_interface", "cleanflight_msp")
    if backend == "px4_mavros":
        optional = Path(get_package_share_directory("robotics_bringup")) / "launch/px4_flight.launch.py"
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(optional)),
                                         launch_arguments={"config": str(config)}.items())]
    if backend != "cleanflight_msp":
        raise ValueError("supported physical backends: cleanflight_msp, optional px4_mavros")
    validate(context, cameras=True)
    camera = data["uvc_stereo"]["ros__parameters"]
    perception = data["stereo_perception"]["ros__parameters"]
    navigation = data["autonomy_pipeline"]["ros__parameters"]
    adapter = data["cleanflight_adapter"]["ros__parameters"]
    serial = validate_device(adapter["serial_device"], "/dev/serial")
    if serial in (validate_device(camera[side + "_device"], "/dev/v4l") for side in ("left", "right")):
        raise ValueError("serial and camera identities must be distinct")
    if adapter.get("simulation_mode") is not False or perception.get("fusion_enabled") is not True:
        raise ValueError("physical Cleanflight requires real hardware and commissioned sensor fusion")
    if (navigation.get("system_mode") != "physical" or navigation.get("simulate_vehicle") is not False or
            navigation.get("auto_start") is not False or navigation.get("unknown_is_free") is not False or
            navigation.get("use_perception_map") is not True):
        raise ValueError("physical navigation requires measured state, conservative mapping and explicit goals")
    validate_stereo_baseline(camera, perception)
    record = json.loads(Path(adapter["commissioning_file"]).read_text())
    if record.get("simulated") is not False:
        raise ValueError("simulated commissioning records cannot authorize physical hardware")
    for key in ("verified_launch_minimum", "verified_launch_maximum", "verified_launch_lifetime_s"):
        if navigation.get(key) != record["navigation"][key]:
            raise ValueError("launch/landing volume must match commissioning evidence: " + key)
    for key in ("max_velocity", "max_acceleration", "max_yaw_rate", "vehicle_clearance_m",
                "braking_acceleration_mps2", "actuation_latency_s", "localization_margin_m", "max_jerk"):
        if navigation.get(key) != record["navigation"][key] or not isinstance(navigation[key], (int, float)) or navigation[key] <= 0:
            raise ValueError("measured navigation envelope must match commissioning: " + key)
    key = Path(data["operator_receiver"]["ros__parameters"]["key_file"])
    if not key.is_file() or key.stat().st_mode & 0o077 or len(key.read_bytes().strip()) < 32:
        raise ValueError("owner-only operator key with at least 32 random bytes required")
    nodes = [
        Node(package="stereo_perception", executable="uvc_stereo_node", parameters=[str(config)], output="screen"),
        Node(package="stereo_perception", executable="perception_node", parameters=[str(config)], output="screen"),
        Node(package="robotics_core", executable="cleanflight_adapter_node", parameters=[str(config)], output="screen"),
        Node(package="robotics_core", executable="onboard_health_node", parameters=[str(config)], output="screen"),
        Node(package="robotics_core", executable="physical_navigation_node", parameters=[str(config),
             {"takeoff_height": record["control"]["takeoff_height"],
              "ground_contact_clearance_m": record["control"]["ground_height"],
              "ground_contact_tolerance_m": record["control"]["ground_tolerance"],
              "ground_contact_max_variance_m2": adapter.get("ground_max_variance_m2", .01)}], output="screen"),
        Node(package="robotics_core", executable="operator_receiver_node", parameters=[str(config)], output="screen"),
    ]
    if adapter.get("ground_source", "range") == "range":
        nodes.append(Node(package="robotics_core", executable="range_sensor_node", parameters=[str(config)], output="screen"))
    handlers = [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[LogInfo(
        msg="Physical component exited: controller freshness and independent FC failsafe remain authoritative")])) for node in nodes]
    return [*nodes, *handlers]


def generate_launch_description():
    default = str(Path(get_package_share_directory("robotics_bringup")) / "config/physical_flight.yaml")
    return LaunchDescription([DeclareLaunchArgument("config", default_value=default), OpaqueFunction(function=start)])
