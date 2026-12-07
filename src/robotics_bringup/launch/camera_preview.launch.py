"""Uncalibrated, acquisition-only stereo preview; no navigation or controller processes."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robotics_bringup.hardware_config import validate_camera_preview


def start(context):
    path = Path(LaunchConfiguration("config").perform(context))
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError("preview requires a hardware configuration mapping")
    camera = data.setdefault("uvc_stereo", {}).setdefault("ros__parameters", {})
    for name, convert in (("width", int), ("height", int), ("fps", float),
                          ("pixel_format", str), ("left_device", str), ("right_device", str)):
        value = LaunchConfiguration(name).perform(context)
        if value:
            camera[name] = convert(value)
    validate_camera_preview(data)
    camera["calibration_mode"] = True
    node = Node(package="stereo_perception", executable="uvc_stereo_node",
                parameters=[camera], output="screen")
    return [
        node,
        RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[Shutdown(reason="camera acquisition stopped")])),
    ]


def generate_launch_description():
    default = str(Path(get_package_share_directory("robotics_bringup")) / "config" / "hardware.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default),
        *[DeclareLaunchArgument(name, default_value="") for name in (
            "width", "height", "fps", "pixel_format", "left_device", "right_device")],
        OpaqueFunction(function=start),
    ])
