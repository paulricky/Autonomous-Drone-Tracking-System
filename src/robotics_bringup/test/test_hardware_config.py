"""Verify preflight rejects configuration before any transport starts."""
from pathlib import Path
import tempfile
import stat
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from launch import LaunchContext
import yaml

from robotics_bringup.hardware_config import validate


class HardwareConfigTest(unittest.TestCase):
    def setUp(self):
        self.config = yaml.safe_load((Path(__file__).parents[1] / "config/hardware.yaml").read_text())

    def check_config(self, **options):
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as stream:
            yaml.safe_dump(self.config, stream)
            stream.flush()
            context = LaunchContext()
            context.launch_configurations["config"] = stream.name
            return validate(context, **options)

    def test_unconfigured_cameras_rejected(self):
        with self.assertRaisesRegex(ValueError, "persistent device path"):
            self.check_config(cameras=True)

    def test_disabled_serial_rejected(self):
        with self.assertRaisesRegex(ValueError, "explicitly enabled"):
            self.check_config(telemetry=True)

    def test_duplicate_camera_device_numbers_rejected_before_calibration(self):
        camera = self.config["uvc_stereo"]["ros__parameters"]
        camera.update(left_device="/dev/v4l/by-path/usb-0:1.0-left",
                      right_device="/dev/v4l/by-path/usb-0:1.2-right")
        # Different node inodes and persistent paths, same major/minor.
        with patch("robotics_bringup.hardware_config.os.stat", side_effect=[
                SimpleNamespace(st_mode=stat.S_IFCHR, st_rdev=123, st_ino=1),
                SimpleNamespace(st_mode=stat.S_IFCHR, st_rdev=123, st_ino=2)]), \
                patch("robotics_bringup.hardware_config.os.access", return_value=True):
            with self.assertRaisesRegex(ValueError, "same camera"):
                self.check_config(cameras=True)

    def test_distinct_devices_keep_mounting_and_output_interlocks(self):
        camera = self.config["uvc_stereo"]["ros__parameters"]
        perception = self.config["stereo_perception"]["ros__parameters"]
        controller = self.config["msp_telemetry"]["ros__parameters"]
        camera.update(left_device="/dev/v4l/by-path/usb-0:1.0-left",
                      right_device="/dev/v4l/by-path/usb-0:1.2-right")
        controller.update(transport_enabled=True, protocol="msp_v1_read_only_candidate",
                          serial_device="/dev/serial/by-path/usb-0:1.4-controller",
                          controller_board="bench inventory", firmware_family="bench inventory",
                          firmware_version="bench inventory")
        with tempfile.NamedTemporaryFile() as calibration, \
                patch("robotics_bringup.hardware_config.validate_device", side_effect=lambda device, _: {
                    camera["left_device"]: 19, camera["right_device"]: 21,
                    controller["serial_device"]: 22}[device]):
            camera["calibration_file"] = perception["calibration_file"] = calibration.name
            with self.assertRaisesRegex(ValueError, "mounting transform"):
                self.check_config(cameras=True)
            self.assertEqual(self.check_config(cameras=True, provisional_mounting=True), [])
            self.assertEqual(self.check_config(cameras=True, telemetry=True, integrated=True, provisional_mounting=True), [])
            for invalid in ([float('nan'), 0, 0], [], [True, 0, 0]):
                perception['body_from_left_optical_translation'] = invalid
                with self.assertRaisesRegex(ValueError, 'mounting parameter'):
                    self.check_config(cameras=True, provisional_mounting=True)
            perception['body_from_left_optical_translation'] = [.052, .030, .035]
            perception["mounting_verified"] = True
            self.assertEqual(self.check_config(cameras=True, telemetry=True, integrated=True), [])
            controller["hardware_output_enabled"] = True
            with self.assertRaisesRegex(ValueError, "output disabled"):
                self.check_config(cameras=True, telemetry=True, integrated=True)
            controller["hardware_output_enabled"] = False
            self.config["physical_command_gate"]["ros__parameters"]["emergency_stop"] = False
            with self.assertRaisesRegex(ValueError, "emergency stop active"):
                self.check_config(cameras=True, telemetry=True, integrated=True)

    def test_read_only_integrated_bringup_can_discover_identity_with_closed_output(self):
        controller = self.config["msp_telemetry"]["ros__parameters"]
        self.assertEqual(self.check_config(integrated=True), [])
        controller.update(controller_board="bench inventory", firmware_family="bench inventory",
                          firmware_version="bench inventory")
        self.assertEqual(self.check_config(integrated=True), [])
        self.config["autonomy_pipeline"]["ros__parameters"]["auto_start"] = True
        with self.assertRaisesRegex(ValueError, "automatic mission disabled"):
            self.check_config(integrated=True)
