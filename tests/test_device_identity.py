"""Hardware identity validation without ROS, Docker, or opening any device."""
import importlib.util
import os
from pathlib import Path
import stat
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import yaml


spec = importlib.util.spec_from_file_location(
    "hardware_config", Path(__file__).parents[1] /
    "src/robotics_bringup/robotics_bringup/hardware_config.py")
hardware = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hardware)


class DeviceIdentityTest(unittest.TestCase):
    def test_configuration_schema_legacy_migration_and_future_rejection(self):
        self.assertEqual(hardware.configuration_schema({}), 0)
        self.assertEqual(hardware.configuration_schema({'deployment': {'ros__parameters': {'configuration_schema_version': 1}}}), 1)
        for value in (True, -1, 2, '1', None):
            with self.subTest(version=value), self.assertRaisesRegex(ValueError, 'configuration schema'):
                hardware.configuration_schema({'deployment': {'ros__parameters': {'configuration_schema_version': value}}})
        with patch.object(hardware, 'validate_device') as device:
            with self.assertRaisesRegex(ValueError, 'configuration schema'):
                hardware.validate_camera_preview({'deployment': {'ros__parameters': {'configuration_schema_version': 999}}})
            device.assert_not_called()
    def preview_config(self):
        return {"uvc_stereo": {"ros__parameters": {
            "left_device": "/dev/v4l/by-path/usb-0:1.0-left",
            "right_device": "/dev/v4l/by-path/usb-0:1.2-right",
            "width": 640, "height": 480, "fps": 100.0, "pixel_format": "MJPG",
            "timestamp_policy": "host_monotonic_receipt_ros_mapped"}}}

    def test_preview_before_calibration_is_exclusive_and_requires_valid_acquisition(self):
        config = self.preview_config()
        with patch.object(hardware, "validate_device", side_effect=[19, 21]):
            self.assertEqual(hardware.validate_camera_preview(config), [])
        with patch.object(hardware, "validate_device", return_value=19):
            with self.assertRaisesRegex(ValueError, "same camera"):
                hardware.validate_camera_preview(config)
        for key, value in (("width", True), ("height", 0), ("fps", float("nan")),
                           ("fps", 241), ("pixel_format", "MJPEG"),
                           ("use_sim_time", True), ("timestamp_policy", "hardware_synced")):
            config = self.preview_config()
            config["uvc_stereo"]["ros__parameters"][key] = value
            with self.subTest(key=key, value=value), patch.object(hardware, "validate_device", side_effect=[19, 21]):
                with self.assertRaises(ValueError):
                    hardware.validate_camera_preview(config)

    def test_file_validation_works_without_ros_and_preview_never_enables_control(self):
        import tempfile
        config = self.preview_config()
        config["uvc_stereo"]["ros__parameters"]["calibration_mode"] = True
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as stream:
            yaml.safe_dump(config, stream)
            stream.flush()
            with patch.object(hardware, "validate_device", side_effect=[19, 21]):
                self.assertEqual(hardware.validate_file(stream.name, cameras=True, calibration_preview=True), [])
            with self.assertRaisesRegex(ValueError, "restricted to isolated"):
                hardware.validate_file(stream.name, cameras=True)
            with self.assertRaisesRegex(ValueError, "cannot start telemetry"):
                hardware.validate_file(stream.name, calibration_preview=True, telemetry=True)

    def test_measured_baseline_is_not_hardcoded_and_requires_uncertainty(self):
        camera = {"expected_baseline_m": .0565, "baseline_tolerance_m": .001}
        self.assertIsNone(hardware.validate_stereo_baseline(camera, dict(camera)))
        for change in ({"expected_baseline_m": .055}, {"baseline_tolerance_m": 0},
                       {"expected_baseline_m": float("nan")}, {"baseline_tolerance_m": .04}):
            with self.subTest(change=change):
                with self.assertRaisesRegex(ValueError, "measured baseline"):
                    hardware.validate_stereo_baseline({**camera, **change}, dict(camera))

    def test_colon_names_and_distinct_character_devices(self):
        left = "/dev/v4l/by-path/platform-usb-0:1.0-video-index0"
        right = "/dev/v4l/by-path/platform-usb-0:1.2-video-index0"
        identities = [SimpleNamespace(st_mode=stat.S_IFCHR | 0o660, st_rdev=os.makedev(81, minor))
                      for minor in (19, 21)]
        with patch.object(hardware.os, "stat", side_effect=identities), \
                patch.object(hardware.os, "access", return_value=True):
            self.assertNotEqual(hardware.validate_device(left, "/dev/v4l"),
                                hardware.validate_device(right, "/dev/v4l"))

    def test_invalid_names_fail_before_stat(self):
        for device in ("/dev/video0", "/dev/video2", "", None, 0, "/dev/v4l/by-id/",
                       "/dev/v4l/by-id/../video0", "/dev/v4l/by-id/UNCONFIGURED",
                       "/dev/v4l/by-id/a,b", "/dev/v4l/by-id/a\nb", "/dev/v4l/by-id/a\0b"):
            with self.subTest(device=device), patch.object(hardware.os, "stat") as get_stat:
                with self.assertRaisesRegex(ValueError, "persistent device path"):
                    hardware.validate_device(device, "/dev/v4l")
                get_stat.assert_not_called()

    def test_missing_inaccessible_and_non_character_devices_fail_closed(self):
        path = "/dev/serial/by-path/usb-0:1.0-controller"
        for error in (FileNotFoundError("missing"), PermissionError("denied")):
            with patch.object(hardware.os, "stat", side_effect=error):
                with self.assertRaisesRegex(ValueError, "unavailable"):
                    hardware.validate_device(path, "/dev/serial")
        for mode, accessible in ((stat.S_IFREG, True), (stat.S_IFDIR, True),
                                 (stat.S_IFBLK, True), (stat.S_IFIFO, True),
                                 (stat.S_IFCHR, False)):
            with patch.object(hardware.os, "stat", return_value=SimpleNamespace(
                    st_mode=mode, st_rdev=os.makedev(81, 19))), \
                    patch.object(hardware.os, "access", return_value=accessible):
                with self.assertRaisesRegex(ValueError, "accessible read/write character device"):
                    hardware.validate_device(path, "/dev/serial")


if __name__ == "__main__":
    unittest.main()
