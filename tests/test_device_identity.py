"""Hardware identity validation without ROS, Docker, or opening any device."""
import importlib.util
import os
from pathlib import Path
import stat
from types import SimpleNamespace
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location(
    "hardware_config", Path(__file__).parents[1] /
    "src/robotics_bringup/robotics_bringup/hardware_config.py")
hardware = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hardware)


class DeviceIdentityTest(unittest.TestCase):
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
