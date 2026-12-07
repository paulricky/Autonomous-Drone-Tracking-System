"""Deployment argument/failure checks with mocked Docker; no devices opened."""
import json
import os
import platform
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class PiDeploymentTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        source = Path(__file__).resolve().parents[1]
        for relative in ("scripts/pi_deploy.sh", "scripts/pi_diagnostics.sh", "scripts/run_drone.py",
                         "src/robotics_bringup/config/hardware.yaml",
                         "src/robotics_bringup/config/physical_flight.yaml"):
            target = self.root / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source / relative, target)
        self.bin = self.root / "bin"
        self.bin.mkdir()
        self.log = self.root / "docker.jsonl"
        self.env = dict(os.environ, PATH=str(self.bin) + os.pathsep + os.environ["PATH"],
                        ROBOTICS_DATA_DIR=str(self.root / "data"),
                        MOCK_DOCKER_LOG=str(self.log), MOCK_ARCH="aarch64", MOCK_DAEMON="arm64")
        self.executable("uname", '#!/bin/sh\ncase "$1" in -s) echo "${MOCK_OS:-Linux}";; -m) echo "$MOCK_ARCH";; *) echo Linux "$MOCK_ARCH";; esac\n')
        self.executable("git", '#!/bin/sh\nif [ "$1" = rev-parse ]; then echo fixture-revision; fi\n')
        self.executable("docker", '''#!/usr/bin/env python3
import json, os, sys
a = sys.argv[1:]
with open(os.environ["MOCK_DOCKER_LOG"], "a") as f: f.write(json.dumps(a) + "\\n")
if a[0] == "info": print(os.environ["MOCK_DAEMON"])
elif a[:2] == ["image", "inspect"]: print("sha256:current")
elif a[:2] == ["container", "inspect"]:
    if not os.environ.get("MOCK_EXISTS"): sys.exit(1)
    print(os.environ.get("MOCK_EXISTING_IMAGE", "sha256:current"))
elif a[0] == "build":
    print("mock build evidence")
    sys.exit(int(os.environ.get("MOCK_BUILD_STATUS", "0")))
''')

    def executable(self, name, text):
        path = self.bin / name
        path.write_text(text)
        path.chmod(0o755)

    def run_script(self, *args):
        return subprocess.run(["bash", str(self.root / "scripts/pi_deploy.sh"), *args],
                              env=self.env, cwd="/tmp", text=True, capture_output=True, timeout=20)

    def calls(self):
        return [json.loads(line) for line in self.log.read_text().splitlines()] if self.log.exists() else []

    def fixture_devices(self):
        # Keep real kernel character-device checks without writing host /dev.
        # Only the persistent directory roots in the isolated script are changed.
        script = self.root / "scripts/pi_deploy.sh"
        text = script.read_text()
        for directory in ("/dev/v4l", "/dev/serial"):
            text = text.replace(directory, str(self.root) + directory)
        script.write_text(text)
        for variable, directory, name, target in (
                ("LEFT_CAMERA_DEVICE", "v4l", "usb-0:1.0-left", "/dev/null"),
                ("RIGHT_CAMERA_DEVICE", "v4l", "usb-0:1.2-right", "/dev/zero"),
                ("FLIGHT_CONTROLLER_DEVICE", "serial", "usb-0:1.4-controller", "/dev/random")):
            path = self.root / "dev" / directory / "by-path" / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.symlink_to(target)
            self.env[variable] = str(path)
        # Implement the GNU utility interfaces on macOS too. Device type/access
        # are still checked by Bash against the real nodes, without opening them.
        self.executable("readlink", '''#!/usr/bin/env python3
from pathlib import Path
import sys
try: print(Path(sys.argv[-1]).resolve(strict=True))
except OSError: sys.exit(1)
''')
        self.executable("stat", '''#!/usr/bin/env python3
import os, sys
info = os.stat(sys.argv[-1])
if os.environ.get("MOCK_SAME_RDEV"):
    print("51:13")
else:
    print(f"{os.major(info.st_rdev):x}:{os.minor(info.st_rdev):x}")
''')

    def assert_mappings(self, run, variables):
        mappings = [run[i + 1] for i, value in enumerate(run) if value == "--device"]
        self.assertEqual(len(mappings), len(variables))
        for variable in variables:
            original = self.env[variable]
            resolved = str(Path(original).resolve())
            self.assertIn(f"{resolved}:{resolved}:rwm", mappings)
            self.assertIn(f"type=bind,src={resolved},dst={original}", run)
        # Every --device has exactly source, destination and permissions fields;
        # colons in persistent identities occur only in --mount arguments.
        self.assertTrue(all(len(mapping.split(":")) == 3 for mapping in mappings))

    def test_colon_paths_mapped_for_all_hardware_launches(self):
        self.fixture_devices()
        for command, variables in (
                ("camera", ("LEFT_CAMERA_DEVICE", "RIGHT_CAMERA_DEVICE")),
                ("telemetry", ("FLIGHT_CONTROLLER_DEVICE",)),
                ("sensors", ("LEFT_CAMERA_DEVICE", "RIGHT_CAMERA_DEVICE", "FLIGHT_CONTROLLER_DEVICE")),
                ("integration", ("LEFT_CAMERA_DEVICE", "RIGHT_CAMERA_DEVICE", "FLIGHT_CONTROLLER_DEVICE"))):
            with self.subTest(command=command):
                result = self.run_script(command)
                self.assertEqual(result.returncode, 0, result.stderr)
                run = self.calls()[-1]
                self.assert_mappings(run, variables)
                self.assertNotIn("--privileged", run)
                self.assertIn(f"type=bind,src={self.root}/data/calibration,dst=/var/lib/robotics/calibration,readonly", run)

    def test_single_flight_application_maps_selected_usb_and_existing_i2c_only(self):
        self.fixture_devices()
        # Isolate the bus-name check while retaining actual kernel char-device checks.
        script = self.root/'scripts/pi_deploy.sh'
        script.write_text(script.read_text().replace('^/dev/i2c-[0-9]+$', '^/dev/null$'))
        self.env['ROBOTICS_I2C_DEVICE'] = '/dev/null'
        result = self.run_script('flight')
        self.assertEqual(result.returncode, 0, result.stderr)
        run = self.calls()[-1]
        mappings = [run[i+1] for i, value in enumerate(run) if value == '--device']
        self.assertEqual(len(mappings), 4)
        self.assertIn('/dev/null:/dev/null:rw', mappings)
        for variable in ('LEFT_CAMERA_DEVICE', 'RIGHT_CAMERA_DEVICE', 'FLIGHT_CONTROLLER_DEVICE'):
            original = self.env[variable]
            resolved = str(Path(original).resolve())
            self.assertIn(f'{resolved}:{resolved}:rwm', mappings)
            self.assertIn(f'type=bind,src={resolved},dst={original}', run)
        self.assertNotIn('--privileged', run)
        self.assertIn('exec python3 /opt/robotics/run_drone.py', ' '.join(run))
        self.assertIn(f'type=bind,src={self.root}/data/config,dst=/var/lib/robotics/config,readonly', run)
        self.assertTrue((self.root/'data/config/physical_flight.yaml').is_file())

    def test_flight_rejects_missing_i2c_before_container_launch(self):
        self.fixture_devices()
        self.env['ROBOTICS_I2C_DEVICE'] = '/dev/i2c-999999'
        result = self.run_script('flight')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('existing I2C character device', result.stderr)
        self.assertFalse(self.calls())

    def test_capture_preserves_original_identities_and_calibration_is_offline(self):
        self.fixture_devices()
        result = self.run_script("capture", "640", "480", "20", "5", "20", "board", "YUYV")
        self.assertEqual(result.returncode, 0, result.stderr)
        run = self.calls()[-1]
        self.assert_mappings(run, ("LEFT_CAMERA_DEVICE", "RIGHT_CAMERA_DEVICE"))
        self.assertEqual(run[-10:], ["capture_stereo", self.env["LEFT_CAMERA_DEVICE"],
                                    self.env["RIGHT_CAMERA_DEVICE"], "640", "480", "20", "5", "20",
                                    "/var/lib/robotics/calibration/board", "YUYV"])
        capture = self.root / "data/calibration/board"
        capture.mkdir()
        (capture / "manifest.csv").write_text(
            "pair,left_device,right_device,left_monotonic_s,right_monotonic_s,delta_s\n"
            f"0,{self.env['LEFT_CAMERA_DEVICE']},{self.env['RIGHT_CAMERA_DEVICE']},1,1,0\n")
        for variable in ("LEFT_CAMERA_DEVICE", "RIGHT_CAMERA_DEVICE"):
            Path(self.env[variable]).unlink()
        result = self.run_script("calibrate", "board", "7", "5", "0.04")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("--device", self.calls()[-1])
        self.assertEqual(self.calls()[-1][-2:], [self.env["LEFT_CAMERA_DEVICE"], self.env["RIGHT_CAMERA_DEVICE"]])
        self.env["RIGHT_CAMERA_DEVICE"] += "-changed"
        count = len(self.calls())
        self.assertIn("disagree", self.run_script("calibrate", "board", "7", "5", "0.04").stderr)
        self.assertEqual(len(self.calls()), count)

    def test_missing_invalid_and_duplicate_devices_never_reach_docker(self):
        self.fixture_devices()
        right = Path(self.env["RIGHT_CAMERA_DEVICE"])
        for target in ("/dev/null", str(self.root / "missing"), str(self.root),
                       str(self.root / "scripts/pi_deploy.sh")):
            with self.subTest(target=target):
                right.unlink()
                right.symlink_to(target)
                for command in (("camera",), ("capture", "640", "480", "20", "5", "20")):
                    result = self.run_script(*command)
                    self.assertNotEqual(result.returncode, 0, result.stderr)
        self.assertFalse(self.calls())
        self.env["RIGHT_CAMERA_DEVICE"] = "/dev/video2"
        self.assertNotEqual(self.run_script("camera").returncode, 0)
        self.assertFalse(self.calls())

    def test_duplicate_rdev_rejected_even_with_distinct_resolved_paths(self):
        self.fixture_devices()
        self.env["MOCK_SAME_RDEV"] = "1"
        self.assertIn("duplicate device identity", self.run_script("camera").stderr)
        self.assertFalse(self.calls())

    def test_invalid_serial_mapping_rejected(self):
        self.fixture_devices()
        controller = Path(self.env["FLIGHT_CONTROLLER_DEVICE"])
        controller.unlink()
        controller.symlink_to(self.root / "scripts/pi_deploy.sh")
        self.assertNotEqual(self.run_script("telemetry").returncode, 0)
        controller.unlink()
        controller.symlink_to("/dev/null")
        self.assertIn("duplicate device identity", self.run_script("integration").stderr)
        controller.unlink()
        self.assertNotEqual(self.run_script("telemetry").returncode, 0)
        self.assertFalse(self.calls())

    def test_arm_build_platform_and_persistent_evidence(self):
        result = self.run_script("build")
        self.assertEqual(result.returncode, 0, result.stderr)
        build = next(call for call in self.calls() if call[0] == "build")
        self.assertEqual(build[build.index("--platform") + 1], "linux/arm64")
        logs = list((self.root / "data/logs").glob("build_*.log"))
        self.assertEqual(len(logs), 1)
        self.assertIn("mock build evidence", logs[0].read_text())

    def test_mismatched_architecture_never_builds(self):
        self.env["MOCK_DAEMON"] = "amd64"
        self.assertNotEqual(self.run_script("build").returncode, 0)
        self.assertFalse(any(call[0] == "build" for call in self.calls()))

    def test_failed_build_preserves_log_and_failure(self):
        self.env["MOCK_BUILD_STATUS"] = "7"
        self.assertEqual(self.run_script("build").returncode, 7)
        self.assertTrue(list((self.root / "data/logs").glob("build_*.log")))
        self.assertFalse((self.root / "data/build-info.txt").exists())

    def test_start_preserves_config_uses_init_readonly_mounts_and_no_devices(self):
        self.assertEqual(self.run_script("start").returncode, 0)
        config = self.root / "data/config/hardware.yaml"
        config.write_text("operator configuration retained\n")
        self.assertEqual(self.run_script("start").returncode, 0)
        self.assertEqual(config.read_text(), "operator configuration retained\n")
        run = next(call for call in self.calls() if call[0] == "run")
        self.assertIn("--init", run)
        self.assertNotIn("--device", run)
        self.assertIn(f"type=bind,src={self.root}/data/config,dst=/var/lib/robotics/config,readonly", run)

    def test_stale_container_image_cannot_silently_start(self):
        self.env.update(MOCK_EXISTS="1", MOCK_EXISTING_IMAGE="sha256:old")
        result = self.run_script("start")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("older image", result.stderr)
        self.assertFalse(any(call[0] in ("run", "start") for call in self.calls()))

    def test_physical_commands_reject_macos_before_device_access(self):
        self.env["MOCK_OS"] = "Darwin"
        for command in ("camera", "capture", "telemetry", "sensors", "diagnose"):
            result = self.run_script(command)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Linux Pi host", result.stderr)
        self.assertFalse(self.calls())

    def test_preflight_is_bounded_read_only_service_query(self):
        self.env["ROBOTICS_QUERY_CONTAINER"] = "robotics-bench"
        self.assertEqual(self.run_script("preflight").returncode, 0)
        call = self.calls()[0]
        self.assertEqual(call[:2], ["exec", "robotics-bench"])
        self.assertIn("timeout 10s ros2 service call /preflight/check", call[-1])

    @unittest.skipUnless(platform.system() == "Linux" and os.geteuid() == 0,
                         "requires an isolated root Linux test container")
    def test_hardware_device_mappings_readonly_calibration_and_safe_launch_args(self):
        # Only fake character-device identities in an isolated /dev; mocked
        # Docker records arguments and never opens these devices.
        for variable, directory, suffix, target in (
                ("LEFT_CAMERA_DEVICE", "/dev/v4l/by-id", "left", "/dev/null"),
                ("RIGHT_CAMERA_DEVICE", "/dev/v4l/by-id", "right", "/dev/zero"),
                ("FLIGHT_CONTROLLER_DEVICE", "/dev/serial/by-path", "usb-0:1.4-controller", "/dev/random")):
            path = Path(directory) / (self.root.name + "-" + suffix)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.symlink_to(target)
            self.addCleanup(path.unlink)
            self.env[variable] = str(path)
        result = self.run_script("sensors")
        self.assertEqual(result.returncode, 0, result.stderr)
        run = next(call for call in self.calls() if call[0] == "run")
        self.assertIn("--init", run)
        self.assertNotIn("--privileged", run)
        self.assert_mappings(run, ("LEFT_CAMERA_DEVICE", "RIGHT_CAMERA_DEVICE", "FLIGHT_CONTROLLER_DEVICE"))
        self.assertIn(f"type=bind,src={self.root}/data/calibration,dst=/var/lib/robotics/calibration,readonly", run)
        self.assertEqual(run[-3:], ["bench_launch", "sensor_diagnostics.launch.py", "config:=/var/lib/robotics/config/hardware.yaml"])
        self.assertIn('exec ros2 launch robotics_bringup "$@"', run[-4])

    @unittest.skipUnless(platform.system() == "Linux", "Ubuntu diagnostic utilities required")
    def test_diagnostics_keep_collecting_after_usb_video_failures(self):
        self.executable("v4l2-ctl", "#!/bin/sh\nexit 6\n")
        self.executable("lsusb", "#!/bin/sh\nexit 7\n")
        result = self.run_script("diagnose")
        self.assertEqual(result.returncode, 0, result.stderr)
        report = Path(result.stdout.strip())
        self.assertIn("exited 6", (report / "cameras.txt").read_text())
        self.assertIn("exited 7", (report / "usb.txt").read_text())
        self.assertTrue((report / "bench_ros_graph.txt").is_file())


@unittest.skipUnless(os.environ.get("ROBOTICS_DEVICE_MAPPING_IMAGE"),
                     "set ROBOTICS_DEVICE_MAPPING_IMAGE to a cached Linux image for real Docker mounts")
class DockerDeviceMappingTest(unittest.TestCase):
    def test_colon_names_preserve_device_identity_inside_container(self):
        # Opt-in Docker integration; only harmless kernel devices are mapped.
        # Neither a camera nor a controller is opened, and no network is used.
        aliases = (
            ("/dev/null", "/dev/v4l/by-path/test-usb-0:1.0-video-index0"),
            ("/dev/zero", "/dev/v4l/by-path/test-usb-0:1.2-video-index0"),
            ("/dev/random", "/dev/serial/by-path/test-usb-0:1.4-controller"),
        )
        command = ["docker", "run", "--rm", "--network", "none"]
        for resolved, persistent in aliases:
            command += ["--device", f"{resolved}:{resolved}:rwm",
                        "--mount", f"type=bind,src={resolved},dst={persistent}"]
        command += [os.environ["ROBOTICS_DEVICE_MAPPING_IMAGE"], "python3", "-c", '''
import os, stat, sys
identities = []
for resolved, persistent in zip(sys.argv[1::2], sys.argv[2::2]):
    original, mapped = os.stat(resolved), os.stat(persistent)
    assert stat.S_ISCHR(mapped.st_mode), persistent
    assert mapped.st_rdev == original.st_rdev, persistent
    assert os.access(persistent, os.R_OK | os.W_OK), persistent
    identities.append(mapped.st_rdev)
assert len(set(identities)) == len(identities), identities
print("persistent container identities verified")
''']
        command += [value for pair in aliases for value in pair]
        result = subprocess.run(command, text=True, capture_output=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("persistent container identities verified", result.stdout)


if __name__ == "__main__":
    unittest.main()
