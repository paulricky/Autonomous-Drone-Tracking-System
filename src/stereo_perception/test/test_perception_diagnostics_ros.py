"""Exercise read-only diagnostics on the actual native synthetic perception path."""

import math
import os
import struct
import subprocess
import time

import pytest

rclpy = pytest.importorskip("rclpy")
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data


def test_native_depth_metrics_rate_limit_disconnect_and_client_cleanup(tmp_path):
    executable = os.environ.get("PERCEPTION_EXECUTABLE")
    if not executable:
        pytest.skip("built native perception executable required")
    rclpy.init()
    node = rclpy.create_node("diagnostic_workflow_test", namespace="/perception_diagnostic_test")
    depths = []
    rectified = []
    diagnostics = []
    depth_sub = node.create_subscription(Image, "stereo/depth", depths.append, qos_profile_sensor_data)
    rect_sub = node.create_subscription(
        Image, "stereo/left/image_rect", rectified.append, qos_profile_sensor_data)
    diagnostic_sub = node.create_subscription(
        DiagnosticArray, "perception/diagnostics", diagnostics.append, 10)
    with (tmp_path / "perception.log").open("w") as log:
        process = subprocess.Popen([
            executable, "--ros-args", "-r", "__ns:=/perception_diagnostic_test",
            "-p", "mode:=synthetic", "-p", "frame_rate:=12.0",
            "-p", "diagnostic_frame_rate:=2.0", "-p", "disconnect_after_frames:=60",
        ], stdout=log, stderr=subprocess.STDOUT)

        def wait_for(condition, seconds=10):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                assert process.poll() is None, (tmp_path / "perception.log").read_text()
                rclpy.spin_once(node, timeout_sec=.05)
                if condition():
                    return
            raise AssertionError((tmp_path / "perception.log").read_text())

        try:
            wait_for(lambda: len(depths) >= 3 and len(rectified) >= 2)
            depth = depths[-1]
            assert depth.encoding == "32FC1"
            assert depth.header.frame_id == "left_camera_rectified_frame"
            assert depth.width > 0 and depth.height > 0
            values = struct.unpack((">" if depth.is_bigendian else "<") +
                                   "f" * (len(depth.data) // 4), bytes(depth.data))
            assert any(math.isfinite(value) and .2 <= value <= 10 for value in values)
            stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in depths]
            assert all(b - a >= .45 for a, b in zip(stamps, stamps[1:]))
            statuses = [s for a in diagnostics for s in a.status if s.name == "stereo_perception"]
            measured = {v.key: v.value for v in statuses[-1].values}
            assert float(measured["valid_depth_fraction"]) > 0
            assert float(measured["processing_latency_ms"]) > 0
            assert measured["calibration_status"] == "synthetic; not physical evidence"
            previous_frames = int(measured["processed_frames"])
            # Removing every image client must leave the production pipeline running.
            node.destroy_subscription(depth_sub)
            node.destroy_subscription(rect_sub)
            wait_for(lambda: any(
                int(dict((v.key, v.value) for v in s.values).get("processed_frames", "0"))
                > previous_frames + 3
                for a in diagnostics for s in a.status))
            wait_for(lambda: any(
                s.message == "camera disconnected" and
                float(dict((v.key, v.value) for v in s.values)["observation_age_s"]) > .5
                for a in diagnostics for s in a.status))
            last = next(s for a in reversed(diagnostics) for s in a.status
                        if s.message == "camera disconnected")
            values = {v.key: v.value for v in last.values}
            assert last.level == DiagnosticStatus.ERROR
            assert float(values["observation_age_s"]) > .5
            assert "corrective_action" in values
            assert "unverified" in values["timestamp_provenance"] or "synthetic" in values["timestamp_provenance"]
        finally:
            process.terminate()
            process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
