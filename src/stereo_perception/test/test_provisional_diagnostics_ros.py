"""External startup and production-topic isolation; calibration is synthetic test data."""
import hashlib
import os
import subprocess
import time

import cv2
import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from diagnostic_msgs.msg import DiagnosticArray
from flight_interfaces.msg import VehicleState, GroundObservation
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import SingleThreadedExecutor


def test_external_provisional_pipeline_reuses_calibration_and_isolates_production(tmp_path):
    executable = os.environ['PERCEPTION_EXECUTABLE']
    path = tmp_path/'synthetic_test_calibration.yaml'
    k = np.array([[240.,0,159.5],[0,240.,119.5],[0,0,1.]])
    r = np.eye(3)
    t = np.array([[-.16],[0.],[0.]])
    rl, rr, pl, pr, q, _, _ = cv2.stereoRectify(k, np.zeros(5), k, np.zeros(5), (320,240), r, t)
    storage = cv2.FileStorage(str(path), cv2.FILE_STORAGE_WRITE)
    for key, value in dict(image_width=320, image_height=240, K_left=k, K_right=k, D_left=np.zeros(5),
        D_right=np.zeros(5), R=r, T=t, R_left=rl, R_right=rr, P_left=pl, P_right=pr, Q=q,
        rms_error=.1, left_rms_error=.1, right_rms_error=.1,
        provenance='OpenCV chessboard stereo calibration').items():
        storage.write(key, value)
    storage.release()
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    args = [executable, '--ros-args', '-p', 'mode:=external', '-p', f'calibration_file:={path}',
        '-p', 'mounting_verified:=false', '-p', 'body_from_left_optical_translation:=[0.052,0.030,0.035]',
        '-p', 'body_from_left_optical_rotation_vector:=[0.0,0.0,0.0]']
    rejected = subprocess.run(args, capture_output=True, text=True, timeout=10)
    assert rejected.returncode != 0 and 'mounting' in rejected.stderr
    context = rclpy.Context()
    domain = 120+os.getpid()%60
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('provisional_test', namespace='/provisional', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    depths, states, grounds = [], [], []
    node.create_subscription(Image, 'stereo/depth', depths.append, qos_profile_sensor_data)
    node.create_subscription(VehicleState, 'diagnostics/state_estimate', states.append, qos_profile_sensor_data)
    node.create_subscription(GroundObservation, 'diagnostics/ground', grounds.append, qos_profile_sensor_data)
    environment = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    log = (tmp_path/'native.log').open('w')
    pipeline = subprocess.Popen(args+['-p','diagnostic_mode:=true','-r','__ns:=/provisional'], env=environment, stdout=log, stderr=subprocess.STDOUT)
    generator = subprocess.Popen([executable,'--ros-args','-r','__ns:=/provisional',
        '-r','__node:=test_image_generator', '-p','mode:=synthetic', '-p','diagnostic_mode:=true',
        '-p','frame_rate:=10.0', '-r','stereo/left/image_raw:=camera/left/image_raw',
        '-r','stereo/right/image_raw:=camera/right/image_raw',
        '-r','diagnostics/state_estimate:=generator/state', '-r','diagnostics/ground:=generator/ground',
        '-r','diagnostics/occupied_points:=generator/cloud'], env=environment, stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic()+15
        while time.monotonic()<deadline:
            assert pipeline.poll() is None and generator.poll() is None
            executor.spin_once(timeout_sec=.05)
            if depths and grounds and any(state.valid for state in states):
                break
        assert depths and grounds and any(state.valid for state in states), (tmp_path/'native.log').read_text()
        assert not grounds[-1].mounting_verified
        for topic in ('perception/state_estimate','perception/ground','perception/occupied_points','flight/odometry','visual_odometry'):
            assert node.count_publishers(topic) == 0, topic
        assert hashlib.sha256(path.read_bytes()).hexdigest() == digest
    finally:
        for process in (pipeline,generator):
            process.terminate()
            process.wait(timeout=5)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
        log.close()
