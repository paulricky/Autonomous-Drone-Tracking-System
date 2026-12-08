"""Actual adapter ground-input fault tests using an inert PTY; no actuator authority."""
import json
import os
from pathlib import Path
import pty
import subprocess
import time
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
from flight_interfaces.msg import GroundObservation
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration


def test_stereo_ground_freshness_invalidity_and_no_implicit_grounded_authority(tmp_path):
    master, slave = pty.openpty()
    namespace = '/ground_input_'+uuid.uuid4().hex
    executable = os.environ['NATIVE_CLEANFLIGHT_EXECUTABLE']
    fixture = Path(__file__).with_name('cleanflight_simulated_profile.json')
    log = (tmp_path/'adapter.log').open('w')
    process = subprocess.Popen([executable,'--ros-args','-r','__ns:='+namespace,
        '-p','simulation_mode:=true','-p','hardware_output_enabled:=false',
        '-p','commissioning_file:='+str(fixture), '-p','serial_device:='+os.ttyname(slave),
        '-p','ground_source:=stereo'], stdout=log, stderr=subprocess.STDOUT)
    rclpy.init()
    node = rclpy.create_node('ground_input_test', namespace=namespace)
    publisher = node.create_publisher(GroundObservation,'perception/ground',qos_profile_sensor_data)
    statuses = []
    node.create_subscription(String,'flight/status',lambda m:statuses.append(json.loads(m.data)),10)
    def wait(predicate, seconds=5):
        deadline = time.monotonic()+seconds
        while time.monotonic()<deadline:
            assert process.poll() is None, (tmp_path/'adapter.log').read_text()
            rclpy.spin_once(node,timeout_sec=.01)
            if predicate(): return
        raise AssertionError(statuses[-1] if statuses else (tmp_path/'adapter.log').read_text())
    def publish(**changes):
        message = GroundObservation()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.valid = message.attitude_valid = message.mounting_verified = True
        message.vertical_distance_m=.25
        message.variance_m2=.001
        message.inlier_fraction=.9
        message.samples=200
        for key,value in changes.items():
            if key == 'frame': message.header.frame_id=value
            elif key == 'age': message.header.stamp=(node.get_clock().now()-Duration(seconds=value)).to_msg()
            else: setattr(message,key,value)
        before=len(statuses)
        publisher.publish(message)
        return before
    try:
        wait(lambda: statuses and publisher.get_subscription_count()>0)
        for changes in ({'valid':False},{'attitude_valid':False},{'mounting_verified':False},
            {'frame':'left_camera_optical_frame'}, {'age':1.}, {'age':-.5},
            {'variance_m2':float('nan')}, {'variance_m2':.5}, {'inlier_fraction':.1},
            {'vertical_distance_m':float('inf')}, {'samples':0}):
            publish()
            wait(lambda: statuses[-1]['ground_observation_valid'])
            before=publish(**changes)
            wait(lambda: len(statuses)>before and not statuses[-1]['ground_observation_valid'])
            assert statuses[-1]['range_m'] is None
        publish()
        wait(lambda: statuses[-1]['ground_observation_valid'])
        wait(lambda: not statuses[-1]['ground_observation_valid'])
        assert not statuses[-1]['ground'] and not statuses[-1]['armed'] and not statuses[-1]['ready']
        os.set_blocking(master,False)
        frames=b''
        try:
            while True: frames += os.read(master,65536)
        except BlockingIOError: pass
        assert b'$M<\x10\xc8' not in frames, 'read-only fixture emitted eight-channel RC command'
    finally:
        process.terminate(); process.wait(timeout=5)
        node.destroy_node(); rclpy.shutdown()
        os.close(master); os.close(slave); log.close()
