"""Lifecycle proof and recovery tests; child is a fake launch, never a hardware process."""
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import pytest
pytest.importorskip('rclpy')


@pytest.mark.parametrize('scenario', ['read_only', 'initialization', 'authority', 'unknown', 'silent'])
def test_manual_supervisor_shutdown_proofs_and_sticky_authority(tmp_path, scenario):
    executable = os.environ['NATIVE_SUPERVISOR_EXECUTABLE']
    namespace = '/supervisor_'+uuid.uuid4().hex
    child_script = tmp_path/'ros2'
    child_script.write_text('''#!/usr/bin/python3
import json, os, signal, time
from pathlib import Path
import rclpy
from std_msgs.msg import String
root = Path(os.environ['SUPERVISOR_FIXTURE'])
scenario = os.environ['SUPERVISOR_SCENARIO']
(root/'child.pid').write_text(str(os.getpid()))
fd = int(os.environ['ROBOTICS_LIFECYCLE_FD'])
if scenario == 'initialization':
    os.write(fd, b'I')
    raise SystemExit(2)
if scenario in ('read_only', 'authority'):
    os.write(fd, b'R')
if scenario in ('read_only', 'silent'):
    signal.signal(signal.SIGINT, lambda *_: exit(0))
    while True: time.sleep(.01)
rclpy.init()
node = rclpy.create_node('fake_launch_feedback', namespace=os.environ['SUPERVISOR_NAMESPACE'])
publisher = node.create_publisher(String, 'flight/status', 10)
stopped = False
def stop(*_):
    global stopped
    stopped = True
signal.signal(signal.SIGINT, stop)
while rclpy.ok() and not stopped:
    release = (root/'release').exists()
    publisher.publish(String(data=json.dumps(dict(connected=True, identity_verified=True,
        hardware_output_enabled=scenario == 'authority', actuator_authority_acquired=scenario == 'authority',
        armed=not release, ground=None))))
    rclpy.spin_once(node, timeout_sec=.02)
node.destroy_node()
rclpy.shutdown()
''')
    child_script.chmod(0o755)
    log_path = tmp_path/'supervisor.log'
    log = log_path.open('w')
    env = dict(os.environ, PATH=str(tmp_path)+os.pathsep+os.environ['PATH'],
               SUPERVISOR_FIXTURE=str(tmp_path), SUPERVISOR_SCENARIO=scenario,
               SUPERVISOR_NAMESPACE=namespace)
    process = subprocess.Popen([executable, '--ros-args', '-r', '__ns:='+namespace,
        '-p', 'operating_mode:=manual_stabilized', '-p', 'config_file:=unused_fixture.yaml'],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    def wait(predicate, timeout=6):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            if predicate(): return
            time.sleep(.02)
        raise AssertionError(log_path.read_text())
    try:
        wait(lambda: (tmp_path/'child.pid').exists())
        if scenario == 'initialization':
            wait(lambda: process.poll() is not None)
            assert process.returncode != 0 and 'component failed' in log_path.read_text()
            return
        if scenario == 'silent':
            process.send_signal(signal.SIGINT)
            wait(lambda: 'Shutdown pending' in log_path.read_text())
            assert process.poll() is None, 'missing feedback must never establish safety'
            return
        if scenario == 'read_only':
            time.sleep(.1)  # let the nonblocking lifecycle pipe callback consume the proof
            process.send_signal(signal.SIGINT)
            wait(lambda: process.poll() is not None)
            assert process.returncode == 0
            assert 'Shutdown pending' not in log_path.read_text()
            return
        wait(lambda: '"armed":true' in log_path.read_text())
        process.send_signal(signal.SIGINT)
        wait(lambda: 'Shutdown pending' in log_path.read_text())
        assert process.poll() is None, 'missing proof or observed authority must retain recovery'
        # Fresh authoritative disarming feedback still releases the existing manual interlock.
        (tmp_path/'release').touch()
        wait(lambda: process.poll() is not None)
        assert process.returncode == 0
    finally:
        if process.poll() is None:
            process.kill(); process.wait(timeout=3)
        pid_file = tmp_path/'child.pid'
        if pid_file.exists():
            try: os.killpg(int(pid_file.read_text()), signal.SIGKILL)
            except ProcessLookupError: pass
        log.close()


@pytest.mark.skipif(os.geteuid() != 0, reason='isolated root Linux PTY fixture required')
def test_real_manual_launch_initialization_failure_exits_supervisor(tmp_path):
    import pty
    import yaml
    master, slave = pty.openpty()
    device = Path('/dev/serial/by-path')/('supervisor-initialization-'+uuid.uuid4().hex)
    device.parent.mkdir(parents=True, exist_ok=True)
    device.symlink_to(os.ttyname(slave))
    key = tmp_path/'operator.key'; key.write_bytes(b'x'*32); key.chmod(0o600)
    record = tmp_path/'invalid.json'; record.write_text('{}')
    config = tmp_path/'manual.yaml'
    # This path cannot emit an actuator command: output is explicitly disabled and profile invalid.
    config.write_text(yaml.safe_dump(dict(
        cleanflight_adapter=dict(ros__parameters=dict(serial_device=str(device), baud_rate=115200,
            hardware_output_enabled=False, simulation_mode=False, commissioning_file=str(record))),
        operator_receiver=dict(ros__parameters=dict(key_file=str(key), port=17447, reference_frame_id='body')))))
    try:
        result = subprocess.run([os.environ['NATIVE_SUPERVISOR_EXECUTABLE'], '--ros-args',
            '-p', 'operating_mode:=manual_stabilized', '-p', 'config_file:='+str(config)],
            capture_output=True, text=True, timeout=15)
        assert result.returncode != 0
        assert 'Initialization failed before actuator output' in result.stdout+result.stderr
        assert 'Shutdown pending' not in result.stdout+result.stderr
    finally:
        device.unlink(); os.close(master); os.close(slave)
