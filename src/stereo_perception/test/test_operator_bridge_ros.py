"""Native synthetic perception -> actual ROS -> operator JSON stream workflows."""
import base64
import fcntl
import json
import os
import queue
import subprocess
import sys
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')


def test_actual_ros_bridge_selective_depth_failure_reconnect_and_export(tmp_path):
    executable = os.environ.get('PERCEPTION_EXECUTABLE')
    if not executable:
        pytest.skip('Built native perception executable required')
    environment = dict(os.environ, ROS_DOMAIN_ID=str(80+os.getpid()%100), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    native_log = (tmp_path/'native.log').open('w')
    bridge_log = (tmp_path/'bridge.log').open('w')
    native = subprocess.Popen([executable, '--ros-args', '-p', 'mode:=synthetic', '-p', 'frame_rate:=10.0',
        '-p', 'diagnostic_frame_rate:=5.0'], env=environment, stdout=native_log, stderr=subprocess.STDOUT)
    service = None
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=int(environment['ROS_DOMAIN_ID']))
    graph = rclpy.create_node('dashboard_subscription_observer', context=context)
    from rclpy.executors import SingleThreadedExecutor
    graph_executor = SingleThreadedExecutor(context=context)
    graph_executor.add_node(graph)
    received = queue.Queue(64)
    pause_reader = threading.Event()

    def start_bridge():
        process = subprocess.Popen([sys.executable, '-u', '-m', 'robotics_tools.operator_service',
            '--data', str(tmp_path/'persistent'), '--config', str(tmp_path/'hardware.yaml')],
            env=environment, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=bridge_log, text=True, bufsize=1)
        # A small real pipe makes slow-consumer backpressure deterministic.
        fcntl.fcntl(process.stdout.fileno(), fcntl.F_SETPIPE_SZ, 4096)
        def reader():
            for line in process.stdout:
                while pause_reader.is_set():
                    time.sleep(.02)
                try:
                    received.put(json.loads(line), timeout=.5)
                except (ValueError, queue.Full):
                    continue
        threading.Thread(target=reader, daemon=True).start()
        return process

    sequence = 0
    def request(command, **values):
        nonlocal sequence
        sequence += 1
        service.stdin.write(json.dumps(dict(id=sequence, command=command, **values))+'\n')
        service.stdin.flush()
        return sequence

    def wait_for(condition, seconds=15):
        deadline = time.monotonic()+seconds
        while time.monotonic()<deadline:
            assert service.poll() is None, (tmp_path/'bridge.log').read_text()
            graph_executor.spin_once(timeout_sec=0)
            try:
                packet = received.get(timeout=.2)
            except queue.Empty:
                continue
            if condition(packet):
                return packet
        raise AssertionError('Operator bridge timed out: '+(tmp_path/'bridge.log').read_text()[-3000:])

    try:
        service = start_bridge()
        hello = request('hello')
        packet = wait_for(lambda p: any(r.get('id')==hello for r in p.get('replies', [])))
        assert packet['replies'][0]['result']['service'] == 'non-actuating operator maintenance'
        assert packet['snapshot']['images'] == []
        request('view', view='depth', spatial=True, assess_board=False)
        def simultaneous(packet):
            snapshot = packet.get('snapshot', {})
            cloud = snapshot.get('observations', {}).get('perception/occupied_points', {})
            return bool(snapshot.get('images') and cloud.get('valid') and cloud.get('value', {}).get('points'))
        packet = wait_for(simultaneous)
        assert base64.b64decode(packet['snapshot']['images'][0]).startswith(b'\xff\xd8')
        wait_for(lambda _: graph.count_subscribers('stereo/depth') == 1
                 and graph.count_subscribers('perception/occupied_points') == 1)
        assert graph.count_subscribers('stereo/depth') == 1
        assert graph.count_subscribers('perception/occupied_points') == 1
        for _ in range(3):
            repeated = request('view', view='depth', spatial=True, assess_board=False)
            wait_for(lambda p: any(r.get('id')==repeated for r in p.get('replies', [])))
        assert graph.count_subscribers('stereo/depth') == 1
        assert graph.count_subscribers('perception/occupied_points') == 1
        measured = request('depth_sample', x=160, y=120, expected_m=2.)
        packet = wait_for(lambda p: any(r.get('id')==measured for r in p.get('replies', [])))
        reply = next(r for r in packet['replies'] if r['id']==measured)
        assert 'result' in reply, reply
        assert reply['result']['measured_m'] > 0
        assert reply['result']['frame'] == 'left_camera_rectified_frame'
        assert (tmp_path/'persistent/operations/depth_validation.json').is_file()
        def processed_frames(packet):
            observation = packet.get('snapshot', {}).get('observations', {}).get('perception/diagnostics', {}).get('value') or {}
            return max([int(dict((v['key'], v['value']) for v in status.get('values', [])).get('processed_frames', 0))
                        for status in observation.get('status', [])] or [0])
        before = processed_frames(packet)
        # Pause actual stdout consumption until the pipe/backpressure queue fills.
        # Native perception must remain independent of that diagnostic client.
        pause_reader.set()
        time.sleep(2)
        assert native.poll() is None
        assert service.poll() is None
        delayed = request('hello')
        time.sleep(.3)
        pause_reader.clear()
        wait_for(lambda p: any(r.get('id')==delayed for r in p.get('replies', [])))
        wait_for(lambda p: bool(p.get('snapshot', {}).get('images')) and processed_frames(p)>before+3)
        # Invalid commands cannot become an alternative controller path.
        rejected = request('ARM')
        packet = wait_for(lambda p: any(r.get('id')==rejected for r in p.get('replies', [])))
        assert 'Unsupported' in next(r for r in packet['replies'] if r['id']==rejected)['error']
        request('view', view='none')
        wait_for(lambda p: p.get('snapshot', {}).get('view')=='none' and not p['snapshot']['images'])
        wait_for(lambda p: graph.count_subscribers('stereo/depth') == 0 and graph.count_subscribers('perception/occupied_points') == 0)
        request('view', view='depth')
        wait_for(lambda p: bool(p.get('snapshot', {}).get('images')))
        native.terminate()
        native.wait(timeout=5)
        wait_for(lambda p: p.get('snapshot', {}).get('view')=='depth' and not p['snapshot']['images'])
        for _ in range(2):
            exported = request('export')
            packet = wait_for(lambda p: any(r.get('id')==exported for r in p.get('replies', [])))
            result = next(r for r in packet['replies'] if r['id']==exported)['result']
            assert base64.b64decode(result['zip']).startswith(b'PK')
        service.stdin.close()
        service.wait(timeout=5)
        while not received.empty():
            received.get_nowait()
        service = start_bridge()
        history = request('history')
        packet = wait_for(lambda p: any(r.get('id')==history for r in p.get('replies', [])))
        assert len(next(r for r in packet['replies'] if r['id']==history)['result'])==2
    finally:
        pause_reader.clear()
        for process in (service, native):
            if process and process.poll() is None:
                process.terminate()
                process.wait(timeout=5)
        native_log.close()
        bridge_log.close()
        graph_executor.shutdown()
        graph.destroy_node()
        rclpy.shutdown(context=context)
