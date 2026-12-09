"""Authenticated Mac-to-native-MSP manual flight path against an inert PTY only."""
import json
import multiprocessing
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import threading
import time
import uuid

import pytest
import numpy as np
rclpy = pytest.importorskip('rclpy')
from std_msgs.msg import String
from robotics_tools.control.protocol import encode, decode
from robotics_tools.simulation.cleanflight_mock import MockPlant, simulated_profile


class SharedManualPlant(MockPlant):
    """Keep serial service independent of the ROS client's GIL and callback scheduling."""
    def __init__(self, profile, context):
        self._channels = context.Array('d', 8)
        self._armed = context.Value('b', False)
        super().__init__(profile)

    @property
    def channels(self):
        return np.array(self._channels[:])

    @channels.setter
    def channels(self, values):
        self._channels[:] = values

    @property
    def armed(self):
        return bool(self._armed.value)

    @armed.setter
    def armed(self, value):
        self._armed.value = value


@pytest.mark.parametrize('fault', ['input_loss', 'network_loss', 'serial_loss', 'emergency', 'incomplete_evidence', 'verification', 'drop', 'drop_input_loss', 'drop_network_loss', 'drop_serial_loss', 'unsupported_recovery', 'native_arm_rejection'])
def test_manual_gateway_receiver_without_any_autonomous_nodes(tmp_path, fault):
    profile = simulated_profile()
    modern = fault.startswith('drop') or fault in ('unsupported_recovery', 'native_arm_rejection')
    if modern:
        packets = profile['expected_packets']
        packets.update({'1': '000127', '3': '020401',
            '4': '53524633000000020a5350524143494e4746330a5350524143494e47463300',
            '44': '006c07dc051a0400750343080213280500000000000000',
            '77': packets['77']+'00'*30, '111': packets['111']+'646400',
            '32': '212a2300000000', '131': '2e04d007e803',
            '64': '0001030204050607', '34': '0000203001012030',
            '75': '040ae80300640002' if fault == 'unsupported_recovery' else '040ae80300640001'})
        packets.pop('114')
        profile['control'].update(channel_map=[0, 1, 3, 2, 4, 5, 6, 7],
            arm_on=1900, angle_on=1900, neutral=[1500, 1500, 1500, 1000, 1000, 1900, 1000, 1000])
    minimal = json.loads(json.dumps(profile))
    minimal.pop('imu'); minimal.pop('navigation')
    allowed = ('channel_map', 'neutral', 'arm_aux', 'angle_aux', 'arm_on', 'arm_off',
               'angle_on', 'idle_throttle', 'feedback_max_age', 'command_max_age')
    minimal['control'] = {key: minimal['control'][key] for key in allowed}
    if fault in ('incomplete_evidence', 'verification'):
        minimal['evidence'] = {}
    record = tmp_path/'receiver.json'; record.write_text(json.dumps(minimal))
    context = multiprocessing.get_context('fork')  # Linux PTY fixture; before rclpy.init().
    manager = context.Manager()
    plant = SharedManualPlant(profile, context)
    native_flags = (1 << 11) if fault == 'native_arm_rejection' else 0
    master, slave = pty.openpty(); os.set_blocking(master, False)
    stopped = context.Event(); serial_loss = context.Event()
    received = manager.list()
    maximum_mock_gap = context.Array('d', [0.])
    def controller():
        pending = bytearray()
        previous = time.monotonic()
        while not stopped.wait(.001):
            current = time.monotonic()
            maximum_mock_gap[0] = max(maximum_mock_gap[0], current-previous)
            previous = current
            try: pending.extend(os.read(master, 4096))
            except BlockingIOError: pass
            for _ in range(32):
                if len(pending) < 6: break
                if pending[:3] != b'$M<': del pending[0]; continue
                length, command = pending[3:5]
                if len(pending) < length+6: break
                payload = bytes(pending[5:5+length]); checksum = length ^ command
                for value in payload: checksum ^= value
                valid = pending[length+5] == checksum
                del pending[:length+6]
                if not valid or serial_loss.is_set(): continue
                now = time.monotonic()
                if command == 200:
                    received.append((now, payload))
                    if modern:
                        wire = struct.unpack('<8H', payload)
                        payload = struct.pack('<8H', *(wire[i] for i in profile['control']['channel_map']))
                    reply = b'' if plant.command(payload, now) else None
                    if native_flags:
                        plant.armed = False  # FC refusal, despite transport ACK.
                elif modern and command == 101:
                    flags = int(plant.armed) | (2 if plant.channels[5] == 1900 else 0)
                    reply = struct.pack('<HHHIBHHBBI', 1000, 0, 1, flags, 0, 0, 0, 0, 20, native_flags)
                else: reply = plant.response(command, now)
                if reply is None: continue
                checksum = len(reply) ^ command
                for value in reply: checksum ^= value
                os.write(master, b'$M>'+bytes((len(reply), command))+reply+bytes((checksum,)))
    worker = context.Process(target=controller); worker.start()
    key = b'0123456789abcdef0123456789abcdef'
    key_file = tmp_path/'operator.key'; key_file.write_bytes(key); key_file.chmod(0o600)
    reservation = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); reservation.bind(('127.0.0.1', 0))
    port = reservation.getsockname()[1]; reservation.close()
    namespace = '/manual_'+uuid.uuid4().hex
    base = ['--ros-args', '-r', '__ns:='+namespace, '-p', 'operating_mode:=manual_stabilized']
    logs = [(tmp_path/name).open('w') for name in ('adapter.log', 'gateway.log')]
    adapter = subprocess.Popen([os.environ['NATIVE_CLEANFLIGHT_EXECUTABLE'], *base,
        '-p', 'simulation_mode:=true', '-p', 'hardware_output_enabled:=false',
        '-p', 'serial_device:='+os.ttyname(slave), '-p', 'commissioning_file:='+str(record),
        '-p', 'propeller_free_verification:='+str(fault == 'verification').lower()], stdout=logs[0], stderr=subprocess.STDOUT)
    gateway = subprocess.Popen([os.environ['NATIVE_OPERATOR_EXECUTABLE'], *base,
        '-p', 'key_file:='+str(key_file), '-p', 'bind_address:=127.0.0.1', '-p', 'port:='+str(port)], stdout=logs[1], stderr=subprocess.STDOUT)
    rclpy.init(); node = rclpy.create_node('manual_observer', namespace=namespace)
    reports = []
    node.create_subscription(String, 'flight/status', lambda m: reports.append(json.loads(m.data)), 10)
    # A competing autonomy publisher must have no subscription in manual mode.
    from flight_interfaces.msg import ControlCommand
    acceleration = node.create_publisher(ControlCommand, 'control/acceleration', 1)
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); client.settimeout(.01)
    session = None; sequence = 0
    transmit_lock = threading.Lock()
    pilot_stream = None
    pilot_stopped = threading.Event()
    def transmit(command, **extra):
        nonlocal sequence
        with transmit_lock:
            sequence += 1
            sent_sequence = sequence
            client.sendto(encode(key, dict(command=command, time=time.time(), seq=sent_sequence,
                session=session, mode='manual_stabilized', **extra)), ('127.0.0.1', port))
            return sent_sequence
    def stream_pilot():
        # Match the Mac network worker: pilot freshness must not depend on round-trip ACK waits.
        while not pilot_stopped.wait(.04):
            sample = pilot_stream
            if sample is not None:
                transmit('PILOT', pilot=sample)
    pilot_worker = threading.Thread(target=stream_pilot)
    pilot_worker.start()
    def spin(duration=.03):
        end = time.monotonic()+duration
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.005)
    def send(command, **extra):
        nonlocal session
        sent_sequence = transmit(command, **extra)
        end = time.monotonic()+.4
        while time.monotonic() < end:
            spin(.01)
            # Drain reply bursts without sleeping per stale/unrelated ACK, as the Mac worker does.
            while time.monotonic() < end:
                try: raw = client.recv(8192)
                except socket.timeout: break
                try: reply = decode(key, raw)
                except ValueError: continue
                if command == 'HELLO' or reply.get('request_seq') == sent_sequence:
                    session = reply['session']; return reply
        raise AssertionError('No gateway reply: '+command)
    def wait(predicate, maintain=None, timeout=7):
        nonlocal pilot_stream
        if maintain is not None:
            pilot_stream = list(maintain)
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            assert adapter.poll() is None, (tmp_path/'adapter.log').read_text()
            assert gateway.poll() is None, (tmp_path/'gateway.log').read_text()
            spin(.02)
            if predicate(): return
        raise AssertionError((reports[-1] if reports else 'No native status',
                              {'maximum_mock_service_gap_s': maximum_mock_gap[0]}))
    try:
        wait(lambda: reports and reports[-1]['identity_verified'] and reports[-1]['connected'])
        assert not received, 'startup must not create receiver authority'
        assert acceleration.get_subscription_count() == 0
        # The adapter can become ready before the separately started UDP gateway binds.
        wait(lambda: node.count_subscribers('flight/status') >= 2)
        send('HELLO')
        wait(lambda: send('HEARTBEAT')['status'].get('identity_verified') is True)
        assert 'REJECTED' in send('PILOT', pilot=[0, 0, 0, 0])['result']
        assert not received
        assert send('ENABLE')['enabled'] is True
        if fault == 'unsupported_recovery':
            pilot_stream = [0, 0, 0, 0]
            wait(lambda: reports[-1].get('recovery_policy') == 'unsupported')
            assert not reports[-1]['ready'] and not reports[-1]['recovery_policy_accepted']
            assert reports[-1]['firmware'] == [2, 4, 1]
            assert 'manual output requires' in send('ARM')['result']
            assert not received and not plant.armed
            return
        if fault == 'incomplete_evidence':
            pilot_stream = [0, 0, 0, 0]
            wait(lambda: reports[-1].get('missing_commissioning_evidence'))
            assert not reports[-1]['ready'] and not reports[-1]['commissioning_complete']
            assert 'technician' in reports[-1]['blocked_reasons']
            assert reports[-1]['firmware'] is not None, 'read-only firmware telemetry must remain live'
            assert 'REJECTED' in send('ARM')['result']
            operation = node.create_publisher(String, 'flight/operator_request', 1)
            wait(lambda: operation.get_subscription_count() > 0)
            operation.publish(String(data='ARM'))
            wait(lambda: reports[-1]['last_operation'] == 'ARM')
            assert not reports[-1]['operation_accepted'] and not reports[-1]['flight_authorized']
            assert not received and not plant.armed
            return
        wait(lambda: send('HEARTBEAT')['status'].get('ready') is True, [0, 0, 0, 0])
        if modern:
            assert reports[-1]['recovery_policy'] == 'native_drop'
            assert list(struct.unpack('<8H', received[0][1])) == [1500, 1500, 1000, 1500, 1000, 1900, 1000, 1000]
            assert not plant.armed
            assert send('ARM')['result'].startswith('arm requested')
            if fault == 'native_arm_rejection':
                # Drain pilot ACKs while waiting for the ARM timeout, as the Mac worker does.
                wait(lambda: send('HEARTBEAT')['status'].get('emergency') is True, [0, 0, 0, 0])
                assert not reports[-1]['armed'] and not reports[-1]['receiver_transmitting']
                assert reports[-1]['controller_arming_disable_reasons'] == ['CALIBRATING']
                assert 'CALIBRATING' in reports[-1]['operation_guidance']
                assert 'CALIBRATING' in send('ARM')['result']
                return
            wait(lambda: reports[-1]['armed'], [0, 0, 0, 0])
            wait(lambda: plant.channels[3] == 1300, [.3, -.2, .1, .3])
            assert list(plant.channels[:3]) == [1650, 1400, 1550]
            assert plant.channels[4] == plant.channels[5] == 1900
            assert list(struct.unpack('<8H', received[-1][1])) == [1650, 1400, 1300, 1550, 1900, 1900, 1000, 1000]
            assert not reports[-1]['propeller_free_verification']
            assert reports[-1]['commissioning_complete']
            assert 'REJECTED' in send('DISARM')['result']
            wait(lambda: plant.channels[3] == 1000, [0, 0, 0, 0])
            send('DISARM', ground_confirmed=True)
            wait(lambda: not reports[-1]['armed'], [0, 0, 0, 0])
            assert send('ARM')['result'].startswith('arm requested')
            wait(lambda: reports[-1]['armed'], [0, 0, 0, 0])
            wait(lambda: plant.channels[3] == 1300, [0, 0, 0, .3])
            if fault in ('drop_input_loss', 'drop_network_loss'):
                pilot_stream = None
            elif fault == 'drop_serial_loss':
                serial_loss.set()
            else:
                send('EMERGENCY')
            if fault == 'drop_input_loss':
                start = time.monotonic()
                while time.monotonic()-start < .9:
                    send('HEARTBEAT'); spin(.02)
            wait(lambda: reports[-1]['emergency'] and not reports[-1]['receiver_transmitting'])
            count = len(received)
            pilot_stream = None
            serial_loss.clear()
            plant.armed = False
            wait(lambda: reports[-1]['connected'] and not reports[-1]['armed'])
            send('HELLO'); send('ENABLE'); send('PILOT', pilot=[0, 0, 0, 0]); send('ARM')
            spin(.2)
            assert len(received) == count and not plant.armed
            return
        assert reports[-1]['ground'] is None and reports[-1]['localization_valid'] is None
        assert reports[-1]['autonomous_requirements'] == 'not applicable'
        assert send('ARM')['result'].startswith('arm requested')
        wait(lambda: reports[-1]['armed'], [0, 0, 0, 0])
        if fault == 'verification':
            # Receiver writes can precede telemetry. Observe the adapter consuming the
            # nonzero sample so the later zero check cannot match cached startup telemetry.
            wait(lambda: plant.channels[0] == 1650 and
                 reports[-1]['commanded_pilot'] == [.3, -.2, .1, .8], [.3, -.2, .1, .8])
            assert plant.channels[3] == profile['control']['idle_throttle']
            assert reports[-1]['propeller_free_verification']
            assert not reports[-1]['flight_authorized'] and not reports[-1]['commissioning_complete']
            wait(lambda: reports[-1]['commanded_pilot'][3] == 0, [0, 0, 0, 0])
            send('DISARM', ground_confirmed=True)
            wait(lambda: reports[-1]['last_operation'] == 'DISARM_GROUNDED' and
                 reports[-1]['operation_accepted'], [0, 0, 0, 0])
            wait(lambda: not reports[-1]['armed'], [0, 0, 0, 0])
            return
        wait(lambda: plant.channels[0] == 1650 and plant.channels[3] == 1300, [.3, -.2, .1, .3])
        assert plant.channels[1] == 1400 and plant.channels[2] == 1550
        assert plant.channels[4] == 2000 and plant.channels[5] == 2000
        assert 'REJECTED' in send('DISARM')['result']
        assert plant.armed
        wait(lambda: plant.channels[3] == 1000, [0, 0, 0, 0])
        send('DISARM', ground_confirmed=True)
        wait(lambda: send('HEARTBEAT')['status'].get('armed') is False, [0, 0, 0, 0])
        assert plant.channels[4] == 1000
        assert send('ARM')['result'].startswith('arm requested')
        wait(lambda: reports[-1]['armed'], [0, 0, 0, 0])
        wait(lambda: plant.channels[3] == 1300, [.3, -.2, .1, .3])
        if fault in ('input_loss', 'network_loss'):
            pilot_stream = None
        if fault == 'emergency':
            # Same receive batch: emergency must supersede later pilot/arm messages.
            for command in ('PILOT', 'EMERGENCY', 'ARM'):
                transmit(command, pilot=[0, 0, 0, 1])
        elif fault == 'serial_loss': serial_loss.set()
        start = time.monotonic()
        while time.monotonic()-start < .9:
            if fault == 'input_loss': send('HEARTBEAT')
            spin(.02)
        assert reports[-1]['emergency']
        assert not reports[-1]['receiver_transmitting']
        if fault == 'serial_loss':
            assert reports[-1]['firmware'] is None and reports[-1]['api'] is None
        count = len(received); spin(.25)
        assert len(received) == count, 'stale throttle must not mask native receiver-loss failsafe'
        assert plant.armed, 'software loss must not issue arbitrary airborne disarm'
        pilot_stream = None
        serial_loss.clear(); plant.armed = False
        wait(lambda: reports[-1]['connected'] and not reports[-1]['armed'])
        send('HELLO'); send('ENABLE'); send('PILOT', pilot=[0, 0, 0, 0]); send('ARM')
        spin(.2)
        assert len(received) == count and not reports[-1]['armed']
    finally:
        pilot_stopped.set(); pilot_worker.join(timeout=2)
        stopped.set(); worker.join(timeout=2)
        for process in (gateway, adapter):
            process.terminate(); process.wait(timeout=5)
        node.destroy_node(); rclpy.shutdown(); client.close()
        os.close(master); os.close(slave)
        for log in logs: log.close()
        manager.shutdown()


def test_adapter_initialization_failure_is_distinct_and_emits_no_receiver_commands(tmp_path):
    master, slave = pty.openpty()
    os.set_blocking(master, False)
    record = tmp_path/'invalid.json'; record.write_text('{}')
    try:
        result = subprocess.run([os.environ['NATIVE_CLEANFLIGHT_EXECUTABLE'], '--ros-args',
            '-p', 'operating_mode:=manual_stabilized', '-p', 'simulation_mode:=true',
            '-p', 'hardware_output_enabled:=false', '-p', 'commissioning_file:='+str(record),
            '-p', 'serial_device:='+os.ttyname(slave)], capture_output=True, text=True, timeout=10)
        assert result.returncode == 2
        assert 'Initialization failed before actuator output' in result.stdout+result.stderr
        try: data = os.read(master, 8192)
        except BlockingIOError: data = b''
        assert not data
    finally:
        os.close(master); os.close(slave)
