import importlib.util
from pathlib import Path
from types import SimpleNamespace
import pytest
from robotics_tools.control.manual import ManualPilotInput


def test_keyboard_release_bounds_throttle_and_neutral():
    pilot = ManualPilotInput(.3, .5)
    pilot.press('up'); pilot.press('right'); pilot.press('x'); pilot.press('r')
    pilot.update(1)
    assert pilot.update(1.1) == pytest.approx([.3, .3, .3, .05])
    pilot.release('right')
    assert pilot.update(1.2)[0] == 0
    pilot.neutral()
    assert pilot.update(1.3) == pytest.approx([0, 0, 0, .1])
    pilot.press('f')
    for i in range(50): pilot.update(1.4+i*.1)
    assert pilot.throttle == 0
    pilot.press('r'); pilot.release('f')
    for i in range(50): pilot.update(7+i*.1)
    assert pilot.throttle == 1


def test_hand_is_explicit_keyboard_overrides_and_loss_disables_without_throttle_change():
    pilot = ManualPilotInput()
    pilot.throttle = .4
    pilot.hand_sample((1, [1, -1, 0]), 1)
    assert pilot.update(1) == [0, 0, 0, .4]
    pilot.hand_enabled = True
    assert pilot.update(1.1) == [.25, .25, 0, .4]
    pilot.press('left')
    assert pilot.update(1.11) == [-.25, 0, 0, .4]
    assert not pilot.hand_enabled
    pilot.neutral(); pilot.hand_enabled = True
    pilot.hand_sample(None, 1.12)
    assert pilot.update(1.12) == [0, 0, 0, .4]
    assert not pilot.hand_enabled
    pilot.hand_enabled = True
    pilot.hand_sample((1.13, [.1, -.1, 0]), 1.13)
    assert pilot.update(1.14) == [0, 0, 0, .4]
    pilot.update(1.4)
    assert not pilot.hand_enabled


def test_bad_sensitivity_rejected():
    for value in (0, 1.1, float('nan')):
        with pytest.raises(ValueError): ManualPilotInput(value)


def test_pi_manual_entry_argument_handling(monkeypatch, tmp_path):
    path = Path(__file__).parents[2]/'scripts/run_drone.py'
    spec = importlib.util.spec_from_file_location('manual_drone', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    config = tmp_path/'manual.yaml'; config.write_text('')
    monkeypatch.setattr(module.platform, 'system', lambda: 'Linux')
    monkeypatch.setattr(module.shutil, 'which', lambda _: '/usr/bin/ros2')
    monkeypatch.setattr('sys.argv', ['run_drone.py', '--mode', 'manual_stabilized', '--config', str(config)])
    executed = []
    monkeypatch.setattr(module.os, 'execvp', lambda *args: executed.append(args))
    module.main()
    assert 'operating_mode:=manual_stabilized' in executed[0][1]
    assert 'simulation_mode:=false' in executed[0][1]


def test_integrated_manual_window_keyboard_focus_camera_failure_and_persistence(tmp_path, monkeypatch):
    import queue
    import tkinter as tk
    import time
    try:
        probe = tk.Tk(); probe.destroy()
    except tk.TclError:
        pytest.skip('Linux/Xvfb or native display required')
    from robotics_tools.operator_app import OperatorApplication
    class Connection:
        mode = 'manual_stabilized'
        started = enabled = quitting = recovery_latched = False
        last_reply = 0
        status = {}
        last_ack = ''
        key = b'x'*32
        calls = []
        def request(self, command): self.calls.append(command)
        def close(self): pass
    args = SimpleNamespace(host='127.0.0.1', port=7447, ssh_host='', key_file='missing',
        calibration='missing', camera=0, mode='manual_stabilized', sensitivity=.25,
        throttle_rate=.15, manual_preferences=tmp_path/'preferences.json')
    connection = Connection()
    app = OperatorApplication(args, connection, SimpleNamespace(Queue=lambda n: queue.Queue(n)), lambda: None)
    try:
        app.sensitivity.set('.35'); app.throttle_rate.set('.2'); app.save_manual_preferences()
        import json
        assert json.loads(args.manual_preferences.read_text()) == dict(sensitivity=.35, throttle_rate=.2)
        assert app.manual_input.throttle == 0
        assert app.control_buttons['TAKEOFF'].instate(['disabled'])
        connection.enabled = connection.started = True
        app.keyboard(SimpleNamespace(keysym='Up', widget=app.root))
        app._tick()
        assert connection.manual_sample[1][:3] == [0, .35, 0]
        app.finish_release('up'); app._tick()
        assert connection.manual_sample[1][:3] == [0, 0, 0]
        app.keyboard(SimpleNamespace(keysym='Right', widget=app.root))
        monkeypatch.setattr(app.root, 'focus_get', lambda: None)
        app.check_focus(); app._tick()
        assert connection.manual_sample[1][:3] == [0, 0, 0]
        app.output.put((time.monotonic(), None, '', None, 0, {'worker_error': 'webcam absent', 'guidance': 'keyboard available'}))
        app._tick()
        assert not connection.calls and not app.manual_input.hand_enabled
        app.keyboard(SimpleNamespace(keysym='t', widget=app.root))
        assert not connection.calls
    finally:
        app.close()


def test_actual_mac_connection_manual_packets_freshness_and_emergency_priority():
    import socket
    import threading
    import time
    from robotics_tools.control.protocol import encode, decode
    path = Path(__file__).parents[2]/'scripts/run_hand_control.py'
    spec = importlib.util.spec_from_file_location('manual_connection', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    key = b'0123456789abcdef0123456789abcdef'
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(('127.0.0.1', 0)); server.settimeout(.02)
    stopped = threading.Event(); packets = []
    def gateway():
        enabled = False; sequence = 0; latched = False
        while not stopped.is_set():
            try: raw, peer = server.recvfrom(8192)
            except socket.timeout: continue
            message = decode(key, raw); packets.append((time.monotonic(), message))
            if message['command'] == 'ENABLE': enabled = True
            if message['command'] == 'EMERGENCY': enabled = False; latched = True
            sequence += 1
            server.sendto(encode(key, dict(time=time.time(), seq=sequence, session='test-session',
                request_seq=message['seq'], enabled=enabled, latched=latched,
                status=dict(armed=False), result='heartbeat')), peer)
    worker = threading.Thread(target=gateway); worker.start()
    connection = module.Connection('127.0.0.1', server.getsockname()[1], key, 'manual_stabilized')
    def wait(predicate):
        end = time.monotonic()+2
        while time.monotonic() < end:
            if predicate(): return
            time.sleep(.005)
        raise AssertionError([m['command'] for _, m in packets])
    try:
        wait(lambda: connection.session is not None)
        assert not connection.enabled and not any(m['command'] in ('ARM', 'PILOT') for _, m in packets)
        connection.request('ENABLE')
        wait(lambda: connection.enabled)
        connection.manual_sample = (time.monotonic(), [.1, -.2, .3, .4])
        wait(lambda: any(m['command'] == 'PILOT' for _, m in packets))
        pilot = next(m for _, m in packets if m['command'] == 'PILOT')
        assert pilot['mode'] == 'manual_stabilized' and pilot['pilot'] == [.1, -.2, .3, .4]
        frozen = connection.manual_sample[0]
        wait(lambda: any(t > frozen+.25 and m['command'] == 'HEARTBEAT' for t, m in packets))
        assert not any(t > frozen+.25 and m['command'] == 'PILOT' for t, m in packets)
        connection.request('ARM'); connection.request('EMERGENCY')
        wait(lambda: any(m['command'] == 'EMERGENCY' for _, m in packets))
        emergency = next(i for i, (_, m) in enumerate(packets) if m['command'] == 'EMERGENCY')
        time.sleep(.1)
        assert not any(m['command'] == 'ARM' for _, m in packets[emergency+1:])
        assert connection.recovery_latched and not connection.enabled
    finally:
        connection.close(); stopped.set(); worker.join(timeout=1); server.close()
