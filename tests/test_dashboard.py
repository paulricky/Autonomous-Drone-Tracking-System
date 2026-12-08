"""Functional Tk monitoring tests using the actual maintenance service and renderer."""
from dataclasses import asdict
import importlib.util
from pathlib import Path
import queue
import socket
import threading
from types import SimpleNamespace
import time

import numpy as np
import pytest

from robotics_tools.operator_app import OperatorApplication, RemoteMaintenance
from test_operator_workflows import service, acquisition, checkerboard, load_pair


@pytest.fixture
def dashboard(service):
    import tkinter as tk
    try:
        probe = tk.Tk()
        probe.destroy()
    except tk.TclError:
        pytest.skip('Native display or Xvfb required for functional GUI workflows')
    backend, settings = service
    requests, flight_requests, processes = [], [], []
    class Maintenance(RemoteMaintenance):
        def request(self, command, **values):
            self.sequence += 1
            requests.append(dict(command=command, **values))
            try:
                result = backend.command(dict(command=command, **values))
                self.events.put_nowait(dict(id=self.sequence, result=result))
            except Exception as error:
                self.events.put_nowait(dict(id=self.sequence, error=str(error)))
            return self.sequence
    class Worker:
        def __init__(self, **kwargs):
            processes.append(self)
            self.live = False
        def start(self): self.live = True
        def is_alive(self): return self.live
        def terminate(self): self.live = False
        def join(self, timeout): pass
    connection = SimpleNamespace(started=False, enabled=False, quitting=False, recovery_latched=False,
        last_reply=0, status={}, last_ack='No acknowledgement', round_trip_ms=None,
        request=flight_requests.append)
    args = SimpleNamespace(host='127.0.0.1', port=7447, ssh_host='', key_file='fixture.key', calibration='fixture.json', camera=0)
    context = SimpleNamespace(Queue=lambda size: queue.Queue(size), Process=Worker)
    app = OperatorApplication(args, connection, context, lambda: None)
    app.maintenance = Maintenance()
    app.maintenance.snapshot = backend.snapshot()
    app.maintenance.received = time.monotonic()
    # Single-step the real poller below. There is no live producer between steps,
    # so background ticks would correctly age out our one-shot hand fixture.
    app.root.after_cancel(app.tick_id)
    app.root.geometry('1100x740')
    app.root.update()
    def select(index):
        app.tabs.select(index)
        app.root.update()
    def render(before_tick=None):
        app.maintenance.snapshot = backend.snapshot()
        app.maintenance.received = time.monotonic()
        if before_tick:
            before_tick()
        app.last_dashboard_update = 0
        app._tick()
        app.root.update_idletasks()
    app.fixture = SimpleNamespace(backend=backend, settings=settings, requests=requests,
        flight_requests=flight_requests, processes=processes, select=select, render=render)
    try:
        yield app
    finally:
        app.close()


def observed(value):
    return dict(value=value, valid=True, age_s=0)


def current_flight(app, **changes):
    state = dict(connected=True, ready=True, armed=False, hardware_output_enabled=False,
                 localization_valid=True, sensors_available=True, mode='ANGLE', simulated=True,
                 position=[1., 2., 3.], velocity=[3., 4., 0.], rpy=[0., 0., np.pi/2],
                 battery_voltage_v=12.1, battery_voltage_valid=True, blocked_reasons='')
    state.update(changes)
    app.connection.last_reply = time.monotonic()
    app.connection.enabled = True
    app.connection.started = True
    app.connection.round_trip_ms = 8.25
    app.connection.status = dict(status=state, navigation='tracking', landing_state='idle')


def spatial_observations(backend, frame='map'):
    header = {'frame_id': frame, 'stamp': {'sec': int(time.time()), 'nanosec': 0}}
    backend.observation('perception/state_estimate', dict(header=header, valid=True,
        position=dict(x=1., y=2., z=3.), velocity=dict(x=0., y=0., z=0.)))
    backend.observation('perception/occupied_points', dict(frame=frame, points=[[2., 3., 1.]], source_count=1))
    backend.observation('mapping/occupied_voxels', dict(frame=frame, points=[[3., 4., 1.]], source_count=1))
    backend.observation('planning/trajectory', dict(header=header, duration=30,
        points=[dict(position=dict(x=1., y=2., z=3.)), dict(position=dict(x=2., y=3., z=3.))]))


def test_dashboard_simultaneously_renders_backend_data_and_valid_telemetry(dashboard):
    app, backend = dashboard, dashboard.fixture.backend
    app.fixture.select(1)
    load_pair(backend, checkerboard())
    spatial_observations(backend)
    def live_operator_input():
        current_flight(app)
        app.frames.put_nowait(np.full((240, 320, 3), 120, np.uint8))
        app.output.put_nowait((time.monotonic(), [1., 0., 0.], 'measured', .02, time.time()+60,
                              dict(tracking_detected=True, reference_error='', reference={})))
    app.fixture.render(live_operator_input)
    assert app.webcam.cget('image')
    assert all(widget.cget('image') for widget in app.forward_images)
    for tag in ('pose', 'observed', 'occupied', 'trajectory'):
        assert app.dashboard_spatial.find_withtag(tag), tag
    assert app.telemetry['Altitude (map Z)'].get() == '+3.00 m'
    assert app.telemetry['Speed'].get() == '5.00 m/s'
    assert app.telemetry['Heading (map yaw)'].get() == '+90.0°'
    assert app.telemetry['Battery / UPS'].get() == '12.10 V'
    assert app.telemetry['UDP round trip'].get() == '8.2 ms'
    assert app.telemetry['Actuator output'].get() == 'INHIBITED'
    assert 'TRACKING' in app.tracking_status.get() and 'angular σ' in app.tracking_status.get(), (
        app.latest_sample, app.worker_status, time.monotonic()-app.latest_sample[0], app.tracking_status.get())
    assert 'SIMULATED' in app.evidence_status.get()
    assert 'tracking' in app.navigation_status.get()
    assert app.events.size() > 0
    assert backend.spatial_enabled and not backend.assess_board
    assert not app.fixture.flight_requests
    # Essential panels share a single visible viewport on the target-size display.
    for widget in (app.webcam, app.forward_images[0], app.dashboard_spatial, app.events):
        assert widget.winfo_viewable()
        assert widget.winfo_rooty()+widget.winfo_height() <= app.root.winfo_rooty()+app.root.winfo_height()
        assert widget.winfo_rootx()+widget.winfo_width() <= app.root.winfo_rootx()+app.root.winfo_width()


def test_stale_invalid_and_unavailable_data_never_become_valid_dashboard_measurements(dashboard):
    app, backend = dashboard, dashboard.fixture.backend
    app.fixture.select(1)
    current_flight(app, position=[float('nan'), 2, 3], velocity=None, rpy=[0, 0, float('inf')],
                   battery_voltage_valid=False, armed=None, emergency=True, blocked_reasons='Battery fault')
    spatial_observations(backend, frame='odom')
    app.fixture.render()
    for key in ('Altitude (map Z)', 'Speed', 'Heading (map yaw)', 'Battery / UPS', 'Armed'):
        assert app.telemetry[key].get() == 'Unavailable'
    # The power producer uses zero when acquisition fails; it is not a battery measurement.
    backend.observation('flight/onboard_health', dict(ups_voltage_v=0, healthy=False))
    app.fixture.render()
    assert app.telemetry['Battery / UPS'].get() == 'Unavailable'
    backend.observation('flight/onboard_health', dict(ups_voltage_v=5.1, healthy=True))
    app.fixture.render()
    assert app.telemetry['Battery / UPS'].get() == 'UPS 5.10 V'
    assert not app.dashboard_spatial.find_withtag('pose')
    assert not app.dashboard_spatial.find_withtag('observed')
    assert 'incompatible' in app.dashboard_spatial.itemcget(app.dashboard_spatial.find_withtag('legend')[0], 'text')
    app.connection.last_reply = time.monotonic()-2
    app.maintenance.received = time.monotonic()-2
    app.last_dashboard_update = 0
    app._tick()
    assert app.telemetry['Authorization'].get() == 'Unavailable'
    assert app.telemetry['UDP round trip'].get() == 'Unavailable'
    assert 'emergency latch: True' in app.critical.get()
    assert 'Battery fault' in app.critical.get()
    assert not app.forward_images[0].cget('image')
    app.fixture.select(4)
    app._tick()
    assert 'emergency latch: True' in app.critical.get()
    assert app.control_buttons['EMERGENCY'].winfo_viewable()
    assert not app.fixture.flight_requests


def test_calibration_quality_controls_and_preview_without_board_prerequisites(dashboard):
    app, backend = dashboard, dashboard.fixture.backend
    for key, value in asdict(app.fixture.settings).items():
        app.capture_values[key].set(str(value))
    app.capture_values['square_m'].set('')
    app.capture_values['columns'].set('not configured')
    assert app.acquisition_settings()['width'] == 640
    with pytest.raises(ValueError):
        app.capture_settings()
    app.capture_values['square_m'].set('.025')
    app.capture_values['columns'].set('9')
    app.fixture.select(2)
    app.create_dataset()
    app.call('resume')
    acquisition(backend, app.fixture.settings)
    load_pair(backend, checkerboard())
    app.fixture.render()
    assert all(widget.cget('image') for widget in app.stereo)
    assert all('BOARD DETECTED' in value.get() for value in app.board_quality)
    assert 'sharpness' in app.board_quality[0].get() and 'Exposure' in app.board_quality[0].get()
    assert 'ms / limit' in app.pair_quality.get()
    assert 'READY' in app.capture_quality.get()
    app.calibration_buttons['Capture pair'].invoke()
    app.fixture.render()
    assert 'ACCEPTED and persisted' in app.last_capture.get()
    assert app.capture_bar['value'] == 1
    assert not app.calibration_form.winfo_manager()
    for widget in (app.stereo[0], app.stereo[1], app.capture_bar, app.calibration_buttons['Capture pair']):
        assert widget.winfo_viewable()
        assert widget.winfo_rooty()+widget.winfo_height() <= app.root.winfo_rooty()+app.root.winfo_height(), [
            (child.winfo_name(), child.winfo_rooty()-app.root.winfo_rooty(), child.winfo_height())
            for child in app.pages['Stereo calibration'].winfo_children()]
    assert '1/20' in app.capture_progress.get()
    assert 'REJECTED' in app.capture_quality.get() and 'Repetitive' in app.capture_quality.get()
    app.call('auto', enabled=True)
    app.fixture.select(1)
    assert not backend.auto_capture and not backend.assess_board
    assert len(backend.dataset.data['pairs']) == 1


def test_shared_selection_tab_changes_reconnection_and_resources_are_bounded(dashboard):
    app, backend = dashboard, dashboard.fixture.backend
    app.fixture.render()
    app.fixture.select(1)
    initial_requests = len(app.fixture.requests)
    for _ in range(10):
        app.select_visible_products()
    assert len(app.fixture.requests) == initial_requests
    app.start_webcam()
    app.start_webcam()
    assert len(app.fixture.processes) == 1
    widgets = len(app.root.winfo_children())
    for _ in range(12):
        app.fixture.select(3)
        app.select_diagnostic_view('depth')
        assert backend.view == 'depth' and not backend.spatial_enabled
        app.fixture.select(1)
        assert backend.view == 'raw' and backend.spatial_enabled
        app.fixture.render()
    assert len(app.root.winfo_children()) == widgets
    assert len(app.photos) <= 12 and len(app.event_rows) <= 64
    assert not app.callbacks
    assert app.frames.maxsize == 1 and app.output.maxsize == 1
    assert len(app.fixture.processes) == 1
    app.maintenance.generation += 1
    app.select_visible_products()
    assert len(app.fixture.requests) > initial_requests
    assert not app.fixture.flight_requests


def test_combined_service_selection_is_idempotent_and_stops_unused_board_work(service):
    backend, settings = service
    selections = []
    backend.subscribe = selections.append
    request = dict(command='view', view='depth', spatial=True, assess_board=False)
    backend.command(request)
    backend.command(request)
    assert selections == ['depth']
    assert backend.snapshot()['spatial'] is True
    backend.command(dict(command='dataset', name='board', settings=asdict(settings)))
    backend.command(dict(command='resume'))
    backend.command(dict(command='view', view='raw'))
    backend.command(dict(command='auto', enabled=True))
    backend.command(dict(command='view', view='raw', spatial=True, assess_board=False))
    assert not backend.auto_capture
    assert backend.snapshot()['quality'] is None
    with pytest.raises(ValueError, match='live stereo'):
        backend.command(dict(command='auto', enabled=True))
    for name in ('spatial', 'assess_board'):
        with pytest.raises(ValueError, match='boolean'):
            backend.command(dict(command='view', view='raw', **{name: 'yes'}))


def test_partial_camera_stream_keeps_right_camera_on_right_and_stale_transfer_is_hidden(dashboard):
    app, backend = dashboard, dashboard.fixture.backend
    app.fixture.select(1)
    backend.image('camera/right/image_raw', checkerboard(), time.time(), 'right_camera_optical_frame')
    app.fixture.render()
    assert not app.forward_images[0].cget('image')
    assert app.forward_images[1].cget('image')
    app.maintenance.snapshot['remote_unix'] = time.time()-2
    app.last_dashboard_update = 0
    app._tick()
    assert not app.forward_images[1].cget('image')
    assert 'Pi offline' in app.telemetry['Connection'].get()
    snapshot = dict(remote_unix=time.time()-.5, observations={
        'perception/state_estimate': dict(valid=True, age_s=.8, value={'valid': True})})
    assert app.observation(snapshot, 'perception/state_estimate') == {}


def test_dashboard_view_selector_routes_depth_without_losing_spatial_monitoring(dashboard):
    app, backend = dashboard, dashboard.fixture.backend
    app.fixture.select(1)
    app.dashboard_view.set('depth')
    app.select_visible_products()
    backend.image('stereo/depth', np.full((48, 64), 2., np.float32), time.time(), 'left_camera_rectified_frame')
    spatial_observations(backend)
    app.fixture.render()
    assert app.forward_images[0].cget('image')
    assert app.dashboard_spatial.find_withtag('pose')
    assert app.dashboard_spatial.find_withtag('trajectory')
    assert backend.view == 'depth' and backend.spatial_enabled
    assert app.fixture.requests[-1]['spatial'] is True


def test_preview_lifecycle_uses_only_acquisition_inputs_and_stop_remains_available(dashboard, monkeypatch):
    app = dashboard
    invoked = threading.Event()
    calls = []
    def run(arguments, **kwargs):
        calls.append(arguments)
        invoked.set()
        return SimpleNamespace(returncode=0, stdout='preview fixture complete', stderr='')
    monkeypatch.setattr('robotics_tools.operator_app.subprocess.run', run)
    app.capture_values['square_m'].set('')
    app.capture_values['columns'].set('not configured')
    app.preview_lifecycle(True)
    assert invoked.wait(2)
    assert 'preview 640 480 20.0 MJPG' in calls[-1][-1]
    invoked.clear()
    app.capture_values['width'].set('invalid')
    app.preview_lifecycle(False)
    assert invoked.wait(2)
    assert 'preview-stop' in calls[-1][-1]
    assert not app.fixture.flight_requests


def test_round_trip_measurement_uses_authenticated_replies_and_expires():
    from robotics_tools.control.protocol import encode, decode
    spec = importlib.util.spec_from_file_location('dashboard_hand_control',
        Path(__file__).parents[1]/'scripts/run_hand_control.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    server = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server.bind(('127.0.0.1', 0))
    server.settimeout(.05)
    stop = threading.Event()
    key = b'dashboard-inhibited-fixture-key32'
    def serve():
        sequence = 0
        while not stop.is_set():
            try:
                packet, peer = server.recvfrom(8192)
                request = decode(key, packet)
                time.sleep(.02)
                sequence += 1
                server.sendto(encode(key, dict(time=time.time(), session='fixture', seq=sequence,
                    request_seq=request['seq'], result='heartbeat', enabled=request['command'] != 'HELLO')), peer)
            except socket.timeout:
                continue
            except OSError:
                break
    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    connection = module.Connection('127.0.0.1', server.getsockname()[1], key)
    try:
        connection.request('ENABLE')
        deadline = time.monotonic()+3
        while time.monotonic()<deadline and (not connection.enabled or connection.round_trip_ms is None):
            time.sleep(.01)
        assert connection.enabled and connection.round_trip_ms >= 15
        assert connection.recent_sends.maxlen == 32
        stop.set()
        server.close()
        deadline = time.monotonic()+2
        while time.monotonic()<deadline and connection.round_trip_ms is not None:
            time.sleep(.01)
        assert connection.round_trip_ms is None and not connection.enabled
    finally:
        stop.set()
        server.close()
        connection.close()
        thread.join(timeout=1)


def test_live_diagnostic_text_updates_preserve_the_operator_scroll_position(dashboard):
    app = dashboard
    app.fixture.select(3)
    before = '\n'.join(f'Observation {i}: current' for i in range(300))
    app.show(app.diagnostic_text, before)
    app.root.update_idletasks()
    app.diagnostic_text.yview_moveto(.6)
    top = app.diagnostic_text.index('@0,0')
    app.show(app.diagnostic_text, before.replace('current', 'updated'))
    app.root.update_idletasks()
    assert app.diagnostic_text.index('@0,0') == top
