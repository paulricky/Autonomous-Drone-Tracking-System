import importlib.util
from pathlib import Path
import queue
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

spec=importlib.util.spec_from_file_location('hand_control',Path(__file__).resolve().parents[2]/'scripts/run_hand_control.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def client():
    c=module.Connection.__new__(module.Connection)
    c.recovery_latched=c.takeoff_key_latched=c.started=c.enabled=False
    c.takeoff_prerequisites=None;c.status={};c.sample=None
    c.emergency_pending=threading.Event();c.pending=queue.PriorityQueue()
    return c


def test_single_t_debounces_but_can_retry_after_readiness_changes():
    c=client();c.request('TAKEOFF');c.request('TAKEOFF')
    assert c.pending.qsize()==1
    c.status={'status':dict(armed=True,ready=True,ground=True,mode='POSCTL',identity_verified=True)}
    c.enabled=True;c.request('TAKEOFF');c.request('TAKEOFF')
    assert c.pending.qsize()==2
    c.takeoff_key_latched=True;c.request('TAKEOFF')
    assert c.pending.qsize()==2


def test_emergency_bypasses_normal_queue_and_inhibits_commands():
    c=client();c.request('EMERGENCY');c.request('ARM')
    assert c.started and c.emergency_pending.is_set() and c.recovery_latched
    assert c.pending.empty() and not c.enabled


def test_missing_credential_cannot_start_or_enqueue_flight_session():
    c = client()
    c.key = b''
    c.request('ENABLE')
    c.request('ARM')
    assert not c.started and c.pending.empty()
    assert 'credential unavailable' in c.last_ack


@pytest.mark.parametrize('calibrating', [False, True])
def test_reference_capture_inhibits_existing_valid_pointing(monkeypatch, calibrating):
    from robotics_tools.hand_tracking import tracker, pointing
    hand = SimpleNamespace(detected=False, timestamp=time.monotonic(), latency_ms=0)
    estimator = SimpleNamespace(frame='reference', angular_std=.01, observation_std=.01,
                                expires=time.time()+60, update=lambda _: np.array([1., 0., 0.]))
    camera = SimpleNamespace(close=lambda: None)
    captures = iter([(np.zeros((240, 320, 3), np.uint8), time.monotonic())])
    def latest():
        try:
            return next(captures)
        except StopIteration:
            raise RuntimeError('fixture finished')
    camera.latest = latest
    monkeypatch.setattr(tracker, 'LatestFrameCamera', lambda _: camera)
    monkeypatch.setattr(tracker, 'MediaPipeHandTracker', lambda: SimpleNamespace(
        process=lambda *args: hand, draw=lambda frame, *args, **kwargs: frame, close=lambda: None))
    monkeypatch.setattr(pointing, 'PointingEstimator', lambda *args, **kwargs: estimator)
    frames, output, commands = queue.Queue(), queue.Queue(), queue.Queue()
    if calibrating:
        commands.put({'command': 'axis', 'axis': 0})
    with pytest.raises(RuntimeError, match='fixture finished'):
        module._tracking_worker(frames, output, 'reference.json', 0, commands)
    sample = output.get_nowait()
    assert sample[1] == (None if calibrating else [1., 0., 0.])


def test_reference_ui_requests_hold_before_collecting_axis():
    from robotics_tools.operator_app import OperatorApplication
    application = OperatorApplication.__new__(OperatorApplication)
    requests = []
    application.connection = SimpleNamespace(started=True, request=requests.append)
    application.worker_commands = queue.Queue(8)
    application.worker_command({'command': 'axis', 'axis': 1})
    assert requests == ['HOLD']
    assert application.worker_commands.get_nowait()['axis'] == 1
