"""Functional maintenance workflows with representative production payloads.

The separate ROS test covers actual topic transport. These fixtures never open
cameras or controllers, publish commands, or provide commissioning authority.
"""
from dataclasses import asdict
from io import BytesIO
import json
from pathlib import Path
import queue
from types import SimpleNamespace
import time
import zipfile
import base64

import cv2
import numpy as np
import pytest
import yaml

from robotics_tools.operator_app import RemoteMaintenance
from robotics_tools.operator_service import OperatorService, MaintenanceLease, observation_state, decode_observation
from robotics_tools.perception.calibration_session import CaptureSettings


@pytest.fixture
def service(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).parents[1]/'src/robotics_bringup'))
    config = tmp_path / 'config' / 'hardware.yaml'
    config.parent.mkdir()
    source = Path(__file__).parents[1] / 'src/robotics_bringup/config/hardware.yaml'
    data = yaml.safe_load(source.read_text())
    settings = CaptureSettings('/dev/v4l/by-path/left:1', '/dev/v4l/by-path/right:2', square_m=.025)
    data['uvc_stereo']['ros__parameters'].update(left_device=settings.left_camera_id,
        right_device=settings.right_camera_id, pixel_format=settings.pixel_format)
    config.write_text(yaml.safe_dump(data))
    instance = OperatorService(tmp_path, config)
    yield instance, settings
    instance.pool.shutdown(wait=True)


def acquisition(service, settings, **changes):
    values = dict(left_camera_id=settings.left_camera_id, right_camera_id=settings.right_camera_id,
                  width=str(settings.width), height=str(settings.height), fps=str(settings.fps),
                  pixel_format=settings.pixel_format, calibration_mode='true')
    values.update(changes)
    service.observation('perception/diagnostics', {'status': [dict(name='uvc_acquisition', level=0,
        values=[dict(key=k, value=v) for k, v in values.items()])]})


def checkerboard():
    image = np.full((480, 640), 140, np.uint8)
    for y in range(7):
        for x in range(10):
            image[60+y*40:60+(y+1)*40, 100+x*40:100+(x+1)*40] = 30 if (x+y)%2 else 220
    return image


def test_plain_navigation_status_and_invalid_numeric_measurements(service):
    instance, _ = service
    value = decode_observation('tracking')
    instance.observation('mission/status', value)
    observed = instance.snapshot()['observations']['mission/status']
    assert observed['valid'] and observed['value']['detail'] == 'tracking'
    assert decode_observation('{"connected":true}') == {'connected': True}
    assert decode_observation({'covariance': [float('nan')]})['invalid'] is True


def test_ros_diagnostic_byte_levels_preserve_preview_interlock(service):
    instance, settings = service
    for level in ('\x00', b'\x00', 0):
        acquisition(instance, settings)
        status = dict(instance.diagnostics['uvc_acquisition'][0], level=level)
        instance.observation('perception/diagnostics', {'status': [status]})
        instance.require_preview()
        assert instance.snapshot()['observations']['perception/diagnostics']['value']['status'][0]['level'] == 0
    status['level'] = '\x02'
    instance.observation('perception/diagnostics', {'status': [status]})
    with pytest.raises(ValueError, match='acquisition-only'):
        instance.require_preview()


def load_pair(service, image):
    stamp = time.time()
    for topic, frame in (('camera/left/image_raw', 'left_camera_optical_frame'), ('camera/right/image_raw', 'right_camera_optical_frame')):
        service.image(topic, image.copy(), stamp, frame)


def test_calibration_preview_rejection_capture_cancel_resume_inspect_delete(service):
    instance, settings = service
    seen = []
    instance.subscribe = seen.append
    instance.command(dict(command='view', view='raw'))
    assert seen == ['raw']
    instance.command(dict(command='dataset', name='session', settings=asdict(settings)))
    instance.command(dict(command='resume'))
    acquisition(instance, settings)
    load_pair(instance, np.full((480, 640), 140, np.uint8))
    rejected = instance.command(dict(command='capture'))
    assert not rejected['accepted'] and any('grid missing' in reason for reason in rejected['reasons'])
    load_pair(instance, checkerboard())
    snapshot = instance.snapshot()
    assert len(snapshot['images']) == 2 and snapshot['quality']['accepted']
    assert instance.command(dict(command='capture'))['accepted']
    pair = instance.dataset.data['pairs'][0]['id']
    assert len(instance.command(dict(command='inspect_pair', pair=pair))['images']) == 2
    repeated = instance.command(dict(command='capture'))
    assert not repeated['accepted'] and any('Repetitive' in reason for reason in repeated['reasons'])
    instance.command(dict(command='cancel'))
    with pytest.raises(ValueError, match='Resume capture'):
        instance.command(dict(command='capture'))
    restored = instance.command(dict(command='resume_dataset', name='session'))
    assert restored['pairs'][0]['id'] == pair and restored['state'] == 'cancelled'
    instance.command(dict(command='delete', pair=pair))
    assert instance.dataset.data['pairs'] == []
    assert json.loads(instance.dataset.manifest.read_text())['pairs'] == []


def test_capture_identity_freshness_and_frames_are_fail_closed(service):
    instance, settings = service
    instance.command(dict(command='dataset', name='session', settings=asdict(settings)))
    instance.command(dict(command='resume'))
    load_pair(instance, checkerboard())
    with pytest.raises(ValueError, match='acquisition'):
        instance.command(dict(command='capture'))
    acquisition(instance, settings, left_camera_id=settings.right_camera_id)
    with pytest.raises(ValueError, match='acquisition'):
        instance.command(dict(command='capture'))
    acquisition(instance, settings)
    instance.observation('perception/diagnostics', {'status': [dict(name='stereo_perception', values=[])]})
    assert instance.acquisition()['left_camera_id'] == settings.left_camera_id
    instance.image('camera/left/image_raw', checkerboard(), time.time(), 'wrong_frame')
    with pytest.raises(ValueError, match='optical frames'):
        instance.command(dict(command='capture'))
    instance.images['camera/left/image_raw'] = (checkerboard(), time.time(), time.monotonic()-1, 'left_camera_optical_frame')
    with pytest.raises(ValueError, match='stale'):
        instance.command(dict(command='capture'))


def test_metric_depth_reference_persists_actual_measurement_and_rejects_stale(service):
    instance, _ = service
    depth = np.full((48, 64), 2.1, np.float32)
    depth[:10] = np.nan
    instance.image('stereo/depth', depth, time.time(), 'left_camera_optical_frame')
    result = instance.command(dict(command='depth_sample', x=30, y=20, expected_m=2.))
    assert result['measured_m'] == pytest.approx(2.1) and result['error_m'] == pytest.approx(.1)
    assert 0 < result['valid_image_fraction'] < 1
    persisted = json.loads((instance.root/'operations/depth_validation.json').read_text())
    assert persisted['measured_m'] == result['measured_m']
    with pytest.raises(ValueError, match='No valid'):
        instance.command(dict(command='depth_sample', x=30, y=2, expected_m=2.))
    with pytest.raises(ValueError, match='positive'):
        instance.command(dict(command='depth_sample', x=30, y=20, expected_m=float('nan')))
    instance.images['stereo/depth'] = (depth, time.time(), time.monotonic()-1, 'left_camera_optical_frame')
    with pytest.raises(ValueError, match='stale'):
        instance.command(dict(command='depth_sample', x=30, y=20, expected_m=2.))


def test_records_readiness_history_repeated_export_and_no_flight_commands(service):
    instance, _ = service
    instance.command(dict(command='evidence', condition='range_sensor', value={'source': 'unavailable'},
                          kind='unverified_assumption', note='Analog acquisition path requires installed-hardware inspection'))
    result = instance.command(dict(command='readiness', mode='physical'))
    assert not result['flight_ready'] and result['result'] == 'UNVERIFIED'
    instance.observation('flight/status', {'connected': True, 'hardware_output_enabled': False})
    assert instance.command(dict(command='readiness', mode='physical'))['result'] == 'BLOCKED'
    history = instance.command(dict(command='history'))
    assert history[0]['session'] == instance.session
    for _ in range(2):
        exported = instance.command(dict(command='export'))
        with zipfile.ZipFile(BytesIO(base64.b64decode(exported['zip']))) as archive:
            assert 'session.json' in archive.namelist()
            assert 'evidence.json' in archive.namelist()
    assert not list((instance.root/'operations').glob('export-*.zip'))
    for command in ('ARM', 'TAKEOFF', 'ENABLE', 'EMERGENCY'):
        with pytest.raises(ValueError, match='Unsupported'):
            instance.command(dict(command=command))


def test_configuration_writes_require_fresh_acquisition_only_mode(service, monkeypatch):
    instance, settings = service
    original = instance.config.read_bytes()
    with pytest.raises(ValueError, match='acquisition-only'):
        instance.command(dict(command='save_config', text=original.decode()))
    assert instance.config.read_bytes() == original
    acquisition(instance, settings, calibration_mode='false')
    with pytest.raises(ValueError, match='acquisition-only'):
        instance.command(dict(command='configure_acquisition', settings=asdict(settings)))
    acquisition(instance, settings)
    with pytest.raises(ValueError, match='cannot change'):
        instance.command(dict(command='set_parameter', node='autonomy_pipeline', parameter='hardware_output_enabled', value=True))
    # Validator remains authoritative; test isolates device existence only.
    import sys
    sys.path.insert(0, str(Path(__file__).parents[1]/'src/robotics_bringup'))
    from robotics_bringup import hardware_config
    monkeypatch.setattr(hardware_config, 'validate_device', lambda device, directory: 1 if 'left' in device else 2)
    result = instance.command(dict(command='configure_acquisition', settings=asdict(settings)))
    assert 'restart' in result['requires'].lower()
    changed = yaml.safe_load(instance.config.read_text())
    assert changed['uvc_stereo']['ros__parameters']['left_device'] == settings.left_camera_id
    assert changed['autonomy_pipeline']['ros__parameters']['hardware_output_enabled'] is False
    assert changed['deployment']['ros__parameters']['configuration_schema_version'] == 1
    assert instance.config.with_suffix('.yaml.previous').read_bytes() == original


def test_remote_transport_bounds_and_command_escaping(monkeypatch):
    remote = RemoteMaintenance()
    with pytest.raises(ValueError, match='Connect maintenance'):
        remote.request('hello')
    with pytest.raises(ValueError, match='SSH'):
        remote.connect('-oProxyCommand=bad', 'robotics-preview')
    with pytest.raises(ValueError, match='container'):
        remote.connect('operator@pi', 'container; command')
    with pytest.raises(ValueError, match='Select hardware'):
        remote.connect('operator@pi', 'robotics-preview', '$(touch bad)')
    remote.process = SimpleNamespace(poll=lambda: None, terminate=lambda: None, stdin=None, wait=lambda timeout: 0)
    remote.state = 'connected'
    for _ in range(16):
        remote.request('view', view='none')
    with pytest.raises(queue.Full):
        remote.request('view', view='none')
    remote.close()
    assert remote.pending.empty() and remote.received == 0


def test_exclusive_maintenance_writer_and_stale_header_handling(tmp_path):
    lease = MaintenanceLease(tmp_path)
    try:
        with pytest.raises(ValueError, match='Another operator'):
            MaintenanceLease(tmp_path)
    finally:
        lease.close()
    restored = MaintenanceLease(tmp_path)
    restored.close()
    now = time.time()
    old = {'header': {'stamp': {'sec': int(now)-10, 'nanosec': 0}}, 'valid': True}
    result = observation_state('perception/state_estimate', old, 100, 100, now)
    assert not result['valid'] and result['value'] is None and 'header timestamp' in result['reason']
    identity = observation_state('flight_controller/identity', old, 100, 200, now)
    assert identity['valid'] and 'inventory' in identity['classification']
    trajectory = dict(old, duration=20)
    planned = observation_state('planning/trajectory', trajectory, 100, 100, now)
    assert planned['valid'] and 'planned trajectory' in planned['classification']
    trajectory['duration'] = 2
    assert not observation_state('planning/trajectory', trajectory, 100, 100, now)['valid']


def test_real_tk_workflows_with_service_results(service):
    """Run actual buttons/controller/results when a native GUI display exists."""
    import tkinter as tk
    try:
        probe = tk.Tk()
        probe.destroy()
    except tk.TclError:
        pytest.skip('No native display; execute this functional test on Intel macOS or Xvfb')
    from robotics_tools.operator_app import OperatorApplication
    instance, settings = service
    class LocalMaintenance(RemoteMaintenance):
        def request(self, command, **values):
            self.sequence += 1
            try:
                result = instance.command(dict(command=command, **values))
                self.events.put_nowait(dict(id=self.sequence, result=result))
            except Exception as error:
                self.events.put_nowait(dict(id=self.sequence, error=str(error)))
            return self.sequence
    class Connection:
        started = enabled = quitting = recovery_latched = False
        last_reply = 0
        status = {}
        last_ack = 'No acknowledgement'
        calls = []
        def request(self, command):
            self.calls.append(command)
    args = SimpleNamespace(host='127.0.0.1', port=7447, ssh_host='', key_file='missing.key', calibration='missing.json', camera=0)
    context = SimpleNamespace(Queue=lambda size: queue.Queue(size))
    connection = Connection()
    app = OperatorApplication(args, connection, context, lambda: None)
    app.maintenance = LocalMaintenance()
    try:
        for key, value in asdict(settings).items():
            app.capture_values[key].set(str(value))
        app.create_dataset()
        app._tick()
        assert instance.dataset is not None
        app.call('resume')
        acquisition(instance, settings)
        load_pair(instance, checkerboard())
        app.call('capture')
        app.maintenance.snapshot = instance.snapshot()
        app.maintenance.received = time.monotonic()
        app.tabs.select(2)
        app._tick()
        assert len(app.pair_ids) == 1
        app.pairs.selection_set(0)
        app.inspect_pair()
        app._tick()
        assert app.inspecting_pair
        app.delete_pair()
        assert instance.dataset.data['pairs'] == []
        app.call('readiness', lambda result: app.show(app.readiness_text, result), mode='physical')
        app._tick()
        assert 'flight_ready' in app.readiness_text.get('1.0', 'end')
        connection.recovery_latched = True
        app.tabs.select(4)
        app._tick()
        assert 'emergency latch: True' in app.critical.get()
        assert not connection.calls
        app.flight('HOLD')
        assert connection.calls == ['HOLD']
    finally:
        app.close()


def test_mount_reference_records_body_motion_without_promoting_mounting(service):
    instance, _ = service
    def pose(x, y=0., z=0.):
        now = time.time()
        header = dict(frame_id='map', stamp=dict(sec=int(now), nanosec=int((now%1)*1e9)))
        instance.observation('diagnostics/state_estimate', dict(header=header, valid=True))
        instance.observation('diagnostics/visual_odometry', dict(header=header, child_frame_id='base_link',
            pose=dict(pose=dict(position=dict(x=x,y=y,z=z), orientation=dict(x=0.,y=0.,z=0.,w=1.)))))
    with pytest.raises(ValueError, match='fresh valid'):
        instance.command(dict(command='mount_reference', action='begin', axis='x'))
    pose(0.)
    instance.command(dict(command='mount_reference', action='begin', axis='x'))
    pose(.10)
    result = instance.command(dict(command='mount_reference', action='finish', axis='x'))
    assert result['passed'] and result['translation_body_start_m'] == pytest.approx([.1,0.,0.])
    assert not yaml.safe_load(instance.config.read_text())['stereo_perception']['ros__parameters']['mounting_verified']
    assert 'camera_mount' not in instance.store.evidence()['records']
    assert json.loads((instance.root/'operations/mount_reference.json').read_text())['x']['passed']
    pose(0.)
    instance.command(dict(command='mount_reference', action='begin', axis='y'))
    pose(0.,-.1)
    assert not instance.command(dict(command='mount_reference', action='finish', axis='y'))['passed']
    instance.observations['diagnostics/state_estimate'] = ({'valid':False}, time.monotonic())
    with pytest.raises(ValueError, match='fresh valid'):
        instance.command(dict(command='mount_reference', action='begin', axis='z'))


def test_schema_and_ir_exclusion_migration_preserve_unrelated_evidence_and_calibration(service, monkeypatch):
    instance, settings = service
    acquisition(instance, settings)
    from robotics_bringup import hardware_config
    monkeypatch.setattr(hardware_config, 'validate_device', lambda device, _: 1 if 'left' in device else 2)
    original = yaml.safe_load(instance.config.read_text())
    original['range_sensor'] = {'ros__parameters': {'source':'unavailable'}}
    original.setdefault('deployment', {}).setdefault('ros__parameters', {})['configuration_schema_version'] = 0
    instance.config.write_text(yaml.safe_dump(original))
    revision = instance.config_revision()
    instance.command(dict(command='evidence', condition='camera_mount', value={'translation':[.052,.030,.035]},
        kind='manually_measured', note='Recorded installation; physical motion verification pending'))
    changed = dict(original)
    changed.pop('range_sensor')
    result = instance.command(dict(command='save_config', text=yaml.safe_dump(changed)))
    record = instance.store.evidence()['records']['camera_mount']
    assert record['config_revision'] == result['revision'] and record['kind'] == 'manually_measured'
    assert record['configuration_migrations'][0]['previous'] == revision
    assert (instance.root/'operations/config_backups'/f'{revision}.yaml').is_file()
    data = yaml.safe_load(instance.config.read_text())
    assert data['stereo_perception'] == original['stereo_perception']
    assert data['uvc_stereo'] == original['uvc_stereo']
    previous = record.copy()
    instance.command(dict(command='save_config', text=instance.config.read_text()))
    assert instance.store.evidence()['records']['camera_mount'] == previous
    checks = instance.command(dict(command='readiness',mode='controlled_testing'))['checks']
    assert 'range_sensor' not in {check['condition'] for check in checks}
    assert 'stereo_ground' in {check['condition'] for check in checks}


def test_prepare_stereo_physical_profile_is_idempotent_preserves_measurements_and_never_authorizes(service, monkeypatch):
    instance, settings = service
    from robotics_bringup import hardware_config
    monkeypatch.setattr(hardware_config, 'validate_device', lambda device, _: 1 if 'left' in device else 2)
    target = instance.config.parent/'physical_flight.yaml'
    template = Path(__file__).parents[1]/'src/robotics_bringup/config/physical_flight.yaml'
    target.write_bytes(template.read_bytes())
    calibration = instance.root/'measured.yaml'
    storage = cv2.FileStorage(str(calibration), cv2.FILE_STORAGE_WRITE)
    storage.write('T', np.array([[-.0554657998],[0.],[0.]]))
    storage.release()
    digest = calibration.read_bytes()
    data = yaml.safe_load(instance.config.read_text())
    data['uvc_stereo']['ros__parameters'].update(calibration_file=str(calibration), fps=100., pixel_format='MJPG')
    data['stereo_perception']['ros__parameters'].update(calibration_file=str(calibration),
        body_from_left_optical_translation=[.052,.030,.035], body_from_left_optical_rotation_vector=[0.,0.,0.])
    instance.config.write_text(yaml.safe_dump(data))
    original_hardware = instance.config.read_bytes()
    with pytest.raises(ValueError, match='acquisition-only'):
        instance.command(dict(command='prepare_physical_config'))
    acquisition(instance, settings)
    instance.command(dict(command='prepare_physical_config'))
    first = target.read_bytes()
    instance.command(dict(command='prepare_physical_config'))
    assert target.read_bytes() == first
    assert instance.config.read_bytes() == original_hardware and calibration.read_bytes() == digest
    physical = yaml.safe_load(first)
    assert physical['uvc_stereo']['ros__parameters']['fps'] == 100.
    assert physical['stereo_perception']['ros__parameters']['mounting_verified'] is False
    assert physical['stereo_perception']['ros__parameters']['body_from_left_optical_translation'] == [.052,.030,.035]
    assert physical['cleanflight_adapter']['ros__parameters']['ground_source'] == 'stereo'
    assert physical['cleanflight_adapter']['ros__parameters']['hardware_output_enabled'] is False
    assert physical['stereo_perception']['ros__parameters']['range_variance'] == 0.
    hardware_config.validate_stereo_baseline(physical['uvc_stereo']['ros__parameters'], physical['stereo_perception']['ros__parameters'])
    physical['stereo_perception']['ros__parameters']['mounting_verified'] = True
    target.write_text(yaml.safe_dump(physical))
    instance.command(dict(command='prepare_physical_config'))
    assert yaml.safe_load(target.read_text())['stereo_perception']['ros__parameters']['mounting_verified'] is True
    physical['stereo_perception']['ros__parameters']['body_from_left_optical_translation'][0] += .01
    target.write_text(yaml.safe_dump(physical))
    before = target.read_bytes()
    with pytest.raises(ValueError, match='mounting'):
        instance.command(dict(command='prepare_physical_config'))
    assert target.read_bytes() == before


def test_diagnostic_readiness_uses_actual_read_only_telemetry_without_inventing_inhibition(service):
    instance, _ = service
    instance.observation('flight_controller/status', dict(connected=True, hardware_output_enabled=False))
    instance.observation('perception/diagnostics', dict(status=[dict(name='stereo_perception', level=1,
        values=[dict(key=k,value=v) for k,v in dict(operating_mode='non-actuating calibrated diagnostics',
            state_topic='diagnostics/state_estimate', observation_age_s='0.05', valid_depth_fraction='.4').items()])]))
    physical = instance.live_evidence('physical')
    assert physical['telemetry_fresh']['value'] is True
    assert 'actuator_inhibited' not in physical and 'perception_valid' not in physical
    diagnostic = instance.live_evidence('integrated')
    assert diagnostic['diagnostic_state_isolated']['value'] and diagnostic['perception_valid']['value']
    assert 'actuator_inhibited' not in diagnostic
