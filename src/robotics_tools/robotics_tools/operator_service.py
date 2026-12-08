"""Read-only ROS adapter and non-actuating maintenance over authenticated SSH.

Run inside the existing onboard container using python -m. No socket listener,
camera handle, ROS command publisher or actuator process is created here.
"""
from __future__ import annotations

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time

import cv2
import numpy as np
import yaml

from robotics_tools.operations import OperationsStore, EVIDENCE_FIELDS, EVIDENCE_KINDS, file_revision
from robotics_tools.perception.calibration_session import CalibrationDataset, CaptureSettings, atomic_json, validate_acquisition

IMAGE_VIEWS = {
    'raw': ('camera/left/image_raw', 'camera/right/image_raw'),
    'rectified': ('stereo/left/image_rect', 'stereo/right/image_rect'),
    'disparity': ('stereo/disparity',), 'depth': ('stereo/depth',),
}


def unchanged_evidence(previous, current):
    """Conservative capability scopes for a configuration-only migration."""
    def parameters(data, node):
        result = dict(data.get(node, {}).get('ros__parameters', {}))
        result.pop('configuration_schema_version', None)
        result.pop('mounting_verified', None) # acceptance state, not measured geometry
        return result
    camera_conditions = {'camera_identity', 'stereo_calibration', 'stereo_baseline',
        'camera_mount', 'stereo_timing', 'depth_validation'}
    unchanged = []
    for condition in EVIDENCE_FIELDS:
        if condition in camera_conditions:
            nodes = ('uvc_stereo', 'stereo_perception')
        elif condition == 'range_sensor':
            nodes = ('range_sensor',)
        else:
            nodes = (set(previous) | set(current)) - {'range_sensor', 'deployment'}
        if all(parameters(previous, node) == parameters(current, node) for node in nodes):
            unchanged.append(condition)
    return unchanged


class MaintenanceLease:
    """One maintenance writer per persistent installation, including reconnects."""
    def __init__(self, root):
        import fcntl
        root = Path(root)
        root.mkdir(parents=True, exist_ok=True)
        self.fd = os.open(root / '.maintenance.lock', os.O_CREAT | os.O_RDWR, 0o600)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as error:
            owner = os.pread(self.fd, 512, 0).decode(errors='replace')
            os.close(self.fd)
            self.fd = None
            raise ValueError('Another operator maintenance session owns this installation; close its dashboard and reconnect after cleanup. Owner: '+(owner or 'not recorded')) from error
        os.ftruncate(self.fd, 0)
        os.write(self.fd, json.dumps(dict(pid=os.getpid(), started_unix=time.time())).encode())

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


def observation_state(topic, value, received, monotonic_now, wall_now):
    age = monotonic_now-received
    classification = 'received production observation'
    maximum = 2. if topic.startswith('flight_controller/') else 1.
    if topic == 'flight_controller/identity':
        maximum = float('inf')
        classification = 'recorded read-only inventory; re-probe after controller restart'
    stamp = value.get('header', {}).get('stamp', value.get('stamp')) if isinstance(value, dict) else None
    stamp_age = None
    if isinstance(stamp, dict) and all(key in stamp for key in ('sec', 'nanosec')):
        stamp_age = wall_now-(stamp['sec']+stamp['nanosec']*1e-9)
    elif type(stamp) in (int, float):
        stamp_age = wall_now-stamp
    if topic == 'planning/trajectory':
        duration = value.get('duration', 0)
        maximum = duration if type(duration) in (int, float) and math.isfinite(duration) and duration > 0 else 0
        classification = 'planned trajectory artifact; not observed motion'
    valid = age <= maximum
    reason = '' if valid else 'Production receipt stale; inspect publisher, connection and source diagnostics'
    if stamp_age is not None and topic != 'flight_controller/identity':
        if not math.isfinite(stamp_age) or stamp_age < -.05 or stamp_age > maximum:
            valid, reason = False, 'Production header timestamp stale/invalid; check clocks, transport and publisher freshness'
    if isinstance(value, dict) and (value.get('invalid', False) or value.get('valid') is False):
        valid, reason = False, 'Production source reports invalid data; '+str(value.get('detail', 'inspect covariance, frames and subsystem diagnostics'))
    return dict(value=value if valid else None, age_s=age, source_stamp_age_s=stamp_age,
                valid=valid, reason=reason, classification=classification)


def image_packet(image):
    if image.dtype == np.float32:
        valid = np.isfinite(image) & (image > 0)
        scale = float(np.percentile(image[valid], 95)) if valid.any() else 1.
        image = cv2.applyColorMap(np.uint8(np.clip(np.nan_to_num(image, nan=0, posinf=0, neginf=0) / max(scale, .001), 0, 1) * 255), cv2.COLORMAP_TURBO)
        image[~valid] = 0
    ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 70])
    if not ok:
        raise ValueError('Preview encoding failed')
    return base64.b64encode(encoded).decode()


def decode_observation(value):
    """ROS String topics support plain status text as well as structured JSON."""
    if isinstance(value, str):
        try:
            value = json.loads(value)
        except ValueError:
            value = {'detail': value}
    try:
        json.dumps(value, allow_nan=False)
    except (ValueError, TypeError):
        return {'detail': 'Invalid/nonfinite production measurement; inspect covariance, frames and source diagnostics', 'invalid': True}
    return value


class OperatorService:
    """Pure service operations; ROS callbacks only replace bounded latest values."""
    def __init__(self, root, config, subscribe=lambda view: None):
        self.root, self.config = Path(root), Path(config)
        self.root.mkdir(parents=True, exist_ok=True)
        self.store = OperationsStore(self.root / 'operations')
        self.session = self.store.start_session({'configuration': self.config_revision(),
            'source': os.environ.get('ROBOTICS_SOURCE_REVISION', 'unavailable'),
            'image': os.environ.get('ROBOTICS_SOURCE_FINGERPRINT', 'unavailable')})
        self.dataset = None
        self.images, self.observations, self.diagnostics = {}, {}, {}
        self.view = 'none'
        self.spatial_enabled = False
        self.assess_board = False
        self.subscribe = subscribe
        self.lock = threading.Lock()
        self.auto_capture = False
        self.last_auto = 0
        self.last_quality = None
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.solve = None
        self.cancel_solve = threading.Event()
        self.last_logged = {}
        self.last_metrics = 0
        self.cpu_previous = None
        self.resource_metrics = {}
        self.reference_start = None

    def config_revision(self):
        return file_revision(self.config) if self.config.is_file() else 'unavailable'

    def image(self, topic, image, stamp, frame):
        with self.lock:
            self.images[topic] = (image, stamp, time.monotonic(), frame)

    def observation(self, topic, value):
        with self.lock:
            if topic in ('perception/diagnostics', 'diagnostics'):
                for status in value.get('status', []):
                    # Jazzy's IDL `byte` becomes a one-character string in
                    # message_to_ordereddict, while direct fixtures use integers.
                    level = status.get('level')
                    if isinstance(level, str) and len(level) == 1:
                        level = ord(level)
                    elif isinstance(level, bytes) and len(level) == 1:
                        level = level[0]
                    status = dict(status, level=level if type(level) is int else 2)
                    self.diagnostics[status['name']] = (status, time.monotonic())
                value = {'status': [status for status, received in self.diagnostics.values() if time.monotonic()-received < 2]}
            self.observations[topic] = (value, time.monotonic())

    def acquisition(self):
        with self.lock:
            diagnostic = self.diagnostics.get('uvc_acquisition')
        if not diagnostic or time.monotonic()-diagnostic[1] > 2 or diagnostic[0].get('level', 2) != 0:
            return {}
        return {v['key']: v['value'] for v in diagnostic[0].get('values', [])}

    def pair(self):
        with self.lock:
            values = [self.images.get(topic) for topic in IMAGE_VIEWS['raw']]
        if any(v is None or time.monotonic() - v[2] > .5 for v in values):
            raise ValueError('Stereo preview unavailable/stale; start acquisition-only preview or select the running acquisition container')
        if any(not math.isfinite(v[1]) or not 0 <= time.time()-v[1] <= .5 for v in values):
            raise ValueError('Stereo image header stale or invalid; check acquisition clocks and delayed transport')
        if any(v[3] != frame for v, frame in zip(values, ('left_camera_optical_frame', 'right_camera_optical_frame'))):
            raise ValueError('Unexpected optical frames; verify camera ordering and frame configuration')
        active = self.acquisition()
        if self.dataset:
            settings = self.dataset.settings
            validate_acquisition(settings, active)
        return values

    def command(self, request):
        command = request.get('command')
        if command == 'view':
            view = request['view']
            if view not in (*IMAGE_VIEWS, 'none', 'spatial'):
                raise ValueError('Unknown diagnostic view')
            spatial = request.get('spatial', view == 'spatial')
            assess_board = request.get('assess_board', view == 'raw')
            if type(spatial) is not bool or type(assess_board) is not bool:
                raise ValueError('Diagnostic selections must be boolean')
            if view == self.view and spatial == self.spatial_enabled and assess_board == self.assess_board:
                return {'view': view, 'spatial': spatial, 'assess_board': assess_board}
            self.spatial_enabled = spatial
            self.assess_board = assess_board
            if not assess_board or view != 'raw':
                self.auto_capture = False
            self.subscribe(view)
            if view != self.view:
                with self.lock:
                    self.images.clear()
            self.view = view
            return {'view': view, 'spatial': spatial, 'assess_board': assess_board}
        if command in ('dataset', 'resume_dataset', 'import_dataset'):
            if self.solve and not self.solve.done():
                raise ValueError('Calibration is running; preserve the active dataset until the native solver finishes')
            name = request['name']
            if not isinstance(name, str) or not name or len(name) > 80 or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in name):
                raise ValueError('Dataset name uses letters, numbers, underscore or dash only')
            settings = CaptureSettings(**request['settings']) if command != 'resume_dataset' else None
            self.dataset = (CalibrationDataset.import_legacy(self.root / 'calibration' / name, settings)
                            if command == 'import_dataset' else CalibrationDataset(self.root / 'calibration' / name, settings))
            self.solve = None
            self.auto_capture = False
            return self.dataset.data
        if command in ('capture', 'pause', 'resume', 'cancel', 'auto', 'delete', 'inspect_pair', 'calibrate', 'activate'):
            if self.dataset is None:
                raise ValueError('Create or resume a dataset first')
            if self.solve and not self.solve.done():
                if command == 'cancel':
                    self.cancel_solve.set()
                    return {'state': 'cancelling', 'guidance': 'Native solver stopping; accepted captures remain persisted'}
                raise ValueError('Calibration is running; wait for the bounded native solver to finish')
            if command in ('pause', 'resume', 'cancel'):
                self.auto_capture = False
                self.dataset.set_state({'pause': 'paused', 'resume': 'capturing', 'cancel': 'cancelled'}[command])
            elif command == 'auto':
                if self.dataset.data['state'] != 'capturing':
                    raise ValueError('Resume capture before enabling criteria-based automatic capture')
                if self.view != 'raw' or not self.assess_board:
                    raise ValueError('Select live stereo calibration before enabling automatic capture')
                self.auto_capture = bool(request['enabled'])
            elif command == 'capture':
                left, right = self.pair()
                self.last_quality = self.dataset.capture(left[0], right[0], left[1], right[1], acquisition=self.acquisition())
                return self.last_quality
            elif command == 'delete':
                self.dataset.delete(request['pair'])
            elif command == 'inspect_pair':
                pair = next((p for p in self.dataset.data['pairs'] if p['id'] == request['pair']), None)
                if pair is None:
                    raise ValueError('Select an accepted pair')
                return {'images': [image_packet(cv2.imread(str(self.dataset.root / pair[side]))) for side in ('left', 'right')], 'pair': pair}
            elif command == 'calibrate':
                self.auto_capture = False
                self.cancel_solve.clear()
                self.solve = self.pool.submit(self.dataset.calibrate, cancel_event=self.cancel_solve)
                return {'state': 'solving', 'guidance': 'Native solver is running; preview remains independent. Up to 300 seconds.'}
            elif command == 'activate':
                return self.activate()
            return self.dataset.data
        if command == 'depth_sample':
            return self.depth_sample(request)
        if command == 'mount_reference':
            return self.mount_reference(request)
        if command == 'prepare_physical_config':
            self.require_preview()
            from robotics_bringup.hardware_config import validate_camera_preview
            source = yaml.safe_load((self.config.parent/'hardware.yaml').read_text())
            validate_camera_preview(source)
            target = self.config.parent/'physical_flight.yaml'
            data = yaml.safe_load(target.read_text())
            original_mount = data.get('stereo_perception', {}).get('ros__parameters', {})
            verified_mount = original_mount.get('mounting_verified') is True
            if verified_mount and any(original_mount.get(key) != source['stereo_perception']['ros__parameters'].get(key)
                    for key in ('calibration_file','body_from_left_optical_translation','body_from_left_optical_rotation_vector')):
                raise ValueError('Verified production mounting differs from saved hardware; review the existing evidence before migration')
            # Saved acquisition/calibration/mounting are authoritative, while
            # production-only fusion/envelope/controller settings are retained.
            for node, keys in (('uvc_stereo', tuple(source['uvc_stereo']['ros__parameters'])),
                               ('stereo_perception', ('mode', 'calibration_file', 'max_pair_delta_s',
                                   'image_max_age_s', 'body_from_left_optical_translation',
                                   'body_from_left_optical_rotation_vector', 'mounting_verified'))):
                original = source[node]['ros__parameters']
                destination = data.setdefault(node, {}).setdefault('ros__parameters', {})
                for key in keys:
                    if key in original:
                        existing = destination.get(key)
                        if key == 'calibration_file' and existing and 'UNCONFIGURED' not in existing and existing != original[key]:
                            raise ValueError('Production already references a different calibration; inspect both configurations before migration')
                        destination[key] = original[key]
            if verified_mount:
                data['stereo_perception']['ros__parameters']['mounting_verified'] = True
            adapter = data.setdefault('cleanflight_adapter', {}).setdefault('ros__parameters', {})
            adapter['ground_source'] = 'stereo'
            adapter.setdefault('ground_max_variance_m2', .01)
            telemetry = source.get('msp_telemetry', {}).get('ros__parameters', {})
            if telemetry.get('serial_device') and 'UNCONFIGURED' not in telemetry['serial_device']:
                adapter['serial_device'] = telemetry['serial_device']
                adapter['baud_rate'] = telemetry.get('baud_rate', 115200)
                data.setdefault('deployment', {}).setdefault('ros__parameters', {})['controller_device'] = telemetry['serial_device']
            calibration = source['uvc_stereo']['ros__parameters']['calibration_file']
            storage = cv2.FileStorage(calibration, cv2.FILE_STORAGE_READ)
            try:
                translation = storage.getNode('T').mat() if storage.isOpened() else None
                baseline = float(np.linalg.norm(translation)) if translation is not None else 0
            finally:
                storage.release()
            if not math.isfinite(baseline) or baseline <= 0:
                raise ValueError('Existing measured calibration must load before preparing the physical profile')
            for node in ('uvc_stereo', 'stereo_perception'):
                parameters = data[node]['ros__parameters']
                if not parameters.get('baseline_tolerance_m', 0) > 0:
                    parameters.update(expected_baseline_m=baseline, baseline_tolerance_m=max(.001, .05*baseline))
            data['deployment']['ros__parameters']['geometry_provenance'] = 'Baseline from saved calibrated T; 5% (minimum 1 mm) configuration-consistency tolerance is an engineering bound, not independent metrology'
            # Keep old optional IR settings for provenance, but no node consumes
            # them in the stereo profile. No flight authorization is created.
            data.setdefault('stereo_perception', {}).setdefault('ros__parameters', {}).update(range_variance=0., range_ground_distance=0.)
            return self.persist_configuration(target, data)
        if command == 'evidence':
            return self.store.record_evidence(request['condition'], request['value'], kind=request['kind'],
                note=request['note'], config_revision=self.config_revision(),
                calibration_revision=(self.dataset.data.get('calibration') or {}).get('revision', '') if self.dataset else '')
        if command == 'readiness':
            return self.store.readiness(request['mode'], observations=self.live_evidence(request['mode']), config_revision=self.config_revision())
        if command == 'config':
            from robotics_bringup.hardware_config import configuration_schema
            return {'path': str(self.config), 'revision': self.config_revision(),
                    'text': self.config.read_text() if self.config.is_file() else '',
                    'schema_version': configuration_schema(yaml.safe_load(self.config.read_text())) if self.config.is_file() else None,
                    'guidance': 'Measured YAML uses ROS parameter names. Save is permitted only in acquisition-only preview; restart/revalidate production separately.'}
        if command == 'configure_acquisition':
            self.require_preview()
            settings = CaptureSettings(**request['settings'])
            data = yaml.safe_load(self.config.read_text())
            camera = data['uvc_stereo']['ros__parameters']
            camera.update(left_device=settings.left_camera_id, right_device=settings.right_camera_id,
                width=settings.width, height=settings.height, fps=settings.fps, pixel_format=settings.pixel_format)
            data['stereo_perception']['ros__parameters']['max_pair_delta_s'] = settings.pair_tolerance_s
            return self.command({'command': 'save_config', 'text': yaml.safe_dump(data, sort_keys=False)})
        if command == 'set_parameter':
            self.require_preview()
            data = yaml.safe_load(self.config.read_text())
            node, parameter = request['node'], request['parameter']
            parameters = data.get(node, {}).get('ros__parameters', {})
            if parameter not in parameters:
                raise ValueError('Select an existing configuration parameter')
            value = request['value']
            if parameter in ('hardware_output_enabled', 'auto_start', 'simulate_vehicle', 'simulation_mode', 'calibration_mode'):
                raise ValueError('Maintenance cannot change actuator, automatic-start or execution-mode gates')
            expected = parameters[parameter]
            if type(expected) in (bool, str, list) and type(value) is not type(expected):
                raise ValueError('Parameter must retain its existing type')
            if type(expected) in (int, float) and (type(value) not in (int, float) or not math.isfinite(value)):
                raise ValueError('Parameter requires a finite number')
            if type(expected) is int and type(value) is not int:
                raise ValueError('Parameter requires an integer')
            parameters[parameter] = value
            return self.command({'command': 'save_config', 'text': yaml.safe_dump(data, sort_keys=False)})
        if command == 'save_config':
            # Preview has a writable configuration mount; flight mounts are read-only.
            # Explicitly require acquisition-only node evidence as an additional interlock.
            self.require_preview()
            text = request['text']
            if not isinstance(text, str) or len(text) > 256000:
                raise ValueError('Configuration must be YAML text below 256 KiB')
            data = yaml.safe_load(text)
            return self.persist_configuration(self.config, data)
        if command == 'history':
            return self.store.sessions()
        if command == 'export':
            import uuid
            path = self.root / 'operations' / ('export-' + uuid.uuid4().hex + '.zip')
            self.store.export_session(request.get('session', self.session), path)
            try:
                if path.stat().st_size > 8 * 1024 * 1024:
                    raise ValueError('Export exceeds 8 MiB; narrow session retention')
                return {'filename': 'diagnostics.zip', 'zip': base64.b64encode(path.read_bytes()).decode()}
            finally:
                path.unlink(missing_ok=True)
        if command == 'hello':
            return {'service': 'non-actuating operator maintenance', 'config_revision': self.config_revision(),
                    'session': self.session, 'fields': EVIDENCE_FIELDS, 'kinds': EVIDENCE_KINDS,
                    'source_revision': os.environ.get('ROBOTICS_SOURCE_REVISION', 'unavailable'),
                    'image_source_fingerprint': os.environ.get('ROBOTICS_SOURCE_FINGERPRINT', 'unavailable'),
                    'datasets': sorted(p.parent.name for p in (self.root / 'calibration').glob('*/dataset.json')),
                    'operator_commands': 'Flight commands use the existing authenticated UDP gateway exclusively'}
        raise ValueError('Unsupported maintenance request')

    def persist_configuration(self, target, data):
        from robotics_bringup.hardware_config import validate_camera_preview, configuration_schema
        configuration_schema(data)
        validate_camera_preview(data)
        for entry in data.values():
            if isinstance(entry, dict) and entry.get('ros__parameters', {}).get('hardware_output_enabled', False) is not False:
                raise ValueError('Operator maintenance cannot enable actuator output')
        data.setdefault('deployment', {}).setdefault('ros__parameters', {})['configuration_schema_version'] = 1
        previous_revision = file_revision(target) if target.exists() else 'unavailable'
        previous_data = yaml.safe_load(target.read_text()) if target.exists() else {}
        backup = target.with_suffix('.yaml.previous')
        if target.exists():
            backup.write_bytes(target.read_bytes())
            archive = self.root / 'operations' / 'config_backups' / (previous_revision+'.yaml')
            archive.parent.mkdir(parents=True, exist_ok=True)
            if not archive.exists():
                archive.write_bytes(target.read_bytes())
        temporary = target.with_suffix('.yaml.pending')
        temporary.write_text(yaml.safe_dump(data, sort_keys=False))
        temporary.replace(target)
        self.store.preserve_configuration_evidence(previous_revision, file_revision(target),
            unchanged_evidence(previous_data, data))
        return {'path': str(target), 'revision': file_revision(target), 'requires': 'Preview restart for acquisition settings; production restart after full measured-configuration validation',
                'validation': 'Acquisition validated; remaining production/commissioning gates are evaluated by authoritative launch and native nodes'}

    def require_preview(self):
        if self.acquisition().get('calibration_mode') != 'true':
            raise ValueError('Configuration changes require fresh acquisition-only preview evidence; stop production and start calibration preview')

    def activate(self):
        self.require_preview()
        validate_acquisition(self.dataset.settings, self.acquisition())
        result = self.dataset.data.get('calibration')
        if not result:
            raise ValueError('Complete native calibration and inspect the result first')
        data = yaml.safe_load(self.config.read_text())
        camera = data['uvc_stereo']['ros__parameters']
        settings = self.dataset.settings
        if (camera['left_device'], camera['right_device'], camera['width'], camera['height'], camera['fps'], camera.get('pixel_format', '')) != (settings.left_camera_id, settings.right_camera_id, settings.width, settings.height, settings.fps, settings.pixel_format):
            raise ValueError('Measured configuration camera identities/resolution differ; correct them before activation')
        for node in ('uvc_stereo', 'stereo_perception'):
            data[node]['ros__parameters']['calibration_file'] = result['path']
        temporary = self.config.with_suffix('.yaml.pending')
        self.config.with_suffix('.yaml.previous').write_bytes(self.config.read_bytes())
        temporary.write_text(yaml.safe_dump(data, sort_keys=False))
        temporary.replace(self.config)
        return {'calibration_revision': result['revision'], 'state': 'persisted configuration; production loading unverified until restart',
                'guidance': 'Restart production separately after commissioning. Confirm loaded revision in perception diagnostics; preview never starts perception or actuators.'}

    def live_evidence(self, mode='physical'):
        with self.lock:
            observations = dict(self.observations)
        now = time.monotonic()
        flight, received = observations.get('flight/status', ({}, 0))
        current = now - received < .5
        def item(value, topic, age):
            return dict(value=value, observed_at=time.time()-age, source=topic, kind='automatically_acquired', simulated=bool(flight.get('simulated', False)))
        # Do not infer hardware inhibition from absence of a running controller.
        result = {'telemetry_fresh': item(bool(flight.get('connected', False)) and current, 'flight/status', now-received)} if received else {}
        if current:
            for key, field in (('localization_valid', 'localization_valid'), ('perception_valid', 'sensors_available'), ('actuator_inhibited', 'actuator_inhibited')):
                if type(flight.get(field)) is bool:
                    result[key] = item(flight[field], 'flight/status', now-received)
            if type(flight.get('hardware_output_enabled')) is bool:
                result['actuator_inhibited'] = item(not flight['hardware_output_enabled'], 'flight/status', now-received)
            if type(flight.get('pilot_enabled')) is bool:
                result['operator_authorized'] = item(flight['pilot_enabled'], 'flight/status', now-received)
        controller, controller_received = observations.get('flight_controller/status', ({}, 0))
        if 'telemetry_fresh' not in result and controller_received:
            available = observation_state('flight_controller/status', controller, controller_received, now, time.time())['valid']
            result['telemetry_fresh'] = item(available and controller.get('connected') is True,
                'flight_controller/status (read-only MSP)', now-controller_received)
        if mode in ('diagnostics', 'integrated'):
            entry, stamp = observations.get('perception/diagnostics', ({}, 0))
            for diagnostic in entry.get('status', []):
                if diagnostic.get('name') != 'stereo_perception' or now-stamp > .5:
                    continue
                values = {v['key']: v['value'] for v in diagnostic.get('values', [])}
                isolated = values.get('operating_mode') == 'non-actuating calibrated diagnostics' and values.get('state_topic') == 'diagnostics/state_estimate'
                result['diagnostic_state_isolated'] = item(isolated, 'perception/diagnostics', now-stamp)
                try:
                    products = 0 <= float(values.get('observation_age_s', 'inf')) <= .25 and float(values.get('valid_depth_fraction', '0')) > 0
                except ValueError:
                    products = False
                result['perception_valid'] = item(products, 'perception/diagnostics', now-stamp)
        return result

    def mount_reference(self, request):
        axis = request.get('axis')
        if axis not in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            raise ValueError('Select a positive body translation or right-handed rotation axis')
        with self.lock:
            observations = dict(self.observations)
        now, wall = time.monotonic(), time.time()
        pose = None
        for odometry, state in (('diagnostics/visual_odometry', 'diagnostics/state_estimate'),
                                ('flight/odometry', 'perception/state_estimate'),
                                ('visual_odometry', 'perception/state_estimate')):
            value, received = observations.get(odometry, ({}, 0))
            status, status_received = observations.get(state, ({}, 0))
            if (now-received > .25 or now-status_received > .25 or status.get('valid') is not True or
                    not observation_state(odometry, value, received, now, wall)['valid']):
                continue
            if value.get('header', {}).get('frame_id') != 'map' or value.get('child_frame_id') != 'base_link':
                continue
            p = value['pose']['pose']
            position = np.array([p['position'][key] for key in ('x', 'y', 'z')], dtype=float)
            x, y, z, w = [p['orientation'][key] for key in ('x', 'y', 'z', 'w')]
            if not np.isfinite([*position, x, y, z, w]).all() or abs(x*x+y*y+z*z+w*w-1) > 1e-5:
                continue
            rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
            pose = dict(position=position, rotation=rotation, topic=odometry, received=received)
            break
        if pose is None:
            raise ValueError('Reference motion requires fresh valid map/base_link visual localization; inspect texture, frame age and VO loss diagnostics, then restart diagnostics if reset is required')
        revision = self.config_revision()
        if request.get('action') == 'begin':
            self.reference_start = dict(pose, axis=axis, revision=revision)
            return {'state': 'reference started', 'axis': axis,
                    'guidance': 'With no actuator authority, translate along the selected positive FLU axis or rotate right-handed, then finish. Keep textured stereo overlap.'}
        if request.get('action') != 'finish' or self.reference_start is None:
            raise ValueError('Begin a reference motion first')
        start = self.reference_start
        if start['axis'] != axis or start['revision'] != revision or start['topic'] != pose['topic']:
            raise ValueError('Reference axis/configuration/source changed; begin again')
        if pose['received'] <= start['received'] or now-start['received'] > 120:
            raise ValueError('Reference needs a newer pose within 120 seconds; begin again')
        displacement = start['rotation'].T @ (pose['position']-start['position'])
        rotation, _ = cv2.Rodrigues(start['rotation'].T @ pose['rotation'])
        values = displacement if axis in ('x', 'y', 'z') else rotation[:, 0]
        index = ('x', 'y', 'z').index(axis) if axis in ('x', 'y', 'z') else ('roll', 'pitch', 'yaw').index(axis)
        component = float(values[index])
        off_axis = float(np.linalg.norm(np.delete(values, index)))
        passed = component > (.03 if axis in ('x', 'y', 'z') else .15) and off_axis < .6*component
        result = dict(axis=axis, passed=passed, translation_body_start_m=displacement.tolist(),
            rotation_body_start_rad=rotation[:, 0].tolist(), config_revision=revision,
            source=pose['topic'], observed_at=wall,
            guidance='Compare with actual physical direction; this result never sets mounting_verified. Record independently reviewed camera_mount evidence in Hardware & commissioning, then persist mounting_verified in acquisition-only preview.' if passed else
                'Reference direction/magnitude failed: inspect camera order, optical-to-FLU transform, motion axis and tracking; repeat without changing recorded calibration arbitrarily.')
        path = self.root / 'operations' / 'mount_reference.json'
        records = json.loads(path.read_text()) if path.exists() else {}
        records[axis] = result
        atomic_json(path, records)
        self.reference_start = None
        return result

    def depth_sample(self, request):
        with self.lock:
            value = self.images.get('stereo/depth')
        if value is None or time.monotonic()-value[2] > .5:
            raise ValueError('Metric depth unavailable/stale; select Depth with calibrated perception running')
        if not math.isfinite(value[1]) or not 0 <= time.time()-value[1] <= .5:
            raise ValueError('Metric depth header stale or invalid; check acquisition clocks')
        expected = request['expected_m']
        if isinstance(expected, bool) or not isinstance(expected, (int, float)) or not math.isfinite(expected) or expected <= 0:
            raise ValueError('Enter an independently measured positive reference distance in metres')
        image = value[0]
        x, y = int(request['x']), int(request['y'])
        if not 0 <= x < image.shape[1] or not 0 <= y < image.shape[0]:
            raise ValueError('Select a pixel inside the metric-depth image')
        region = image[max(0, y-2):y+3, max(0, x-2):x+3]
        valid = np.isfinite(region) & (region > 0)
        if not valid.any():
            raise ValueError('No valid measured depth at target; use a textured reference and check occlusion/calibration')
        measured = float(np.median(region[valid]))
        evidence = dict(expected_m=expected, measured_m=measured, error_m=measured-expected,
                        relative_error=(measured-expected)/expected, valid_patch_fraction=float(valid.mean()),
                        valid_image_fraction=float(np.mean(np.isfinite(image) & (image > 0))),
                        pixel=[x, y], frame=value[3], image_stamp=value[1])
        atomic_json(self.root / 'operations' / 'depth_validation.json', evidence)
        self.store.record_evidence('depth_validation', evidence, kind='manually_measured',
            note='Independent reference entry compared with current production metric-depth patch; acceptability requires measured operating limits', config_revision=self.config_revision())
        return evidence

    def close(self):
        self.cancel_solve.set()
        self.pool.shutdown(wait=True, cancel_futures=True)

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            images = {k: v for k, v in self.images.items() if now-v[2] < .5}
            observations = {k: observation_state(k, v[0], v[1], now, time.time()) for k, v in self.observations.items()}
        preview, image_topics, quality = [], [], None
        # Sampling/logging belongs to this low-rate isolated diagnostics process.
        if now-self.last_metrics >= 1:
            self.last_metrics = now
            self.resource_metrics = self.measure_resources()
            for topic in ('flight/status', 'mission/status', 'flight/onboard_health', 'flight/range_status'):
                entry = observations.get(topic)
                if not entry:
                    continue
                value = entry['value']
                state = {key: value.get(key) for key in ('mode', 'armed', 'connected', 'ready', 'emergency', 'healthy', 'resource_fault', 'detail', 'blocked_reasons')} if isinstance(value, dict) else value
                serialized = json.dumps(state, sort_keys=True)
                if self.last_logged.get(topic) != serialized:
                    self.store.log_event(self.session, topic, 'current' if entry['valid'] else 'stale',
                        serialized[:2048] or 'Unavailable observation',
                        guidance='Inspect current diagnostics and native blocked reasons; independent recovery remains authoritative',
                        classification='observed' if entry['valid'] else 'unavailable')
                    self.last_logged[topic] = serialized
        if self.view == 'raw' and self.assess_board and self.dataset and all(k in images for k in IMAGE_VIEWS['raw']):
            left, right = [images[k] for k in IMAGE_VIEWS['raw']]
            quality, lp, rp = self.dataset.assess(left[0], right[0], left[1], right[1])
            try:
                self.pair()
            except ValueError as error:
                quality['reasons'].append(str(error))
                quality['accepted'] = False
            preview = [image_packet(lp), image_packet(rp)]
            image_topics = list(IMAGE_VIEWS['raw'])
            if self.auto_capture and quality['accepted'] and now-self.last_auto >= 2:
                try:
                    self.pair()  # Validate the current acquisition identity and configuration.
                    self.dataset.capture(left[0], right[0], left[1], right[1], acquisition=self.acquisition())
                    self.last_auto = now
                except ValueError as error:
                    self.auto_capture = False
                    quality['reasons'].append(str(error))
                    quality['accepted'] = False
        else:
            image_topics = [k for k in IMAGE_VIEWS.get(self.view, ()) if k in images]
            preview = [image_packet(images[k][0]) for k in image_topics]
        solve = None
        if self.solve:
            if self.solve.done():
                try:
                    solve = {'state': 'complete', 'result': self.solve.result()}
                except Exception as error:
                    solve = {'state': 'failed', 'reason': str(error)}
            else:
                solve = {'state': 'solving'}
        dataset = None
        if self.dataset:
            dataset = {key: value for key, value in self.dataset.data.items() if key != 'pairs'}
            dataset['pairs'] = [{'id': pair['id']} for pair in self.dataset.data['pairs']]
        return {'view': self.view, 'spatial': self.spatial_enabled, 'assess_board': self.assess_board,
                'auto_capture': self.auto_capture, 'images': preview, 'quality': quality,
                'image_topics': image_topics,
                'dataset': dataset, 'resources': self.resource_metrics,
                'observations': observations, 'solve': solve, 'remote_unix': time.time()}

    def measure_resources(self):
        import shutil
        metrics = {'classification': 'current Linux host/container observations; native Pi performance unverified',
                   'cpu_percent': None, 'memory_available_bytes': None,
                   'throttling': 'unavailable without supported platform telemetry',
                   'undervoltage': 'unavailable without supported platform telemetry',
                   'diagnostic_frame_rate_limit_hz': 5, 'image_queue_depth': 1, 'request_queue_depth': 16}
        try:
            fields = Path('/proc/stat').read_text().splitlines()[0].split()[1:9]
            counters = [int(value) for value in fields]
            total, idle = sum(counters), counters[3]+counters[4]
            if self.cpu_previous:
                dt, di = total-self.cpu_previous[0], idle-self.cpu_previous[1]
                metrics['cpu_percent'] = 100*(1-di/dt) if dt > 0 else None
            self.cpu_previous = total, idle
            memory = {line.split(':')[0]: line.split(':')[1].strip() for line in Path('/proc/meminfo').read_text().splitlines()}
            metrics['memory_available_bytes'] = int(memory['MemAvailable'].split()[0])*1024
            metrics['storage_available_bytes'] = shutil.disk_usage(self.root).free
            metrics['load_average'] = list(os.getloadavg())
            counters = []
            for line in Path('/proc/net/dev').read_text().splitlines()[2:]:
                name, text = line.split(':', 1)
                fields = text.split()
                if name.strip() != 'lo':
                    counters.append({'interface': name.strip(), 'received_bytes': int(fields[0]), 'transmitted_bytes': int(fields[8])})
            metrics['network_counters'] = counters
        except (OSError, ValueError, KeyError):
            metrics['platform_metrics'] = 'unavailable; requires Linux procfs'
        return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', default='/var/lib/robotics')
    parser.add_argument('--config', default='/var/lib/robotics/config/hardware.yaml')
    args, ros_arguments = parser.parse_known_args()
    try:
        lease = MaintenanceLease(Path(args.data) / 'operations')
    except ValueError as error:
        print(json.dumps({'error': str(error)}), flush=True)
        return
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from sensor_msgs.msg import Image, PointCloud2, Imu
    from nav_msgs.msg import Odometry
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import String
    from flight_interfaces.msg import VehicleState, TimedTrajectory, PlannerStatus, FlightControllerStatus, MspControllerIdentity, MspRawTelemetry, GroundObservation
    from tf2_msgs.msg import TFMessage
    from cv_bridge import CvBridge
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init(args=ros_arguments)
    node = rclpy.create_node('operator_diagnostics_adapter')
    bridge = CvBridge()
    subscriptions = {}
    service = OperatorService(args.data, args.config)
    def receive_image(topic, message):
        service.image(topic, bridge.imgmsg_to_cv2(message, desired_encoding='passthrough'),
                      message.header.stamp.sec + message.header.stamp.nanosec * 1e-9, message.header.frame_id)
    def set_view(view):
        cloud_topics = ('perception/occupied_points', 'diagnostics/occupied_points', 'mapping/occupied_voxels')
        desired = set(IMAGE_VIEWS.get(view, ()))
        if service.spatial_enabled:
            desired.update(cloud_topics)
        for topic in set(subscriptions)-desired:
            node.destroy_subscription(subscriptions.pop(topic))
        for topic in IMAGE_VIEWS.get(view, ()):
            if topic not in subscriptions:
                subscriptions[topic] = node.create_subscription(Image, topic, lambda m, t=topic: receive_image(t, m), qos_profile_sensor_data)
        if service.spatial_enabled:
            def cloud(message, topic):
                # Bounded diagnostic sample; native authoritative map remains intact.
                offsets = {field.name: field.offset for field in message.fields}
                if not all(key in offsets for key in ('x', 'y', 'z')):
                    return
                count = message.width * message.height
                stride = max(1, math.ceil(count / 2000))
                indices = np.arange(0, count, stride)
                rows, columns = indices // message.width, indices % message.width
                endian = '>f4' if message.is_bigendian else '<f4'
                data = memoryview(message.data)
                # Native cloud fields are FLOAT32; never guess a foreign layout.
                if any(field.datatype != 7 for field in message.fields if field.name in ('x', 'y', 'z')):
                    return
                points = np.stack([np.ndarray((message.height, message.width), dtype=endian,
                    buffer=data, offset=offsets[key], strides=(message.row_step, message.point_step))[rows, columns]
                    for key in ('x', 'y', 'z')], axis=1)
                points = points[np.isfinite(points).all(axis=1)]
                service.observation(topic, dict(frame=message.header.frame_id, header=message_to_ordereddict(message.header), points=points.tolist(), source_count=count))
            for topic in cloud_topics:
                if topic not in subscriptions:
                    subscriptions[topic] = node.create_subscription(PointCloud2, topic, lambda m, t=topic: cloud(m, t), qos_profile_sensor_data)
    service.subscribe = set_view
    for topic, kind in (('flight/status', String), ('flight/onboard_health', String),
                        ('mission/status', String), ('perception/diagnostics', DiagnosticArray),
                        ('flight/clearance', String),
                        ('flight/range_status', String), ('flight_controller/identity', MspControllerIdentity),
                        ('flight_controller/raw_telemetry', MspRawTelemetry),
                        ('diagnostics', DiagnosticArray), ('flight_controller/status', FlightControllerStatus),
                        ('planning/status', PlannerStatus), ('tf', TFMessage),
                        ('visual_odometry', Odometry), ('flight/odometry', Odometry),
                        ('diagnostics/visual_odometry', Odometry), ('diagnostics/odometry', Odometry),
                        ('diagnostics/state_estimate', VehicleState),
                        ('diagnostics/imu', Imu),
                        ('diagnostics/ground', GroundObservation), ('perception/ground', GroundObservation),
                        ('perception/state_estimate', VehicleState), ('planning/trajectory', TimedTrajectory)):
        def receive(message, topic=topic):
            value = decode_observation(message.data if isinstance(message, String) else message_to_ordereddict(message))
            service.observation(topic, value)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE) if topic in ('planning/trajectory', 'flight_controller/identity') else qos_profile_sensor_data
        node.create_subscription(kind, topic, receive, qos)
    incoming, outgoing = queue.Queue(16), queue.Queue(1)
    stopped = threading.Event()
    def reader():
        try:
            for line in sys.stdin:
                if len(line) > 256000:
                    raise ValueError('Oversized maintenance request')
                incoming.put(json.loads(line), timeout=1)
        finally:
            stopped.set()
    def writer():
        try:
            while not stopped.is_set():
                try:
                    message = outgoing.get(timeout=.5)
                except queue.Empty:
                    continue
                print(json.dumps(message, allow_nan=False, separators=(',', ':')), flush=True)
        except (BrokenPipeError, OSError):
            stopped.set()
    threading.Thread(target=reader, daemon=True).start()
    threading.Thread(target=writer, daemon=True).start()
    last = 0
    pending_replies = []
    try:
        while not stopped.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.01)
            replies = pending_replies
            try:
                if replies:
                    raise queue.Empty
                request = incoming.get_nowait()
                try:
                    result = service.command(request)
                    replies.append({'id': request.get('id'), 'result': result})
                    service.store.log_event(service.session, 'operator_workflow', str(request.get('command')), 'Maintenance request completed', classification='acknowledged')
                except Exception as error:
                    replies.append({'id': request.get('id'), 'error': str(error)})
                    service.store.log_event(service.session, 'operator_workflow', str(request.get('command')), str(error), guidance='Correct the indicated input or acquisition state')
            except queue.Empty:
                pass
            if not outgoing.full() and (replies or time.monotonic()-last > .2):
                try:
                    packet = {'replies': replies, 'snapshot': service.snapshot()}
                except Exception as error:
                    packet = {'replies': replies, 'error': str(error)}
                try:
                    outgoing.put_nowait(packet)
                    pending_replies = []
                except queue.Full:
                    # Bound replies and apply backpressure before more maintenance
                    # requests. Slow diagnostics never enter native control paths.
                    pending_replies = replies
                last = time.monotonic()
    finally:
        stopped.set()
        service.close()
        node.destroy_node()
        rclpy.shutdown()
        lease.close()


if __name__ == '__main__':
    main()
