"""Recoverable capture datasets shared by the operator UI and headless tooling.

Acquisition belongs to the native UVC node. This module only inspects received
images and invokes the authoritative native calibration executable offline.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
import csv
import hashlib
import json
import math
import os
import signal
import subprocess
import tempfile
import time
import uuid

import cv2
import numpy as np


def check_cancelled(cancel_event):
    if cancel_event is not None and cancel_event.is_set():
        raise ValueError('Calibration cancelled; committed captures are preserved')


def run_solver(command, cancel_event):
    """Bound and reap the entire offline ROS wrapper/solver process group."""
    check_cancelled(cancel_event)
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                               text=True, start_new_session=True)
    deadline = time.monotonic() + 300
    finished = False
    try:
        while True:
            check_cancelled(cancel_event)
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise ValueError('Native calibration exceeded 300 seconds; captures preserved; inspect dataset quality and platform resources')
            try:
                stdout, stderr = process.communicate(timeout=min(.1, remaining))
            except subprocess.TimeoutExpired:
                continue
            finished = True
            check_cancelled(cancel_event)
            return subprocess.CompletedProcess(command, process.returncode, stdout, stderr)
    except BaseException:
        if finished:
            raise
        # ros2 run may own a native child; killing only the wrapper would leak
        # the solver across reconnects and permit competing dataset writers.
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            process.communicate(timeout=1)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.communicate(timeout=1)
        raise


def atomic_json(path, value):
    path = Path(path)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, prefix=path.name + '.',
                                         suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            json.dump(value, stream, indent=2, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def validate_acquisition_settings(values):
    """Shared camera-only validation; preview does not need a checkerboard."""
    left, right = values['left_camera_id'], values['right_camera_id']
    for identity in (left, right):
        if (not isinstance(identity, str) or
                str(Path(identity).parent) not in ('/dev/v4l/by-id', '/dev/v4l/by-path') or
                Path(identity).name in ('', '.', '..') or 'UNCONFIGURED' in identity or
                any(c in identity for c in ',\n\r\0')):
            raise ValueError('Select persistent /dev/v4l/by-id or by-path camera identities')
    if left == right:
        raise ValueError('Left and right camera identities must differ')
    for name in ('width', 'height'):
        if type(values[name]) is not int or not 16 <= values[name] <= 4096:
            raise ValueError(f'{name} must be an integer between 16 and 4096')
    fps = values['fps']
    if isinstance(fps, bool) or not isinstance(fps, (int, float)) or not math.isfinite(fps) or not 0 < fps <= 240:
        raise ValueError('fps must be finite and in (0, 240]')
    format = values['pixel_format']
    if not isinstance(format, str) or len(format) != 4 or not format.isascii():
        raise ValueError('Pixel format must have four ASCII characters, e.g. MJPG')
    return values


@dataclass(frozen=True)
class CaptureSettings:
    left_camera_id: str
    right_camera_id: str
    columns: int = 9
    rows: int = 6
    square_m: float = .025
    width: int = 640
    height: int = 480
    fps: float = 20
    pixel_format: str = 'MJPG'
    required_count: int = 20
    pair_tolerance_s: float = .005
    minimum_sharpness: float = 40
    minimum_coverage: float = .04
    maximum_clipped_fraction: float = .35
    minimum_pose_distance: float = .04
    maximum_rectification_rms_px: float = 1.

    def __post_init__(self):
        validate_acquisition_settings(asdict(self))
        for name, low, high in (('columns', 2, 30), ('rows', 2, 30), ('required_count', 8, 1000)):
            value = getattr(self, name)
            if type(value) is not int or not low <= value <= high:
                raise ValueError(f'{name} must be an integer between {low} and {high}')
        for name, low, high in (('square_m', 0, 1),
                                ('pair_tolerance_s', 0, .1), ('minimum_sharpness', 0, 100000),
                                ('minimum_coverage', 0, 1), ('maximum_clipped_fraction', 0, 1),
                                ('minimum_pose_distance', 0, 1), ('maximum_rectification_rms_px', 0, 10)):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low < value <= high:
                raise ValueError(f'{name} must be finite and in ({low}, {high}]')


def validate_acquisition(settings, values):
    """Bind capture labels to native acquisition metadata; freshness is checked by the transport."""
    if not isinstance(values, dict):
        raise ValueError('Fresh native acquisition metadata is required before capturing')
    expected = dict(left_camera_id=settings.left_camera_id, right_camera_id=settings.right_camera_id,
                    width=str(settings.width), height=str(settings.height),
                    pixel_format=settings.pixel_format)
    for key, value in expected.items():
        if str(values.get(key, '')) != value:
            raise ValueError(f'Active acquisition {key} differs from dataset settings; restart preview with the recorded configuration')
    try:
        fps = float(values.get('fps', 'nan'))
    except (TypeError, ValueError):
        fps = float('nan')
    if not math.isfinite(fps) or not math.isclose(fps, settings.fps, rel_tol=1e-6, abs_tol=1e-6):
        raise ValueError('Active acquisition fps differs from dataset settings; restart preview with the recorded configuration')
    return dict(left_camera_id=settings.left_camera_id, right_camera_id=settings.right_camera_id,
                width=settings.width, height=settings.height, fps=fps, pixel_format=settings.pixel_format,
                source='native uvc_acquisition diagnostic configuration; driver negotiation checked')


def inspect_board(image, settings, *, include_corners=False):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    if gray.shape != (settings.height, settings.width) or gray.dtype != np.uint8:
        raise ValueError('Received image resolution/encoding differs from capture configuration')
    found, corners = cv2.findChessboardCorners(gray, (settings.columns, settings.rows),
                                               cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    clipped = float(np.mean((gray <= 3) | (gray >= 252)))
    preview = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    coverage, pose = 0., None
    if found:
        corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, .01))
        points = corners[:, 0, :]
        coverage = float(cv2.contourArea(cv2.convexHull(points)) / gray.size)
        center = points.mean(axis=0) / np.array([settings.width, settings.height])
        horizontal = points[settings.columns - 1] - points[0]
        vertical = points[-settings.columns] - points[0]
        pose = [*center.tolist(), math.sqrt(coverage),
                float(math.atan2(horizontal[1], horizontal[0]) / math.pi),
                float(np.linalg.norm(vertical) / max(1., np.linalg.norm(horizontal)))]
        cv2.drawChessboardCorners(preview, (settings.columns, settings.rows), corners, found)
    reasons = []
    if not found:
        reasons.append('Complete inner-corner grid missing; keep the entire board visible in both cameras')
    if sharpness < settings.minimum_sharpness:
        reasons.append('Image blurred; hold the board still and check focus/exposure')
    if clipped > settings.maximum_clipped_fraction:
        reasons.append('Image clipped; improve lighting or exposure')
    if found and coverage < settings.minimum_coverage:
        reasons.append('Board too small; move closer while keeping every corner visible')
    quality = dict(found=bool(found), sharpness=sharpness, clipped_fraction=clipped,
                   coverage=coverage, pose=pose, reasons=reasons)
    if include_corners:
        quality['corners_px'] = corners[:, 0, :].tolist() if found else None
    return quality, preview


class CalibrationDataset:
    def __init__(self, root, settings=None):
        self.root = Path(root)
        self.root.mkdir(parents=True, exist_ok=True)
        self.manifest = self.root / 'dataset.json'
        if self.manifest.exists():
            self.data = json.loads(self.manifest.read_text())
            if self.data.get('schema_version') != 1:
                raise ValueError('Unsupported dataset schema; preserve this dataset and use a new session')
            existing = CaptureSettings(**self.data['settings'])
            if settings and existing != settings:
                raise ValueError('Dataset settings differ; resume with the recorded settings or use a new dataset')
            self.settings = existing
        else:
            if (self.root / 'manifest.csv').exists():
                raise ValueError('Legacy manifest.csv found; explicitly import it before creating a new dataset')
            if settings is None:
                raise ValueError('Capture configuration is required for a new dataset')
            self.settings = settings
            self.data = dict(schema_version=1, revision=uuid.uuid4().hex, settings=asdict(settings),
                             state='paused', pairs=[], created_unix=time.time(), calibration=None)
            self.save()
        # Interrupted capture leaves at most orphaned images; committed pairs survive.
        self.data['integrity_errors'] = self.missing_images()

    def missing_images(self):
        return [p['id'] for p in self.data['pairs'] if not all(
            (self.root / p[s]).is_file() for s in ('left', 'right'))]

    @classmethod
    def import_legacy(cls, root, settings):
        """Inspect native capture_stereo CSV datasets without overwriting their source images."""
        root = Path(root)
        if (root / 'dataset.json').exists():
            raise ValueError('Dataset already imported; resume its dataset.json instead')
        with (root / 'manifest.csv').open(newline='') as stream:
            reader = csv.DictReader(stream)
            required = {'pair', 'left_device', 'right_device', 'left_monotonic_s', 'right_monotonic_s', 'delta_s'}
            if not reader.fieldnames or not required.issubset(reader.fieldnames):
                raise ValueError('Unsupported legacy manifest; expected native capture_stereo CSV columns')
            rows = list(reader)
        if not rows or len(rows) > 1000:
            raise ValueError('Legacy import requires 1-1000 recorded stereo pairs')
        instance = cls.__new__(cls)
        instance.root, instance.manifest, instance.settings = root, root / 'dataset.json', settings
        instance.data = dict(schema_version=1, revision=uuid.uuid4().hex, settings=asdict(settings),
                             state='paused', pairs=[], created_unix=time.time(), calibration=None)
        rejected, seen = [], set()
        for row in rows:
            number = row['pair']
            if not number.isdigit() or number in seen:
                raise ValueError('Legacy manifest pair identifiers must be unique nonnegative integers')
            seen.add(number)
            if (row['left_device'], row['right_device']) != (settings.left_camera_id, settings.right_camera_id):
                raise ValueError('Legacy camera identities/order differ from the selected dataset configuration')
            left_stamp, right_stamp = float(row['left_monotonic_s']), float(row['right_monotonic_s'])
            delta = float(row['delta_s'])
            if (not all(math.isfinite(v) and v >= 0 for v in (left_stamp, right_stamp, delta)) or
                    not math.isclose(delta, abs(left_stamp-right_stamp), abs_tol=1e-9, rel_tol=1e-6)):
                raise ValueError('Legacy manifest has invalid or inconsistent host receipt timestamps')
            paths = {side: f'{side}_{number}.png' for side in ('left', 'right')}
            images = [cv2.imread(str(root / paths[side]), cv2.IMREAD_GRAYSCALE) for side in ('left', 'right')]
            if any(image is None for image in images):
                raise ValueError(f'Legacy pair {number} has missing/unreadable images; restore originals before import')
            quality, _, _ = instance.assess(*images, left_stamp, right_stamp)
            if quality['accepted']:
                instance.data['pairs'].append(dict(id='legacy-' + number, **paths,
                    left_stamp=left_stamp, right_stamp=right_stamp, quality=quality, legacy_source=True))
            else:
                rejected.append(dict(pair=number, reasons=quality['reasons']))
        instance.data['legacy_import'] = dict(source='manifest.csv', rejected=rejected,
            accepted=len(instance.data['pairs']), source_images_preserved=True,
            limitations='Camera identities and timestamps recorded; original acquisition FPS/pixel format unavailable and unverified')
        instance.save()
        return instance

    def save(self):
        self.data['integrity_errors'] = self.missing_images()
        self.data['updated_unix'] = time.time()
        try:
            atomic_json(self.manifest, self.data)
        except (OSError, ValueError, TypeError):
            # A failed persistence operation must not leave the live service using
            # state that a restart would lose. Orphaned image files remain recoverable.
            try:
                self.data = json.loads(self.manifest.read_text())
            except (OSError, ValueError):
                pass
            raise

    def set_state(self, state):
        if state not in ('capturing', 'paused', 'cancelled'):
            raise ValueError('Unknown capture state')
        self.data['state'] = state
        self.save()

    def assess(self, left, right, left_stamp, right_stamp):
        l, lp = inspect_board(left, self.settings)
        r, rp = inspect_board(right, self.settings)
        delta = abs(left_stamp - right_stamp)
        reasons = ['Left: ' + x for x in l['reasons']] + ['Right: ' + x for x in r['reasons']]
        if (not all(math.isfinite(v) and v >= 0 for v in (left_stamp, right_stamp)) or
                not math.isfinite(delta) or delta > self.settings.pair_tolerance_s):
            reasons.append('Host receipt skew exceeds pairing tolerance; hold still/check camera timing')
        if l['pose'] is not None and any(np.linalg.norm(np.array(l['pose']) - p['quality']['left']['pose']) < self.settings.minimum_pose_distance for p in self.data['pairs']):
            reasons.append('Repetitive pose; move across the image, change distance and tilt the board')
        quality = dict(left=l, right=r, host_receipt_skew_s=delta if math.isfinite(delta) else None, reasons=reasons,
                       accepted=not reasons, timestamp_provenance='host receipt; exposure synchronization unverified')
        return quality, lp, rp

    def capture(self, left, right, left_stamp, right_stamp, *, acquisition=None):
        if self.data['state'] != 'capturing':
            raise ValueError('Resume capture first; cancelled and paused datasets retain valid pairs')
        if len(self.data['pairs']) >= self.settings.required_count:
            raise ValueError('Requested dataset size reached; delete a pair to replace it')
        binding = validate_acquisition(self.settings, acquisition)
        quality, _, _ = self.assess(left, right, left_stamp, right_stamp)
        if quality['reasons']:
            return quality
        pair = uuid.uuid4().hex
        entry = dict(id=pair, left=f'left_{pair}.png', right=f'right_{pair}.png',
                     left_stamp=left_stamp, right_stamp=right_stamp, quality=quality,
                     acquisition=binding)
        for side, image in (('left', left), ('right', right)):
            if not cv2.imwrite(str(self.root / entry[side]), image):
                raise OSError('Cannot persist capture; check storage and permissions')
            with (self.root / entry[side]).open('rb') as stream:
                os.fsync(stream.fileno())
        self.data['pairs'].append(entry)
        self.data['calibration'] = None
        self.data['revision'] = uuid.uuid4().hex
        self.save()
        return quality

    def delete(self, pair_id):
        pair = next((p for p in self.data['pairs'] if p['id'] == pair_id), None)
        if pair is None:
            raise ValueError('Select an existing pair')
        self.data['pairs'].remove(pair)
        self.data['calibration'] = None
        self.data['revision'] = uuid.uuid4().hex
        self.save()
        # Manifest commits first; a crash never leaves referenced missing images.
        if not pair.get('legacy_source'):
            for side in ('left', 'right'):
                (self.root / pair[side]).unlink(missing_ok=True)

    def calibrate(self, executable=None, cancel_event=None):
        check_cancelled(cancel_event)
        missing = self.missing_images()
        if missing:
            raise ValueError(f'Dataset images missing for pairs {missing}; restore originals or delete and recapture affected pairs')
        if len(self.data['pairs']) < self.settings.required_count:
            raise ValueError('Capture the configured number of accepted, diverse stereo pairs first')
        self.set_state('paused')
        binding_verified = all(pair.get('acquisition') for pair in self.data['pairs'])
        for pair in self.data['pairs']:
            if pair.get('acquisition'):
                validate_acquisition(self.settings, pair['acquisition'])
        # Use only committed pairs; stale orphan files must not enter calibration.
        with tempfile.TemporaryDirectory(dir=self.root, prefix='solve-') as directory:
            directory = Path(directory)
            for i, pair in enumerate(self.data['pairs']):
                check_cancelled(cancel_event)
                for side in ('left', 'right'):
                    (directory / f'{side}_{i:05d}.png').symlink_to((self.root / pair[side]).resolve())
            command = ([str(executable)] if isinstance(executable, (str, Path)) else executable) or ['ros2', 'run', 'stereo_perception', 'calibrate_stereo']
            output = self.root / ('candidate_' + uuid.uuid4().hex + '.yaml')
            result = run_solver([*command, str(directory / 'left_*.png'), str(directory / 'right_*.png'),
                                     str(self.settings.columns), str(self.settings.rows), str(self.settings.square_m),
                                     str(output), self.settings.left_camera_id, self.settings.right_camera_id], cancel_event)
            if result.returncode:
                raise ValueError('Native calibration rejected dataset: ' + result.stderr[-4000:])
        fs = cv2.FileStorage(str(output), cv2.FILE_STORAGE_READ)
        try:
            if not fs.isOpened():
                raise ValueError('Native solver did not create a readable calibration result')
            required = ('K_left', 'D_left', 'K_right', 'D_right', 'R', 'T', 'R_left', 'R_right',
                        'P_left', 'P_right', 'Q', 'rms_error', 'left_rms_error', 'right_rms_error',
                        'image_width', 'image_height', 'left_camera_id', 'right_camera_id', 'provenance')
            if any(fs.getNode(key).empty() for key in required):
                raise ValueError('Native calibration result is missing required geometry, identity or quality metadata')
            matrices = {key: fs.getNode(key).mat() for key in ('K_left', 'D_left', 'K_right', 'D_right', 'R', 'T', 'R_left', 'R_right', 'P_left', 'P_right', 'Q')}
            errors = {key: fs.getNode(key).real() for key in ('rms_error', 'left_rms_error', 'right_rms_error')}
            if any(v is None or not np.isfinite(v).all() for v in matrices.values()) or any(not math.isfinite(v) or v > 1 or v < 0 for v in errors.values()):
                raise ValueError('Native calibration output invalid')
            shapes = dict(K_left=(3, 3), K_right=(3, 3), R=(3, 3), R_left=(3, 3),
                          R_right=(3, 3), P_left=(3, 4), P_right=(3, 4), Q=(4, 4))
            if (any(matrices[key].shape != shape for key, shape in shapes.items()) or
                    matrices['T'].size != 3 or any(matrices[key].size != 5 for key in ('D_left', 'D_right'))):
                raise ValueError('Native calibration result has incompatible matrix dimensions')
            if (int(fs.getNode('image_width').real()), int(fs.getNode('image_height').real())) != (self.settings.width, self.settings.height):
                raise ValueError('Native calibration acquisition resolution differs from the dataset')
            if (fs.getNode('left_camera_id').string(), fs.getNode('right_camera_id').string()) != (self.settings.left_camera_id, self.settings.right_camera_id):
                raise ValueError('Native calibration camera identities/order differ from the dataset')
            if fs.getNode('provenance').string() != 'OpenCV chessboard stereo calibration':
                raise ValueError('Native calibration measured-checkerboard provenance is missing')
            baseline = float(np.linalg.norm(matrices['T']))
            if (baseline <= 0 or matrices['Q'][3, 2] <= 0 or matrices['P_right'][0, 3] >= 0 or
                    abs(matrices['P_right'][1, 3]) > 1e-6):
                raise ValueError('Camera ordering/geometry incompatible with forward positive-disparity stereo')
        finally:
            fs.release()
        check_cancelled(cancel_event)
        rectification = self.rectification_quality(matrices, cancel_event=cancel_event)
        self.data['last_calibration_attempt'] = dict(
            state='evaluated', candidate=str(output), rectification=rectification, timestamp=time.time())
        self.save()
        if len(rectification['accepted_pairs']) < self.settings.required_count:
            raise ValueError('Some committed boards could not be redetected for rectification validation; inspect and replace the reported pairs')
        if rectification['rms_vertical_error_px'] > self.settings.maximum_rectification_rms_px:
            raise ValueError(f'Rectification vertical residual {rectification["rms_vertical_error_px"]:.3f} px exceeds configured acceptance; inspect pair ordering and repeat diverse board poses')
        revision = hashlib.sha256(output.read_bytes() + json.dumps(
            dict(settings=asdict(self.settings), dataset_revision=self.data['revision']),
            sort_keys=True).encode()).hexdigest()
        # Native FileStorage accepts appended scalar metadata, retaining authoritative matrices.
        with output.open('a') as stream:
            stream.write(f'calibration_revision: "{revision}"\ndataset_revision: "{self.data["revision"]}"\n')
            if binding_verified:
                stream.write(f'acquisition_fps: {self.settings.fps}\npixel_format: "{self.settings.pixel_format}"\n')
            stream.flush()
            os.fsync(stream.fileno())
        final = self.root / f'stereo_{revision[:16]}.yaml'
        check_cancelled(cancel_event)
        output.replace(final)
        check_cancelled(cancel_event)
        self.data['calibration'] = dict(revision=revision, path=str(final), baseline_m=baseline,
            reference_baseline_m=.0565, baseline_difference_m=baseline-.0565,
            reference_baseline_evidence='historical approximate measurement; current verification outstanding', **errors,
            matrices={k: v.tolist() for k, v in matrices.items()}, accepted_pairs=len(rectification['accepted_pairs']),
            rectification=rectification,
            acquisition_binding='verified native capture metadata' if binding_verified else 'unverified legacy FPS/pixel format',
            limitations='RMS and rectification residuals measure dataset fit, not physical accuracy; independently validate metric depth and sensing envelope',
            settings=asdict(self.settings), created_unix=time.time())
        self.save()
        return self.data['calibration']

    def rectification_quality(self, matrices, cancel_event=None):
        """Measure vertical epipolar residual on actual committed checkerboard corners."""
        residuals, accepted, rejected = [], [], []
        for pair in self.data['pairs']:
            check_cancelled(cancel_event)
            rectified = []
            for side in ('left', 'right'):
                image = cv2.imread(str(self.root / pair[side]), cv2.IMREAD_GRAYSCALE)
                if image is None:
                    raise ValueError('Committed calibration image missing/unreadable; restore dataset before solving')
                quality, _ = inspect_board(image, self.settings, include_corners=True)
                if not quality['found']:
                    break
                points = np.asarray(quality['corners_px'], dtype=np.float64).reshape(-1, 1, 2)
                rectified.append(cv2.undistortPoints(points, matrices['K_' + side],
                    matrices['D_' + side], R=matrices['R_' + side], P=matrices['P_' + side])[:, 0, :])
            if len(rectified) != 2:
                rejected.append(dict(pair=pair['id'], reason='Complete checkerboard could not be redetected'))
                continue
            vertical = rectified[0][:, 1] - rectified[1][:, 1]
            if not np.isfinite(vertical).all():
                raise ValueError('Rectification produced invalid corner geometry')
            residuals.extend(vertical.tolist())
            accepted.append(pair['id'])
        if not residuals:
            raise ValueError('No corresponding checkerboard corners for rectification validation')
        values = np.asarray(residuals)
        return dict(rms_vertical_error_px=float(np.sqrt(np.mean(values**2))),
                    p95_vertical_error_px=float(np.percentile(np.abs(values), 95)),
                    maximum_vertical_error_px=float(np.max(np.abs(values))),
                    corresponding_corners=len(values), accepted_pairs=accepted, rejected_pairs=rejected,
                    evidence='measured on committed dataset; not an independent physical depth validation')
