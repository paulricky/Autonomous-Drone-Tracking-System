"""Recoverable calibration workflows using explicitly synthetic projected checkerboards."""

import csv
import json
import os
from pathlib import Path
import sys
import threading
import time

import cv2
import numpy as np
import pytest

from robotics_tools.perception.calibration_session import (
    CalibrationDataset, CaptureSettings, inspect_board, validate_acquisition)


def settings(**kwargs):
    return CaptureSettings('/dev/v4l/by-path/usb-0:1.0-left', '/dev/v4l/by-path/usb-0:1.2-right',
                           columns=7, rows=5, required_count=12, minimum_pose_distance=.003, **kwargs)


def acquisition(config):
    return {key: str(value) for key, value in dict(left_camera_id=config.left_camera_id,
        right_camera_id=config.right_camera_id, width=config.width, height=config.height,
        fps=config.fps, pixel_format=config.pixel_format).items()}


def render_checkerboard(index=0):
    """Project a known 40mm-square planar board into a synthetic 56.5mm stereo rig."""
    board = np.empty((300, 400), dtype=np.uint8)
    for y in range(6):
        for x in range(8):
            board[y*50:(y+1)*50, x*50:(x+1)*50] = 240 if (x+y) % 2 else 15
    intrinsic = np.array([[500., 0, 319.5], [0, 500., 239.5], [0, 0, 1.]])
    corners = np.array([[0, 0, 0], [.32, 0, 0], [.32, .24, 0], [0, .24, 0]], dtype=np.float32)
    source = np.array([[0, 0], [399, 0], [399, 299], [0, 299]], dtype=np.float32)
    rotation = np.array([.12*(index % 3-1), .16*(index % 4-1), .04*(index % 5-2)])
    translation = np.array([-.16+.025*(index % 3-1), -.12+.02*(index % 4-1), .75+.04*(index % 4)])
    images = []
    for eye in (0, 1):
        shift = translation - np.array([eye*.0565, 0, 0])
        pixels, _ = cv2.projectPoints(corners, rotation, shift, intrinsic, None)
        images.append(cv2.warpPerspective(board, cv2.getPerspectiveTransform(source, pixels[:, 0, :]),
                                          (640, 480), borderValue=180))
    return images


def populate(dataset):
    dataset.set_state('capturing')
    for index in range(dataset.settings.required_count):
        quality = dataset.capture(*render_checkerboard(index), 1+index, 1.001+index,
                                  acquisition=acquisition(dataset.settings))
        assert quality['accepted'], quality['reasons']


def test_live_quality_pairing_repetition_and_capture_binding(tmp_path):
    config = settings()
    dataset = CalibrationDataset(tmp_path, config)
    left, right = render_checkerboard()
    info, overlay = inspect_board(left, config)
    assert info['found'] and not info['reasons']
    assert info['coverage'] > .04 and info['sharpness'] > 40
    assert overlay.shape == (480, 640, 3)
    blurred = cv2.GaussianBlur(left, (41, 41), 8)
    assert any('blurred' in reason for reason in inspect_board(blurred, config)[0]['reasons'])
    assert any('clipped' in reason for reason in inspect_board(np.full_like(left, 255), config)[0]['reasons'])
    quality, _, _ = dataset.assess(left, right, 1., 1.1)
    assert not quality['accepted'] and any('skew' in reason for reason in quality['reasons'])
    dataset.set_state('capturing')
    with pytest.raises(ValueError, match='acquisition metadata'):
        dataset.capture(left, right, 1., 1.001)
    assert dataset.capture(left, right, 1., 1.001, acquisition=acquisition(config))['accepted']
    repeated = dataset.capture(left, right, 2., 2.001, acquisition=acquisition(config))
    assert not repeated['accepted'] and any('Repetitive' in reason for reason in repeated['reasons'])
    for key in ('left_camera_id', 'right_camera_id', 'width', 'height', 'fps', 'pixel_format'):
        changed = {**acquisition(config), key: 'wrong'}
        with pytest.raises(ValueError, match='acquisition'):
            validate_acquisition(config, changed)


def test_pause_cancel_restart_inspection_delete_replacement_and_orphan_preservation(tmp_path):
    dataset = CalibrationDataset(tmp_path, settings())
    dataset.set_state('capturing')
    dataset.capture(*render_checkerboard(), 1., 1.001, acquisition=acquisition(dataset.settings))
    pair = dataset.data['pairs'][0]
    first_revision = dataset.data['revision']
    dataset.set_state('paused')
    with pytest.raises(ValueError, match='Resume'):
        dataset.capture(*render_checkerboard(1), 2., 2.001, acquisition=acquisition(dataset.settings))
    dataset.set_state('cancelled')
    (tmp_path / 'left_orphan.png').write_bytes(b'interrupted uncommitted capture')
    recovered = CalibrationDataset(tmp_path)
    assert recovered.data['state'] == 'cancelled' and len(recovered.data['pairs']) == 1
    assert cv2.imread(str(tmp_path / pair['left'])) is not None
    recovered.delete(pair['id'])
    assert not (tmp_path / pair['left']).exists()
    assert recovered.data['revision'] != first_revision
    recovered.set_state('capturing')
    assert recovered.capture(*render_checkerboard(1), 2., 2.001,
                             acquisition=acquisition(recovered.settings))['accepted']
    assert (tmp_path / 'left_orphan.png').read_bytes() == b'interrupted uncommitted capture'
    assert len(json.loads((tmp_path / 'dataset.json').read_text())['pairs']) == 1


def test_legacy_import_inspects_sources_preserves_originals_and_reports_rejections(tmp_path):
    config = settings()
    left, right = render_checkerboard()
    for number, images in ((0, (left, right)), (1, (np.zeros_like(left), np.zeros_like(right)))):
        for side, image in zip(('left', 'right'), images):
            assert cv2.imwrite(str(tmp_path / f'{side}_{number}.png'), image)
    with (tmp_path / 'manifest.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['pair', 'left_device', 'right_device', 'left_monotonic_s', 'right_monotonic_s', 'delta_s'])
        for number in (0, 1):
            writer.writerow([number, config.left_camera_id, config.right_camera_id, 1+number, 1.001+number, .001])
    originals = {path.name: path.read_bytes() for path in tmp_path.iterdir()}
    with pytest.raises(ValueError, match='explicitly import'):
        CalibrationDataset(tmp_path, config)
    imported = CalibrationDataset.import_legacy(tmp_path, config)
    assert imported.data['legacy_import']['accepted'] == 1
    assert imported.data['legacy_import']['rejected'][0]['pair'] == '1'
    assert 'unverified' in imported.data['legacy_import']['limitations']
    imported.delete('legacy-0')
    assert all((tmp_path / name).read_bytes() == content for name, content in originals.items())


def test_failed_or_missing_solver_output_never_reuses_old_candidate(tmp_path):
    dataset = CalibrationDataset(tmp_path, settings())
    populate(dataset)
    (tmp_path / 'candidate.yaml').write_text('stale output from interrupted solver')
    with pytest.raises(ValueError, match='readable calibration'):
        dataset.calibrate([sys.executable, '-c', 'pass'])
    assert dataset.data['calibration'] is None
    assert len(CalibrationDataset(tmp_path).data['pairs']) == 12


def test_manifest_storage_failure_rolls_back_live_state_and_preserves_captures(tmp_path, monkeypatch):
    dataset = CalibrationDataset(tmp_path, settings())
    dataset.set_state('capturing')
    dataset.capture(*render_checkerboard(), 1., 1.001, acquisition=acquisition(dataset.settings))
    previous = json.loads(dataset.manifest.read_text())

    def interrupted(*args):
        raise OSError('representative storage failure')

    monkeypatch.setattr('robotics_tools.perception.calibration_session.atomic_json', interrupted)
    with pytest.raises(OSError, match='storage failure'):
        dataset.delete(dataset.data['pairs'][0]['id'])
    assert dataset.data == previous
    assert all((tmp_path / pair['left']).is_file() for pair in previous['pairs'])
    assert json.loads(dataset.manifest.read_text()) == previous


def test_missing_pair_can_be_recovered_without_blocking_valid_dataset_records(tmp_path):
    dataset = CalibrationDataset(tmp_path, settings())
    dataset.set_state('capturing')
    for index in range(2):
        dataset.capture(*render_checkerboard(index), 1+index, 1.001+index,
                        acquisition=acquisition(dataset.settings))
    missing, valid = dataset.data['pairs']
    (tmp_path / missing['left']).unlink()
    recovered = CalibrationDataset(tmp_path)
    assert recovered.data['integrity_errors'] == [missing['id']]
    with pytest.raises(ValueError, match='delete and recapture'):
        recovered.calibrate()
    recovered.delete(missing['id'])
    assert not recovered.data['integrity_errors']
    assert recovered.data['pairs'][0]['id'] == valid['id']
    assert (tmp_path / valid['left']).is_file()


def test_rectification_quality_measures_actual_vertical_misalignment(tmp_path):
    dataset = CalibrationDataset(tmp_path, settings())
    dataset.set_state('capturing')
    dataset.capture(*render_checkerboard(), 1., 1.001, acquisition=acquisition(dataset.settings))
    intrinsic = np.array([[500., 0, 319.5], [0, 500., 239.5], [0, 0, 1.]])
    projection = np.column_stack([intrinsic, np.zeros(3)])
    matrices = dict(K_left=intrinsic, K_right=intrinsic, D_left=np.zeros(5), D_right=np.zeros(5),
                    R_left=np.eye(3), R_right=np.eye(3), P_left=projection.copy(), P_right=projection.copy())
    good = dataset.rectification_quality(matrices)
    assert good['rms_vertical_error_px'] < .5
    matrices['P_right'][1, 2] += 4.
    misaligned = dataset.rectification_quality(matrices)
    assert 3.5 < misaligned['rms_vertical_error_px'] < 4.5
    assert misaligned['corresponding_corners'] == 35
    assert misaligned['accepted_pairs'] == [dataset.data['pairs'][0]['id']]


def test_actual_native_solver_persistence_rectification_and_loading(tmp_path):
    executable = os.environ.get('CALIBRATE_STEREO_EXECUTABLE')
    if not executable:
        pytest.skip('Native Jazzy calibrate_stereo executable required')
    dataset = CalibrationDataset(tmp_path, settings(square_m=.04))
    populate(dataset)
    result = dataset.calibrate([executable])
    assert abs(result['baseline_m']-.0565) < .005
    assert result['accepted_pairs'] == 12
    assert result['rectification']['corresponding_corners'] == 12*7*5
    assert result['rectification']['rms_vertical_error_px'] < 1.
    assert result['acquisition_binding'] == 'verified native capture metadata'
    reloaded = CalibrationDataset(tmp_path)
    assert reloaded.data['calibration']['revision'] == result['revision']
    fs = cv2.FileStorage(result['path'], cv2.FILE_STORAGE_READ)
    try:
        assert fs.getNode('calibration_revision').string() == result['revision']
        assert fs.getNode('acquisition_fps').real() == dataset.settings.fps
        assert fs.getNode('pixel_format').string() == 'MJPG'
        assert fs.getNode('left_camera_id').string() == dataset.settings.left_camera_id
    finally:
        fs.release()


def test_cancel_reaps_unresponsive_solver_within_two_seconds_and_preserves_dataset(tmp_path):
    dataset = CalibrationDataset(tmp_path, settings())
    populate(dataset)
    original_ids = [pair['id'] for pair in dataset.data['pairs']]
    pid_file = tmp_path / 'solver.pid'
    script = ('import os,signal,time;from pathlib import Path;'
              'signal.signal(signal.SIGTERM,signal.SIG_IGN);'
              f'Path({str(pid_file)!r}).write_text(str(os.getpid()));time.sleep(60)')
    cancelled = threading.Event()

    def cancel_after_start():
        deadline = time.monotonic() + 1
        while not pid_file.exists() and time.monotonic() < deadline:
            time.sleep(.01)
        cancelled.set()

    canceller = threading.Thread(target=cancel_after_start)
    canceller.start()
    begin = time.monotonic()
    try:
        with pytest.raises(ValueError, match='cancelled'):
            dataset.calibrate([sys.executable, '-c', script], cancel_event=cancelled)
    finally:
        canceller.join(timeout=1)
    assert time.monotonic()-begin < 2
    assert pid_file.exists()
    with pytest.raises(ProcessLookupError):
        os.kill(int(pid_file.read_text()), 0)
    recovered = CalibrationDataset(tmp_path)
    assert [pair['id'] for pair in recovered.data['pairs']] == original_ids
    assert recovered.data['calibration'] is None
    assert not list(tmp_path.glob('stereo_*.yaml'))
