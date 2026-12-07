"""Shared CLI/application pointing reference acquisition against realistic landmarks."""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from robotics_tools.hand_tracking.calibration import PointingReferenceCapture
from robotics_tools.hand_tracking.pointing import PointingEstimator


def hand(direction, timestamp):
    landmarks = np.tile([.45, .45, 0.], (21, 1))
    for i, landmark in enumerate((5, 6, 7, 8)):
        landmarks[landmark] += i * .04 * np.asarray(direction) / [4 / 3, 1, 4 / 3]
    return SimpleNamespace(detected=True, landmarks=landmarks, timestamp=timestamp)


def collect(reference, directions):
    timestamp = 0
    for axis, direction in enumerate(directions):
        reference.begin_axis(axis)
        for _ in range(reference.samples):
            timestamp += .03
            reference.observe(hand(direction, timestamp), (480, 640, 3))


def test_reference_workflow_roundtrip_estimator_consumption_and_expiry(tmp_path, monkeypatch):
    angle = np.deg2rad(20)
    rotation = np.array([[np.cos(angle), -np.sin(angle), 0],
                         [np.sin(angle), np.cos(angle), 0], [0, 0, 1.]])
    reference = PointingReferenceCapture(samples=20)
    collect(reference, rotation.T)
    assert reference.status["ready"]
    assert reference.status["counts"] == [20, 20, 20]
    monkeypatch.setattr("time.time", lambda: 1000.)
    path = tmp_path / "reference.json"
    result = reference.save(path, "measured-map", 1.5, valid_minutes=5)
    assert result["valid_until_unix"] == 1300
    assert np.allclose(np.asarray(result["R_wc"]), rotation.T)
    estimator = PointingEstimator(path, require_current_reference=True)
    assert np.allclose(estimator.update(hand(rotation.T[0], 2)), [1, 0, 0])
    assert json.loads(path.read_text())["sample_count"] == 20
    monkeypatch.setattr("time.time", lambda: 1301.)
    assert estimator.update(hand(rotation.T[0], 3)) is None
    with pytest.raises(ValueError, match="current measured"):
        PointingEstimator(path, require_current_reference=True)


def test_rejects_repeated_frames_lost_hand_and_incompatible_image_shape():
    reference = PointingReferenceCapture(20)
    reference.begin_axis(0)
    state = hand([1, 0, 0], 1)
    reference.observe(state, (480, 640))
    reference.observe(state, (480, 640))
    assert reference.status["counts"] == [1, 0, 0]
    state = hand([1, 0, 0], 2)
    state.detected = False
    reference.observe(state, (480, 640))
    assert "No usable" in reference.status["message"]
    assert reference.status["counts"] == [1, 0, 0]
    with pytest.raises(ValueError, match="aspect ratio"):
        reference.observe(hand([1, 0, 0], 3), (720, 1280))
    reference.begin_axis(0)
    assert reference.status["counts"] == [0, 0, 0]


def test_bad_axes_missing_axes_and_uncertainty_do_not_overwrite_reference(tmp_path):
    path = tmp_path / "reference.json"
    path.write_text("existing reference")
    reference = PointingReferenceCapture(20)
    with pytest.raises(ValueError, match="all three"):
        reference.save(path, "measured-map", 2)
    collect(reference, [[1, 0, 0]] * 3)
    with pytest.raises(ValueError, match="not independent"):
        reference.save(path, "measured-map", 2)
    assert path.read_text() == "existing reference"
    for axis in (-1, 3, True):
        with pytest.raises(ValueError, match="axis"):
            reference.begin_axis(axis)
    with pytest.raises(ValueError, match="uncertainty"):
        reference.save(path, "measured-map", float("nan"))


def test_atomic_reference_save_preserves_previous_record_on_interruption(tmp_path, monkeypatch):
    reference = PointingReferenceCapture(20)
    collect(reference, np.eye(3))
    path = tmp_path / "reference.json"
    path.write_text("old record")

    def interrupted(*args):
        raise OSError("representative storage failure")

    monkeypatch.setattr("robotics_tools.hand_tracking.calibration.os.replace", interrupted)
    with pytest.raises(OSError, match="storage failure"):
        reference.save(path, "measured-map", 2)
    assert path.read_text() == "old record"
    assert list(tmp_path.iterdir()) == [path]
