"""Persisted hand workspace calibration with actionable missing-data errors."""

from __future__ import annotations
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import tempfile
import time
import numpy as np

from .pointing import index_finger_axis


class HandCalibrationError(RuntimeError):
    pass


@dataclass(slots=True)
class HandCalibration:
    neutral: list[float]
    left: list[float]
    right: list[float]
    up: list[float]
    down: list[float]
    forward_scale: float
    backward_scale: float
    wrist_neutral: float = 0.0
    wrist_range: float = 1.0

    def __post_init__(self) -> None:
        for name in ("neutral", "left", "right", "up", "down"):
            value = np.asarray(getattr(self, name), dtype=float)
            if value.shape != (2,) or not np.all(np.isfinite(value)):
                raise HandCalibrationError(f"{name} must contain two finite normalized coordinates")
        if self.forward_scale <= self.backward_scale:
            raise HandCalibrationError("forward_scale must be greater than backward_scale")

    def save(self, path: str | Path) -> None:
        output = Path(path)
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("w", encoding="utf-8") as stream:
            json.dump(asdict(self), stream, indent=2)

    @classmethod
    def load(cls, path: str | Path) -> "HandCalibration":
        calibration_path = Path(path)
        if not calibration_path.is_file():
            raise HandCalibrationError(
                "Hand calibration data not found.\n\nRun:\n\npython scripts/calibrate_hand.py")
        try:
            with calibration_path.open("r", encoding="utf-8") as stream:
                return cls(**json.load(stream))
        except (OSError, json.JSONDecodeError, TypeError, KeyError) as exc:
            raise HandCalibrationError(f"Invalid hand calibration file: {calibration_path}: {exc}") from exc


def default_calibration() -> HandCalibration:
    """Conservative normalized defaults for mock/tests, not a user calibration."""
    return HandCalibration([0.5, 0.5], [0.2, 0.5], [0.8, 0.5],
                           [0.5, 0.2], [0.5, 0.8], 0.28, 0.10)


class PointingReferenceCapture:
    """Collect measured map-axis observations from the application's existing webcam."""

    def __init__(self, samples=30):
        if type(samples) is not int or not 20 <= samples <= 300:
            raise ValueError("20-300 samples per measured axis required")
        self.samples = samples
        self.observations = {}
        self.collecting = None
        self.scale = None
        self.last_timestamp = None
        self.message = "Point along measured map +X/+Y/+Z and begin the corresponding axis"

    @property
    def status(self):
        counts = [len(self.observations.get(i, [])) for i in range(3)]
        return dict(counts=counts, samples=self.samples, collecting=self.collecting,
                    ready=all(count >= self.samples for count in counts), message=self.message)

    def begin_axis(self, axis):
        if type(axis) is not int or axis not in (0, 1, 2):
            raise ValueError("axis must be 0 (+X), 1 (+Y), or 2 (+Z)")
        self.collecting = axis
        self.observations[axis] = []
        self.message = f"Collecting measured +{'XYZ'[axis]}: keep the index finger straight"
        return self.status

    def observe(self, hand, image_shape):
        if len(image_shape) < 2 or image_shape[0] <= 0 or image_shape[1] <= 0:
            raise ValueError("valid webcam image height and width required")
        aspect = image_shape[1] / image_shape[0]
        scale = np.array([aspect, 1., aspect])
        if self.scale is not None and not np.allclose(scale, self.scale):
            raise ValueError("webcam aspect ratio changed; restart reference acquisition")
        if self.collecting is None:
            return self.status
        if not np.isfinite(hand.timestamp) or (self.last_timestamp is not None and hand.timestamp <= self.last_timestamp):
            self.message = "Waiting for a new webcam observation"
            return self.status
        self.last_timestamp = hand.timestamp
        observation = index_finger_axis(hand, scale)
        if observation is None:
            self.message = "No usable straight index finger; show the complete hand and straighten the finger"
            return self.status
        self.scale = scale
        self.observations[self.collecting].append(observation[0].copy())
        if len(self.observations[self.collecting]) >= self.samples:
            self.message = f"Measured +{'XYZ'[self.collecting]} captured; collect the other axes or save"
            self.collecting = None
        return self.status

    def save(self, path, frame_id, reference_error_deg, valid_minutes=30, samples=None):
        required = self.samples if samples is None else samples
        if type(required) is not int or not 20 <= required <= 300:
            raise ValueError("20-300 samples per measured axis required")
        if not isinstance(frame_id, str) or not frame_id.strip() or len(frame_id) > 128:
            raise ValueError("commissioned Pi reference frame identifier required")
        if (not np.isfinite(reference_error_deg) or not 0 < reference_error_deg < 15 or
                not np.isfinite(valid_minutes) or not 1 <= valid_minutes <= 120):
            raise ValueError("positive measured alignment uncertainty below 15 degrees and 1-120 minute validity required")
        if self.scale is None or any(len(self.observations.get(i, [])) < required for i in range(3)):
            raise ValueError("capture the required samples along all three measured map axes before saving")
        observed = np.stack([np.mean(self.observations[i], axis=0) for i in range(3)], axis=1)
        norms = np.linalg.norm(observed, axis=0)
        if np.min(norms) < .5:
            raise ValueError("inconsistent pointing directions; repeat all measured axes")
        observed /= norms
        u, singular, vh = np.linalg.svd(observed.T)
        if np.min(singular) < .5:
            raise ValueError("measured axes are not independent; repeat three distinct map axes")
        correction = np.eye(3)
        correction[2, 2] = np.linalg.det(u @ vh)
        rotation = u @ correction @ vh
        error = np.arccos(np.clip(np.diag(rotation @ observed), -1, 1))
        all_errors = []
        for i in range(3):
            transformed = np.asarray(self.observations[i]) @ rotation.T
            all_errors.extend(np.arccos(np.clip(transformed[:, i], -1, 1)))
        uncertainty = float(np.sqrt(np.mean(np.square(all_errors)) + np.deg2rad(reference_error_deg)**2))
        if np.max(error) > np.deg2rad(15) or uncertainty >= np.deg2rad(15):
            raise ValueError("reference residual or combined uncertainty exceeds 15 degrees; repeat measured directions")
        result = dict(frame_id=frame_id.strip(), R_wc=rotation.tolist(),
                      landmark_axis_scale=self.scale.tolist(), max_residual_rad=float(max(error)),
                      angular_std_rad=uncertainty, valid_until_unix=time.time() + valid_minutes * 60,
                      sample_count=required, date=time.strftime("%Y-%m-%d"))
        output = Path(path)
        output.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=output.parent,
                                             prefix=output.name + ".", delete=False) as stream:
                temporary = Path(stream.name)
                json.dump(result, stream, indent=2, allow_nan=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, output)
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()
        self.message = f"Saved current measured pointing reference to {output}"
        return result

