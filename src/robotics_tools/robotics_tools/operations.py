"""Persistent, non-actuating operator evidence, readiness and bounded session records.

These records support commissioning; they never replace the native controller
profile, grant operator authority, clear a latch, or enable actuator output.
"""
from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import tempfile
import threading
import time
import uuid
import zipfile


EVIDENCE_KINDS = (
    "automatically_acquired", "manually_measured", "independently_verified_hardware",
    "recorded_physical", "simulated", "unverified_assumption", "outstanding_physical",
)

# Each entry is a discoverable acquisition/measurement workflow, not a checkbox
# that a software installation can use to certify flight safety.
EVIDENCE_FIELDS = {
    "camera_identity": "Inventory persistent /dev/v4l/by-id or by-path names; cover one lens at a time to confirm left/right ordering.",
    "stereo_calibration": "Capture diverse stationary checkerboard poses with both previews; measure printed square width in metres and inspect accepted calibration.",
    "stereo_baseline": "Measure lens-centre separation in metres (historical reference 0.0565 m); compare with estimated stereo translation, never substitute it.",
    "camera_mount": "Measure left optical camera to body translation (metres) and rotation (radians), with body x forward/y left/z up; verify transformed reference motion.",
    "stereo_timing": "Measure pair receipt skew, frame age, dropouts and rates under load; host receipt timing does not prove exposure synchronization.",
    "depth_validation": "Place a textured target at an independently measured distance; inspect metric depth and record expected/measured values and valid coverage.",
    "imu_axes_scale_bias": "Use stationary samples and independently measured rotations to verify controller-to-body orientation, SI scales and bias.",
    "imu_timing_covariance": "Measure serial latency, timestamp uncertainty and stationary/motion covariance; reject nonfinite or negative variance.",
    "localization_motion": "With output inhibited, move along measured body axes; compare position, velocity, attitude, drift and reset/loss reporting.",
    "controller_identity": "Read API, variant, firmware version, board ID and UID through the read-only inventory; compare with physical board markings.",
    "controller_compatibility": "Match installed firmware packets and channel/mode configuration to the native Cleanflight commissioning profile; an MSP ACK is not physical execution.",
    "range_sensor": "Identify the installed analog-to-digital acquisition path and measure voltage/distance/latency against references. Pi GPIO cannot directly measure analog voltage.",
    "stereo_ground": "With output absent/inhibited, inspect the stereo ground plane, body-origin clearance, support, uncertainty and freshness. Verify against physical grounded observation; unavailable ground must inhibit grounded disarm/takeoff confirmation.",
    "battery_power": "Measure regulated supply under simultaneous camera/CPU load; validate aircraft VBAT scaling separately from UPS cell voltage.",
    "platform_health": "Observe CPU temperature, throttling/undervoltage flags, USB stability, memory and storage under representative workload; unavailable flags remain unverified.",
    "network_reliability": "Measure authenticated telemetry age and loss/reconnect behavior under representative Wi-Fi load with output inhibited.",
    "pointing_reference": "Preview the laptop webcam; capture known reference directions and measure confidence and repeatability; repeat after changing camera or operator geometry.",
    "independent_recovery": "Record separately supervised serial/process/operator-loss tests and independent pilot recovery for the exact installed receiver/firmware configuration.",
    "flight_envelope": "Measure vehicle clearance, braking, latency, limits and launch/landing volume; forward cameras do not observe the surrounding turning/braking volume.",
    "motor_configuration": "Under separate supervised propeller-free authorization verify motor order/direction, ESC configuration, AUX arming and ANGLE mode.",
    "ground_landing": "Verify range/state ground dwell, landing progress, timeout and grounded disarm against physical observation under supervised commissioning.",
    "native_pi_runtime": "Retain native Ubuntu 24.04 ARM64 build revision and measured runtime diagnostics; AMD64/emulated tests do not establish Pi performance.",
}

MODES = ("development", "simulation", "calibration", "diagnostics", "integrated", "bench", "commissioning", "controlled_testing", "physical", "autonomous")
_PHYSICAL_FIELDS = tuple(key for key in EVIDENCE_FIELDS if key != "range_sensor")
_MODE_FIELDS = {
    "development": (), "simulation": (),
    "calibration": ("camera_identity", "stereo_timing"),
    "diagnostics": ("camera_identity", "stereo_calibration"),
    "integrated": ("camera_identity", "stereo_calibration", "controller_identity"),
    "bench": ("camera_identity", "stereo_calibration", "camera_mount", "controller_identity", "controller_compatibility"),
    "commissioning": ("camera_identity", "stereo_calibration", "controller_identity"),
    "controlled_testing": tuple(key for key in _PHYSICAL_FIELDS if key != "pointing_reference"),
    "physical": _PHYSICAL_FIELDS, "autonomous": _PHYSICAL_FIELDS,
}
_LIVE = {
    "diagnostic_state_isolated": ("perception", "Start calibrated diagnostics; its state, clouds and ground outputs must use diagnostics topics, without production state or actuator authority."),
    "telemetry_fresh": ("controller", "Inspect connected controller telemetry, firmware compatibility and message age."),
    "localization_valid": ("localization", "Check calibrated frames, state covariance, reference motion and update age."),
    "perception_valid": ("perception", "Check both cameras, texture, calibration compatibility, paired frame age and depth coverage."),
    "operator_authorized": ("operator", "Establish the authenticated operator session and separately verify required pilot authority."),
    "actuator_inhibited": ("controller", "Keep physical output disabled during diagnostics, calibration and bench work."),
}
_LIVE_MODES = {
    "development": (), "simulation": (), "calibration": ("actuator_inhibited",),
    "diagnostics": ("diagnostic_state_isolated", "perception_valid"),
    "integrated": ("diagnostic_state_isolated", "telemetry_fresh", "perception_valid"),
    "bench": ("actuator_inhibited", "telemetry_fresh"),
    "commissioning": ("actuator_inhibited", "telemetry_fresh"),
    "controlled_testing": ("telemetry_fresh", "localization_valid", "perception_valid", "operator_authorized"),
    "physical": ("telemetry_fresh", "localization_valid", "perception_valid", "operator_authorized"),
    "autonomous": ("telemetry_fresh", "localization_valid", "perception_valid", "operator_authorized"),
}


def _utc(timestamp=None):
    return datetime.fromtimestamp(time.time() if timestamp is None else timestamp, timezone.utc).isoformat()


def _json(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, ensure_ascii=False, indent=2)


def _reject_json_constant(value):
    raise ValueError(f"nonfinite JSON value: {value}")


def _text(value, name, maximum=4096):
    if not isinstance(value, str) or not value.strip() or len(value) > maximum or "\x00" in value:
        raise ValueError(f"{name} must contain 1..{maximum} characters")
    return value


def _atomic_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(prefix=".pending-", dir=path.parent)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            stream.write(_json(value))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def file_revision(path):
    """Content revision; do not call on operator keys or secret-containing files."""
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(65536), b""):
            digest.update(chunk)
    return digest.hexdigest()


class OperationsStore:
    """Keep supplemental evidence and redacted operational records in persistent data.

    The caller owns slow I/O scheduling; no operation belongs in a native control
    callback. Bounds apply to records generated by this service, never calibration
    datasets or the authoritative commissioning profile.
    """

    def __init__(self, root, *, max_sessions=20, max_events=2000):
        self.root = Path(root)
        if type(max_sessions) is not int or type(max_events) is not int or not 1 <= max_sessions <= 1000 or not 1 <= max_events <= 2000:
            raise ValueError("invalid session retention bounds")
        self.max_sessions, self.max_events = max_sessions, max_events
        self._lock = threading.RLock()

    def _read(self, path, default):
        if not path.exists():
            return default
        if path.stat().st_size > 16 * 1024 * 1024:
            raise ValueError("operational record exceeds supported size; preserve it and inspect externally")
        try:
            return json.loads(path.read_text(encoding="utf-8"), parse_constant=_reject_json_constant)
        except (OSError, ValueError) as error:
            raise ValueError(f"Cannot read {path.name}; preserve file and restore a validated copy: {error}") from error

    def evidence(self):
        with self._lock:
            data = self._read(self.root / "evidence.json", {"schema": 1, "records": {}})
            if not isinstance(data, dict) or data.get("schema") != 1 or not isinstance(data.get("records"), dict):
                raise ValueError("unsupported evidence schema; preserve file before migration")
            return data

    def record_evidence(self, condition, value, *, kind, note, config_revision="",
                        calibration_revision="", observed_at=None):
        if condition not in EVIDENCE_FIELDS:
            raise ValueError("unknown evidence condition")
        if kind not in EVIDENCE_KINDS:
            raise ValueError("unknown evidence classification")
        _text(note, "measurement/procedure note")
        encoded = _json(value)
        if len(encoded.encode("utf-8")) > 16384:
            raise ValueError("evidence value too large; record a procedure/result reference")
        now = time.time()
        timestamp = now if observed_at is None else observed_at
        if isinstance(timestamp, bool) or not isinstance(timestamp, (float, int)) or not math.isfinite(timestamp) or timestamp <= 0 or timestamp > now + 5:
            raise ValueError("observed_at must be a finite past Unix timestamp")
        for revision in (config_revision, calibration_revision):
            if not isinstance(revision, str) or len(revision) > 256:
                raise ValueError("invalid evidence revision")
        record = {"condition": condition, "value": value, "kind": kind, "note": note,
                  "observed_at": timestamp, "timestamp": _utc(timestamp), "recorded_at": _utc(),
                  "config_revision": config_revision, "calibration_revision": calibration_revision,
                  "authority": "supplemental evidence; does not authorize actuator output"}
        with self._lock:
            data = self.evidence()
            previous = data["records"].get(condition, {}).get("history", [])
            prior = data["records"].get(condition)
            if prior:
                previous = [*previous, {key: item for key, item in prior.items() if key != "history"}][-8:]
            record["history"] = previous
            data["records"][condition] = record
            _atomic_json(self.root / "evidence.json", data)
        return record

    def preserve_configuration_evidence(self, previous, current, conditions):
        """Rebind only unchanged capabilities; never change kind/value/observation time."""
        if previous == current:
            return
        with self._lock:
            data = self.evidence()
            changed = False
            for condition in conditions:
                record = data['records'].get(condition)
                if record and record.get('config_revision') == previous:
                    record.setdefault('configuration_migrations', []).append({
                        'previous': previous, 'current': current, 'at': _utc(),
                        'reason': 'Relevant capability configuration unchanged'})
                    record['configuration_migrations'] = record['configuration_migrations'][-20:]
                    record['config_revision'] = current
                    changed = True
            if changed:
                _atomic_json(self.root / 'evidence.json', data)

    def readiness(self, mode, observations=None, *, config_revision="", calibration_revision="",
                  now=None, observation_max_age_s=0.5, evidence_max_age_s=30 * 86400):
        if mode not in MODES:
            raise ValueError("unknown operational mode")
        now = time.time() if now is None else now
        if (isinstance(now, bool) or not isinstance(now, (float, int)) or not math.isfinite(now) or
                not all(isinstance(value, (float, int)) and not isinstance(value, bool) and
                        math.isfinite(value) and value > 0
                        for value in (observation_max_age_s, evidence_max_age_s))):
            raise ValueError("invalid readiness time/freshness bounds")
        observations = observations or {}
        records = self.evidence()["records"]
        checks = []

        def check(condition, result, evidence, age, subsystem, reason, action, classification):
            checks.append({"condition": condition, "mode": mode, "result": result,
                           "evidence": evidence, "evidence_age_s": age,
                           "subsystem": subsystem, "reason": reason,
                           "corrective_action": action, "classification": classification})

        for condition in _MODE_FIELDS[mode]:
            record = records.get(condition)
            result, reason, age = "UNVERIFIED", "No recorded measurement or verification", None
            classification = "outstanding physical verification"
            if record:
                age = now - record["observed_at"]
                if age < -5 or age > evidence_max_age_s:
                    reason = "Evidence is stale or has an invalid future timestamp"
                elif (config_revision and record["config_revision"] != config_revision) or (calibration_revision and record["calibration_revision"] != calibration_revision):
                    reason, classification = "Evidence belongs to a different configuration/calibration revision", "configuration problem"
                elif record["kind"] in ("unverified_assumption", "outstanding_physical"):
                    reason = "Evidence explicitly remains unverified"
                elif record["kind"] == "simulated" and mode != "simulation":
                    reason = "Simulated evidence does not verify installed physical hardware"
                elif record["value"] is False:
                    result, reason = "FAIL", "Recorded verification failed"
                elif record["kind"] == "manually_measured":
                    reason = "Measurement recorded; compatibility and physical acceptance need independent verification"
                else:
                    result, reason = "PASS", "Recorded evidence available; native safety gates remain authoritative"
            check(condition, result, record, age, "commissioning", reason,
                  EVIDENCE_FIELDS[condition], classification)

        for condition in _LIVE_MODES[mode]:
            subsystem, action = _LIVE[condition]
            observation = observations.get(condition)
            result, reason, age = "UNVERIFIED", "Current production observation unavailable", None
            if isinstance(observation, dict):
                timestamp = observation.get("observed_at")
                value = observation.get("value")
                if isinstance(timestamp, (float, int)) and not isinstance(timestamp, bool) and math.isfinite(timestamp):
                    age = now - timestamp
                    if age < -0.05 or age > observation_max_age_s:
                        result, reason = "FAIL", "Production observation stale or future-dated"
                    elif observation.get("kind") != "automatically_acquired" or not observation.get("source"):
                        reason = "Live status requires a named production observation source"
                    elif mode != "simulation" and observation.get("simulated", False):
                        reason = "Simulated observation does not verify hardware"
                    elif type(value) is bool:
                        result = "PASS" if value else "FAIL"
                        reason = "Fresh production observation" if value else "Production condition is not satisfied"
            check(condition, result, observation, age, subsystem, reason, action,
                  "configuration problem" if condition == "actuator_inhibited" else "outstanding physical verification")

        if mode in ("physical", "controlled_testing", "autonomous"):
            inhibited = observations.get("actuator_inhibited", {})
            is_inhibited = isinstance(inhibited, dict) and inhibited.get("value") is True
            check("physical_authorization", "BLOCKED" if is_inhibited else "UNVERIFIED",
                  inhibited, None, "controller",
                  "Actuator backend is implemented and intentionally inhibited" if is_inhibited else "Supplemental evidence does not establish physical authorization",
                  "Use authoritative native controller readiness, commissioned firmware and separately supervised physical authorization; this workflow never enables output.",
                  "outstanding physical verification")
        elif not checks:
            check("physical_evidence", "NOT_APPLICABLE", None, None, "commissioning",
                  "Physical commissioning does not gate this software-only mode",
                  "Keep simulated and physical evidence separate", "outstanding physical verification")
        order = ("FAIL", "BLOCKED", "UNVERIFIED", "PASS", "NOT_APPLICABLE")
        overall = next(result for result in order if any(item["result"] == result for item in checks))
        return {"mode": mode, "result": overall, "timestamp": _utc(now), "checks": checks,
                "flight_ready": False, "authority": "advisory evidence readiness; native controller safety remains authoritative"}

    def _session_path(self, session):
        if not isinstance(session, str) or not re.fullmatch(r"[0-9a-f]{32}", session):
            raise ValueError("invalid session identifier")
        return self.root / "sessions" / (session + ".json")

    def start_session(self, revisions=None):
        # Restrict metadata to revision identifiers: never collect key files or
        # complete arbitrary configuration/log trees in diagnostic exports.
        revisions = revisions or {}
        if not isinstance(revisions, dict) or any(key not in ("source", "image", "configuration", "calibration", "commissioning") for key in revisions):
            raise ValueError("unsupported session revision field")
        if any(not isinstance(value, str) or len(value) > 256 for value in revisions.values()):
            raise ValueError("revision identifiers must be short strings")
        session = uuid.uuid4().hex
        with self._lock:
            _atomic_json(self._session_path(session), {"schema": 1, "session": session,
                         "started_at": _utc(), "revisions": revisions, "events": [], "discarded_events": 0})
            paths = sorted((self.root / "sessions").glob("*.json"), key=lambda path: path.stat().st_mtime)
            for path in paths[:-self.max_sessions]:
                path.unlink()
        return session

    def log_event(self, session, subsystem, state, reason, guidance="", classification="observed"):
        if classification not in ("requested", "acknowledged", "inferred", "observed", "simulated", "unavailable", "physically_verified"):
            raise ValueError("unknown event classification")
        for name, value in (("subsystem", subsystem), ("state", state)):
            _text(value, name, 128)
        _text(reason, "reason", 2048)
        if not isinstance(guidance, str) or len(guidance) > 2048:
            raise ValueError("invalid corrective guidance")
        event = {"timestamp": _utc(), "subsystem": subsystem, "state": state,
                 "reason": reason, "corrective_action": guidance, "classification": classification}
        with self._lock:
            path = self._session_path(session)
            data = self._read(path, None)
            if data is None:
                raise ValueError("session unavailable or expired by retention policy")
            data["events"].append(event)
            excess = max(0, len(data["events"]) - self.max_events)
            if excess:
                data["events"] = data["events"][excess:]
                data["discarded_events"] += excess
            _atomic_json(path, data)
        return event

    def sessions(self):
        with self._lock:
            paths = sorted((self.root / "sessions").glob("*.json"), key=lambda path: path.stat().st_mtime, reverse=True)
            return [self._read(path, None) for path in paths[:self.max_sessions]]

    def export_session(self, session, destination):
        with self._lock:
            data = self._read(self._session_path(session), None)
            if data is None:
                raise ValueError("session unavailable or expired by retention policy")
            destination = Path(destination)
            if destination.exists():
                raise ValueError("export destination already exists; choose a new file")
            destination.parent.mkdir(parents=True, exist_ok=True)
            with zipfile.ZipFile(destination, "x", compression=zipfile.ZIP_DEFLATED) as archive:
                archive.writestr("session.json", _json(data))
                archive.writestr("evidence.json", _json(self.evidence()))
                archive.writestr("README.txt", "Supplemental operator evidence. Native safety gates remain authoritative. No flight authorization is granted.\n")
        return str(destination)
