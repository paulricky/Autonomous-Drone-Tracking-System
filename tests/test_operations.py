"""Operational evidence exercises real persistence without granting propulsion."""
import json
import time
import zipfile

import pytest

from robotics_tools.operations import OperationsStore, EVIDENCE_FIELDS, file_revision


def test_evidence_survives_restart_tracks_revisions_and_preserves_previous(tmp_path):
    store = OperationsStore(tmp_path)
    now = time.time()
    store.record_evidence("stereo_baseline", .0565, kind="manually_measured",
                          note="Measured lens centres with ruler", config_revision="c1", observed_at=now)
    store.record_evidence("stereo_baseline", .0566, kind="manually_measured",
                          note="Repeated physical ruler measurement", config_revision="c1", observed_at=now)
    loaded = OperationsStore(tmp_path).evidence()["records"]["stereo_baseline"]
    assert loaded["value"] == .0566
    assert loaded["history"][0]["value"] == .0565
    assert loaded["config_revision"] == "c1"
    assert "does not authorize" in loaded["authority"]


def test_evidence_missing_invalid_future_and_corrupt_never_silently_reset(tmp_path):
    store = OperationsStore(tmp_path)
    with pytest.raises(ValueError, match="condition"):
        store.record_evidence("no", True, kind="simulated", note="A recorded simulated input")
    with pytest.raises(ValueError, match="finite past"):
        store.record_evidence("camera_identity", True, kind="simulated", note="A recorded simulated input", observed_at=time.time() + 60)
    with pytest.raises(ValueError):
        store.record_evidence("stereo_baseline", float("nan"), kind="manually_measured", note="Invalid value")
    (tmp_path / "evidence.json").write_text("{partial")
    with pytest.raises(ValueError, match="preserve"):
        store.evidence()
    assert (tmp_path / "evidence.json").read_text() == "{partial"


def observation(value, timestamp):
    return {"value": value, "observed_at": timestamp, "kind": "automatically_acquired", "source": "flight/status"}


def test_mode_readiness_separates_stale_simulated_configuration_and_inhibition(tmp_path):
    store = OperationsStore(tmp_path)
    now = time.time()
    assert store.readiness("development")["result"] == "NOT_APPLICABLE"
    store.record_evidence("camera_identity", True, kind="recorded_physical", note="Covered lenses and matched persistent identities", config_revision="c1", observed_at=now)
    store.record_evidence("stereo_timing", True, kind="simulated", note="Simulated timing fixture", config_revision="c1", observed_at=now)
    live = {"actuator_inhibited": observation(True, now)}
    report = store.readiness("calibration", live, config_revision="c1", now=now)
    conditions = {item["condition"]: item for item in report["checks"]}
    assert conditions["camera_identity"]["result"] == "PASS"
    assert conditions["stereo_timing"]["result"] == "UNVERIFIED"
    assert conditions["actuator_inhibited"]["result"] == "PASS"
    assert all(item["corrective_action"] and item["classification"] for item in report["checks"])
    changed = store.readiness("calibration", live, config_revision="c2", now=now)
    assert "different configuration" in changed["checks"][0]["reason"]
    stale = store.readiness("calibration", live, now=now + 1)
    assert stale["result"] == "FAIL"
    assert stale["checks"][-1]["evidence_age_s"] == pytest.approx(1)
    physical = store.readiness("physical", live, now=now)
    assert not physical["flight_ready"]
    assert physical["result"] == "BLOCKED"
    assert "implemented and intentionally inhibited" in physical["checks"][-1]["reason"]


def test_forged_unavailable_or_false_live_observations_are_not_valid(tmp_path):
    store = OperationsStore(tmp_path)
    now = time.time()
    for observation_value, expected in ((True, "UNVERIFIED"), ({"value": True, "observed_at": now}, "UNVERIFIED"),
                                        (observation(False, now), "FAIL"), (observation(True, now + 2), "FAIL")):
        result = store.readiness("calibration", {"actuator_inhibited": observation_value}, now=now)
        assert result["checks"][-1]["result"] == expected
    simulated = observation(True, now)
    simulated["simulated"] = True
    assert store.readiness("calibration", {"actuator_inhibited": simulated}, now=now)["checks"][-1]["result"] == "UNVERIFIED"
    for key in ("observation_max_age_s", "evidence_max_age_s"):
        for value in (float("nan"), float("inf"), True, -1):
            with pytest.raises(ValueError, match="freshness"):
                store.readiness("calibration", **{key: value})


def test_physical_evidence_expiration_and_measurement_review(tmp_path):
    store = OperationsStore(tmp_path)
    now = time.time()
    store.record_evidence("camera_identity", True, kind="recorded_physical", note="Recorded physical identification", observed_at=now - 100)
    result = store.readiness("calibration", now=now, evidence_max_age_s=5)
    assert "stale" in result["checks"][0]["reason"]
    store.record_evidence("camera_identity", True, kind="manually_measured", note="Manual identity entry requires review", observed_at=now)
    assert store.readiness("calibration", now=now)["checks"][0]["result"] == "UNVERIFIED"


def test_session_history_bounds_restart_export_and_path_validation(tmp_path):
    store = OperationsStore(tmp_path / "records", max_sessions=2, max_events=2)
    first = store.start_session({"source": "commit", "calibration": "measurement"})
    for number in range(4):
        store.log_event(first, "perception", "stale", str(number), "Check frame acquisition")
    history = OperationsStore(tmp_path / "records").sessions()
    assert [event["reason"] for event in history[0]["events"]] == ["2", "3"]
    assert history[0]["discarded_events"] == 2
    output = tmp_path / "diagnostics.zip"
    store.export_session(first, output)
    with zipfile.ZipFile(output) as archive:
        assert set(archive.namelist()) == {"session.json", "evidence.json", "README.txt"}
        assert json.loads(archive.read("session.json"))["revisions"]["source"] == "commit"
    with pytest.raises(ValueError, match="already exists"):
        store.export_session(first, output)
    with pytest.raises(ValueError, match="identifier"):
        store.export_session("../../operator.key", tmp_path / "leak.zip")
    with pytest.raises(ValueError, match="revision"):
        store.start_session({"operator_key": "never export keys"})
    store.start_session()
    store.start_session()
    assert len(store.sessions()) == 2
    with pytest.raises(ValueError, match="expired"):
        store.log_event(first, "test", "late", "Expired session")


def test_evidence_domains_and_revision_hash(tmp_path):
    assert all(EVIDENCE_FIELDS.values())
    assert {"range_sensor", "imu_axes_scale_bias", "independent_recovery", "native_pi_runtime"} <= EVIDENCE_FIELDS.keys()
    file = tmp_path / "config.yaml"
    file.write_text("a: 1\n")
    before = file_revision(file)
    file.write_text("a: 2\n")
    assert len(before) == 64 and file_revision(file) != before
