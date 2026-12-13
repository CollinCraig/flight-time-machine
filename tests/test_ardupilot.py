"""Real ArduPilot DataFlash parsing: a tracked ArduCopter SITL flight (tests/fixtures/sitl_hover.bin)."""
from __future__ import annotations

import hashlib
import json
import shutil

import numpy as np
import pytest

from flight_time_machine.ingest import ardupilot, load_log
from flight_time_machine.metrics import phases
from flight_time_machine.replay.mission import plan_from_log
from flight_time_machine.scorecard import SCHEMA


@pytest.fixture(scope="module")
def log(sitl_fixture):
    return load_log(sitl_fixture)


@pytest.mark.parametrize("trim", [False, True])
def test_reader_closes_on_parse_error(monkeypatch, sitl_fixture, tmp_path, trim):
    from unittest.mock import Mock
    reader = Mock()
    reader.recv_match.side_effect = ValueError("invalid record")
    monkeypatch.setattr(ardupilot, "_open", lambda path: reader)
    with pytest.raises(ValueError, match="invalid record"):
        if trim:
            ardupilot.trim(sitl_fixture, tmp_path / "out.bin")
        else:
            ardupilot.load(sitl_fixture)
    reader.close.assert_called_once_with()


def test_log_identity(log):
    assert log.autopilot == "ardupilot"
    assert log.firmware.startswith("ArduCopter V4.")
    assert log.home == (pytest.approx(-35.363262, abs=1e-5), pytest.approx(149.165237, abs=1e-5),
                        pytest.approx(584.0, abs=0.5))
    assert 70.0 < log.duration_s < 90.0
    assert log.params["LOG_BITMASK"] == 662.0
    assert log.params["SIM_FRM_BAT_RES"] == pytest.approx(0.024)
    assert len(log.params) > 1000


def test_streams_are_present_and_sane(log):
    for name in ("imu0", "imu1", "vibe0", "att", "alt", "ekf", "batt", "pos", "local", "gps", "sim"):
        assert log.has(name) and len(log.streams[name]["t"]) > 10, name
    assert len(log.streams["guided"]["t"]) == 2                # the two GUIDED targets of the mission
    for stream in log.streams.values():
        assert np.all(np.diff(stream["t"]) >= 0)             # time never runs backwards
    imu = log.streams["imu0"]
    assert float(np.median(imu["az"])) == pytest.approx(-9.81, abs=0.3)
    assert set(np.unique(log.streams["ekf"]["primary"])) == {0.0}
    batt = log.streams["batt"]
    assert 15.5 < float(batt["volt"].min()) and float(batt["volt"].max()) <= 16.81
    assert float(batt["curr"].max()) == pytest.approx(30.0, abs=3.0)
    gps = log.streams["gps"]
    assert float(gps["status"].max()) >= 3 and float(gps["nsats"].max()) >= 8


def test_events_and_flight_phases(log):
    assert [e.kind for e in log.events if e.kind in ("arm", "disarm")] == ["arm", "disarm"]
    texts = [e.detail for e in log.events_of("text")]
    assert "Arming motors" in texts and "Disarming motors" in texts
    assert any(text.startswith("SIM Hit ground at") for text in texts)
    assert [e.detail for e in log.events_of("mode")][-2:] == ["GUIDED", "LAND"]
    flights = phases.find_flights(log)
    assert len(flights) == 1
    flight = flights[0]
    assert flight.t_arm == pytest.approx(43.9, abs=1.5)
    assert flight.max_alt_m == pytest.approx(5.0, abs=0.15)
    assert 26.0 < flight.air_time_s < 36.0
    assert flight.t_arm < flight.t_takeoff < flight.t_touchdown <= flight.t_disarm
    assert phases.detect_fault_window(log, flight) is None


def test_scorecard_of_a_real_flight(sitl_analysis, sitl_fixture):
    card = sitl_analysis.scorecard
    assert card["schema"] == SCHEMA
    assert card["log"]["file"] == "sitl_hover.bin"
    assert card["log"]["bytes"] == sitl_fixture.stat().st_size
    assert card["log"]["sha256"] == hashlib.sha256(sitl_fixture.read_bytes()).hexdigest()
    assert card["status"] == "PASS" and 60.0 < card["score"] <= 100.0
    assert {name: sub["status"] for name, sub in card["subsystems"].items()} == {
        "vibration": "PASS", "estimator": "PASS", "battery": "PASS", "tracking": "PASS", "landing": "PASS",
        "companion": "NA"}
    metrics = card["metrics"]

    imu = metrics["vibration"]["imus"][0]
    assert imu["sample_rate_hz"] == pytest.approx(25.0, abs=1.0)        # LOG_BITMASK 662 has no fast IMU record
    assert 0.02 < imu["rms_ms2"]["x"] < 1.0 and metrics["vibration"]["clip_count"] == 0
    assert metrics["vibration"]["max_vibe_ms2"] > 0.1

    estimator = metrics["estimator"]
    assert estimator["estimator"].startswith("EKF3")
    assert 0.0 < estimator["max_ratio"] < 0.5
    assert estimator["lane_switches"] == 0 and estimator["ekf_failsafe_count"] == 0
    assert estimator["position_lost_s"] == 0.0

    battery = metrics["battery"]
    assert battery["cells"] == 4 and battery["chemistry"] == "lipo"
    # The simulated pack has 24 mOhm of resistance; dV/dI must find it from the flight alone.
    assert battery["ir_mohm"] == pytest.approx(24.0, abs=3.0)
    assert set(battery["ir_methods_mohm"]) == {"regression", "load_steps", "binned"}
    assert 0.4 < battery["sag_v"] < 1.2 and 3.9 < battery["min_cell_v"] < 4.2
    assert 100.0 < battery["consumed_mah"] < 400.0

    tracking = metrics["tracking"]
    assert tracking["roll_rmse_deg"] < 1.5 and tracking["pitch_rmse_deg"] < 1.5
    assert tracking["alt_rmse_m"] < 0.2 and tracking["alt_overshoot_m"] < 0.5

    landing = metrics["landing"]
    assert landing["landing_count"] == 1 and landing["reference"] == "takeoff_point"
    assert landing["cep50_cm"] < 30.0
    assert landing["touchdown_speed_ms"] == pytest.approx(0.5, abs=0.1)  # the simulator reports 0.499 m/s
    assert "sim_truth" in landing["landings"][0]["errors"]

    assert card["fault_window"] is None
    assert metrics["fault_recovery"]["available"] is False
    assert set(card["series"]) == {"ekf_max_ratio", "altitude", "alt_error", "voltage"}
    assert len(card["series"]["altitude"]["t"]) <= 400
    assert max(card["series"]["altitude"]["v"]) == pytest.approx(5.0, abs=0.2)
    json.dumps(card, allow_nan=False)


def test_battery_profile_changes_the_limits_not_the_measurement(sitl_fixture, sitl_analysis):
    from flight_time_machine.scorecard import AnalyzeOptions, analyze_file
    liion = analyze_file(sitl_fixture, AnalyzeOptions(battery_profile="liion-4s-21700")).scorecard
    lipo = sitl_analysis.scorecard
    assert liion["metrics"]["battery"]["ir_mohm"] == lipo["metrics"]["battery"]["ir_mohm"]
    checks = {c["metric"]: c for c in liion["subsystems"]["battery"]["checks"]}
    assert (checks["pack_ir_mohm"]["warn"], checks["pack_ir_mohm"]["fail"]) == (124.0, 184.0)
    assert (checks["min_cell_v"]["warn"], checks["min_cell_v"]["fail"]) == (3.0, 2.75)
    lipo_checks = {c["metric"]: c for c in lipo["subsystems"]["battery"]["checks"]}
    assert (lipo_checks["pack_ir_mohm"]["warn"], lipo_checks["pack_ir_mohm"]["fail"]) == (36.0, 64.0)
    six_cell = analyze_file(sitl_fixture, AnalyzeOptions(battery_profile="lipo", cells=6)).scorecard
    assert six_cell["metrics"]["battery"]["cells"] == 6
    assert six_cell["subsystems"]["battery"]["status"] == "FAIL"        # 16 V on a 6S pack is deeply discharged


def test_timeline_extraction_for_replay(log):
    plan = plan_from_log(log)
    assert plan.takeoff_alt_m == pytest.approx(5.0, abs=0.01)
    assert [(round(w.north), round(w.east), round(w.alt)) for w in plan.waypoints] == [(4, 0, 5), (0, 0, 5)]
    assert [w.t for w in plan.waypoints] == pytest.approx([12.0, 18.0], abs=0.6)
    assert plan.end_action == "land" and plan.end_t == pytest.approx(24.0, abs=0.6)
    assert "GUIP" in plan.source
    assert plan.startup_params["SIM_FRM_BAT_RES"] == pytest.approx(0.024)
    assert plan.home[0] == pytest.approx(-35.363262, abs=1e-5)


def test_trim_keeps_everything_the_analysis_reads(sitl_fixture, tmp_path, sitl_analysis):
    out = tmp_path / "again.bin"
    result = ardupilot.trim(sitl_fixture, out)
    assert result["bytes_in"] == sitl_fixture.stat().st_size
    assert out.read_bytes() == sitl_fixture.read_bytes()       # the fixture is already trimmed: nothing to drop
    assert result["dropped"] == {}
    small = tmp_path / "attitude_only.bin"
    result = ardupilot.trim(sitl_fixture, small, keep=["ATT", "MODE", "ARM", "EV", "MSG", "CTUN"])
    assert result["bytes_out"] < result["bytes_in"] / 3 and "IMU" in result["dropped"]
    reduced = load_log(small)
    assert reduced.has("att") and not reduced.has("imu0") and not reduced.has("batt")
    from flight_time_machine.scorecard import analyze_log
    card = analyze_log(reduced).scorecard                       # missing subsystems grade as NA, not as errors
    assert card["subsystems"]["battery"]["status"] == "NA" and card["subsystems"]["vibration"]["status"] == "NA"
    assert card["subsystems"]["tracking"]["status"] == "PASS"
    assert card["metrics"]["tracking"]["roll_rmse_deg"] == sitl_analysis.scorecard["metrics"]["tracking"]["roll_rmse_deg"]


def test_log_type_is_detected_from_the_content(sitl_fixture, px4_log, tmp_path):
    renamed = tmp_path / "flight.dat"
    shutil.copyfile(sitl_fixture, renamed)
    assert load_log(renamed).autopilot == "ardupilot"
    renamed_ulg = tmp_path / "flight.log"
    shutil.copyfile(px4_log, renamed_ulg)
    assert load_log(renamed_ulg).autopilot == "px4"
    junk = tmp_path / "notes.txt"
    junk.write_text("not a flight log", encoding="utf-8")
    with pytest.raises(ValueError):
        load_log(junk)
    with pytest.raises(FileNotFoundError):
        load_log(tmp_path / "missing.bin")
