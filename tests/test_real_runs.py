"""Checks on the full-size SITL logs under runs/ (made by the commands in the README).

runs/ is not part of the repository, so on a fresh checkout these tests are skipped. The
tracked fixture in tests/fixtures covers real log parsing everywhere.
"""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from flight_time_machine import diff
from flight_time_machine.scorecard import AnalyzeOptions, analyze_file

RUNS = Path(__file__).resolve().parents[1] / "runs"
NOMINAL, DROPOUT = RUNS / "nominal.bin", RUNS / "gps_dropout.bin"

pytestmark = pytest.mark.skipif(not (NOMINAL.is_file() and DROPOUT.is_file()),
                                reason="runs/nominal.bin and runs/gps_dropout.bin are not present")


@pytest.fixture(scope="module")
def nominal():
    return analyze_file(NOMINAL, AnalyzeOptions(battery_profile="lipo-4s")).scorecard


@pytest.fixture(scope="module")
def dropout():
    return analyze_file(DROPOUT, AnalyzeOptions(battery_profile="lipo-4s")).scorecard


def test_nominal_flight_numbers(nominal):
    assert nominal["status"] == "PASS" and nominal["fault_window"] is None
    assert nominal["flight"]["max_alt_m"] == pytest.approx(15.0, abs=0.2)
    imu = nominal["metrics"]["vibration"]["imus"][0]
    assert imu["sample_rate_hz"] == pytest.approx(400.0, abs=2.0)
    # The mission sets the simulated airframe vibration to 60, 80 and 110 Hz on X, Y and Z.
    assert imu["peaks"]["x"][0]["freq_hz"] == pytest.approx(60.0, abs=1.5)
    assert imu["peaks"]["y"][0]["freq_hz"] == pytest.approx(80.0, abs=1.5)
    assert imu["peaks"]["z"][0]["freq_hz"] == pytest.approx(110.0, abs=1.5)
    assert nominal["metrics"]["vibration"]["clip_count"] == 0
    assert nominal["metrics"]["estimator"]["max_ratio"] < 0.5
    assert nominal["metrics"]["estimator"]["ekf_failsafe_count"] == 0
    battery = nominal["metrics"]["battery"]
    assert battery["ir_mohm"] == pytest.approx(24.0, abs=3.0)           # the simulated pack is 24 mOhm
    assert battery["cells"] == 4 and 0.5 < battery["sag_v"] < 1.5
    tracking = nominal["metrics"]["tracking"]
    assert tracking["roll_rmse_deg"] < 1.5 and tracking["pitch_rmse_deg"] < 1.5 and tracking["alt_rmse_m"] < 0.1
    assert nominal["metrics"]["landing"]["cep50_cm"] < 30.0


def test_gps_dropout_flight_numbers(dropout):
    assert dropout["status"] == "FAIL"
    start, end = dropout["fault_window"]
    assert end - start == pytest.approx(12.0, abs=0.3)
    assert start - dropout["flight"]["t_arm"] == pytest.approx(30.0, abs=0.5)
    estimator = dropout["metrics"]["estimator"]
    assert estimator["ekf_failsafe_count"] >= 1 and estimator["position_lost_s"] > 2.0
    recovery = dropout["metrics"]["fault_recovery"]
    assert recovery["available"] and recovery["recovered"]
    assert 0.0 < recovery["recovery_time_s"] < 10.0
    assert 4.0 < recovery["time_to_failsafe_s"] < 12.0
    assert any(change["mode"] == "LAND" for change in recovery["mode_changes"])
    assert dropout["metrics"]["battery"]["ir_mohm"] == pytest.approx(24.0, abs=3.0)


def test_regression_diff_of_the_two_flights(nominal, dropout):
    card = diff.compare(nominal, dropout)
    assert card["verdict"] == "FAIL"
    assert card["groups"] == {"EKF stability": "FAIL", "Recovery time": "PASS", "Altitude overshoot": "PASS",
                              "Landing CEP": "PASS"}
    gates = {gate["gate"]: gate["status"] for gate in card["gates"]}
    assert gates["ekf_failsafes"] == "FAIL" and gates["ekf_position_lost_s"] == "FAIL"
    assert gates["recovery_time_s"] == "PASS" and gates["landing_cep_cm"] == "PASS"


def test_generated_artifacts_are_offline_and_consistent(nominal, dropout):
    expected = {"nominal_scorecard.json": nominal, "gps_dropout_scorecard.json": dropout}
    for name, card in expected.items():
        path = RUNS / name
        if not path.is_file():
            pytest.skip(f"{name} has not been generated")
        saved = json.loads(path.read_text(encoding="utf-8"))
        assert saved["log"]["sha256"] == card["log"]["sha256"]
        assert saved["status"] == card["status"] and saved["score"] == card["score"]
    for name in ("nominal_report.html", "gps_dropout_report.html", "regression_diff.html"):
        path = RUNS / name
        if not path.is_file():
            pytest.skip(f"{name} has not been generated")
        document = path.read_text(encoding="utf-8")
        assert document.count("<svg") >= 6
        for forbidden in ("http://", "https://", "<link", "<img", "@import", "url("):
            assert forbidden not in document
        assert chr(0x2014) not in document
