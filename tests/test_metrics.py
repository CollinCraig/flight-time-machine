"""Unit tests for the metric building blocks, grading and profiles, on hand-made data."""
from __future__ import annotations

import json
import math

import numpy as np
import pytest

from flight_time_machine.ingest.model import Event, FlightLog, interp, make_stream, sample_rate, window
from flight_time_machine.metrics import battery, companion_sync, estimator, landing, phases, tracking, vibration
from flight_time_machine.profiles import (BATTERY_PROFILES, DEFAULT_THRESHOLDS, battery_profile, load_thresholds)
from flight_time_machine.scorecard import analyze_log, grade, make_check, sanitize, worst


# ---- grading --------------------------------------------------------------------------------------
@pytest.mark.parametrize("value, status, score", [
    (0.0, "PASS", 100.0), (0.25, "PASS", 85.0), (0.5, "WARN", 70.0), (0.75, "WARN", 55.0),
    (1.0, "FAIL", 40.0), (1.5, "FAIL", 20.0), (2.0, "FAIL", 0.0), (9.0, "FAIL", 0.0),
])
def test_grade_higher_is_worse(value, status, score):
    got_status, got_score = grade(value, warn=0.5, fail=1.0)
    assert got_status == status and got_score == pytest.approx(score)


@pytest.mark.parametrize("value, status", [(4.1, "PASS"), (3.5, "PASS"), (3.49, "WARN"), (3.3, "WARN"),
                                           (3.29, "FAIL"), (2.0, "FAIL")])
def test_grade_lower_is_worse(value, status):
    got_status, score = grade(value, warn=3.5, fail=3.3, lower_is_worse=True)
    assert got_status == status and 0.0 <= score <= 100.0


def test_grade_missing_values_are_not_graded():
    assert grade(None, 1, 2) == ("NA", None)
    assert grade(float("nan"), 1, 2) == ("NA", None)
    assert worst(["PASS", "NA", "WARN"]) == "WARN" and worst(["PASS", "FAIL", "WARN"]) == "FAIL"
    assert worst([]) == "NA"


def test_make_check_records_the_thresholds():
    check = make_check("min_cell_v", "Lowest cell", 3.4, "V", {"warn": 3.5, "fail": 3.3})
    assert check["status"] == "WARN" and check["direction"] == "lower is worse"
    assert (check["warn"], check["fail"], check["unit"]) == (3.5, 3.3, "V")
    count = make_check("clip_count", "Clips", 3.0, "count", {"warn": 1.0, "fail": 100.0}, 0)
    assert count["value"] == 3 and isinstance(count["value"], int) and count["status"] == "WARN"


def test_sanitize_makes_strict_json():
    data = sanitize({"a": float("nan"), "b": [np.float64(1.5), float("inf")], "c": np.int64(3), "d": (1, 2)})
    assert data == {"a": None, "b": [1.5, None], "c": 3, "d": [1, 2]}
    json.dumps(data, allow_nan=False)


# ---- profiles -------------------------------------------------------------------------------------
def test_battery_profiles_lipo_against_liion():
    lipo, liion = battery_profile("lipo-4s"), battery_profile("liion-4s-21700")
    assert (lipo.cells, lipo.chemistry, lipo.capacity_mah) == (4, "lipo", 5200.0)
    assert (liion.cells, liion.chemistry, liion.capacity_mah) == (4, "liion", 4500.0)
    assert lipo.thresholds(4)["pack_ir_mohm"] == {"warn": 36.0, "fail": 64.0}      # 4 cells x 8/15 mOhm + harness
    assert liion.thresholds(4)["pack_ir_mohm"] == {"warn": 124.0, "fail": 184.0}   # 4 cells x 30/45 mOhm + harness
    assert lipo.thresholds(4)["min_cell_v"] == {"warn": 3.5, "fail": 3.3}
    assert liion.thresholds(4)["min_cell_v"] == {"warn": 3.0, "fail": 2.75}
    assert lipo.thresholds(4)["sag_v"] == {"warn": pytest.approx(1.2), "fail": pytest.approx(2.0)}
    assert liion.thresholds(4)["sag_v"] == {"warn": pytest.approx(2.2), "fail": pytest.approx(3.2)}
    assert set(BATTERY_PROFILES) == {"auto", "lipo-4s", "liion-4s-21700", "lipo", "liion"}


def test_battery_profile_overrides_and_cell_detection():
    custom = battery_profile("liion", cells=6, capacity_mah=8000)
    assert (custom.cells, custom.capacity_mah) == (6, 8000.0)
    assert custom.thresholds(6)["pack_ir_mohm"]["warn"] == 6 * 30.0 + 4.0
    auto = battery_profile("auto")
    assert auto.resolve_cells(16.7) == 4 and auto.resolve_cells(12.5) == 3 and auto.resolve_cells(25.0) == 6
    assert battery_profile("lipo-4s").resolve_cells(25.0) == 4            # an explicit cell count wins
    with pytest.raises(ValueError, match="unknown battery profile"):
        battery_profile("nimh")


def test_threshold_overrides(tmp_path):
    path = tmp_path / "limits.yaml"
    path.write_text("vibration:\n  accel_rms_ms2: {warn: 1.0}\nlanding:\n  cep50_cm: {warn: 20, fail: 50}\n",
                    encoding="utf-8")
    limits = load_thresholds(path)
    assert limits["vibration"]["accel_rms_ms2"] == {"warn": 1.0, "fail": 6.0}
    assert limits["landing"]["cep50_cm"] == {"warn": 20.0, "fail": 50.0}
    assert DEFAULT_THRESHOLDS["landing"]["cep50_cm"] == {"warn": 100.0, "fail": 300.0}   # defaults untouched
    as_json = tmp_path / "limits.json"
    as_json.write_text(json.dumps({"tracking": {"alt_rmse_m": {"fail": 9}}}), encoding="utf-8")
    assert load_thresholds(as_json)["tracking"]["alt_rmse_m"] == {"warn": 0.5, "fail": 9.0}
    bad = tmp_path / "bad.yaml"
    bad.write_text("- 1\n- 2\n", encoding="utf-8")
    with pytest.raises(ValueError):
        load_thresholds(bad)


# ---- stream helpers -------------------------------------------------------------------------------
def test_stream_helpers():
    stream = make_stream([(2.0, 20.0), (1.0, 10.0), (3.0, 30.0)], ("t", "v"))
    assert list(stream["t"]) == [1.0, 2.0, 3.0] and list(stream["v"]) == [10.0, 20.0, 30.0]
    assert list(window(stream, 1.5, 3.0)["v"]) == [20.0, 30.0]
    assert sample_rate(np.arange(0, 1, 0.0025)) == pytest.approx(400.0)
    assert sample_rate(np.array([1.0])) == 0.0
    out = interp(np.array([0.0, 1.5, 9.0]), stream["t"], stream["v"])
    assert math.isnan(out[0]) and out[1] == 15.0 and math.isnan(out[2])
    assert make_stream([], ("t", "v"))["t"].size == 0


# ---- vibration ------------------------------------------------------------------------------------
def test_spectrum_finds_lines_and_amplitudes():
    fs = 400.0
    t = np.arange(0, 30, 1 / fs)
    signal = 9.81 + 1.2 * np.sin(2 * np.pi * 50.0 * t) + 0.4 * np.sin(2 * np.pi * 125.0 * t)
    freq, amp, rate = vibration.spectrum(t, signal)
    assert rate == pytest.approx(fs)
    peaks = vibration.top_peaks(freq, amp, 2)
    assert [round(p["freq_hz"]) for p in peaks] == [50, 125]
    assert peaks[0]["amp_ms2"] == pytest.approx(1.2, rel=0.12)
    assert peaks[1]["amp_ms2"] == pytest.approx(0.4, rel=0.12)
    assert freq[0] >= 0.0 and freq[-1] <= fs / 2 + 1e-6                      # nothing above Nyquist


def _hover_log(accel_noise=0.0, clip=0.0, rate=400.0, seconds=20.0) -> FlightLog:
    """A minimal log: arm at 1 s, climb to 5 m, land, disarm."""
    log = FlightLog(path="memory.bin", autopilot="ardupilot")
    t = np.arange(0.0, seconds, 1.0 / rate)
    az = -9.81 + accel_noise * np.sin(2 * np.pi * 70.0 * t)
    log.streams["imu0"] = {"t": t, "ax": np.zeros(len(t)), "ay": np.zeros(len(t)), "az": az,
                           "gx": np.zeros(len(t)), "gy": np.zeros(len(t)), "gz": np.zeros(len(t))}
    ta = np.arange(0.0, seconds, 0.1)
    alt = np.clip(np.minimum(ta - 2.0, seconds - 3.0 - ta), 0.0, 5.0)
    log.streams["alt"] = {"t": ta, "alt": alt, "des_alt": alt + 0.2, "crt": np.gradient(alt, ta),
                          "des_crt": np.zeros(len(ta)), "thr": np.zeros(len(ta))}
    log.streams["vibe0"] = {"t": ta, "x": np.full(len(ta), 2.0), "y": np.full(len(ta), 3.0),
                            "z": np.full(len(ta), 12.0), "clip": np.linspace(0.0, clip, len(ta))}
    log.events = [Event(1.0, "arm", "test"), Event(seconds - 1.0, "disarm", "test")]
    return log


def test_vibration_analysis_on_a_synthetic_log():
    log = _hover_log(accel_noise=4.0, clip=7.0)
    result = vibration.analyze(log, phases.primary_flight(log))
    imu = result["imus"][0]
    assert imu["sample_rate_hz"] == pytest.approx(400.0, abs=1.0)
    assert imu["rms_ms2"]["z"] == pytest.approx(4.0 / math.sqrt(2.0), rel=0.05)
    assert imu["dominant_hz"] == pytest.approx(70.0, abs=1.0)
    assert result["max_vibe_ms2"] == pytest.approx(12.0)
    assert 5 <= result["clip_count"] <= 7                                # clips counted inside the flight only
    card = analyze_log(log).scorecard
    checks = {c["metric"]: c["status"] for c in card["subsystems"]["vibration"]["checks"]}
    assert checks == {"accel_rms_ms2": "PASS", "vibe_level_ms2": "PASS", "clip_count": "WARN"}


# ---- estimator ------------------------------------------------------------------------------------
def test_breach_counting():
    t = np.arange(0.0, 10.0, 0.1)
    values = np.where((t >= 2.0) & (t < 3.0), 0.8, 0.1)
    values = np.where((t >= 6.0) & (t < 6.5), 1.4, values)
    count, seconds = estimator.breaches(t, values, 0.5)
    assert count == 2 and seconds == pytest.approx(1.5, abs=0.11)
    count, seconds = estimator.breaches(t, values, 1.0)
    assert count == 1 and seconds == pytest.approx(0.5, abs=0.11)
    assert estimator.breaches(np.array([0.0]), np.array([9.0]), 1.0) == (0, 0.0)


def test_estimator_analysis_and_fault_recovery():
    log = _hover_log()
    t = np.arange(0.0, 20.0, 0.1)
    vel = np.where((t >= 8.0) & (t < 11.0), 1.6, 0.05)                   # a three second velocity rejection
    log.streams["ekf"] = {"t": t, "core": np.zeros(len(t)), "vel": vel, "pos": np.full(len(t), 0.05),
                          "hgt": np.full(len(t), 0.02), "mag": np.full(len(t), 0.1), "primary": np.zeros(len(t)),
                          "fs": np.zeros(len(t)), "ts": np.zeros(len(t)), "ss": np.full(len(t), 0x10)}
    log.events += [Event(9.0, "failsafe", "EKF"), Event(12.5, "failsafe_clear", "EKF"),
                   Event(9.5, "lane_switch", "core 0 to 1")]
    flight = phases.primary_flight(log)
    result = estimator.analyze(log, flight)
    assert result["max_ratio"] == pytest.approx(1.6)
    assert result["ratios"]["vel"]["breaches_above_fail"] == 1
    assert result["seconds_above_fail"] == pytest.approx(3.0, abs=0.15)
    assert result["lane_switches"] == 1
    recovery = estimator.recovery(log, (8.0, 10.0), flight)
    assert recovery["available"] and recovery["recovered"]
    assert recovery["estimator_recovery_s"] == pytest.approx(1.0, abs=0.15)      # healthy from 11.0 s
    assert recovery["failsafe_clear_after_fault_end_s"] == pytest.approx(2.5, abs=0.01)
    assert recovery["recovery_time_s"] == pytest.approx(2.5, abs=0.01)           # the slower of the two
    assert recovery["time_to_failsafe_s"] == pytest.approx(1.0, abs=0.01)
    assert estimator.recovery(log, None, flight)["available"] is False


# ---- battery --------------------------------------------------------------------------------------
def _pack(resistance=0.024, rest=16.8, soc_slope=0.0005, seconds=120.0):
    t = np.arange(0.0, seconds, 0.1)
    curr = 20.0 + 6.0 * np.sin(0.7 * t) + np.where((t > 30) & (t < 40), 10.0, 0.0)
    mah = np.cumsum(curr * 0.1) / 3.6
    volt = rest - resistance * curr - soc_slope * mah
    return t, volt, curr, mah


def test_resistance_estimators_agree_with_the_truth():
    t, volt, curr, mah = _pack(resistance=0.024)
    r, v0, slope, r2 = battery.resistance_regression(volt, curr, mah)
    assert r == pytest.approx(0.024, abs=1e-6) and v0 == pytest.approx(16.8, abs=1e-6)
    assert slope == pytest.approx(0.0005, abs=1e-7) and r2 == pytest.approx(1.0)
    steps, used = battery.resistance_steps(t, volt, curr)
    assert steps == pytest.approx(0.024, abs=0.002) and used > 10
    binned, bins = battery.resistance_binned(volt, curr, mah, slope)
    assert binned == pytest.approx(0.024, abs=1e-4) and len(bins) >= 3


def test_resistance_needs_a_current_swing():
    t = np.arange(0.0, 60.0, 0.1)
    curr = np.full(len(t), 10.0)
    volt = np.full(len(t), 16.0)
    assert math.isnan(battery.resistance_steps(t, volt, curr)[0])
    assert math.isnan(battery.resistance_binned(volt, curr, np.zeros(len(t)), 0.0)[0])


def test_battery_analysis_grades_by_chemistry():
    log = _hover_log(seconds=140.0)
    t, volt, curr, mah = _pack(resistance=0.080, rest=16.6)                     # an 80 mOhm pack
    log.streams["batt"] = {"t": t + 2.0, "volt": volt, "curr": curr, "mah": mah,
                           "res": np.full(len(t), np.nan), "volt_rest": np.full(len(t), np.nan)}
    flight = phases.primary_flight(log)
    lipo = battery.analyze(log, flight, battery_profile("lipo-4s"))
    liion = battery.analyze(log, flight, battery_profile("liion-4s-21700"))
    assert lipo["ir_mohm"] == pytest.approx(80.0, abs=1.5) == liion["ir_mohm"]
    assert lipo["cells"] == liion["cells"] == 4
    assert lipo["ir_mohm_per_cell"] == pytest.approx(20.0, abs=0.5)
    assert grade(lipo["ir_mohm"], **lipo["thresholds"]["pack_ir_mohm"])[0] == "FAIL"     # bad for a LiPo
    assert grade(liion["ir_mohm"], **liion["thresholds"]["pack_ir_mohm"])[0] == "PASS"   # normal for 21700 cells
    assert lipo["peak_current_a"] == pytest.approx(36.0, abs=0.5)
    assert lipo["min_cell_v"] == pytest.approx(lipo["v_min"] / 4.0, abs=1e-3)
    assert lipo["sag_v"] > 2.0


# ---- tracking and landing -------------------------------------------------------------------------
def test_tracking_rmse_and_yaw_wrap():
    log = _hover_log()
    t = np.arange(0.0, 20.0, 0.02)
    log.streams["att"] = {"t": t, "roll": 2.0 * np.ones(len(t)), "pitch": np.sin(t), "yaw": np.full(len(t), 179.0),
                          "des_roll": np.zeros(len(t)), "des_pitch": np.zeros(len(t)),
                          "des_yaw": np.full(len(t), -179.0)}
    result = tracking.analyze(log, phases.primary_flight(log))
    assert result["roll_rmse_deg"] == pytest.approx(2.0)
    assert result["yaw_rmse_deg"] == pytest.approx(2.0)                  # 179 against -179 is 2 degrees, not 358
    assert 0.5 < result["pitch_rmse_deg"] < 0.9
    assert result["alt_rmse_m"] == pytest.approx(0.2, abs=0.02)
    assert result["alt_overshoot_m"] == 0.0 and result["alt_undershoot_m"] == pytest.approx(0.2, abs=0.01)
    assert list(tracking.wrap180(np.array([190.0, -190.0, 360.0]))) == [-170.0, 170.0, 0.0]


def test_cep50_and_offsets():
    assert landing.cep50([10.0, 30.0, 20.0]) == 20.0
    assert landing.cep50([5.0, None, float("nan")]) == 5.0
    assert landing.cep50([]) is None
    north, east = landing.offset_m(47.0, 8.0, 47.0 + 1.0 / 111194.9, 8.0)
    assert north == pytest.approx(1.0, abs=0.002) and east == pytest.approx(0.0, abs=1e-9)
    north, east = landing.offset_m(47.0, 8.0, 47.0, 8.0001)
    assert east == pytest.approx(7.58, abs=0.02) and north == 0.0


def test_multiple_landings_give_a_median_cep():
    log = FlightLog(path="memory.bin", autopilot="ardupilot")
    t = np.arange(0.0, 90.0, 0.1)
    alt = np.zeros(len(t))
    north = np.zeros(len(t))
    offsets = (0.10, 0.50, 0.30)
    for i, offset in enumerate(offsets):
        t0 = 5.0 + 30.0 * i
        hop = (t >= t0) & (t < t0 + 20.0)
        alt[hop] = np.clip(np.minimum(t[hop] - t0, t0 + 20.0 - t[hop]), 0.0, 4.0)
        north[t >= t0 + 10.0] += offset                                  # each hop lands further north
        log.events += [Event(t0 - 2.0, "arm", "test"), Event(t0 + 22.0, "disarm", "test")]
    zeros = np.zeros(len(t))
    log.streams["alt"] = {"t": t, "alt": alt, "des_alt": alt, "crt": zeros, "des_crt": zeros, "thr": zeros}
    log.streams["local"] = {"t": t, "n": north, "e": zeros, "d": -alt, "vn": zeros, "ve": zeros, "vd": zeros}
    flights = phases.find_flights(log)
    assert len(flights) == 3
    result = landing.analyze(log, flights)
    assert result["landing_count"] == 3 and result["reference"] == "takeoff_point"
    assert [row["radial_error_cm"] for row in result["landings"]] == pytest.approx([10.0, 50.0, 30.0], abs=0.5)
    assert result["cep50_cm"] == pytest.approx(30.0, abs=0.5)
    assert result["max_radial_error_cm"] == pytest.approx(50.0, abs=0.5)


def test_flight_detection_ignores_ground_runs():
    log = _hover_log()
    log.events += [Event(30.0, "arm", "bench test"), Event(35.0, "disarm", "bench test")]
    flights = phases.find_flights(log)
    assert len(flights) == 1 and flights[0].t_arm == 1.0
    assert phases.primary_flight(FlightLog(path="empty.bin", autopilot="ardupilot")) is None


def test_fault_window_from_parameter_changes():
    log = _hover_log()
    flight = phases.primary_flight(log)
    log.param_changes = [(0.5, "SIM_SPEEDUP", 5.0), (6.0, "SIM_GPS1_ENABLE", 0.0), (9.0, "SIM_GPS1_ENABLE", 1.0),
                         (7.0, "WP_SPD", 3.0)]
    assert phases.detect_fault_window(log, flight) == (6.0, 9.0)
    log.param_changes = [(6.0, "SIM_GPS1_ENABLE", 0.0)]
    assert phases.detect_fault_window(log, flight) is None


# ---- companion sync -------------------------------------------------------------------------------
def test_clock_fit_recovers_offset_drift_and_rejects_outliers():
    rng = np.random.default_rng(3)
    companion_t = 5000.0 + np.arange(0.0, 300.0, 1.0)
    fc_t = 12.0 + (companion_t - 5000.0) * (1.0 + 40e-6) + rng.normal(0.0, 0.002, len(companion_t))
    fc_t[50] += 0.8                                                      # one wild pair
    fit = companion_sync.fit_clock(companion_t, fc_t)
    assert fit["drift_ppm"] == pytest.approx(40.0, abs=8.0)
    assert fit["jitter_ms"] == pytest.approx(2.0, abs=0.6)
    assert fit["pairs_rejected"] >= 1
    assert companion_sync.to_fc_time(fit, [5100.0])[0] == pytest.approx(112.004, abs=0.003)


def test_an_empty_log_scores_as_not_available():
    card = analyze_log(FlightLog(path="empty.bin", autopilot="ardupilot")).scorecard
    assert card["status"] == "NA" and card["score"] is None and card["flight"] is None
    assert all(sub["status"] == "NA" for sub in card["subsystems"].values())
    assert card["series"] == {}
