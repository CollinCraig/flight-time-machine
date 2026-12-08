"""PX4 ULog: a synthetic flight with known ground truth, written, parsed and scored end to end."""
from __future__ import annotations

import json

import numpy as np
import pytest
from pyulog import ULog

import synth
from flight_time_machine.ingest import load_log, px4
from flight_time_machine.ingest.ulog_writer import ULogWriter
from flight_time_machine.report import flight as flight_report
from flight_time_machine.scorecard import SCHEMA, AnalyzeOptions, analyze_file


def test_ulog_writer_output_is_a_valid_ulog(px4_log):
    ulog = ULog(str(px4_log))
    topics = {(d.name, d.multi_id) for d in ulog.data_list}
    for name in ("sensor_combined", "vehicle_attitude", "vehicle_attitude_setpoint", "vehicle_local_position",
                 "vehicle_local_position_setpoint", "vehicle_global_position", "battery_status", "estimator_status",
                 "estimator_selector_status", "sensor_gps", "landing_target_pose", "vehicle_status",
                 "vehicle_land_detected", "vehicle_imu_status"):
        assert (name, 0) in topics
    imu = next(d for d in ulog.data_list if d.name == "sensor_combined")
    assert len(imu.data["timestamp"]) == 74 * 250
    assert ulog.initial_parameters["BAT1_N_CELLS"] == 4
    assert ulog.initial_parameters["MPC_XY_CRUISE"] == pytest.approx(5.0)
    assert ulog.msg_info_dict["sys_name"] == "PX4"
    assert [m.message for m in ulog.logged_messages] == ["Armed by external command", "Takeoff detected",
                                                         "Landing detected"]


def test_ulog_writer_checks_record_width(tmp_path):
    writer = ULogWriter()
    topic = writer.add_topic("battery_status", [("float", "voltage_v"), ("float", "current_a")])
    with pytest.raises(ValueError, match="expected 3 values"):
        writer.log(topic, 0, 16.0)
    writer.log(topic, 1000, 16.0, 2.5)
    data = ULog(str(writer.write(tmp_path / "tiny.ulg"))).data_list[0].data
    assert data["voltage_v"][0] == pytest.approx(16.0) and data["current_a"][0] == pytest.approx(2.5)


def test_px4_reader_streams_and_events(px4_log, truth):
    log = load_log(px4_log)
    assert log.autopilot == "px4" and "PX4" in log.firmware
    for name in ("imu0", "vibe0", "att", "alt", "local", "pos", "batt", "ekf", "gps", "land_target"):
        assert log.has(name), name
    assert log.armed_intervals() == [(pytest.approx(truth["t_arm"]), pytest.approx(truth["t_disarm"]))]
    modes = [e.detail for e in log.events_of("mode")]
    assert modes == ["AUTO_LOITER", "AUTO_TAKEOFF", "OFFBOARD", "AUTO_LAND"]
    assert [round(e.t) for e in log.events_of("takeoff")] == [7]
    assert [round(e.t) for e in log.events_of("land")] == [70]
    assert log.home == (pytest.approx(synth.HOME[0]), pytest.approx(synth.HOME[1]), pytest.approx(synth.HOME[2]))
    assert log.params["BAT1_N_CELLS"] == 4.0
    assert "estimator: EKF2 (estimator_status)" in log.notes
    assert float(np.nanmax(log.streams["alt"]["alt"])) == pytest.approx(truth["cruise_alt_m"], abs=0.01)


def test_quaternion_conversion_round_trip():
    for roll, pitch, yaw in ((0, 0, 0), (10, -5, 30), (-45, 20, -170), (3, 60, 179)):
        got = px4.quat_to_euler_deg(*(np.array([v]) for v in synth._quat(roll, pitch, yaw)))
        assert [float(v[0]) for v in got] == pytest.approx([roll, pitch, yaw], abs=1e-6)


def test_px4_scorecard_recovers_the_ground_truth(px4_analysis, truth):
    card = px4_analysis.scorecard
    assert card["schema"] == SCHEMA and card["log"]["autopilot"] == "px4"
    flight = card["flight"]
    assert flight["t_arm"] == pytest.approx(truth["t_arm"], abs=0.01)
    assert flight["t_takeoff"] == pytest.approx(truth["t_takeoff"], abs=0.3)
    assert flight["t_touchdown"] == pytest.approx(70.0, abs=0.3)
    assert flight["max_alt_m"] == pytest.approx(10.0, abs=0.01)
    metrics = card["metrics"]

    imu = metrics["vibration"]["imus"][0]
    assert imu["sample_rate_hz"] == pytest.approx(250.0, abs=0.5) and imu["nyquist_hz"] == pytest.approx(125.0, abs=0.3)
    assert imu["peaks"]["x"][0]["freq_hz"] == pytest.approx(truth["vibration_hz"]["x"], abs=1.0)
    assert imu["peaks"]["z"][0]["freq_hz"] == pytest.approx(truth["vibration_hz"]["z"], abs=1.0)
    assert imu["peaks"]["z"][0]["amp_ms2"] == pytest.approx(truth["vibration_amp"]["z"], rel=0.15)
    assert imu["rms_ms2"]["x"] == pytest.approx(truth["vibration_amp"]["x"] / np.sqrt(2.0), rel=0.03)
    assert imu["rms_ms2"]["z"] == pytest.approx(truth["vibration_amp"]["z"] / np.sqrt(2.0), rel=0.03)
    assert imu["rms_ms2"]["y"] < 0.05
    assert metrics["vibration"]["clip_count"] == 0

    battery = metrics["battery"]
    assert battery["cells"] == 4 and battery["chemistry"] == "liion" and battery["profile"] == "liion-4s-21700"
    for method, value in battery["ir_methods_mohm"].items():
        assert value == pytest.approx(truth["pack_resistance_ohm"] * 1000.0, abs=0.5), method
    assert battery["ir_mohm"] == pytest.approx(30.0, abs=0.5)
    assert battery["peak_current_a"] == pytest.approx(32.0, abs=0.2)
    assert battery["thresholds"]["pack_ir_mohm"] == {"warn": 124.0, "fail": 184.0}

    estimator = metrics["estimator"]
    assert estimator["estimator"].startswith("EKF2")
    assert estimator["ratios"]["mag"]["max"] == pytest.approx(truth["mag_spike_ratio"], abs=1e-6)
    assert estimator["ratios"]["mag"]["t_max"] == pytest.approx(truth["mag_spike_t"], abs=0.3)
    assert estimator["ratios"]["mag"]["breaches_above_warn"] == 1
    assert estimator["lane_switches"] == 0 and estimator["ekf_failsafe_count"] == 0
    assert card["subsystems"]["estimator"]["status"] == "WARN"

    tracking = metrics["tracking"]
    assert tracking["roll_rmse_deg"] == pytest.approx(0.5 / np.sqrt(2.0), abs=0.02)
    assert tracking["pitch_rmse_deg"] == pytest.approx(0.4 / np.sqrt(2.0), abs=0.02)
    assert tracking["yaw_rmse_deg"] == pytest.approx(1.0, abs=0.02)
    assert 0.0 < tracking["alt_rmse_m"] < 0.3

    landing = metrics["landing"]
    expected_cm = 100.0 * float(np.hypot(truth["touchdown_north_m"], truth["touchdown_east_m"]))
    assert landing["cep50_cm"] == pytest.approx(expected_cm, abs=0.3)
    assert landing["reference"] == "companion_target"
    assert set(landing["landings"][0]["errors"]) == {"companion_target", "landing_target", "takeoff_point", "gps_raw"}
    assert landing["touchdown_speed_ms"] == pytest.approx(1.0, abs=0.05)

    assert card["status"] == "WARN"
    json.dumps(card, allow_nan=False)                         # strict JSON, no NaN anywhere


def test_companion_sync_metrics(px4_analysis, truth):
    companion = px4_analysis.scorecard["metrics"]["companion"]
    assert companion["synced"] and companion["sync_method"] == "paired autopilot timestamps"
    assert companion["skipped_lines"] == 1
    assert companion["sync_pairs"] == 71 and companion["sync_pairs_rejected"] == 0
    assert companion["clock_offset_s"] == pytest.approx(-truth["companion_offset_s"], abs=0.01)
    assert companion["sync_jitter_ms"] < 0.5 and abs(companion["clock_drift_ppm"]) < 20
    assert companion["frame_rate_hz"] == pytest.approx(20.0, abs=0.1)
    assert companion["dropped_frames"] == truth["companion_dropped_frames"]
    assert companion["latency_p95_ms"] == pytest.approx(truth["companion_latency_ms"], abs=0.1)
    assert companion["target_offset_m"]["last"] == pytest.approx(0.13, abs=0.002)
    assert px4_analysis.scorecard["subsystems"]["companion"]["status"] == "PASS"


def test_px4_without_companion_uses_the_landing_target(px4_log):
    card = analyze_file(px4_log, AnalyzeOptions()).scorecard
    assert card["subsystems"]["companion"]["status"] == "NA"
    assert card["metrics"]["landing"]["reference"] == "landing_target"
    assert card["metrics"]["landing"]["cep50_cm"] == pytest.approx(13.0, abs=0.3)
    assert card["metrics"]["battery"]["cells"] == 4            # detected from the pack voltage


def test_companion_manual_offset_and_unsynced(px4_log, tmp_path):
    lines = [json.dumps({"t": 1002.0 + i * 0.05, "type": "frame", "frame_id": i}) for i in range(400)]
    path = tmp_path / "no_pairs.jsonl"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    unsynced = analyze_file(px4_log, AnalyzeOptions(companion_jsonl=str(path))).scorecard
    assert unsynced["metrics"]["companion"]["synced"] is False
    assert unsynced["subsystems"]["companion"]["status"] == "WARN"
    synced = analyze_file(px4_log, AnalyzeOptions(companion_jsonl=str(path), companion_offset_s=-1000.0)).scorecard
    assert synced["metrics"]["companion"]["sync_method"] == "manual offset"
    assert synced["metrics"]["companion"]["overlap_with_log_s"] == pytest.approx(19.95, abs=0.1)


def test_px4_lane_switch_is_counted(tmp_path):
    path = synth.write_px4_flight(tmp_path / "lane.ulg", with_lane_switch=True)
    card = analyze_file(path).scorecard
    assert card["metrics"]["estimator"]["lane_switches"] == 1
    assert [e["kind"] for e in card["events"]].count("lane_switch") == 1
    assert card["subsystems"]["estimator"]["status"] == "WARN"


def test_px4_report_is_offline_html(px4_analysis):
    html = flight_report.build(px4_analysis)
    assert html.count("<svg") >= 10 and "synthetic_flight.ulg" in html
    assert "http://" not in html and "https://" not in html
    assert "Companion sync" in html and "EKF2" in html
