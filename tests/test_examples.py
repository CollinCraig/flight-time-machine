"""Every file under examples/ must load with the code as it is today."""
from __future__ import annotations

import pytest

from flight_time_machine import diff
from flight_time_machine.ingest import companion
from flight_time_machine.profiles import load_thresholds
from flight_time_machine.replay import faults, mission


def test_example_fault_profiles(repo_root):
    files = sorted((repo_root / "examples" / "faults").glob("*.yaml"))
    assert len(files) >= 2
    for path in files:
        profile = faults.load_profile(str(path))
        assert profile.name == path.stem and profile.description
    combined = faults.load_profile(str(repo_root / "examples" / "faults" / "compass_offset_lossy_link.yaml"))
    assert combined.link.drop_rate == 0.4 and combined.link.seed == 42
    values, _restore = combined.resolve({"SIM_MAG_OFS_X": 0.0})          # falls back to the older name
    assert values == {"SIM_MAG_OFS_X": 150.0}
    sag = faults.load_profile(str(repo_root / "examples" / "faults" / "battery_step_sag.yaml"))
    assert sag.resolve({"SIM_BATT_VOLTAGE": 16.8})[0] == {"SIM_BATT_VOLTAGE": 14.8}


def test_example_missions(repo_root):
    for path in sorted((repo_root / "examples" / "missions").glob("*.yaml")):
        assert mission.load_plan(str(path)).waypoints


def test_example_gates_and_thresholds(repo_root):
    gates = diff.load_gates(repo_root / "examples" / "gates" / "strict.yaml")
    assert gates["landing_cep_cm"] == {"max": 30.0, "max_increase": 10.0}
    assert set(gates) == set(diff.DEFAULT_GATES)
    limits = load_thresholds(repo_root / "examples" / "thresholds" / "small_quad.yaml")
    assert limits["landing"]["cep50_cm"] == {"warn": 30.0, "fail": 100.0}
    assert limits["battery"]["pack_ir_mohm"] == {"warn": 30.0, "fail": 50.0}


def test_example_companion_timeline(repo_root):
    timeline = companion.load(repo_root / "examples" / "companion" / "timeline_sample.jsonl")
    assert len(timeline.records) == 9 and timeline.skipped_lines == 0
    assert len(timeline.of("frame")) == 4 and len(timeline.of("landing_target")) == 2
    assert [r.fc_t for r in timeline.of("timesync")] == pytest.approx([41.25, 42.2501, 43.25])


def test_example_gps_dropout_log_fails_the_ekf_gates(repo_root, sitl_analysis):
    """The README preview and quick start compare the tracked fixture with this faulted SITL replay."""
    from flight_time_machine.scorecard import AnalyzeOptions, analyze_file

    log = repo_root / "examples" / "logs" / "sitl_hover_gps_dropout.bin"
    candidate = analyze_file(log, AnalyzeOptions(battery_profile="lipo-4s")).scorecard
    assert candidate["status"] == "FAIL"
    card = diff.compare(sitl_analysis.scorecard, candidate)
    assert card["verdict"] == "FAIL"
    status = {gate["gate"]: gate["status"] for gate in card["gates"]}
    assert status == {"ekf_max_innovation_ratio": "PASS", "ekf_failsafes": "FAIL", "ekf_position_lost_s": "FAIL",
                      "recovery_time_s": "PASS", "alt_overshoot_m": "PASS", "landing_cep_cm": "PASS"}
    assert card["summary"].startswith("2 of 6 gates failed")
