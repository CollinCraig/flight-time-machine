"""Real simulator runs. They need an ArduCopter SITL binary:

    FTM_ARDUCOPTER_BIN=/path/to/ardupilot/build/sitl/bin/arducopter pytest -m sitl

On Windows the binary runs inside WSL (set FTM_WSL_DISTRO to pick the distribution).
Without FTM_ARDUCOPTER_BIN these tests are skipped.
"""
from __future__ import annotations

import os

import pytest

from flight_time_machine import cli, diff
from flight_time_machine.ingest import load_log
from flight_time_machine.metrics import phases
from flight_time_machine.replay import sitl
from flight_time_machine.replay.runner import load_run_record
from flight_time_machine.scorecard import AnalyzeOptions, analyze_file

pytestmark = [
    pytest.mark.sitl,
    pytest.mark.skipif(not os.environ.get(sitl.ENV_BIN), reason=f"{sitl.ENV_BIN} is not set"),
]


def _leftover_workdirs() -> set[str]:
    backend = sitl.pick_backend("auto")
    if backend.name == "wsl":
        done = sitl._run(backend._argv("find", "/tmp", "-maxdepth", "1", "-name", f"{sitl.WORKDIR_PREFIX}*"))
        return {line for line in done.stdout.split("\n") if line.strip()}
    import tempfile
    from pathlib import Path
    return {str(p) for p in Path(tempfile.gettempdir()).glob(f"{sitl.WORKDIR_PREFIX}*")}


@pytest.fixture(scope="module")
def hover_log(tmp_path_factory, repo_root):
    """Fly the example hover mission once for this module."""
    out = tmp_path_factory.mktemp("sitl") / "hover.bin"
    before = _leftover_workdirs()
    code = cli.main(["replay", "--mission", str(repo_root / "examples" / "missions" / "hover_small_log.yaml"),
                     "--out", str(out)])
    assert code == 0
    assert _leftover_workdirs() <= before, "the simulator left a scratch directory behind"
    return out


def test_headless_flight_lands_and_cleans_up(hover_log):
    record = load_run_record(hover_log)
    assert record["schema"] == "ftm.run/1" and record["outcome"] == "landed"
    assert record["cleanup"]["orphans_after"] is False
    assert record["cleanup"]["terminated"] or record["cleanup"]["killed"]
    assert [e["event"] for e in record["timeline"]] == ["armed", "takeoff", "waypoint", "waypoint", "end_action",
                                                       "disarmed"]
    assert record["log_bytes"] == hover_log.stat().st_size > 500_000
    assert "ArduCopter" in record["firmware"]


def test_flown_log_matches_the_tracked_fixture(hover_log, sitl_analysis):
    """The same mission flown again gives the same flight as the fixture in the repository."""
    fresh = analyze_file(hover_log, AnalyzeOptions(battery_profile="lipo-4s")).scorecard
    tracked = sitl_analysis.scorecard
    assert fresh["status"] == "PASS"
    assert fresh["flight"]["max_alt_m"] == pytest.approx(tracked["flight"]["max_alt_m"], abs=0.1)
    assert fresh["flight"]["air_time_s"] == pytest.approx(tracked["flight"]["air_time_s"], abs=1.5)
    assert fresh["metrics"]["battery"]["ir_mohm"] == pytest.approx(tracked["metrics"]["battery"]["ir_mohm"], abs=2.0)
    assert fresh["metrics"]["battery"]["peak_current_a"] == pytest.approx(
        tracked["metrics"]["battery"]["peak_current_a"], abs=1.0)
    assert fresh["metrics"]["landing"]["touchdown_speed_ms"] == pytest.approx(0.5, abs=0.1)
    assert fresh["metrics"]["landing"]["cep50_cm"] < 30.0
    card = diff.compare(tracked, fresh)
    assert card["verdict"] == "PASS", card["summary"]


def test_gps_dropout_replay_fails_the_regression_gates(hover_log, tmp_path):
    candidate = tmp_path / "gps_dropout.bin"
    json_out, html_out = tmp_path / "diff.json", tmp_path / "diff.html"
    before = _leftover_workdirs()
    code = cli.main(["replay", "--baseline", str(hover_log), "--candidate", str(candidate), "--fault",
                     "gps-dropout", "--onset", "8", "--duration", "12", "--json-out", str(json_out),
                     "--html-out", str(html_out)])
    assert _leftover_workdirs() <= before
    record = load_run_record(candidate)
    assert record["outcome"] == "landed" and record["cleanup"]["orphans_after"] is False
    assert record["fault_params"]["during"] == {"SIM_GPS1_ENABLE": 0.0}      # the name this binary really has
    assert record["fault_params"]["restore"] == {"SIM_GPS1_ENABLE": 1.0}
    window = record["fault_window"]
    assert window["end"] - window["start"] == pytest.approx(12.0, abs=0.5)
    assert window["start"] - record["t_arm_s"] == pytest.approx(8.0, abs=0.5)  # on the autopilot clock

    log = load_log(candidate)
    changes = [(name, value) for _t, name, value in log.param_changes if name == "SIM_GPS1_ENABLE"]
    assert changes[0] == ("SIM_GPS1_ENABLE", 0.0)
    card = analyze_file(candidate).scorecard
    assert card["fault_window"] is not None
    assert card["metrics"]["estimator"]["ekf_failsafe_count"] >= 1
    assert card["metrics"]["estimator"]["position_lost_s"] > 1.0
    assert card["subsystems"]["estimator"]["status"] == "FAIL"
    assert any(e["kind"] == "failsafe" for e in card["events"])

    assert code == 1                                                          # a failed gate is a non-zero exit
    import json
    result = json.loads(json_out.read_text(encoding="utf-8"))
    assert result["verdict"] == "FAIL" and result["groups"]["EKF stability"] == "FAIL"
    gates = {gate["gate"]: gate["status"] for gate in result["gates"]}
    assert gates["ekf_failsafes"] == "FAIL" and gates["ekf_position_lost_s"] == "FAIL"
    assert "Regression Diff Card" in html_out.read_text(encoding="utf-8")
    assert phases.primary_flight(log) is not None
