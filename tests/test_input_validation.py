"""Damaged, hostile and mistyped inputs are refused clearly, and one bad record never loses a whole file."""
from __future__ import annotations

import json
import math
import shutil
from pathlib import Path

import pytest

from flight_time_machine import cli, diff
from flight_time_machine.ingest import companion, load_log, px4
from flight_time_machine.profiles import BATTERY_METRICS, DEFAULT_THRESHOLDS, BatteryProfile, load_thresholds
from flight_time_machine.scorecard import _recorded_fault_window

EXIT_ERROR = 2


def run(capsys, *argv) -> tuple[int, str, str]:
    code = cli.main([str(a) for a in argv])
    captured = capsys.readouterr()
    return code, captured.out, captured.err


# ---- a file with no flight data is not a flight -----------------------------------------------------
NOISE = bytes((i * 131 + 17) % 256 for i in range(4096))


@pytest.mark.parametrize("name, content", [
    ("noise.bin", NOISE),
    ("one_byte.bin", b"\x00"),
    ("text.bin", b"this is not a flight log\n" * 40),
    ("noise.ulg", NOISE),
    ("magic_only.ulg", b"ULog\x01\x12\x35\x01" + bytes(8)),
    ("empty.bin", b""),
    ("empty.ulg", b""),
])
def test_a_file_without_flight_data_is_refused(capsys, tmp_path, name, content):
    """Before the fix a file of noise named ``.bin`` graded NA with exit 0 and a written report."""
    log = tmp_path / name
    log.write_bytes(content)
    json_out, html_out = tmp_path / "card.json", tmp_path / "report.html"
    code, out, err = run(capsys, "analyze", log, "--json-out", json_out, "--html-out", html_out)
    assert code == EXIT_ERROR, f"exit {code}\n{out}"
    assert err.startswith("ftm: error:") and "Traceback" not in err
    assert "overall:" not in out
    assert not json_out.exists() and not html_out.exists(), "no report for a file that is not a flight"
    with pytest.raises((ValueError, OSError)):
        load_log(log)


def test_only_the_header_of_a_real_log_is_refused(capsys, sitl_fixture, tmp_path):
    log = tmp_path / "header_only.bin"
    log.write_bytes(sitl_fixture.read_bytes()[:1000])      # record formats, but not one data record
    code, _out, err = run(capsys, "analyze", log, "--json-out", tmp_path / "card.json")
    assert code == EXIT_ERROR and "no flight data records found" in err
    assert not (tmp_path / "card.json").exists()


def test_a_log_that_ends_early_is_still_analyzed(capsys, sitl_fixture, tmp_path):
    """A log cut short by a power loss is real data: the guard must not turn it away."""
    data = sitl_fixture.read_bytes()
    log = tmp_path / "cut_short.bin"
    log.write_bytes(data[: len(data) * 2 // 3])
    code, out, _err = run(capsys, "analyze", log)
    assert code == 0 and "overall:" in out
    assert load_log(log).has("att")


def test_a_json_result_reports_bad_input(capsys, tmp_path):
    log = tmp_path / "noise.bin"
    log.write_bytes(NOISE)
    code, out, _err = run(capsys, "analyze", log, "--json")
    result = json.loads(out)
    assert code == EXIT_ERROR and result["ok"] is False and result["error"]["code"] == "bad_input"


# ---- threshold files --------------------------------------------------------------------------------
@pytest.mark.parametrize("text, message", [
    ("tracking:\n  yaw_rmse: {warn: 0.1, fail: 0.2}\n", "unknown tracking metric 'yaw_rmse'"),      # misspelled
    ("vibrations:\n  accel_rms_ms2: {warn: 1, fail: 2}\n", "unknown subsystem 'vibrations'"),
    ("battery:\n  pack_ir: {warn: 30, fail: 50}\n", "unknown battery metric 'pack_ir'"),
    ("landing:\n  cep50_cm: {warm: 20, fail: 50}\n", "unknown level 'warm'"),
    ("landing:\n  cep50_cm: {warn: .nan, fail: 50}\n", "finite number"),
    ("landing:\n  cep50_cm: {warn: 20, fail: .inf}\n", "finite number"),
    ("landing:\n  cep50_cm: {warn: 20, fail: -.inf}\n", "finite number"),
    ("landing:\n  cep50_cm: {warn: '20', fail: 50}\n", "must be a number"),
    ("landing:\n  cep50_cm: {warn: true, fail: 50}\n", "must be a number"),
    ("landing:\n  cep50_cm: {warn: [20], fail: 50}\n", "must be a number"),
    ("landing:\n  cep50_cm: 50\n", "must be a mapping"),
    ("landing:\n  cep50_cm: [20, 50]\n", "must be a mapping"),
    ("landing:\n  cep50_cm: {}\n", "must be a mapping"),
    ("landing: 5\n", "must be a mapping"),
    ("- 1\n- 2\n", "must hold one mapping"),
])
def test_a_threshold_file_with_a_mistake_is_refused(tmp_path, text, message):
    """A misspelled name was ignored before, so the looser default stayed in force without a word."""
    path = tmp_path / "limits.yaml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ValueError, match=message):
        load_thresholds(path)


def test_a_json_threshold_file_is_checked_the_same_way(tmp_path):
    path = tmp_path / "limits.json"
    path.write_text('{"landing": {"cep50_cm": {"warn": NaN, "fail": 50}}}', encoding="utf-8")
    with pytest.raises(ValueError, match="finite number"):
        load_thresholds(path)
    path.write_text('{"landing": {"cep50_cm": {"warn": 1' + "0" * 400 + ', "fail": 50}}}', encoding="utf-8")
    with pytest.raises(ValueError, match="finite number"):
        load_thresholds(path)


def test_a_mistyped_threshold_stops_the_analysis(capsys, sitl_fixture, tmp_path):
    limits = tmp_path / "strict.yaml"
    limits.write_text("tracking:\n  yaw_rmse: {warn: 0.1, fail: 0.2}\n", encoding="utf-8")
    code, out, err = run(capsys, "analyze", sitl_fixture, "--thresholds", limits, "--strict")
    assert code == EXIT_ERROR and "unknown tracking metric 'yaw_rmse'" in err and "overall: PASS" not in out


def test_every_real_threshold_name_is_accepted(tmp_path, repo_root):
    names = {sub: list(metrics) for sub, metrics in DEFAULT_THRESHOLDS.items() if sub != "battery"}
    names["battery"] = list(BATTERY_METRICS)
    path = tmp_path / "all.json"
    path.write_text(json.dumps({sub: {m: {"warn": 1, "fail": 2.5} for m in metrics} for sub, metrics in names.items()}),
                    encoding="utf-8")
    limits = load_thresholds(path)
    assert all(limits[sub][m] == {"warn": 1.0, "fail": 2.5} for sub, metrics in names.items() for m in metrics)
    # The names an override may use are the names the battery profile really produces.
    profile = BatteryProfile(name="t", chemistry="lipo", cells=4, capacity_mah=1.0, description="", cell_full_v=4.2,
                             cell_nominal_v=3.7, cell_warn_v=3.5, cell_fail_v=3.3, ir_warn_mohm_per_cell=8.0,
                             ir_fail_mohm_per_cell=15.0, harness_mohm=4.0, sag_warn_v_per_cell=0.3,
                             sag_fail_v_per_cell=0.5, usage_warn_pct=80.0, usage_fail_pct=95.0)
    assert set(profile.thresholds(4)) == set(BATTERY_METRICS)
    for example in (repo_root / "examples" / "thresholds").glob("*.yaml"):
        load_thresholds(example)
    assert DEFAULT_THRESHOLDS["battery"] == {}, "loading a file never changes the defaults"


# ---- companion timeline ------------------------------------------------------------------------------
def test_one_bad_companion_line_does_not_lose_the_file(tmp_path):
    lines = [
        '{"t": 1.0, "type": "frame", "frame_id": 1, "fc_boot_ms": 1000}',
        '{"t": NaN, "type": "frame", "frame_id": 2}',
        '{"t": Infinity, "type": "frame", "frame_id": 3}',
        '{"t": 1e999, "type": "frame", "frame_id": 4}',
        '{"t": 1' + "0" * 400 + ', "type": "frame", "frame_id": 5}',
        '{"t": 2.0, "type": "frame", "frame_id": 1' + "0" * 400 + '}',      # was OverflowError for the whole file
        '{"t": 3.0, "type": "detection", "x": NaN, "y": -Infinity, "confidence": 0.9, "latency_ms": 1e999}',
        '{"t": true, "type": "frame"}',
        "not json at all",
        "[1, 2, 3]",
        '{"t_ms": 4000, "type": "frame", "frame_id": 7}',
    ]
    path = tmp_path / "companion.jsonl"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    timeline = companion.load(path)
    assert [r.t for r in timeline.records] == [1.0, 2.0, 3.0, 4.0]
    assert timeline.skipped_lines == 7
    by_time = {r.t: r for r in timeline.records}
    assert by_time[2.0].frame_id is None
    detection = by_time[3.0]
    assert (detection.x, detection.y, detection.latency_ms, detection.confidence) == (None, None, None, 0.9)
    for record in timeline.records:
        for value in vars(record).values():
            assert not isinstance(value, float) or math.isfinite(value)


# ---- PX4 parameters -----------------------------------------------------------------------------------
def test_a_damaged_px4_parameter_is_skipped_not_fatal():
    assert px4._param_value(3) == 3.0 and px4._param_value(2.5) == 2.5
    for damaged in (b"\xff\xfe junk", "text", None, math.nan, math.inf, [1], 10 ** 400):
        assert px4._param_value(damaged) is None


# ---- diff ---------------------------------------------------------------------------------------------
def _scorecard(repo_root: Path, tmp_path: Path, name: str, **estimator) -> Path:
    data = json.loads((repo_root / "runs" / "nominal_scorecard.json").read_text(encoding="utf-8"))
    data["metrics"]["estimator"].update(estimator)
    path = tmp_path / name
    path.write_text(json.dumps(data), encoding="utf-8")
    return path


def test_a_difference_that_overflows_is_a_fail_not_a_crash(capsys, repo_root, tmp_path):
    """The two values are finite and their difference is not. The card could not be written before."""
    base = _scorecard(repo_root, tmp_path, "base.json", max_ratio=-1.7e308)
    cand = _scorecard(repo_root, tmp_path, "cand.json", max_ratio=1.7e308)
    out = tmp_path / "card.json"
    code, text, _err = run(capsys, "diff", base, cand, "--json-out", out, "--html-out", tmp_path / "card.html")
    assert code == 1 and "verdict: FAIL" in text, "a gate failure must be reported as one (exit 1), not as exit 2"
    card = json.loads(out.read_text(encoding="utf-8"))
    gate = next(g for g in card["gates"] if g["gate"] == "ekf_max_innovation_ratio")
    assert gate["status"] == "FAIL" and gate["delta"] is None
    assert (tmp_path / "card.html").read_text(encoding="utf-8").rstrip().endswith("</html>")


def test_numbers_too_large_for_a_float_are_no_measurement(repo_root, tmp_path):
    assert diff._finite(10 ** 400) is False and diff._finite(10 ** 300) is True
    assert diff._finite(True) is False and diff._finite(math.nan) is False and diff._finite("1") is False
    assert diff._delta(1.0, None, 4) is None and diff._delta(1.0, 3.5, 4) == 2.5
    assert diff._delta(-1.7e308, 1.7e308, 4) is None
    cand = _scorecard(repo_root, tmp_path, "huge.json", max_ratio=10 ** 400)
    with pytest.raises(diff.DiffError, match="invalid estimator.max_ratio"):
        diff.load_side(cand)


# ---- the run record next to a log ---------------------------------------------------------------------
@pytest.mark.parametrize("record, expected", [
    ({"fault_window": {"start": 12.5, "end": 20}}, (12.5, 20.0)),
    ({"fault_window": {"start": "12.5", "end": 20}}, None),        # was ValueError or a wrong type downstream
    ({"fault_window": {"start": "abc", "end": 20}}, None),
    ({"fault_window": {"start": 20, "end": 12.5}}, None),          # ends before it starts
    ({"fault_window": {"start": 5, "end": 5}}, None),
    ({"fault_window": {"start": True, "end": 20}}, None),
    ({"fault_window": {"start": [1], "end": {"a": 1}}}, None),
    ({"fault_window": {"start": 1}}, None),
    ({"fault_window": [1, 2]}, None),
    ({"fault_window": None}, None),
    ({}, None),
    ([1, 2, 3], None),
])
def test_only_a_real_window_is_taken_from_the_run_record(tmp_path, record, expected):
    log = tmp_path / "flight.bin"
    log.with_suffix(".run.json").write_text(json.dumps(record), encoding="utf-8")
    assert _recorded_fault_window(log) == expected


@pytest.mark.parametrize("text", ['{"fault_window": {"start": NaN, "end": 20}}',
                                  '{"fault_window": {"start": 1, "end": Infinity}}',
                                  '{"fault_window": {"start": 1, "end": 1' + "0" * 400 + "}}",
                                  "{not json", ""])
def test_a_damaged_run_record_gives_no_window(tmp_path, text):
    log = tmp_path / "flight.bin"
    log.with_suffix(".run.json").write_text(text, encoding="utf-8")
    assert _recorded_fault_window(log) is None


def test_a_damaged_run_record_does_not_stop_the_analysis(capsys, sitl_fixture, tmp_path):
    log = Path(shutil.copy(sitl_fixture, tmp_path / "flight.bin"))
    log.with_suffix(".run.json").write_text('{"fault_window": {"start": "soon", "end": NaN}}', encoding="utf-8")
    code, out, _err = run(capsys, "analyze", log, "--battery-profile", "lipo-4s")
    assert code == 0 and "overall: PASS" in out and "fault window" not in out
