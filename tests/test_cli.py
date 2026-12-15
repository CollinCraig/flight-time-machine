"""The ``ftm`` command line, driven in process."""
from __future__ import annotations

import json
from importlib.metadata import version
from pathlib import Path, PureWindowsPath
import subprocess
import sys

import pytest

from flight_time_machine import __version__, cli
from flight_time_machine.replay import sitl


def run(capsys, *argv: str) -> tuple[int, str, str]:
    code = cli.main(list(argv))
    captured = capsys.readouterr()
    return code, captured.out, captured.err


def test_help_lists_every_command(capsys):
    with pytest.raises(SystemExit) as stop:
        cli.main(["--help"])
    assert stop.value.code == 0
    out = capsys.readouterr().out
    for command in ("analyze", "replay", "inject", "diff", "diff-batch", "plan", "trim", "profiles", "hil"):
        assert command in out
    assert "FTM_ARDUCOPTER_BIN" in out and "--arducopter-bin" in out


def test_version_and_module_entry_point():
    assert version("flight-time-machine") == __version__
    done = subprocess.run([sys.executable, "-m", "flight_time_machine.cli", "--version"], capture_output=True,
                          text=True, timeout=120)
    assert done.returncode == 0 and done.stdout.strip() == f"flight-time-machine {__version__}"


def test_analyze_writes_scorecard_and_report(capsys, sitl_fixture, tmp_path):
    json_out, html_out = tmp_path / "out" / "scorecard.json", tmp_path / "out" / "report.html"
    code, out, err = run(capsys, "analyze", str(sitl_fixture), "--battery-profile", "lipo-4s",
                         "--json-out", str(json_out), "--html-out", str(html_out), "--strict")
    assert code == 0 and err == ""
    assert "overall: PASS" in out and "IMU vibration" in out and "ArduCopter V4.8.0-dev" in out
    card = json.loads(json_out.read_text(encoding="utf-8"))
    assert card["schema"] == "ftm.scorecard/1" and card["status"] == "PASS"
    assert card["battery_profile"]["name"] == "lipo-4s"
    assert set(card["subsystems"]) == {"vibration", "estimator", "battery", "tracking", "landing", "companion"}
    for sub in card["subsystems"].values():
        assert {"title", "status", "score", "checks", "summary"} <= set(sub)
        for check in sub["checks"]:
            assert {"metric", "value", "unit", "warn", "fail", "status", "score"} <= set(check)
    document = html_out.read_text(encoding="utf-8")
    assert document.startswith("<!doctype html>") and "<svg" in document and "https://" not in document


def test_analyze_px4_with_companion_and_cells(capsys, px4_log, companion_file, tmp_path):
    json_out = tmp_path / "px4.json"
    code, out, _err = run(capsys, "analyze", str(px4_log), "--battery-profile", "liion-4s-21700",
                          "--companion-jsonl", str(companion_file), "--capacity-mah", "4000",
                          "--json-out", str(json_out))
    assert code == 0 and "px4 log" in out and "Companion sync" in out and "overall: WARN" in out
    card = json.loads(json_out.read_text(encoding="utf-8"))
    assert card["metrics"]["companion"]["synced"] is True
    assert card["metrics"]["battery"]["capacity_mah"] == 4000.0


def test_strict_mode_and_thresholds(capsys, sitl_fixture, tmp_path):
    limits = tmp_path / "strict.yaml"
    limits.write_text("tracking:\n  yaw_rmse_deg: {warn: 0.1, fail: 0.2}\n", encoding="utf-8")
    code, out, _err = run(capsys, "analyze", str(sitl_fixture), "--thresholds", str(limits))
    assert code == 0 and "overall: FAIL" in out and "FAIL: Yaw tracking RMSE" in out
    code, _out, _err = run(capsys, "analyze", str(sitl_fixture), "--thresholds", str(limits), "--strict")
    assert code == 1


def test_fault_window_option(capsys, sitl_fixture, tmp_path):
    json_out = tmp_path / "fault.json"
    code, out, _err = run(capsys, "analyze", str(sitl_fixture), "--fault-window", "55", "60",
                          "--json-out", str(json_out))
    assert code == 0 and "fault window: 55.0 s to 60.0 s" in out
    recovery = json.loads(json_out.read_text(encoding="utf-8"))["metrics"]["fault_recovery"]
    assert recovery["available"] and recovery["recovered"] and recovery["recovery_time_s"] < 1.0


def test_errors_are_one_clean_line(capsys, tmp_path):
    code, out, err = run(capsys, "analyze", str(tmp_path / "nope.bin"))
    assert code == 2 and out == "" and err.strip() == "ftm: error: log file not found: nope.bin"
    code, _out, err = run(capsys, "analyze", __file__)
    assert code == 2 and "unsupported log type" in err
    with pytest.raises(SystemExit) as stop:
        cli.main(["analyze"])
    assert stop.value.code == 2


def test_diff_command_exit_codes(capsys, sitl_fixture, tmp_path):
    json_out, html_out = tmp_path / "diff.json", tmp_path / "diff.html"
    code, out, _err = run(capsys, "diff", str(sitl_fixture), str(sitl_fixture), "--json-out", str(json_out),
                          "--html-out", str(html_out))
    assert code == 0 and "verdict: PASS" in out
    card = json.loads(json_out.read_text(encoding="utf-8"))
    assert card["schema"] == "ftm.diff/1" and card["verdict"] == "PASS"
    assert "Regression Diff Card" in html_out.read_text(encoding="utf-8")
    gates = tmp_path / "gates.yaml"
    gates.write_text("landing_cep_cm: {max: 0.5}\n", encoding="utf-8")
    code, out, _err = run(capsys, "diff", str(sitl_fixture), str(sitl_fixture), "--gates", str(gates))
    assert code == 1 and "verdict: FAIL" in out and "Landing CEP50" in out
    code, _out, _err = run(capsys, "diff", str(sitl_fixture), str(sitl_fixture), "--gates", str(gates),
                           "--report-only")
    assert code == 0


def test_batch_matches_separate_diffs(capsys, sitl_fixture, sitl_analysis, tmp_path, monkeypatch):
    from flight_time_machine import diff, scorecard
    base = str(sitl_fixture)
    bad = json.loads(json.dumps(sitl_analysis.scorecard))
    bad["metrics"]["landing"]["cep50_cm"] = 500
    candidate = str(scorecard.write_json(bad, tmp_path / "candidate.json"))
    repeated = tmp_path / "repeat.bin"
    repeated.write_bytes(sitl_fixture.read_bytes())
    candidates = [candidate, str(repeated), str(repeated)]
    pattern = str(tmp_path / "report-{index}")
    args = ["--json-out", pattern + ".json", "--html-out", pattern + ".html"]
    expected = []
    reports = {}
    for index, path in enumerate(candidates, 1):
        outputs = [arg.replace("{index}", str(index)) for arg in args]
        code, out, err = run(capsys, "diff", base, path, *outputs)
        assert code == (1 if index == 1 else 0) and not err
        expected.append(out)
        for name in outputs[1::2]:
            reports[name] = Path(name).read_bytes()
            Path(name).write_bytes(b"old")

    loads = []
    original = diff.analyze_file

    def counted(path, options):
        loads.append(path)
        return original(path, options)

    monkeypatch.setattr(diff, "analyze_file", counted)
    assert run(capsys, "diff-batch", base, *candidates, *args) == (1, "".join(expected), "")
    assert loads == [sitl_fixture, repeated, repeated]
    assert all(Path(name).read_bytes() == data for name, data in reports.items())
    assert run(capsys, "diff-batch", base, candidate, "--report-only")[0] == 0
    assert len(loads) == 4  # a new command starts fresh


def test_invalid_baselines_stop_before_first_candidate(capsys, tmp_path, sitl_analysis):
    bad_log = tmp_path / "bad.bin"
    bad_log.write_bytes(b"garbage")
    bad_json = tmp_path / "bad.json"
    bad_json.write_bytes(b"[]")
    card = json.loads(json.dumps(sitl_analysis.scorecard))
    card["metrics"]["landing"]["cep50_cm"] = float("nan")
    invalid = tmp_path / "invalid.json"
    invalid.write_text(json.dumps(card), encoding="utf-8")
    pattern = str(tmp_path / "diff-{index}.json")
    for base, extra in ((bad_log, []), (bad_log, ["--fault-window", "2", "4"]),
                        (bad_json, []), (invalid, []), (tmp_path / "missing.bin", [])):
        args = [str(base), "unread.bin", "--report-only", *extra]
        single = run(capsys, "diff", *args)
        assert single[0] == 2 and not single[1] and base.name in single[2]
        assert run(capsys, "diff-batch", *args, "--json-out", pattern) == single
        assert not (tmp_path / "diff-1.json").exists()


def test_batch_errors_keep_earlier_reports(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = str(write_json(sitl_analysis.scorecard, tmp_path / "base.json"))
    wrong = tmp_path / "wrong.json"
    wrong.write_text("{}", encoding="utf-8")
    pattern = str(tmp_path / "diff-{index}.json")
    for path in (wrong, tmp_path / "missing.bin"):
        single = run(capsys, "diff", base, str(path))
        assert single[0] == 2
        target = tmp_path / "diff-2.json"
        target.write_bytes(b"previous")
        code, out, err = run(capsys, "diff-batch", base, base, str(path), base, "--json-out", pattern)
        assert code == 2 and err == single[2] and out.count("verdict:") == 1
        assert json.loads((tmp_path / "diff-1.json").read_bytes())["schema"] == "ftm.diff/1"
        assert target.read_bytes() == b"previous" and not (tmp_path / "diff-3.json").exists()
    for args in (["--json-out", base], ["--json-out", pattern, "--html-out", pattern],
                 ["--json-out", pattern, "--gates", str(tmp_path / "diff-2.json")]):
        code, out, err = run(capsys, "diff-batch", base, base, base, *args)
        assert code == 2 and not out and "batch output" in err


def test_replay_compare_mode_with_existing_logs(capsys, sitl_fixture, tmp_path):
    html_out = tmp_path / "compare.html"
    code, out, _err = run(capsys, "replay", "--baseline", str(sitl_fixture), "--candidate", str(sitl_fixture),
                          "--html-out", str(html_out))
    assert code == 0 and "verdict: PASS" in out and html_out.is_file()


def test_replay_argument_checks(capsys, sitl_fixture, tmp_path, monkeypatch):
    monkeypatch.delenv(sitl.ENV_BIN, raising=False)
    code, _out, err = run(capsys, "replay", "--mission", "hover")
    assert code == 2 and "--out is required" in err
    code, _out, err = run(capsys, "replay", "--out", str(tmp_path / "x.bin"))
    assert code == 2 and "exactly one of --log" in err
    code, _out, err = run(capsys, "replay", "--baseline", str(sitl_fixture))
    assert code == 2 and "--baseline and --candidate go together" in err
    code, _out, err = run(capsys, "replay", "--mission", "hover", "--out", str(tmp_path / "x.bin"))
    assert code == 2 and "--arducopter-bin" in err and "FTM_ARDUCOPTER_BIN" in err
    assert not (tmp_path / "x.bin").exists()
    code, _out, err = run(capsys, "inject", "--mission", "hover", "--profile", "no-such-fault",
                          "--out", str(tmp_path / "x.bin"))
    assert code == 2 and "unknown fault profile" in err
    # A candidate that does not exist has to be flown, which needs the simulator path.
    code, out, err = run(capsys, "replay", "--baseline", str(sitl_fixture), "--candidate",
                         str(tmp_path / "new.bin"), "--fault", "gps-dropout")
    assert code == 2 and "replaying the baseline timeline" in out and "--arducopter-bin" in err


def test_plan_and_trim_and_profiles(capsys, sitl_fixture, tmp_path):
    code, out, _err = run(capsys, "plan", str(sitl_fixture))
    plan = json.loads(out)
    assert code == 0 and plan["takeoff_alt_m"] == 5.0 and len(plan["waypoints"]) == 2
    code, out, _err = run(capsys, "plan", str(sitl_fixture), "--out", str(tmp_path / "plan.yaml"))
    assert code == 0 and (tmp_path / "plan.yaml").is_file() and "2 targets" in out
    code, out, _err = run(capsys, "trim", str(sitl_fixture), "--out", str(tmp_path / "small.bin"))
    assert code == 0 and (tmp_path / "small.bin").stat().st_size == sitl_fixture.stat().st_size
    code, out, _err = run(capsys, "profiles")
    assert code == 0
    for name in ("gps-dropout", "optical-flow-dropout", "compass-interference", "battery-sag", "link-blackout",
                 "link-degraded", "nominal-box", "lipo-4s", "liion-4s-21700"):
        assert name in out


def test_hil_commands_on_the_mock_device(capsys, sitl_fixture, tmp_path):
    code, out, _err = run(capsys, "hil", "selftest")
    assert code == 0 and "selftest: 12 of 12 steps passed" in out and "loopback (mock device)" in out
    result_path = tmp_path / "feed.json"
    code, out, _err = run(capsys, "hil", "feed", str(sitl_fixture), "--max-seconds", "6", "--imu-noise-mg", "40",
                          "--imu-clip-mg", "800", "--seed", "5", "--json-out", str(result_path))
    assert code == 0 and "CRC errors 0, sequence gaps 0" in out
    result = json.loads(result_path.read_text(encoding="utf-8"))
    assert result["frames_sent"] == 300 and result["clip_count"] > 100 and len(result["stream_sha256"]) == 64
    code, out, _err = run(capsys, "hil", "feed", str(sitl_fixture), "--max-seconds", "6", "--dry-run")
    assert code == 0 and result["stream_sha256"] in out          # the same log always gives the same stream
    code, out, _err = run(capsys, "hil", "monitor", "--seconds", "1")
    assert code == 0 and "accel (0, 0, 1000) mg" in out and "pack 15500 mV" in out
    code, _out, err = run(capsys, "hil", "selftest", "--port", "FTM_NO_SUCH_PORT")
    assert code == 2 and "cannot open FTM_NO_SUCH_PORT" in err


def test_output_survives_a_narrow_console_encoding(sitl_fixture):
    done = subprocess.run([sys.executable, "-m", "flight_time_machine.cli", "analyze", str(sitl_fixture)],
                          capture_output=True, timeout=300, env={**__import__("os").environ,
                                                                 "PYTHONIOENCODING": "ascii"})
    assert done.returncode == 0 and b"overall: PASS" in done.stdout


def test_nonfinite_json_numbers_are_rejected_before_reporting(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = str(write_json(sitl_analysis.scorecard, tmp_path / "base.json"))
    text = Path(base).read_text(encoding="utf-8")
    pattern = str(tmp_path / "diff-{index}.json")
    for token in ("NaN", "Infinity", "-Infinity", "1e999"):
        card = json.loads(text)
        card["metrics"]["battery"]["ir_mohm"] = 12345.5   # informational row, not a gate
        bad = tmp_path / "bad.json"
        bad.write_text(json.dumps(card).replace("12345.5", token), encoding="utf-8")
        for command, args in (("diff", [base, str(bad)]), ("diff", [str(bad), base]),
                              ("diff-batch", [base, str(bad), "--json-out", pattern])):
            code, out, err = run(capsys, command, *args)
            assert code == 2 and not out and "bad.json" in err and "non-finite" in err, (token, command, err)
        assert not (tmp_path / "diff-1.json").exists()


def test_malformed_json_names_the_file(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = str(write_json(sitl_analysis.scorecard, tmp_path / "base.json"))
    broken = tmp_path / "broken.json"
    broken.write_text("{", encoding="utf-8")
    code, out, err = run(capsys, "diff-batch", base, base, str(broken))
    assert code == 2 and "broken.json" in err and out.count("verdict: PASS") == 1


def test_preflight_original_parents(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = write_json(sitl_analysis.scorecard, tmp_path / "base.json")
    (tmp_path / "file-1").mkdir()
    regular = tmp_path / "file-2"
    regular.write_bytes(b"regular")
    reports = [tmp_path / f"report-{i}.json" for i in (1, 2)]
    for report in reports:
        report.write_bytes(b"previous")
    pattern = tmp_path / "file-{index}" / ".." / "report-{index}.json"
    args = ["diff-batch", str(base), str(base), str(base), "--json-out", str(pattern)]
    code, out, err = run(capsys, *args)
    assert [p.read_bytes() for p in reports] == [b"previous", b"previous"]
    assert regular.read_bytes() == b"regular"
    assert code == 2 and not out and "conflicts" in err
    assert run(capsys, *args[:-1], str(pattern).replace("file-{index}", "file-1"))[0] == 0
    assert all(json.loads(p.read_bytes())["verdict"] == "PASS" for p in reports)


def test_preflight_planned_parent(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = write_json(sitl_analysis.scorecard, tmp_path / "base.json")
    output = tmp_path / "file-{index}"
    nested = output / ".." / "report-{index}.html"
    code, out, err = run(capsys, "diff-batch", str(base), str(base),
                         "--json-out", str(output), "--html-out", str(nested))
    assert not (tmp_path / "file-1").exists()
    assert code == 2 and not out and "conflicts" in err


@pytest.mark.skipif(sys.platform != "win32", reason="Windows extended paths")
def test_extended_inputs_without_outputs(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = write_json(sitl_analysis.scorecard, tmp_path / "base-1.json")
    original = base.read_bytes()
    extended = "\\\\?\\" + str(base.resolve())
    for pair in ((extended, str(base)), (str(base), extended)):
        assert run(capsys, "diff-batch", *pair) == run(capsys, "diff", *pair)
        code, out, err = run(capsys, "diff-batch", *pair, "--json-out", str(tmp_path / "base-{index}.json"))
        assert code == 2 and not out and "conflicts" in err
        assert base.read_bytes() == original


def test_missing_log_metadata(capsys, tmp_path, sitl_analysis):
    from flight_time_machine import diff
    from flight_time_machine.scorecard import write_json
    base = write_json(sitl_analysis.scorecard, tmp_path / "base.json")
    bad = tmp_path / "bad.json"
    for fields in ({}, {"log": {}}, {"log": None}, {"log": {"file": 1}}, {"log": {"file": ""}}):
        card = {"schema": "ftm.scorecard/1", "metrics": {"battery": {}}, **fields}
        bad.write_text(json.dumps(card), encoding="utf-8")
        with pytest.raises(diff.DiffError, match=r"bad\.json: invalid log\.file"):
            diff.load_side(bad)
        with pytest.raises(diff.DiffError, match=r"log\.file"):
            diff.compare(sitl_analysis.scorecard, card)
        for cmd in ("diff", "diff-batch"):
            code, out, err = run(capsys, cmd, str(base), str(bad), "--report-only")
            assert code == 2 and not out and "bad.json: invalid log.file" in err


def test_oversized_gate_integer(capsys, tmp_path, sitl_analysis):
    from flight_time_machine import diff
    card = json.loads(json.dumps(sitl_analysis.scorecard))
    card["metrics"]["landing"]["cep50_cm"] = 10**399
    bad = tmp_path / "huge.json"
    bad.write_text(json.dumps(card), encoding="utf-8")
    with pytest.raises(diff.DiffError, match=r"huge\.json: invalid landing\.cep50_cm"):
        diff.load_side(bad)
    for cmd in ("diff", "diff-batch"):
        code, out, err = run(capsys, cmd, str(bad), "unread.bin", "--report-only")
        assert code == 2 and not out and "huge.json: invalid landing.cep50_cm" in err


def test_invalid_gate_limits(capsys, tmp_path, sitl_fixture):
    gates = tmp_path / "limits.yaml"
    from flight_time_machine import diff
    for limits in ("{max: .nan}", "{max_increase: .inf}", "null", "{max: true}", "{mx: 5}", "{}",
                   "{max: null}", "{max: [1]}", "{max: {}}", "{max: bad}"):
        gates.write_text(f"landing_cep_cm: {limits}", encoding="utf-8")
        with pytest.raises(diff.DiffError) as caught:
            diff.load_gates(gates)
        expected = "limits.yaml: invalid landing_cep_cm"
        if limits.startswith("{max"):
            expected += "." + limits[1:].split(":")[0]
        assert str(caught.value) == expected
        code, out, err = run(capsys, "diff-batch", str(sitl_fixture), str(sitl_fixture), "--gates", str(gates))
        assert code == 2 and not out and expected in err


def test_zero_graded_gates_is_not_a_pass(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = str(write_json(sitl_analysis.scorecard, tmp_path / "base.json"))
    card = json.loads(json.dumps(sitl_analysis.scorecard))
    for section in ("estimator", "tracking", "landing"):
        card["metrics"][section] = {"available": False, "reason": "not logged"}
    assert card["status"] != "NA"
    partial = str(write_json(card, tmp_path / "partial.json"))
    out_json = tmp_path / "card.json"
    code, out, err = run(capsys, "diff", base, partial, "--json-out", str(out_json))
    assert code == 2 and not out and "0 graded gates" in err and not out_json.exists()
    assert run(capsys, "diff", base, partial, "--report-only")[0] == 2
    code, out, err = run(capsys, "diff-batch", base, base, partial)
    assert code == 2 and out.count("verdict: PASS") == 1 and "0 graded gates" in err
    assert run(capsys, "diff", partial, base)[0] == 0   # a sparse baseline still grades absolute limits


def test_batch_preflights_case_aliases(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    target = tmp_path / "report-1"
    target.write_bytes(b"keep")
    args = cli.build_parser().parse_args(["diff-batch", "base.bin", "candidate.bin",
                                          "--json-out", "new-{index}", "--html-out", "NEW-{index}"])
    if (tmp_path / "REPORT-1").exists():
        with pytest.raises(ValueError, match="batch output"):
            list(cli._batch_outputs(args))
    else:
        assert list(cli._batch_outputs(args)) == [["new-1", "NEW-1"]]
    monkeypatch.setattr(cli, "_case_insensitive", lambda path: True)
    with pytest.raises(ValueError, match="batch output"):
        list(cli._batch_outputs(args))
    assert list(tmp_path.iterdir()) == [target] and target.read_bytes() == b"keep"


def test_batch_case_probe_fails_closed(tmp_path, monkeypatch):
    import tempfile

    def denied(**kwargs):
        raise PermissionError

    monkeypatch.setattr(tempfile, "NamedTemporaryFile", denied)
    assert cli._case_insensitive(tmp_path / "out.json")
    assert cli._case_insensitive(Path(tmp_path.anchor))


def test_windows_batch_components():
    for text in ("out.json.", "out.json ", "dir. /out", "out:stream", r"\\?\C:\out"):
        assert cli._ambiguous_windows_path(PureWindowsPath(text))
    assert not cli._ambiguous_windows_path(PureWindowsPath(r"C:\dir\..\new file.json"))


def test_batch_aliases_preserve_inputs_and_outputs(capsys, tmp_path, sitl_analysis, monkeypatch):
    from flight_time_machine.scorecard import write_json
    monkeypatch.chdir(tmp_path)
    base = write_json(sitl_analysis.scorecard, Path("caf\u00e9-1.json"))
    original = base.read_bytes()
    aliases = [("r\u00e9sult-{index}.json", "re\u0301sult-{index}.json"),
               ("caf\u00e9-{index}", "cafe\u0301-{index}/child"),
               ("new-{index}", "cafe\u0301-{index}.json")]
    if sys.platform == "win32":
        for suffix in (".", " "):
            aliases.append(("out-{index}.json", "out-{index}.json" + suffix))
            aliases.append(("new-{index}", "caf\u00e9-{index}.json" + suffix))
    for first, second in aliases:
        for a, b in ((first, second), (second, first)):
            code, out, err = run(capsys, "diff-batch", str(base), str(base), "--json-out", a, "--html-out", b)
            assert code == 2 and not out and "batch output" in err
            assert len(list(tmp_path.iterdir())) == 1 and base.read_bytes() == original


def test_batch_preflights_directory_conflicts(capsys, tmp_path, sitl_analysis):
    from flight_time_machine.scorecard import write_json
    base = str(write_json(sitl_analysis.scorecard, tmp_path / "base.json"))
    (tmp_path / "dir-2").mkdir()
    (tmp_path / "file-2").write_bytes(b"keep")
    report = str(tmp_path / "report-{index}")
    for other in ("dir-{index}", "file-{index}/child", "report-{index}/child"):
        code, out, err = run(capsys, "diff-batch", base, base, base, "--json-out", report,
                             "--html-out", str(tmp_path / other))
        assert code == 2 and not out and "batch output" in err
        assert not (tmp_path / "report-1").exists()


# ---- fail closed -------------------------------------------------------------------------------------
@pytest.fixture()
def strict_gates(tmp_path):
    path = tmp_path / "strict_gates.yaml"
    path.write_text("landing_cep_cm: {max: 0.5}\n", encoding="utf-8")
    return str(path)


def test_diff_never_passes_without_data(capsys, sitl_fixture, sitl_analysis, tmp_path):
    from flight_time_machine.scorecard import write_json
    base = str(sitl_fixture)
    data = sitl_fixture.read_bytes()
    stub = tmp_path / "stub.bin"                                 # the first 5%: nothing to grade, an error
    stub.write_bytes(data[:data.index(b"\xa3\x95", int(len(data) * 0.05))])
    code, out, err = run(capsys, "diff", base, str(stub))
    assert code == 2 and "verdict" not in out and "stub.bin" in err
    cut = tmp_path / "cut.bin"                                   # the first 30%: some gates have no data
    cut.write_bytes(data[:data.index(b"\xa3\x95", int(len(data) * 0.30))])
    code, out, _err = run(capsys, "diff", base, str(cut))
    assert code == 1 and "verdict: FAIL" in out and "no data" in out and "verdict: PASS" not in out
    assert run(capsys, "diff", base, str(cut), "--allow-na", "--require-graded", "5")[0] == 1
    assert run(capsys, "diff", base, str(cut), "--report-only")[0] == 0
    # A scorecard that lost one measurement fails that gate; with NA allowed, the count still decides.
    lost = json.loads(json.dumps(sitl_analysis.scorecard))
    del lost["metrics"]["landing"]["cep50_cm"]
    partial = str(write_json(lost, tmp_path / "partial.json"))
    code, out, _err = run(capsys, "diff", base, partial)
    assert code == 1 and "verdict: FAIL" in out and "no data" in out
    assert run(capsys, "diff", base, partial, "--allow-na")[0] == 0
    code, out, _err = run(capsys, "diff", base, partial, "--allow-na", "--require-graded", "5")
    assert code == 1 and "verdict: NO_DATA" in out and "4 of 6 gates could be graded" in out
    assert run(capsys, "diff", base, partial, "--allow-na", "--require-graded", "5", "--report-only")[0] == 0
    assert run(capsys, "diff-batch", base, base, partial)[0] == 1
    # Nothing usable at all stays an error (exit 2), with or without --allow-na and --report-only.
    empty = tmp_path / "empty.json"
    empty.write_text(json.dumps({**sitl_analysis.scorecard, "metrics": {}}), encoding="utf-8")
    for extra in ([], ["--allow-na"], ["--report-only"]):
        code, out, err = run(capsys, "diff", base, str(empty), *extra)
        assert code == 2 and not out and "empty.json" in err
    code, out, _err = run(capsys, "diff", base, base, "--require-graded", "6")
    assert code == 1 and "verdict: NO_DATA" in out
    assert run(capsys, "diff", base, base, "--require-graded", "5")[0] == 0
    code, _out, err = run(capsys, "diff", base, base, "--require-graded", "0")
    assert code == 2 and "must be graded" in err
    nan_scorecard = tmp_path / "nan.json"                        # not strict JSON, but Python reads it
    nan_scorecard.write_text(json.dumps({**sitl_analysis.scorecard, "series": None}).replace(
        '"cep50_cm": ', '"cep50_cm": NaN, "was": '), encoding="utf-8")
    code, out, err = run(capsys, "diff", base, str(nan_scorecard))
    assert code == 2 and not out and "nan.json" in err and "non-finite" in err
    for text in ("alt_overshoot_m: {max: .nan}\n", "alt_overshoot_m: {max: .inf}\n"):
        gates = tmp_path / "nan_gates.yaml"
        gates.write_text(text, encoding="utf-8")
        code, out, err = run(capsys, "diff", base, base, "--gates", str(gates))
        assert code == 2 and "nan_gates.yaml: invalid alt_overshoot_m.max" in err and "verdict" not in out


class _ClosedPipe:
    """A stdout whose reader went away."""
    encoding = "utf-8"

    def write(self, _text):
        raise BrokenPipeError(32, "Broken pipe")

    def flush(self):
        raise BrokenPipeError(32, "Broken pipe")


def test_a_failed_gate_is_never_exit_0_on_a_closed_stdout(capsys, sitl_fixture, strict_gates, tmp_path, monkeypatch):
    base = str(sitl_fixture)
    json_out = tmp_path / "closed.json"
    for argv, expected in ((["diff", base, base, "--gates", strict_gates, "--json-out", str(json_out)], 1),
                           (["diff", base, base, "--gates", strict_gates, "--json"], 1),
                           (["diff", base, base], 0),
                           (["diff", base, str(tmp_path / "missing.bin")], 2),
                           (["analyze", str(tmp_path / "missing.bin")], 2)):
        with monkeypatch.context() as patch:
            patch.setattr(sys, "stdout", _ClosedPipe())
            code = cli.main(argv)
            if not isinstance(sys.stdout, _ClosedPipe):
                sys.stdout.close()                               # the quiet replacement the CLI installed
        assert code == expected, argv
    assert json.loads(json_out.read_text(encoding="utf-8"))["verdict"] == "FAIL"   # the work was still done
    capsys.readouterr()


@pytest.mark.parametrize("extra, expected", [(["--gates", "GATES"], 1), ([], 0), (["--gates", "GATES", "--json"], 1)])
def test_exit_status_survives_a_reader_that_closes_the_pipe(sitl_fixture, strict_gates, extra, expected):
    argv = [sys.executable, "-m", "flight_time_machine.cli", "diff", str(sitl_fixture), str(sitl_fixture)]
    argv += [strict_gates if item == "GATES" else item for item in extra]
    process = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    process.stdout.close()                                       # like "ftm diff ... | head -0"
    stderr = process.stderr.read().decode("utf-8", "replace")
    process.stderr.close()
    assert process.wait(timeout=300) == expected
    assert "Traceback" not in stderr and "Exception ignored" not in stderr


# ---- the JSON result object --------------------------------------------------------------------------
def run_json(capsys, *argv: str) -> tuple[int, dict, str]:
    """Run with --json. Stdout must be exactly one JSON object on one line."""
    code, out, err = run(capsys, *argv)
    assert out.endswith("\n") and out.count("\n") == 1, out[:200]
    result = json.loads(out)
    assert list(result) == ["schema", "version", "command", "ok", "exit_code", "verdict", "data", "error"]
    assert result["schema"] == "ftm.result/1" and result["version"] == __version__
    assert result["exit_code"] == code and result["ok"] is (code == 0)
    return code, result, err


def test_json_result_for_diff(capsys, sitl_fixture, strict_gates, tmp_path):
    base = str(sitl_fixture)
    code, result, err = run_json(capsys, "diff", base, base, "--json", "--json-out", str(tmp_path / "card.json"))
    assert code == 0 and result["command"] == "diff" and result["verdict"] == "PASS" and result["error"] is None
    assert "verdict: PASS" in err                               # the text for people moved to stderr
    card = result["data"]["card"]
    assert card["schema"] == "ftm.diff/1" and card["graded"] == 5 and "series" not in card
    assert result["data"]["files"] == {"json": str(tmp_path / "card.json")}
    code, result, _err = run_json(capsys, "--json", "diff", base, base, "--gates", strict_gates)
    assert code == 1 and result["verdict"] == "FAIL" and result["error"]["code"] == "gate_failed"
    assert "Landing CEP50" in result["error"]["message"]
    code, result, _err = run_json(capsys, "diff", base, base, "--gates", strict_gates, "--report-only", "--json")
    assert code == 0 and result["ok"] and result["verdict"] == "FAIL" and result["error"]["code"] == "gate_failed"
    code, result, _err = run_json(capsys, "diff", base, base, "--require-graded", "6", "--json")
    assert code == 1 and result["verdict"] == "NO_DATA" and result["error"]["code"] == "no_data"
    code, result, _err = run_json(capsys, "diff-batch", base, base, base, "--json")
    assert code == 0 and result["command"] == "diff-batch" and len(result["data"]["cards"]) == 2
    first = run(capsys, "diff", base, base, "--json")[1]
    assert first == run(capsys, "diff", base, base, "--json")[1]   # the same input gives the same bytes


def test_json_result_for_errors(capsys, sitl_fixture, tmp_path):
    code, result, err = run_json(capsys, "analyze", str(tmp_path / "nope.bin"), "--json")
    assert code == 2 and result["verdict"] is None and result["data"] is None
    assert result["error"] == {"code": "not_found", "message": "log file not found: nope.bin"}
    assert err.strip() == "ftm: error: log file not found: nope.bin"
    code, result, _err = run_json(capsys, "diff", str(sitl_fixture), __file__, "--json")
    assert code == 2 and result["error"]["code"] == "bad_input"
    with pytest.raises(SystemExit) as stop:                     # a usage error is still reported as an object
        cli.main(["diff", "--json"])
    captured = capsys.readouterr()
    result = json.loads(captured.out)
    assert stop.value.code == 2 and result["exit_code"] == 2 and not result["ok"]
    assert result["error"]["code"] == "usage" and "required" in result["error"]["message"]
    assert "usage: ftm diff" in captured.err


def test_json_result_for_analyze_and_the_other_commands(capsys, sitl_fixture, tmp_path):
    code, result, err = run_json(capsys, "analyze", str(sitl_fixture), "--json")
    assert code == 0 and result["verdict"] == "PASS" and "overall: PASS" in err
    assert result["data"]["scorecard"]["schema"] == "ftm.scorecard/1" and "series" not in result["data"]["scorecard"]
    limits = tmp_path / "strict.yaml"
    limits.write_text("tracking:\n  yaw_rmse_deg: {warn: 0.1, fail: 0.2}\n", encoding="utf-8")
    code, result, _err = run_json(capsys, "analyze", str(sitl_fixture), "--thresholds", str(limits), "--json")
    assert code == 1 and result["verdict"] == "FAIL" and result["error"]["code"] == "flight_failed"
    code, result, _err = run_json(capsys, "plan", str(sitl_fixture), "--json")
    assert code == 0 and result["data"]["plan"]["takeoff_alt_m"] == 5.0
    code, result, _err = run_json(capsys, "profiles", "--json")
    assert code == 0 and "gps-dropout" in [row["name"] for row in result["data"]["fault_profiles"]]
    code, result, _err = run_json(capsys, "hil", "selftest", "--json")
    assert code == 0 and result["command"] == "hil selftest" and result["verdict"] == "PASS"
    assert len(result["data"]["steps"]) == 12 and all(row["ok"] for row in result["data"]["steps"])
    code, result, _err = run_json(capsys, "hil", "feed", str(sitl_fixture), "--max-seconds", "3", "--json")
    assert code == 0 and result["verdict"] == "PASS" and result["data"]["feed"]["clean"] is True
    code, result, _err = run_json(capsys, "hil", "feed", str(sitl_fixture), "--max-seconds", "3", "--dry-run",
                                  "--json")
    assert code == 0 and len(result["data"]["stream"]["stream_sha256"]) == 64


def test_selftest_command(capsys):
    code, out, err = run(capsys, "selftest", "--skip-firmware")
    assert code == 0 and err == "" and "selftest: 5 passed, 0 failed, 1 skipped" in out
    code, result, _err = run_json(capsys, "selftest", "--json")
    checks = {row["id"]: row["status"] for row in result["data"]["checks"]}
    assert code == 0 and result["verdict"] == "PASS"
    assert list(checks) == ["protocol.frames", "hil.loopback", "hil.sim_stop_replay", "hil.feed_refusal",
                            "diff.fail_closed", "firmware.parity"]
    assert set(list(checks.values())[:5]) == {"pass"} and checks["firmware.parity"] in ("pass", "skip")


def test_selftest_reports_a_failed_check(capsys, monkeypatch):
    from flight_time_machine import diff
    original = diff.compare
    monkeypatch.setattr(diff, "compare", lambda *a, **k: dict(original(*a, **k), verdict="PASS"))   # fails open
    code, result, _err = run_json(capsys, "selftest", "--skip-firmware", "--json")
    assert code == 1 and result["verdict"] == "FAIL" and result["error"]["code"] == "selftest_failed"
    assert {row["id"] for row in result["data"]["checks"] if row["status"] == "fail"} == {"diff.fail_closed"}


def test_hil_feed_reports_refused_commands(capsys, sitl_fixture, monkeypatch):
    from flight_time_machine.hil import HilBridge, LoopbackTransport

    def latched(_args):
        bridge = HilBridge(LoopbackTransport())
        bridge.heartbeat()
        bridge.transport.device.sim_stop_pressed = True
        bridge.wait(20)
        bridge.transport.device.sim_stop_pressed = False         # SIM STOP is latched: the device refuses the feed
        return bridge

    monkeypatch.setattr(cli, "_open_bridge", latched)
    argv = ["hil", "feed", str(sitl_fixture), "--max-seconds", "20", "--fault-window", "50", "55"]
    code, out, _err = run(capsys, *argv)
    assert code == 1 and "2 refused" in out and "feed: NOT CLEAN" in out and "CRC errors 0, sequence gaps 0" in out
    code, result, _err = run_json(capsys, *argv, "--json")
    assert code == 1 and result["verdict"] == "FAIL" and result["error"]["code"] == "feed_not_clean"
    feed = result["data"]["feed"]
    assert (feed["commands_sent"], feed["commands_acked"], feed["commands_denied"]) == (2, 0, 2)
    assert feed["samples_refused"] > 100 and feed["clean"] is False
    with pytest.raises(SystemExit):
        cli.main(["hil", "feed", str(sitl_fixture), "--rate", "0"])
    capsys.readouterr()
