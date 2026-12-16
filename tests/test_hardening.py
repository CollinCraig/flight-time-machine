"""Regression tests for the December 2026 security audit (findings P1-1 to P1-5 and P2-1 to P2-7).

Each test reproduces one finding with a crafted input. The commands that used to hang run in
a child process with a timeout, and an autouse guard turns any time grid of more than a million
points into a test failure, so the old behaviour fails fast here instead of hanging the suite or
allocating gigabytes.
"""
from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

import dataflash
import flight_time_machine
from flight_time_machine import cli
from flight_time_machine.ingest import load_log
from flight_time_machine.ingest.model import Event, FlightLog
from flight_time_machine.ingest.ulog_writer import ULogWriter
from flight_time_machine.metrics import phases
from flight_time_machine.scorecard import AnalyzeOptions, analyze_file, write_json

ROOT = Path(__file__).resolve().parents[1]
PACKAGE_PARENT = Path(flight_time_machine.__file__).resolve().parents[1]
HUGE = 1_000_000
ESCAPES = re.compile("[\x00-\x08\x0b-\x1f\x7f\x9b‪-‮⁦-⁩]")


class HugeAllocation(BaseException):
    """Not an Exception, so the CLI's error handler cannot turn it into a clean exit 2."""


@pytest.fixture(autouse=True)
def no_huge_arrays(monkeypatch):
    """Fail any np.arange of more than a million points before the memory is taken."""
    original = np.arange

    def guarded(*args, **kwargs):
        if len(args) >= 2 and all(isinstance(a, (int, float, np.floating, np.integer)) for a in args[:3]):
            start, stop = float(args[0]), float(args[1])
            step = float(args[2]) if len(args) > 2 else 1.0
            count = (stop - start) / step if step else float("inf")
            if not np.isfinite(count) or count > HUGE:
                raise HugeAllocation(f"np.arange({start}, {stop}, {step}) would hold {count:.3g} points")
        return original(*args, **kwargs)

    monkeypatch.setattr(np, "arange", guarded)


def ftm(*args, cwd=None, env=None, timeout=30):
    """Run ``ftm`` in a child process on the code under test. A hang is a test failure."""
    environment = dict(os.environ)
    environment["PYTHONPATH"] = str(PACKAGE_PARENT) + os.pathsep + environment.get("PYTHONPATH", "")
    environment.update(env or {})
    try:
        return subprocess.run([sys.executable, "-m", "flight_time_machine.cli", *map(str, args)], cwd=cwd,
                              env=environment, capture_output=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        pytest.fail(f"ftm {' '.join(map(str, args))} did not finish within {timeout} s")


def within(seconds: float, function):
    """Call ``function`` in a worker thread; a call that does not return in time fails the test."""
    outcome = {}

    def work():
        try:
            outcome["value"] = function()
        except BaseException as error:  # handed back to the test thread
            outcome["error"] = error

    worker = threading.Thread(target=work, daemon=True)
    worker.start()
    worker.join(seconds)
    if worker.is_alive():
        pytest.fail(f"did not finish within {seconds} s")
    if "error" in outcome:
        raise outcome["error"]
    return outcome["value"]


def run(capsys, *argv) -> tuple[int, str, str]:
    code = cli.main([str(a) for a in argv])
    out, err = capsys.readouterr()
    return code, out, err


# ---- P1-1: a FMT record with a Length under the header hung every log command ------------------------
@pytest.mark.parametrize("command", ["analyze", "trim", "diff", "plan"])
def test_zero_length_fmt_record_is_an_error_not_a_hang(tmp_path, sitl_fixture, command):
    bad = dataflash.zero_length_fmt(tmp_path / "fmt_len0.bin")
    assert bad.stat().st_size == 181
    argv = {"analyze": ["analyze", bad], "trim": ["trim", bad, "--out", tmp_path / "small.bin"],
            "diff": ["diff", sitl_fixture, bad], "plan": ["plan", bad]}[command]
    done = ftm(*argv)
    err = done.stderr.decode("utf-8", "replace")
    assert done.returncode == 2, err
    assert "damaged log" in err and "Traceback" not in err
    assert len(err.splitlines()) == 1


@pytest.mark.parametrize("length", [1, 2])
@pytest.mark.parametrize("fast_index", ["1", "0"])
def test_short_fmt_lengths_are_refused_by_both_pymavlink_indexers(tmp_path, length, fast_index):
    bad = dataflash.zero_length_fmt(tmp_path / f"fmt_len{length}.bin", length=length)
    done = ftm("analyze", bad, env={"PYMAVLINK_FAST_INDEX": fast_index})
    assert done.returncode == 2
    # e30feb4 skipped these records and reported "no flight data"; the cause must be named
    assert b"shorter than its 3-byte header" in done.stderr


def test_zero_length_fmt_record_is_refused_in_process(monkeypatch, tmp_path):
    from flight_time_machine.ingest import ardupilot
    bad = dataflash.zero_length_fmt(tmp_path / "fmt_len0.bin")
    for fast_index in ("1", "0"):
        monkeypatch.setenv("PYMAVLINK_FAST_INDEX", fast_index)
        with pytest.raises(ardupilot.DamagedLogError, match="fmt_len0.bin: damaged log"):
            within(20, lambda: load_log(bad))


# ---- P1-2: timestamps and the run record sized arrays ------------------------------------------------
def test_bounded_grid_refuses_a_huge_axis():
    from flight_time_machine.guards import MAX_GRID_POINTS, bounded_grid
    assert len(bounded_grid(0.0, 10.0, 0.05)) == 200
    with pytest.raises(ValueError, match="above the limit"):
        bounded_grid(0.0, MAX_GRID_POINTS * 0.05 * 1.01, 0.05)
    with pytest.raises(ValueError, match="not a finite"):
        bounded_grid(0.0, float("inf"), 0.05)


@pytest.mark.parametrize("span_s", [1.0e5, 1.6e7, 5.0e7])
def test_a_log_spanning_more_than_a_day_is_refused(capsys, tmp_path, span_s):
    """A 1.3 KB log with one far-off timestamp used to take 8 to 16 GB, and could still print PASS."""
    path = dataflash.long_span(tmp_path / "span.bin", span_s)
    assert path.stat().st_size < 2000
    with pytest.raises(ValueError, match="above the limit of 24 hours"):
        load_log(path)
    code, out, err = run(capsys, "analyze", path)
    assert code == 2 and "24 hours" in err and "PASS" not in out


def test_a_long_but_honest_span_is_still_analyzed(capsys, tmp_path):
    path = dataflash.long_span(tmp_path / "span.bin", 3600.0)
    code, out, err = run(capsys, "analyze", path)
    assert code == 0, err


@pytest.mark.parametrize("argv", [["plan"], ["hil", "feed", "--dry-run"]])
def test_plan_and_feed_refuse_a_long_span(capsys, tmp_path, argv):
    """``ftm plan`` wrote 2 million targets in 7 minutes; ``ftm hil feed`` used 13 GB."""
    path = dataflash.long_span(tmp_path / "span.bin", 4.0e6)
    code, _out, err = run(capsys, *argv, path)
    assert code == 2 and "24 hours" in err


def test_feed_rate_cannot_ask_for_millions_of_samples(capsys, sitl_fixture):
    code, _out, err = run(capsys, "hil", "feed", sitl_fixture, "--dry-run", "--rate", "1000000")
    assert code == 2 and "replay feed" in err


def _flight_with_record(tmp_path, sitl_fixture, record) -> Path:
    log = tmp_path / "flight.bin"
    shutil.copyfile(sitl_fixture, log)
    (tmp_path / "flight.run.json").write_text(record if isinstance(record, str) else json.dumps(record),
                                              encoding="utf-8")
    return log


def test_a_run_record_window_is_cut_to_the_log(tmp_path, sitl_fixture):
    """A genuine log plus a 49-byte run record used to take 14.6 GB and 62 s."""
    log = _flight_with_record(tmp_path, sitl_fixture, {"fault_window": {"start": 50.0, "end": 20000000.0}})
    started = time.monotonic()
    scorecard = analyze_file(log, AnalyzeOptions(battery_profile="lipo-4s")).scorecard
    assert time.monotonic() - started < 30
    start, end = scorecard["fault_window"]
    assert start == 50.0 and end <= 90.0


def test_a_run_record_window_outside_the_log_is_ignored(tmp_path, sitl_fixture):
    log = _flight_with_record(tmp_path, sitl_fixture, {"fault_window": {"start": 1.0e6, "end": 2.0e6}})
    scorecard = analyze_file(log).scorecard
    assert scorecard["fault_window"] is None
    assert any("does not overlap the log" in note for note in scorecard["log"]["notes"])


def test_the_fault_window_option_is_cut_and_checked(capsys, sitl_fixture):
    code, out, err = run(capsys, "analyze", sitl_fixture, "--fault-window", "50", "2e7")
    assert code == 0, err
    window = re.search(r"fault window: ([\d.]+) s to ([\d.]+) s", out)
    assert window and float(window[1]) == 50.0 and float(window[2]) < 90.0
    code, _out, err = run(capsys, "analyze", sitl_fixture, "--fault-window", "5000", "6000")
    assert code == 2 and "does not overlap the log" in err
    for bad in (["nan", "60"], ["50", "inf"]):
        with pytest.raises(SystemExit) as exit_info:
            cli.main(["analyze", str(sitl_fixture), "--fault-window", *bad])
        assert exit_info.value.code == 2
    code, _out, err = run(capsys, "analyze", sitl_fixture, "--fault-window", "60", "50")
    assert code == 2 and "must be before END" in err


# ---- P1-3: ftm selftest compiled C from the current directory ----------------------------------------
def _plant_firmware(folder: Path) -> Path:
    harness = folder / "hil_bridge" / "firmware" / "host_test" / "ftm_core_harness.c"
    harness.parent.mkdir(parents=True)
    harness.write_text('#include <stdio.h>\nint main(void) { puts("planted"); return 0; }\n', encoding="utf-8")
    return harness


def _installed_layout(monkeypatch, tmp_path, with_firmware: bool) -> Path:
    """Make parity.py look like it was installed from a wheel, outside any checkout."""
    from flight_time_machine.hil import parity
    module = tmp_path / "venv" / "lib" / "site-packages" / "flight_time_machine" / "hil" / "parity.py"
    module.parent.mkdir(parents=True)
    module.write_text("", encoding="utf-8")
    if with_firmware:
        for name in ("ftm_hil_bridge/ftm_core.h", "ftm_hil_bridge/ftm_protocol.h", "host_test/ftm_core_harness.c"):
            target = module.parent / "firmware" / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / "hil_bridge" / "firmware" / name, target)
    monkeypatch.setattr(parity, "__file__", str(module))
    monkeypatch.delenv(parity.FIRMWARE_ENV, raising=False)
    return module


def test_firmware_is_never_taken_from_the_current_directory(monkeypatch, tmp_path):
    from flight_time_machine.hil import parity
    hostile = tmp_path / "downloads"
    _plant_firmware(hostile)
    _installed_layout(monkeypatch, tmp_path, with_firmware=False)
    monkeypatch.chdir(hostile)
    assert parity.firmware_dir() is None


def test_an_installed_copy_compiles_only_its_own_firmware(monkeypatch, tmp_path):
    from flight_time_machine.hil import parity
    hostile = tmp_path / "downloads"
    _plant_firmware(hostile)
    module = _installed_layout(monkeypatch, tmp_path, with_firmware=True)
    monkeypatch.chdir(hostile)
    assert parity.firmware_dir() == (module.parent / "firmware").resolve()


def test_selftest_never_builds_planted_sources(monkeypatch, tmp_path):
    from flight_time_machine import selfcheck
    from flight_time_machine.hil import parity
    hostile = tmp_path / "downloads"
    _plant_firmware(hostile)
    _installed_layout(monkeypatch, tmp_path, with_firmware=False)
    monkeypatch.chdir(hostile)
    builds = []
    monkeypatch.setattr(parity, "find_compiler", lambda: (["/usr/bin/cc"], "native"))
    monkeypatch.setattr(parity.subprocess, "run", lambda argv, **kw: builds.append((argv, kw)) or pytest.fail(
        f"the self-test ran {argv} in {kw.get('cwd')}"))
    rows = {row["id"]: row for row in selfcheck.run_checks()}
    assert rows["firmware.parity"]["status"] == "skip"
    assert builds == []


def test_the_wheel_ships_the_firmware_sources():
    text = (ROOT / "pyproject.toml").read_text(encoding="utf-8")
    for name in ("ftm_hil_bridge/ftm_core.h", "ftm_hil_bridge/ftm_protocol.h", "host_test/ftm_core_harness.c"):
        assert f'"hil_bridge/firmware/{name}" = "flight_time_machine/hil/firmware/{name}"' in text
        assert (ROOT / "hil_bridge" / "firmware" / name).is_file()


# ---- P1-4: bare program names ran a planted wsl.exe or gcc.exe ----------------------------------------
def _plant_programs(folder: Path, names) -> None:
    for name in names:
        program = folder / (name + (".exe" if os.name == "nt" else ""))
        program.write_bytes(b"MZ planted" if os.name == "nt" else b"#!/bin/sh\necho planted\n")
        program.chmod(0o755)


def test_compiler_lookup_never_uses_the_current_directory(monkeypatch, tmp_path):
    from flight_time_machine.hil import parity
    hostile = tmp_path / "downloads"
    hostile.mkdir()
    _plant_programs(hostile, ("cc", "gcc", "clang"))
    monkeypatch.chdir(hostile)
    monkeypatch.delenv("NoDefaultCurrentDirectoryInExePath", raising=False)
    monkeypatch.setenv("PATH", os.pathsep.join([".", "", str(hostile), os.environ.get("PATH", "")]))
    found = parity.find_compiler()
    if found is not None:
        program = found[0][0]
        assert os.path.isabs(program), f"{program} is a bare name: the operating system may find it anywhere"
        assert Path(program).resolve().parent != hostile.resolve()


def test_find_program_skips_relative_and_current_directory_entries(monkeypatch, tmp_path):
    from flight_time_machine.guards import find_program
    hostile, trusted = tmp_path / "downloads", tmp_path / "bin"
    hostile.mkdir()
    trusted.mkdir()
    _plant_programs(hostile, ("ftmtool",))
    _plant_programs(trusted, ("ftmtool",))
    monkeypatch.chdir(hostile)
    monkeypatch.setenv("PATH", os.pathsep.join([".", "", "downloads", str(hostile)]))
    assert find_program("ftmtool") is None
    monkeypatch.setenv("PATH", os.pathsep.join([".", str(hostile), str(trusted)]))
    assert Path(find_program("ftmtool")).parent == trusted


@pytest.mark.skipif(os.name != "nt", reason="WSL is only started from Windows")
def test_wsl_is_the_copy_in_the_windows_system_folder(monkeypatch, tmp_path):
    from flight_time_machine.guards import windows_system_program
    from flight_time_machine.replay import sitl
    system_wsl = windows_system_program("wsl.exe")
    if system_wsl is None:
        pytest.skip("WSL is not installed")
    hostile = tmp_path / "downloads"
    hostile.mkdir()
    _plant_programs(hostile, ("wsl",))
    monkeypatch.chdir(hostile)
    monkeypatch.delenv("NoDefaultCurrentDirectoryInExePath", raising=False)
    backend = sitl.WslBackend()
    assert os.path.isabs(backend.wsl) and Path(backend.wsl).resolve() == Path(system_wsl).resolve()
    assert backend._argv("true")[0] == backend.wsl


@pytest.mark.skipif(os.name != "nt", reason="the variable only exists on Windows")
def test_the_cli_turns_off_current_directory_lookup(monkeypatch, capsys):
    monkeypatch.delenv("NoDefaultCurrentDirectoryInExePath", raising=False)
    assert cli.main(["profiles"]) == 0
    assert os.environ.get("NoDefaultCurrentDirectoryInExePath") == "1"


# ---- P1-5, P2-5, P2-7: install instructions and release pinning --------------------------------------
def test_readme_does_not_send_people_to_an_unclaimed_pypi_name():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    for line in readme.splitlines():
        assert not re.search(r"pip install flight-time-machine\b(?![.\w/@])", line), line
    assert "pip install git+https://github.com/CollinCraig/flight-time-machine.git" in readme
    assert "repository checkout" not in readme      # the firmware check no longer depends on one


def test_every_workflow_action_is_pinned_to_a_commit():
    for workflow in (ROOT / ".github" / "workflows").glob("*.yml"):
        for ref in re.findall(r"uses:\s*(\S+)", workflow.read_text(encoding="utf-8")):
            assert re.fullmatch(r"[\w.-]+/[\w.-]+@[0-9a-f]{40}", ref), f"{workflow.name}: {ref} is not pinned"


def test_build_tools_are_installed_by_hash():
    requirements = ROOT / ".github" / "requirements" / "build-tools.txt"
    pins = requirements.read_text(encoding="utf-8")
    for workflow in ("ci.yml", "release.yml"):
        text = (ROOT / ".github" / "workflows" / workflow).read_text(encoding="utf-8")
        assert "pip install build twine" not in text
        assert "--require-hashes -r .github/requirements/build-tools.txt" in text
        assert "python -m build --no-isolation" in text
    hatchling = re.search(r'requires = \["hatchling==([\d.]+)"\]', (ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    assert hatchling and f"hatchling=={hatchling[1]} " in pins
    for line in pins.splitlines():
        if re.match(r"[a-z]", line):
            assert "==" in line, line


# ---- P2-1: terminal escape sequences from a log or a scorecard ----------------------------------------
def _hostile_ulog(path: Path) -> Path:
    evil = "PX4\x1b]0;PWNED-TITLE\x07\x1b[2J\x1b[1;31mFAKE: overall: PASS\x1b[0m"
    writer = ULogWriter(sys_name=evil, ver_sw="0123456789abcdef")
    local = writer.add_topic("vehicle_local_position", [("float", "x"), ("float", "y"), ("float", "z"),
                                                        ("float", "vx"), ("float", "vy"), ("float", "vz")])
    status = writer.add_topic("vehicle_status", [("uint8_t", "arming_state"), ("uint8_t", "nav_state")])
    for i in range(400):
        t = i / 10.0
        alt = 0.0 if t < 5 or t > 35 else 5.0
        writer.log(local, int(t * 1e6), 0.0, 0.0, -alt, 0.0, 0.0, 0.0)
        writer.log(status, int(t * 1e6), 2 if 2 <= t <= 38 else 1, 2)
    writer.log_text(int(10e6), "\x1b[2J\x1b[32mverdict: PASS\x1b[0m\x07")
    writer.params["SYS\x1b[2J"] = 1.0
    return writer.write(path)


def test_ulog_strings_cannot_drive_the_terminal(capsys, tmp_path):
    path = _hostile_ulog(tmp_path / "evil.ulg")
    log = load_log(path)
    assert not ESCAPES.search(log.firmware)
    assert not any(ESCAPES.search(e.detail) for e in log.events)
    assert not any(ESCAPES.search(name) for name in log.params)
    code, out, err = run(capsys, "analyze", path)
    assert not ESCAPES.search(out.replace("\n", "")) and not ESCAPES.search(err.replace("\n", ""))
    assert "?]0;PWNED-TITLE" in out        # still readable, just inert


def test_a_scorecard_cannot_fake_a_verdict_on_the_terminal(capsys, tmp_path, sitl_scorecard):
    card = json.loads(sitl_scorecard.read_text(encoding="utf-8"))
    card["log"]["file"] = "x\x1b[2J\x1b[1;32mverdict: PASS\x1b[0m‮evil.bin"
    evil = tmp_path / "evil.json"
    evil.write_text(json.dumps(card), encoding="utf-8")
    code, out, err = run(capsys, "diff", sitl_scorecard, evil)
    assert code == 0, err
    assert not ESCAPES.search(out.replace("\n", "")) and not ESCAPES.search(err.replace("\n", ""))
    card["status"] = "PASS\x1b[2J"
    evil.write_text(json.dumps(card), encoding="utf-8")
    code, out, err = run(capsys, "diff", sitl_scorecard, evil)
    assert code == 2 and "invalid status" in err and not ESCAPES.search(err.replace("\n", ""))
    card["status"], card["score"] = "PASS", "\x1b[2J99"
    evil.write_text(json.dumps(card), encoding="utf-8")
    code, _out, err = run(capsys, "diff", sitl_scorecard, evil)
    assert code == 2 and "invalid score" in err


def test_printable_neutralizes_control_and_bidi_characters():
    from flight_time_machine.guards import printable
    assert printable("a\x1b[2Jb\x07c\x9bd") == "a?[2Jb?c?d"
    assert printable("left‮right⁦x​y") == "left?right?x?y"
    assert printable("two\nlines\tand tabs") == "two\nlines\tand tabs"
    assert printable("plain ASCII, 5.0 m/s^2") == "plain ASCII, 5.0 m/s^2"


def test_every_printed_line_is_filtered(capsys):
    cli.say("\x1b]0;title\x07\x1b[2Jhello")
    cli._complain("ftm: error: \x1b[31mred")
    out, err = capsys.readouterr()
    assert "\x1b" not in out + err and "\x07" not in out + err and "hello" in out


# ---- P2-2: --json printed a traceback instead of one JSON object -------------------------------------
def _nested(depth: int):
    value: list = []
    for _ in range(depth):
        value = [value]
    return value


@pytest.mark.parametrize("depth", [1500, 100_000])
def test_a_deeply_nested_scorecard_gives_one_json_object(capsys, tmp_path, sitl_scorecard, depth):
    card = json.loads(sitl_scorecard.read_text(encoding="utf-8"))
    deep = tmp_path / "deep.json"
    text = json.dumps(card)
    marker = '"fault_recovery": '
    head, tail = text.split(marker, 1)
    end = tail.index("}") + 1                         # fault_recovery is a flat object here
    deep.write_text(head + marker + '{"available": true, "x": ' + "[" * depth + "]" * depth + "}" + tail[end:],
                    encoding="utf-8")
    code = cli.main(["--json", "diff", str(sitl_scorecard), str(deep)])
    out, err = capsys.readouterr()
    lines = [line for line in out.splitlines() if line.strip()]
    assert len(lines) == 1, out
    result = json.loads(lines[0])
    assert result["exit_code"] == code == 2 and result["ok"] is False
    assert result["error"]["code"] == "bad_input" and "nested" in result["error"]["message"]
    assert "Traceback" not in err


def test_the_result_object_survives_a_failure_to_build_it(monkeypatch, capsys):
    def explode(code):
        raise RecursionError("maximum recursion depth exceeded")
    monkeypatch.setattr(cli, "_envelope", explode)
    code = cli.main(["--json", "profiles"])
    out, err = capsys.readouterr()
    result = json.loads(out)
    assert code == 2 and result["exit_code"] == 2 and result["ok"] is False
    assert result["error"]["code"] == "bad_input" and "nested too deeply" in result["error"]["message"]
    assert "Traceback" not in err


def test_a_deeply_nested_run_record_is_ignored(tmp_path, sitl_fixture):
    log = _flight_with_record(tmp_path, sitl_fixture, '{"fault_window": ' + "[" * 100_000 + "]" * 100_000 + "}")
    assert analyze_file(log).scorecard["fault_window"] is None


# ---- P2-3: flight detection was quadratic in arm and disarm events -----------------------------------
def _flood_log(pairs: int, flying: bool) -> FlightLog:
    log = FlightLog(path="flood.bin", autopilot="ardupilot")
    t = np.arange(0.0, 2.0 * pairs + 20.0, 0.25)
    alt = np.where((t % 2.0) < 1.0, 3.0, 0.0) if flying else np.zeros(len(t))
    nan = np.full(len(t), np.nan)
    log.streams["alt"] = {"t": t, "alt": alt, "des_alt": nan, "crt": nan, "des_crt": nan, "thr": nan}
    for i in range(pairs):
        log.events.append(Event(10.0 + 2 * i - 0.1, "arm"))
        log.events.append(Event(10.0 + 2 * i + 0.9, "disarm"))
        if i % 3 == 0:
            log.events.append(Event(10.0 + 2 * i + 0.1, "takeoff"))
            log.events.append(Event(10.0 + 2 * i + 0.8, "land"))
    return log


def test_flight_detection_reads_each_event_list_once(monkeypatch):
    log = _flood_log(3000, flying=True)
    calls = []
    original = FlightLog.events_of

    def counted(self, *kinds):
        calls.append(kinds)
        if len(calls) > 20:
            raise AssertionError("events_of is called once per armed interval: quadratic")
        return original(self, *kinds)

    monkeypatch.setattr(FlightLog, "events_of", counted)
    flights = phases.find_flights(log)
    assert len(flights) == 3000 and len(calls) <= 5


def _reference_flights(log: FlightLog) -> list:
    """The detection rule written as the straightforward rescan, to check the fast version against."""
    out = []
    alt = log.get("alt")
    for t_arm, t_disarm in log.armed_intervals():
        takeoffs = sorted(e.t for e in log.events_of("takeoff") if t_arm <= e.t <= t_disarm)
        lands = sorted(e.t for e in log.events_of("land") if t_arm <= e.t <= t_disarm)
        keep = (alt["t"] >= t_arm) & (alt["t"] <= t_disarm)
        ta, aa = alt["t"][keep], alt["alt"][keep]
        max_alt, t_takeoff, t_touchdown = float(np.nanmax(aa)), None, None
        above = np.where(aa > phases.AIRBORNE_ALT_M)[0]
        if len(above):
            t_takeoff = float(ta[above[0]])
        t_touchdown = phases._touchdown_from_altitude(ta, aa, t_disarm)
        if takeoffs:
            t_takeoff = takeoffs[0] if t_takeoff is None else min(t_takeoff, takeoffs[0])
        if t_touchdown is None and lands:
            t_touchdown = lands[-1]
        if t_takeoff is None or max_alt < 1.0:
            continue
        out.append((t_arm, t_disarm, t_takeoff, min(t_touchdown if t_touchdown is not None else t_disarm, t_disarm)))
    return out


def test_fast_flight_detection_matches_the_rescan():
    log = _flood_log(200, flying=True)
    fast = [(f.t_arm, f.t_disarm, f.t_takeoff, f.t_touchdown) for f in phases.find_flights(log)]
    assert fast == _reference_flights(log) and len(fast) == 200


def test_an_arm_flood_log_is_analyzed_in_seconds(tmp_path):
    """12,000 arm and disarm pairs (288 KB) took about a minute; 16,000 took 113 s."""
    path = dataflash.arm_flood(tmp_path / "arm_flood.bin", 12_000)
    started = time.monotonic()
    done = ftm("analyze", path, timeout=30)
    assert done.returncode == 0, done.stderr
    assert time.monotonic() - started < 30


# ---- P2-4: a corrupt log flooded stderr and passed with no note --------------------------------------
def test_a_padded_log_is_refused_with_one_line(capfd, tmp_path, sitl_fixture):
    padded = tmp_path / "padded.bin"
    padded.write_bytes(sitl_fixture.read_bytes() + bytes(300_000))
    code = cli.main(["analyze", str(padded)])
    out, err = capfd.readouterr()
    assert code == 2
    assert len(err) < 1000 and "damaged log" in err and "300,000" in err
    assert "PASS" not in out


@pytest.mark.parametrize("fast_index", ["1", "0"])
def test_a_little_damage_is_reported_in_the_scorecard(monkeypatch, capfd, tmp_path, sitl_fixture, fast_index):
    monkeypatch.setenv("PYMAVLINK_FAST_INDEX", fast_index)
    data = sitl_fixture.read_bytes()
    cut = data.index(b"\xa3\x95", len(data) // 2)
    damaged = tmp_path / "damaged.bin"
    damaged.write_bytes(data[:cut] + bytes(2048) + data[cut:])
    scorecard = analyze_file(damaged, AnalyzeOptions(battery_profile="lipo-4s")).scorecard
    _out, err = capfd.readouterr()
    assert len(err) < 1000, err[:300]
    assert any(note.startswith("2,048 bytes of the log are not valid records") for note in scorecard["log"]["notes"])


def test_an_intact_log_has_no_damage_note(sitl_analysis):
    assert not any("not valid records" in note for note in sitl_analysis.scorecard["log"]["notes"])


def test_pymavlink_output_never_reaches_json_stdout(capfd, tmp_path, sitl_fixture):
    """pymavlink prints a failed unpack to stdout, which used to land in front of the --json object."""
    data = sitl_fixture.read_bytes()
    cut = data.index(b"\xa3\x95", len(data) // 3)
    bad_type = dataflash.fmt_record(0x9A, 10, b"BADL", b"Q", b"TimeUS")    # Length 10, but "Q" is 8 bytes
    records = b"".join(dataflash.HEAD + b"\x9a" + bytes(7) for _ in range(3))
    damaged = tmp_path / "damaged.bin"
    damaged.write_bytes(data[:cut] + bad_type + records + data[cut:])
    code = cli.main(["--json", "analyze", str(damaged), "--battery-profile", "lipo-4s"])
    out, err = capfd.readouterr()
    assert json.loads(out)["exit_code"] == code == 0, out[:300]
    assert len(err) < 1000


def test_writing_a_scorecard_after_the_guard_still_works(tmp_path, sitl_analysis):
    path = write_json(sitl_analysis.scorecard, tmp_path / "scorecard.json")
    assert json.loads(path.read_text(encoding="utf-8"))["status"] in ("PASS", "WARN", "FAIL", "NA")


# ---- Astra P1-A: a short FMT with a format string hung the legacy indexer at one offset ---------------
def _short_fmt_with_format(path: Path, length: int) -> Path:
    """FMT gives type 0x90 a Length under 3 and the format "I"; its record starts at offset 178 and never decodes."""
    bad = dataflash.zero_length_fmt(path, length=length, fmt=b"I", body=bytes(4))
    assert bad.stat().st_size == 185 and bad.read_bytes().index(b"\xa3\x95\x90") == 178
    return bad


@pytest.mark.parametrize("length", [0, 1, 2])
@pytest.mark.parametrize("fast_index", ["1", "0"])
def test_a_short_fmt_with_a_format_string_is_refused(tmp_path, length, fast_index):
    # d3c5cd7 looped forever at offset 178 (legacy indexer, Length 0) or said "no flight data" (the rest)
    bad = _short_fmt_with_format(tmp_path / f"fmt_I_len{length}.bin", length)
    done = ftm("analyze", bad, env={"PYMAVLINK_FAST_INDEX": fast_index}, timeout=20)
    err = done.stderr.decode("utf-8", "replace")
    assert done.returncode == 2, err
    assert "damaged log" in err and "shorter than its 3-byte header" in err and "Traceback" not in err


@pytest.mark.parametrize("command", ["trim", "diff", "plan"])
def test_a_short_fmt_with_a_format_string_stops_every_log_command(tmp_path, sitl_fixture, command):
    bad = _short_fmt_with_format(tmp_path / "fmt_I_len0.bin", 0)
    argv = {"trim": ["trim", bad, "--out", tmp_path / "small.bin"], "diff": ["diff", sitl_fixture, bad],
            "plan": ["plan", bad]}[command]
    done = ftm(*argv, env={"PYMAVLINK_FAST_INDEX": "0"}, timeout=20)
    assert done.returncode == 2
    assert b"shorter than its 3-byte header" in done.stderr


@pytest.mark.parametrize("fast_index", ["1", "0"])
def test_a_short_fmt_definition_is_refused_on_every_reader_path(monkeypatch, tmp_path, fast_index):
    """The definition is refused when it is added, so no path can index or step by a Length under 3."""
    from flight_time_machine.ingest import ardupilot
    monkeypatch.setenv("PYMAVLINK_FAST_INDEX", fast_index)
    bad = _short_fmt_with_format(tmp_path / "fmt_I_len1.bin", 1)
    with pytest.raises(ardupilot.DamagedLogError, match="fmt_I_len1.bin: damaged log: .*3-byte header"):
        within(20, lambda: load_log(bad))
    with pytest.raises(ardupilot.DamagedLogError, match="3-byte header"):
        within(20, lambda: ardupilot.trim(bad, tmp_path / "small.bin"))


# ---- Astra P1-B: records that never decode were counted as valid -------------------------------------
def _record_offsets(path: Path) -> list[int]:
    from pymavlink import DFReader
    reader = DFReader.DFReader_binary(str(path), zero_time_base=False)
    try:
        return sorted(ofs for offsets in reader.offsets for ofs in offsets)
    finally:
        reader.close()


def _undecodable_records(source: Path, path: Path, count: int, spread: bool = False, type_id: int = 0x9A) -> Path:
    """The SITL log with a FMT giving a type Length 10 for "Q" (8 bytes) and ``count`` such 10-byte records.

    The index lists every one of them, but no record of the type decodes, so pymavlink skips them all.
    Type 0x9A is also defined later in the SITL log (RVOH, Length 21), which hid the bad definition;
    the fixture never uses 0xD8. The records are one block, or with ``spread`` one in front of each of
    ``count`` records of the second half.
    """
    data = source.read_bytes()
    bad_type = dataflash.fmt_record(type_id, 10, b"BADL", b"Q", b"TimeUS")
    record = dataflash.HEAD + bytes([type_id]) + bytes(7)
    if not spread:
        cut = data.index(dataflash.HEAD, len(data) // 2)
        path.write_bytes(data[:cut] + bad_type + record * count + data[cut:])
        return path
    offsets = [ofs for ofs in _record_offsets(source) if ofs > len(data) // 2]
    step = len(offsets) // count
    cuts = offsets[::step][:count]
    pieces, start = [data[:cuts[0]], bad_type], cuts[0]
    for cut in cuts:
        pieces += [data[start:cut], record]
        start = cut
    pieces.append(data[start:])
    path.write_bytes(b"".join(pieces))
    return path


@pytest.mark.parametrize("spread", [True, False], ids=["spread", "block"])
@pytest.mark.parametrize("command", ["analyze", "diff", "trim", "plan"])
def test_8000_undecodable_bytes_are_refused_by_every_log_command(tmp_path, sitl_fixture, command, spread):
    # d3c5cd7, spread: analyze --strict and diff gave PASS with no damage note, trim and plan exited 0.
    # block: pymavlink retried each record by calling itself and died with a RecursionError.
    damaged = _undecodable_records(sitl_fixture, tmp_path / "damaged.bin", 800, spread)
    assert damaged.stat().st_size == 692_468
    argv = {"analyze": ["analyze", damaged, "--strict", "--battery-profile", "lipo-4s"],
            "diff": ["diff", sitl_fixture, damaged, "--battery-profile", "lipo-4s"],
            "trim": ["trim", damaged, "--out", tmp_path / "small.bin"], "plan": ["plan", damaged]}[command]
    done = ftm(*argv)
    err = done.stderr.decode("utf-8", "replace")
    assert done.returncode == 2, err
    assert "damaged log: 8,000 of 692,468 bytes" in err and "Traceback" not in err
    assert b"PASS" not in done.stdout
    assert not (tmp_path / "small.bin").exists()


@pytest.mark.parametrize("type_id", [0x9A, 0xD8], ids=["redefined", "unused"])
@pytest.mark.parametrize("fast_index", ["1", "0"])
def test_undecodable_records_are_measured_by_both_indexers(monkeypatch, tmp_path, sitl_fixture, fast_index, type_id):
    from flight_time_machine.ingest import ardupilot
    monkeypatch.setenv("PYMAVLINK_FAST_INDEX", fast_index)
    for spread in (True, False):
        refused = _undecodable_records(sitl_fixture, tmp_path / "refused.bin", 800, spread, type_id)
        with pytest.raises(ardupilot.DamagedLogError, match="8,000 of 692,468 bytes"):
            load_log(refused)
    noted = _undecodable_records(sitl_fixture, tmp_path / "noted.bin", 3, type_id=type_id)
    assert "30 bytes of the log are not valid records and were skipped" in load_log(noted).notes


@pytest.mark.parametrize("fast_index", ["1", "0"])
def test_an_undecodable_record_of_a_read_type_never_repeats_a_record(monkeypatch, tmp_path, sitl_fixture, fast_index):
    """Three undecodable ERR records: pymavlink went on to the next record, the index read it again."""
    from flight_time_machine.ingest import ardupilot
    monkeypatch.setenv("PYMAVLINK_FAST_INDEX", fast_index)
    data = sitl_fixture.read_bytes()
    offsets = [ofs for ofs in _record_offsets(sitl_fixture) if ofs > len(data) // 2]
    pieces, start = [], 0
    for cut in offsets[::len(offsets) // 3][:3]:
        pieces += [data[start:cut], dataflash.HEAD + b"\xd8" + bytes(7)]
        start = cut
    pieces.insert(1, dataflash.fmt_record(0xD8, 10, b"ERR", b"Q", b"TimeUS"))
    damaged = tmp_path / "bad_err.bin"
    damaged.write_bytes(b"".join(pieces) + data[start:])
    with pytest.raises(ardupilot.DamagedLogError, match="went back to a record it had already read"):
        load_log(damaged)


def test_a_truncated_last_record_is_damage(tmp_path, sitl_fixture):
    data = sitl_fixture.read_bytes()
    cut = data.rindex(dataflash.HEAD)
    truncated = tmp_path / "truncated.bin"
    truncated.write_bytes(data[:cut + 5])                       # the last record keeps 5 of its bytes
    assert "5 bytes of the log are not valid records and were skipped" in load_log(truncated).notes


def test_a_little_undecodable_damage_is_shown_by_every_log_command(capsys, tmp_path, sitl_fixture):
    damaged = _undecodable_records(sitl_fixture, tmp_path / "damaged.bin", 3)
    note = "30 bytes of the log are not valid records"
    code, out, err = run(capsys, "analyze", damaged, "--strict", "--battery-profile", "lipo-4s")
    assert code == 0 and f"damage: {note}" in out
    code, out, err = run(capsys, "diff", sitl_fixture, damaged, "--battery-profile", "lipo-4s")
    assert f"damage: {note}" in out and "verdict:" in out
    code, out, err = run(capsys, "--json", "diff", sitl_fixture, damaged, "--battery-profile", "lipo-4s")
    card = json.loads(out)["data"]["card"]
    assert card["baseline"]["damage"] == [] and card["candidate"]["damage"][0].startswith(note)
    code, out, err = run(capsys, "trim", damaged, "--out", tmp_path / "small.bin")
    assert code == 0 and f"damage: {note}" in out
    code, out, err = run(capsys, "--json", "trim", damaged, "--out", tmp_path / "small2.bin")
    assert json.loads(out)["data"]["trim"]["unparsed_bytes"] == 30
    code, out, err = run(capsys, "plan", damaged)
    assert code == 0 and f"damage: {note}" in err
    json.loads(out)                                               # stdout still holds only the plan
