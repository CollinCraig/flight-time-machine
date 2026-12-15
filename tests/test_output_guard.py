"""An output file must never replace an input file.

Every writer replaces its target. Before the guard, ``ftm analyze flight.bin --json-out flight.bin``
ended with exit 0 and a flight log that held a scorecard, and ``ftm diff base.json cand.json
--json-out base.json`` replaced the baseline scorecard with a diff card.
"""
from __future__ import annotations

import hashlib
import os
import shutil
import sys
from pathlib import Path

import pytest

from flight_time_machine import cli

EXIT_ERROR = 2


def run(capsys, *argv: str) -> tuple[int, str, str]:
    code = cli.main([str(a) for a in argv])
    captured = capsys.readouterr()
    return code, captured.out, captured.err


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture()
def log(sitl_fixture, tmp_path) -> Path:
    """A private copy of the flight log, so a failing test cannot damage the tracked fixture."""
    return Path(shutil.copy(sitl_fixture, tmp_path / "flight.bin"))


@pytest.fixture()
def scorecards(repo_root, tmp_path) -> tuple[Path, Path]:
    source = repo_root / "runs" / "nominal_scorecard.json"
    return Path(shutil.copy(source, tmp_path / "base.json")), Path(shutil.copy(source, tmp_path / "cand.json"))


def refused(capsys, protected: list[Path], *argv) -> str:
    """Run a command that must be refused, and check that no protected file changed."""
    before = {path: digest(path) for path in protected}
    code, out, err = run(capsys, *argv)
    assert code == EXIT_ERROR, f"exit {code}\n{out}\n{err}"
    assert "ftm: error:" in err
    for path, value in before.items():
        assert path.is_file() and digest(path) == value, f"{path.name} was changed"
    return err


@pytest.mark.parametrize("option", ["--json-out", "--html-out"])
def test_analyze_does_not_overwrite_the_log(capsys, log, option):
    err = refused(capsys, [log], "analyze", log, option, log)
    assert f"{option} would overwrite the log" in err


def test_analyze_sees_through_other_spellings_of_the_log(capsys, log, tmp_path, monkeypatch):
    (tmp_path / "sub").mkdir()
    monkeypatch.chdir(tmp_path)
    spellings = [tmp_path / "sub" / ".." / "flight.bin", Path("flight.bin"), Path("sub") / ".." / "flight.bin"]
    if sys.platform == "win32":
        spellings.append(tmp_path / "FLIGHT.BIN")
    for spelling in spellings:
        refused(capsys, [log], "analyze", log, "--json-out", spelling)


def test_analyze_sees_through_links_to_the_log(capsys, log, tmp_path):
    link = tmp_path / "hardlink.json"
    try:
        os.link(log, link)
    except OSError:
        pytest.skip("this file system has no hard links")
    refused(capsys, [log], "analyze", log, "--json-out", link)


def test_analyze_protects_the_run_record_and_the_settings_files(capsys, log, tmp_path):
    record = log.with_suffix(".run.json")
    record.write_text('{"fault": null}', encoding="utf-8")
    assert "run record" in refused(capsys, [log, record], "analyze", log, "--json-out", record)
    thresholds = tmp_path / "limits.yaml"
    thresholds.write_text("vibration: {}\n", encoding="utf-8")
    err = refused(capsys, [log, thresholds], "analyze", log, "--thresholds", thresholds, "--html-out", thresholds)
    assert "--thresholds" in err


def test_two_outputs_cannot_be_one_file(capsys, log, tmp_path):
    out = tmp_path / "result"
    err = refused(capsys, [log], "analyze", log, "--json-out", out, "--html-out", out)
    assert "--json-out and --html-out name the same file" in err
    assert not out.exists(), "nothing is written before the check"


def test_an_output_cannot_be_a_directory(capsys, log, tmp_path):
    assert "is a directory" in refused(capsys, [log], "analyze", log, "--json-out", tmp_path)


@pytest.mark.parametrize("option", ["--json-out", "--html-out"])
@pytest.mark.parametrize("side", [0, 1])
def test_diff_does_not_overwrite_a_scorecard(capsys, scorecards, option, side):
    err = refused(capsys, list(scorecards), "diff", scorecards[0], scorecards[1], option, scorecards[side])
    assert f"{option} would overwrite the {'baseline' if side == 0 else 'candidate'}" in err


def test_trim_and_plan_do_not_overwrite_the_log(capsys, log):
    assert "--out would overwrite the log" in refused(capsys, [log], "trim", log, "--out", log)
    assert "--out would overwrite the log" in refused(capsys, [log], "plan", log, "--out", log)


def test_a_simulated_flight_does_not_overwrite_its_source(capsys, log, tmp_path):
    # The check runs before the simulator is looked for, so this needs no simulator.
    binary = ["--arducopter-bin", tmp_path / "no-such-arducopter"]
    assert "the flight log would overwrite --log" in refused(capsys, [log], "replay", "--log", log, "--out", log, *binary)
    assert "the flight log would overwrite --log" in refused(
        capsys, [log], "inject", "--log", log, "--profile", "gps_dropout", "--out", log, *binary)
    err = refused(capsys, [log], "replay", "--baseline", log, "--candidate", log, "--refly", *binary)
    assert "the flight log would overwrite the baseline" in err
    err = refused(capsys, [log], "inject", "--log", log, "--profile", "gps_dropout", "--out", tmp_path / "new.bin",
                  "--json-out", log, *binary)
    assert "--json-out would overwrite --log" in err
    assert not (tmp_path / "new.bin").exists()


def test_separate_outputs_still_work(capsys, log, scorecards, tmp_path):
    json_out, html_out = tmp_path / "out" / "card.json", tmp_path / "out" / "card.html"
    code, _out, err = run(capsys, "analyze", log, "--battery-profile", "lipo-4s", "--json-out", json_out,
                          "--html-out", html_out)
    assert code == 0 and err == "" and json_out.is_file() and html_out.is_file()
    code, _out, _err = run(capsys, "diff", scorecards[0], scorecards[1], "--json-out", tmp_path / "diff.json",
                           "--html-out", tmp_path / "diff.html")
    assert code == 0 and (tmp_path / "diff.json").is_file() and (tmp_path / "diff.html").is_file()
    small = tmp_path / "small.bin"
    code, _out, _err = run(capsys, "trim", log, "--out", small)
    assert code == 0 and small.is_file()
