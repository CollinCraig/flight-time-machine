from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

import synth  # noqa: E402  (tests/synth.py)

from flight_time_machine.scorecard import AnalyzeOptions, analyze_file  # noqa: E402


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return ROOT


@pytest.fixture(scope="session")
def sitl_fixture() -> Path:
    """A real ArduCopter SITL flight (hover and a short leg), trimmed with ``ftm trim``."""
    path = ROOT / "tests" / "fixtures" / "sitl_hover.bin"
    assert path.is_file(), "the tracked SITL fixture is missing"
    return path


@pytest.fixture(scope="session")
def px4_log(tmp_path_factory) -> Path:
    return synth.write_px4_flight(tmp_path_factory.mktemp("px4") / "synthetic_flight.ulg")


@pytest.fixture(scope="session")
def companion_file(tmp_path_factory) -> Path:
    return synth.write_companion_timeline(tmp_path_factory.mktemp("companion") / "companion.jsonl")


@pytest.fixture(scope="session")
def sitl_analysis(sitl_fixture):
    return analyze_file(sitl_fixture, AnalyzeOptions(battery_profile="lipo-4s"))


@pytest.fixture(scope="session")
def px4_analysis(px4_log, companion_file):
    return analyze_file(px4_log, AnalyzeOptions(battery_profile="liion-4s-21700",
                                                companion_jsonl=str(companion_file)))


@pytest.fixture(scope="session")
def truth() -> dict:
    return synth.TRUTH
