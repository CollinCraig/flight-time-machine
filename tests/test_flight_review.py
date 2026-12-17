"""Flight Review: the barometer readers, the drift check, the replay frames and the JSON contract.

Most tests run on synthetic flights shaped like a reference SITL flight (see ``synth_baro.py``).
The last group is opt in: it runs on a real log with that shape when ``FTM_REVIEW_REAL_DRIFT_LOG``
names one. No real log is part of the repository. Set ``FTM_REVIEW_REAL_DRIFT_SHA256`` as well to
pin the exact file.
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
import shutil
import statistics
import subprocess
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
import synth_baro as sb

from flight_time_machine.cli import main
from flight_time_machine.ingest import load_log
from flight_time_machine.ingest.model import FlightLog, window
from flight_time_machine.ingest.px4 import pressure_altitude
from flight_time_machine.review import FlightReplay, build_review, review_file
from flight_time_machine.review import contract
from flight_time_machine.review import page as review_page
from flight_time_machine.review.baro import (
    BaroDriftOptions,
    analysis_window,
    check_baro,
    fit_onset,
    trailing_mean,
)

ROOT = Path(__file__).resolve().parents[1]
TRUTH = sb.DRIFT_REFERENCE
EM_DASH, EN_DASH = chr(0x2014), chr(0x2013)


@pytest.fixture(scope="module")
def logs(tmp_path_factory):
    """Synthetic flights, written once for the module. Each value is the path of a log."""
    root = tmp_path_factory.mktemp("baro")
    specs = {
        "drift": (TRUTH, sb.write_dataflash),
        "clean": (sb.CLEAN, sb.write_dataflash),
        "reference_drift": (replace(TRUTH, drift_instance=0), sb.write_dataflash),
        "no_gps": (replace(TRUTH, gps=False), sb.write_dataflash),
        "negative": (replace(TRUTH, drift_shift_m=-0.37), sb.write_dataflash),
        "returns": (replace(TRUTH, drift_return_t=115.0), sb.write_dataflash),
        "glitch": (replace(TRUTH, drift_shift_m=0.0, glitch=(100.0, 1.0, 1.0)), sb.write_dataflash),
        "gapped_ids": (replace(TRUTH, ids=(0, 2), drift_instance=2), sb.write_dataflash),
        "single": (replace(sb.CLEAN, ids=(0,), with_instance_column=False), sb.write_dataflash),
        "primary_1": (replace(TRUTH, primary=1), sb.write_dataflash),
        "unhealthy": (replace(sb.CLEAN, unhealthy=(80.0, 85.0)), sb.write_dataflash),
        "short": (replace(TRUTH, t_arm=100.0, t_disarm=112.0), sb.write_dataflash),
        "no_arm": (replace(sb.CLEAN, t_arm=None, t_disarm=None), sb.write_dataflash),
        "px4_drift": (replace(TRUTH, ids=(0, 2), drift_instance=2), sb.write_ulog),
        "px4_clean": (sb.CLEAN, sb.write_ulog),
    }
    out = {}
    for name, (spec, writer) in specs.items():
        suffix = ".ulg" if writer is sb.write_ulog else ".bin"
        out[name] = writer(root / f"{name}{suffix}", spec)
    return out


@pytest.fixture(scope="module")
def drift_review(logs):
    return review_file(logs["drift"])


def _pair(review, index=0) -> dict:
    return review.document["checks"][0]["pairs"][index]


# ---- readers ---------------------------------------------------------------------------------------
def test_ardupilot_reader_keeps_every_barometer_sample(logs):
    log = load_log(logs["drift"])
    assert log.instances("baro") == ["baro0", "baro1"]
    for name in ("baro0", "baro1"):
        stream = log.get(name)
        assert len(stream["t"]) == TRUTH.samples == 1505       # the reference count, per sensor
        assert set(stream) == {"t", "alt", "press", "temp", "healthy"}
        assert np.all(np.diff(stream["t"]) > 0) and np.all(stream["healthy"] == 1)
    # The two sensors are not merged and not overwritten: their altitudes differ sample by sample.
    assert not np.allclose(log.get("baro0")["alt"], log.get("baro1")["alt"])


def test_nonconsecutive_sensor_ids_keep_their_own_ids(logs):
    review = review_file(logs["gapped_ids"])
    instances = review.document["sensors"]["baro"]["instances"]
    assert list(instances) == ["0", "2"] and "1" not in instances
    assert all(info["samples"] == 1505 for info in instances.values())
    assert _pair(review)["instance"] == "2" and review.document["checks"][0]["drifting_instance"] == "2"


def test_a_log_without_an_instance_column_is_sensor_zero(logs):
    log = load_log(logs["single"])
    assert log.instances("baro") == ["baro0"] and np.isnan(log.get("baro0")["healthy"]).all()


def test_a_damaged_instance_number_is_not_a_sensor(tmp_path):
    from dataflash import US, DataFlash
    df = DataFlash()
    df.define(0x89, "BARO", "QBfffB", "TimeUS,I,Alt,Press,Temp,H")
    for i in range(20):
        df.add("BARO", (5 + i) * US, 0, 0.0, 101325.0, 25.0, 1)
        df.add("BARO", (5 + i) * US, 200, 0.0, 101325.0, 25.0, 1)
    log = load_log(df.save(tmp_path / "bad_id.bin"))
    assert log.instances("baro") == ["baro0"]


def test_px4_sensor_baro_instances_become_streams_with_pressure_altitude(logs):
    log = load_log(logs["px4_clean"])
    assert log.instances("baro") == ["baro0", "baro1"]
    for name in ("baro0", "baro1"):
        baro = log.get(name)
        t, alt = baro["t"], baro["alt"]
        # Each sensor is zeroed at its first pressure, which carries that sample's noise. The climb
        # from the ground to the 24 m hover must come out as 24 m at a 584 m field elevation.
        ground, hover = alt[(t > 5.0) & (t < 45.0)].mean(), alt[(t > 60.0) & (t < 128.0)].mean()
        assert hover - ground == pytest.approx(24.0, abs=0.06), name
        assert alt[0] == 0.0 and np.isnan(baro["healthy"]).sum() == 0


def test_pressure_altitude_formula():
    assert pressure_altitude(np.array([101325.0]), 101325.0)[0] == 0.0
    # About 8.4 m per hPa near sea level.
    assert pressure_altitude(np.array([101225.0]), 101325.0)[0] == pytest.approx(8.3, abs=0.1)
    assert np.isnan(pressure_altitude(np.array([100.0, -1.0]), float("nan"))).all()
    assert np.isnan(pressure_altitude(np.array([-1.0]), 101325.0)[0])


# ---- the drift check -------------------------------------------------------------------------------
def test_reference_shape_is_found_timed_and_attributed(drift_review):
    doc = drift_review.document
    pair, check = _pair(drift_review), doc["checks"][0]
    assert doc["verdict"] == "DRIFT" and check["status"] == "drift"
    assert (pair["reference"], pair["instance"]) == ("0", "1")
    assert doc["sensors"]["baro"]["reference_source"] == "BARO_PRIMARY"
    # Timing: onset within 2.5 s of the truth (the fit spreads about 1 s across noise seeds).
    assert pair["onset_t"] == pytest.approx(TRUTH.drift_onset, abs=2.5)
    assert pair["onset_after_arm_s"] == pytest.approx(TRUTH.drift_onset - TRUTH.t_arm, abs=2.5)
    assert pair["ramp_end_t"] == pytest.approx(TRUTH.drift_onset + TRUTH.drift_ramp_s, abs=2.5)
    assert pair["onset_t"] < pair["detected_t"] < pair["onset_t"] + 15.0
    # Size: the plateau holds, so the final change matches the injected shift.
    assert pair["final_shift_m"] == pytest.approx(TRUTH.drift_shift_m, abs=0.06)
    assert pair["peak_shift_m"] >= pair["final_shift_m"] > pair["threshold_m"]
    assert pair["persistent"] is True and pair["shape"] == "ramp" and pair["ramp_rate_m_s"] > 0
    # GPS altitude names barometer 1, and barometer 0 barely moved against it.
    attribution = check["attribution"]
    assert attribution["method"] == "gps_altitude" and attribution["instance"] == "1"
    assert check["drifting_instance"] == "1"
    assert attribution["changes_m"]["1"] == pytest.approx(TRUTH.drift_shift_m, abs=0.08)
    assert abs(attribution["changes_m"]["0"]) < 0.08


def test_finding_cites_sensor_timing_and_measurements(drift_review):
    (finding,) = drift_review.document["findings"]
    assert finding["id"] == "baro_divergence:0:1" and finding["instance"] == "1"
    assert finding["text"].startswith("Barometer 1 moved +0.")
    assert "against barometer 0" in finding["text"] and "after arming" in finding["text"]
    assert "stayed there to the end of the analysis window" in finding["text"]
    for needle in ("Baseline difference", "per-sample spread", "threshold 0.20 m", "paired samples",
                   "Against GPS altitude, barometer 1 moved"):
        assert needle in finding["evidence"]


def test_clean_twin_is_clear(logs):
    review = review_file(logs["clean"])
    pair = _pair(review)
    assert review.document["verdict"] == "CLEAR" and review.document["findings"] == []
    assert pair["status"] == "no_drift" and abs(pair["peak_shift_m"]) < pair["threshold_m"]
    assert pair["detected_t"] is None and pair["onset_t"] is None


def test_ground_calibration_jump_is_outside_the_window(logs):
    log = load_log(logs["clean"])
    start, end, source, calibration = analysis_window(log, settle_s=2.0)
    assert source == "armed" and start == pytest.approx(TRUTH.t_arm) and calibration == pytest.approx(20.0395)
    # Without arming the window is the whole log, so it must start after the calibration instead.
    log = load_log(logs["no_arm"])
    start, _end, source, calibration = analysis_window(log, settle_s=2.0)
    assert source == "whole_log" and start == pytest.approx(calibration + 2.0)
    review = review_file(logs["no_arm"])
    assert review.document["verdict"] == "CLEAR"     # the 0.19 m calibration step is not a drift


def test_calibration_inside_the_window_would_be_a_false_drift(logs):
    """Regression guard: the step at 20 s is as big as a drift. Ignoring calibrations flags a clean flight."""
    log = load_log(logs["no_arm"])
    log.param_changes = [c for c in log.param_changes if "GND_PRESS" not in c[1]]
    check = check_baro(log)
    assert check.status == "drift" and check.pairs[0].onset_t == pytest.approx(20.04, abs=1.5)


def test_drift_on_the_reference_sensor_is_named(logs):
    review = review_file(logs["reference_drift"])
    check, pair = review.document["checks"][0], _pair(review)
    assert pair["peak_shift_m"] < 0                       # barometer 1 minus a rising barometer 0
    assert check["drifting_instance"] == "0"
    assert review.document["findings"][0]["text"].startswith("Barometer 0 moved +0.")


def test_without_gps_the_drifting_sensor_is_not_guessed(logs):
    review = review_file(logs["no_gps"])
    check = review.document["checks"][0]
    assert check["status"] == "drift" and check["drifting_instance"] is None
    assert check["attribution"]["method"] == "none" and "not which one moved" in check["attribution"]["reason"]
    assert review.document["findings"][0]["text"].startswith("The difference between barometers 1 and 0")


def test_negative_drift_is_found(logs):
    pair = _pair(review_file(logs["negative"]))
    assert pair["status"] == "drift" and pair["final_shift_m"] == pytest.approx(-0.37, abs=0.06)


def test_a_drift_that_comes_back_is_not_persistent(logs):
    review = review_file(logs["returns"])
    pair = _pair(review)
    assert pair["status"] == "drift" and pair["persistent"] is False and abs(pair["final_shift_m"]) < 0.1
    assert "came back toward its baseline" in review.document["findings"][0]["text"]


def test_a_one_second_glitch_is_not_a_drift(logs):
    pair = _pair(review_file(logs["glitch"]))
    assert pair["status"] == "no_drift"


def test_reference_follows_baro_primary(logs):
    review = review_file(logs["primary_1"])
    assert review.document["sensors"]["baro"]["reference"] == "1"
    pair = _pair(review)
    assert (pair["reference"], pair["instance"]) == ("1", "0")
    assert review.document["checks"][0]["drifting_instance"] == "1"


def test_unhealthy_samples_are_counted_and_skipped(logs):
    review = review_file(logs["unhealthy"])
    assert review.document["sensors"]["baro"]["instances"]["1"]["unhealthy_samples"] == 50
    assert review.document["verdict"] == "CLEAR"          # 500 m of garbage altitude never reached the check


def test_one_barometer_is_insufficient_evidence(logs):
    review = review_file(logs["single"])
    check = review.document["checks"][0]
    assert review.document["verdict"] == "INSUFFICIENT" and check["status"] == "insufficient_evidence"
    assert "needs two" in check["summary"] and check["pairs"] == []
    assert review.document["sensors"]["baro"]["reference_source"] == "only_sensor"


def test_a_short_window_is_insufficient_evidence(logs):
    review = review_file(logs["short"])
    assert review.document["verdict"] == "INSUFFICIENT"
    assert "s needed" in _pair(review)["reason"]


def test_no_barometer_is_unsupported(sitl_fixture):
    review = review_file(sitl_fixture)       # the tracked fixture was trimmed without BARO records
    doc = review.document
    assert doc["verdict"] == "UNSUPPORTED" and doc["checks"][0]["status"] == "unsupported"
    assert doc["window"] is None and doc["sensors"]["baro"]["instances"] == {}
    assert contract.errors(doc) == []


def test_px4_drift_on_gapped_ids(logs):
    review = review_file(logs["px4_drift"])
    pair, check = _pair(review), review.document["checks"][0]
    assert review.document["flight"]["autopilot"] == "px4"
    assert list(review.document["sensors"]["baro"]["instances"]) == ["0", "2"]
    assert pair["status"] == "drift" and pair["onset_t"] == pytest.approx(TRUTH.drift_onset, abs=2.5)
    assert check["drifting_instance"] == "2"
    assert review_file(logs["px4_clean"]).document["verdict"] == "CLEAR"


@pytest.mark.parametrize("bad", [0, -1, float("nan"), float("inf")])
def test_options_must_be_positive_and_finite(bad):
    with pytest.raises(ValueError, match="above zero"):
        BaroDriftOptions(min_shift_m=bad)


def test_trailing_mean_matches_a_direct_mean_with_gaps():
    t = np.array([0.0, 0.1, 0.2, 0.3, 5.0, 5.1, 5.2])
    v = np.array([1.0, 2.0, 3.0, 4.0, 10.0, 20.0, 30.0])
    expect = [np.mean(v[(t > x - 0.25) & (t <= x)]) for x in t]
    assert np.allclose(trailing_mean(t, v, 0.25), expect)
    assert trailing_mean(np.zeros(0), np.zeros(0), 1.0).size == 0


def test_onset_fit_recovers_a_noise_free_ramp_and_step():
    options = BaroDriftOptions()
    t = np.arange(40.0, 140.0, 0.1)
    ramp = np.clip((t - 96.5) / 6.8, 0.0, 1.0) * 0.37 + 0.03       # a small baseline error is absorbed
    onset, length, level = fit_onset(t, ramp, 60.0, 100.0, options)
    assert (onset, length, level) == pytest.approx((96.5, 6.8, 0.37), abs=0.051)
    step = np.where(t >= 96.5, 0.37, 0.0)
    onset, length, level = fit_onset(t, step, 60.0, 100.0, options)
    assert onset == pytest.approx(96.4, abs=0.15) and length <= 0.2 and level == pytest.approx(0.37, abs=0.01)
    assert fit_onset(t[:2], ramp[:2], 60.0, 100.0, options) is None


def test_onset_accuracy_across_noise_seeds(tmp_path):
    """The onset estimate is unbiased: across 8 seeds its mean is within 0.6 s of the truth."""
    onsets = []
    for seed in range(8):
        review = review_file(sb.write_dataflash(tmp_path / f"s{seed}.bin", replace(TRUTH, seed=seed)))
        onsets.append(_pair(review)["onset_t"])
    assert statistics.mean(onsets) == pytest.approx(TRUTH.drift_onset, abs=0.6)
    assert max(abs(x - TRUTH.drift_onset) for x in onsets) < 2.5


# ---- replay ----------------------------------------------------------------------------------------
def test_replay_is_deterministic(logs):
    first = json.dumps(FlightReplay(review_file(logs["drift"])).document(0.5), sort_keys=True)
    second = json.dumps(FlightReplay(review_file(logs["drift"])).document(0.5), sort_keys=True)
    assert first == second


def test_replay_frames_cover_the_log_and_every_event_once(drift_review):
    replay = FlightReplay(drift_review)
    doc = replay.document(1.0)
    frames = doc["frames"]
    assert doc["frame_count"] == len(frames) == math.ceil(replay.t_end - replay.t_start) + 1
    assert frames[0]["t"] == pytest.approx(replay.t_start, abs=1e-3) and frames[-1]["t"] >= replay.t_end - 1e-3
    seen = [(e["t"], e["kind"]) for f in frames for e in f["events"]]
    assert seen == [(e["t"], e["kind"]) for e in drift_review.document["events"]]
    assert [e["kind"] for e in drift_review.document["events"]] == ["arm", "disarm"]


def test_replay_states_follow_the_check(drift_review):
    replay = FlightReplay(drift_review)
    pair = drift_review.baro.pairs[0]
    assert replay.frame_at(10.0)["state"] == "outside"            # before arming
    assert replay.frame_at(TRUTH.t_arm + 5.0)["state"] == "baseline"
    assert replay.frame_at(80.0)["state"] == "nominal"
    before = replay.frame_at(pair.detected_t - 0.05)
    assert before["state"] in ("nominal", "watch") and before["findings"] == []
    after = replay.frame_at(pair.detected_t + 0.05)
    assert after["state"] == "drift" and after["findings"] == ["baro_divergence:0:1"]
    assert replay.frame_at(153.0)["state"] == "outside" and replay.frame_at(153.0)["findings"]


def test_frame_at_equals_the_listed_frame(drift_review):
    replay = FlightReplay(drift_review)
    frames = replay.frames(2.0)
    assert replay.frame_at(frames[40]["t"], frames[39]["t"]) == frames[40]


def _truncated(log: FlightLog, t_cut: float) -> FlightLog:
    cut = copy.deepcopy(log)
    cut.streams = {name: window(stream, -math.inf, t_cut) for name, stream in log.streams.items()}
    cut.events = [e for e in log.events if e.t <= t_cut]
    cut.param_changes = [c for c in log.param_changes if c[0] <= t_cut]
    return cut


@pytest.mark.parametrize("t_cut", [80.0, 101.0, 104.0, 120.0])
def test_frames_never_look_ahead(logs, t_cut):
    """A frame at t equals the frame the same review gives when the log ends at t."""
    log = load_log(logs["drift"])
    full = FlightReplay(build_review(log)).frame_at(t_cut)
    short = FlightReplay(build_review(_truncated(log, t_cut))).frame_at(t_cut)
    assert short["baro_alt_m"] == full["baro_alt_m"] and short["baro_diff_m"] == full["baro_diff_m"]
    assert short["excursion_m"] == pytest.approx(full["excursion_m"], abs=1e-9)


@pytest.mark.parametrize("step", [0, -1.0, float("nan"), float("inf"), "1"])
def test_replay_step_is_checked(drift_review, step):
    with pytest.raises(ValueError):
        FlightReplay(drift_review).frames(step)


def test_replay_frame_count_is_bounded(drift_review):
    with pytest.raises(ValueError, match="above the limit"):
        FlightReplay(drift_review).frames(1e-4)


def test_replay_on_a_log_without_barometers(sitl_fixture):
    doc = FlightReplay(review_file(sitl_fixture)).document(5.0)
    assert {f["state"] for f in doc["frames"]} == {"no_check"} and contract.errors(doc, "replay") == []


# ---- contract --------------------------------------------------------------------------------------
def test_review_and_replay_documents_conform(drift_review, logs):
    assert contract.errors(drift_review.document) == []
    assert contract.errors(FlightReplay(drift_review).document(1.0), "replay") == []
    for name in ("clean", "single", "no_gps", "gapped_ids", "px4_drift"):
        review = review_file(logs[name])
        assert contract.errors(review.document) == [], name


@pytest.mark.parametrize("mutate, message", [
    (lambda d: d.pop("verdict"), "missing required key 'verdict'"),
    (lambda d: d.update(extra=1), "unexpected key 'extra'"),
    (lambda d: d.update(verdict="PASS"), "is not one of"),
    (lambda d: d["sensors"]["baro"]["instances"].update(a=d["sensors"]["baro"]["instances"]["0"]), "does not match"),
    (lambda d: d["sensors"]["baro"]["instances"]["0"].update(samples=True), "expected integer"),
    (lambda d: d["checks"][0]["pairs"][0].update(onset_t="96.5"), "expected number or null"),
    (lambda d: d["findings"][0].update(pair=["0"]), "at least 2 needed"),
    (lambda d: d["flight"].update(sha256="xyz"), "allowed shapes"),
])
def test_contract_rejects_broken_documents(drift_review, mutate, message):
    doc = copy.deepcopy(drift_review.document)
    mutate(doc)
    found = contract.errors(doc)
    assert any(message in error for error in found), found
    with pytest.raises(ValueError, match="not a valid review document"):
        contract.validate(doc)


def test_validator_refuses_keywords_it_does_not_check(monkeypatch):
    schema = copy.deepcopy(contract.load_schema("review"))
    schema["properties"]["verdict"]["anyOf"] = []
    monkeypatch.setattr(contract, "load_schema", lambda kind: schema)
    with pytest.raises(ValueError, match="does not check"):
        contract.errors({"verdict": "DRIFT"})


def _ts_interfaces() -> dict[str, set[str]]:
    text = (ROOT / "contract" / "flight-review.ts").read_text(encoding="utf-8")
    out = {}
    for name, body in re.findall(r"export interface (\w+) \{\n(.*?)\n\}", text, re.S):
        out[name] = {m.group(1) for m in re.finditer(r"^\s+(\w+)\??:", body, re.M)}
    return out


@pytest.mark.parametrize("interface, kind, pointer", [
    ("FlightReview", "review", ""), ("Flight", "review", "flight"), ("AnalysisWindow", "review", "window"),
    ("BaroInstance", "review", "baroInstance"), ("BaroSensors", "review", "baroSensors"),
    ("Pair", "review", "pair"), ("Attribution", "review", "attribution"), ("Check", "review", "check"),
    ("Finding", "review", "finding"), ("FlightEvent", "review", "event"), ("Options", "review", "options"),
    ("ReplayDocument", "replay", ""), ("Frame", "replay", "frame"),
])
def test_typescript_types_match_the_schema(interface, kind, pointer):
    schema = contract.load_schema(kind)
    node = schema["$defs"][pointer] if pointer else schema
    assert _ts_interfaces()[interface] == set(node["properties"]), interface
    assert set(node["required"]) == set(node["properties"])


def _node_with_types() -> str | None:
    node = shutil.which("node")
    if not node:
        return None
    try:
        out = subprocess.run([node, "-e", "process.stdout.write(process.versions.node)"], capture_output=True,
                             text=True, timeout=30).stdout
        major, minor = (int(x) for x in out.split(".")[:2])
    except (OSError, ValueError, subprocess.SubprocessError):
        return None
    return node if (major, minor) >= (22, 18) else None


def test_typescript_checker_agrees_with_python(drift_review, tmp_path):
    node = _node_with_types()
    if node is None:
        pytest.skip("Node 22.18 or later is needed to run the TypeScript checker")
    good = tmp_path / "review.json"
    good.write_text(json.dumps(drift_review.document), encoding="utf-8")
    frames = tmp_path / "frames.json"
    frames.write_text(json.dumps(FlightReplay(drift_review).document(1.0)), encoding="utf-8")
    bad_doc = copy.deepcopy(drift_review.document)
    bad_doc["sensors"]["baro"]["instances"]["x"] = bad_doc["sensors"]["baro"]["instances"]["0"]
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(bad_doc), encoding="utf-8")
    script = str(ROOT / "contract" / "check-flight-review.ts")
    ok = subprocess.run([node, script, str(good), str(frames)], capture_output=True, text=True, timeout=60)
    assert ok.returncode == 0, ok.stdout + ok.stderr
    assert ok.stdout.count("OK ") == 2 and "DRIFT, 1 finding(s)" in ok.stdout
    broken = subprocess.run([node, script, str(bad)], capture_output=True, text=True, timeout=60)
    assert broken.returncode == 1 and "does not match" in broken.stdout
    assert contract.errors(bad_doc)          # and Python rejects the same file


# ---- command line and page -------------------------------------------------------------------------
def _run(capsys, *argv):
    code = main([str(a) for a in argv])
    out, err = capsys.readouterr()
    return code, out, err


def test_review_command_on_a_drift(capsys, logs, tmp_path):
    files = {k: tmp_path / f"out.{k}" for k in ("json", "frames.json", "html")}
    code, out, _err = _run(capsys, "review", logs["drift"], "--json-out", files["json"],
                           "--frames-out", files["frames.json"], "--html-out", files["html"], "--step", "0.5")
    assert code == 1 and "verdict: DRIFT" in out and "finding: Barometer 1 moved" in out
    assert "barometers: 0 (1505 samples" in out and "reference 0 (BARO_PRIMARY)" in out
    assert contract.errors(json.loads(files["json"].read_text(encoding="utf-8"))) == []
    frames = json.loads(files["frames.json"].read_text(encoding="utf-8"))
    assert frames["step_s"] == 0.5 and contract.errors(frames, "replay") == []
    html = files["html"].read_text(encoding="utf-8")
    assert "Flight Review" in html and 'id="ftm-scrub"' in html and "ftm-frames" in html
    assert not re.search(r"(?i)\b(https?:)?//[a-z0-9.-]+\.[a-z]{2,}", html)
    assert EM_DASH not in html and EN_DASH not in html
    embedded = html.split('id="ftm-frames">', 1)[1].split("</script>", 1)[0]
    assert json.loads(embedded) == frames          # the page replays exactly the frames file


def test_review_command_exit_status(capsys, logs):
    assert _run(capsys, "review", logs["clean"])[0] == 0
    assert _run(capsys, "review", logs["single"])[0] == 1
    code, out, _err = _run(capsys, "--json", "review", logs["drift"])
    result = json.loads(out)
    assert code == 1 and result["verdict"] == "DRIFT" and result["error"]["code"] == "drift_found"
    assert result["data"]["review"]["schema"] == "ftm.flight_review/1"
    code, out, _err = _run(capsys, "review", logs["single"], "--json")
    assert json.loads(out)["error"]["code"] == "insufficient_evidence"


def test_review_options_reach_the_check(capsys, logs):
    code, out, _err = _run(capsys, "--json", "review", logs["drift"], "--min-shift", "1.0")
    result = json.loads(out)
    assert code == 0 and result["verdict"] == "CLEAR"
    assert result["data"]["review"]["options"]["min_shift_m"] == 1.0


def test_review_refuses_to_overwrite_its_log(capsys, logs, tmp_path):
    victim = tmp_path / "copy.bin"
    victim.write_bytes(Path(logs["drift"]).read_bytes())
    code, _out, err = _run(capsys, "review", victim, "--json-out", victim)
    assert code == 2 and "would overwrite" in err and victim.read_bytes() == Path(logs["drift"]).read_bytes()


def test_review_is_listed_in_help(capsys):
    with pytest.raises(SystemExit):
        main(["--help"])
    assert "review" in capsys.readouterr().out


def test_page_escapes_script_breakers(drift_review):
    data = review_page._script_json({"x": "</script><b>"})
    assert "<" not in data and ">" not in data and json.loads(data) == {"x": "</script><b>"}


def test_new_files_have_no_dashes():
    paths = [ROOT / "contract" / "flight-review.ts", ROOT / "contract" / "check-flight-review.ts",
             *(ROOT / "src" / "flight_time_machine" / "review").rglob("*.*"), Path(__file__), Path(sb.__file__)]
    for path in paths:
        if path.suffix in (".py", ".ts", ".json"):
            text = path.read_text(encoding="utf-8")
            assert EM_DASH not in text and EN_DASH not in text, path.name


# ---- the real log ----------------------------------------------------------------------------------
REAL_ENV = "FTM_REVIEW_REAL_DRIFT_LOG"
REAL_SHA_ENV = "FTM_REVIEW_REAL_DRIFT_SHA256"


@pytest.fixture(scope="module")
def real_review():
    path = os.environ.get(REAL_ENV)
    if not path:
        pytest.skip(f"{REAL_ENV} is not set (no real log is in the repository)")
    review = review_file(path)
    expected = os.environ.get(REAL_SHA_ENV, "").strip().lower()
    if expected and review.document["flight"]["sha256"] != expected:
        pytest.fail(f"{REAL_ENV} does not name the expected log: its SHA-256 differs")
    return review


def test_real_drift_log_review(real_review):
    doc = real_review.document
    pair, check = _pair(real_review), doc["checks"][0]
    assert doc["verdict"] == "DRIFT" and doc["flight"]["firmware"] == "ArduCopter V4.7.2 (fb773567)"
    assert {k: v["samples"] for k, v in doc["sensors"]["baro"]["instances"].items()} == {"0": 1505, "1": 1505}
    assert doc["sensors"]["baro"]["reference_source"] == "BARO_PRIMARY"
    assert doc["window"] == {"t_start": pytest.approx(43.3368, abs=1e-3), "t_end": pytest.approx(151.8717, abs=1e-3),
                             "source": "armed", "calibration_t": pytest.approx(20.0395, abs=1e-3)}
    assert pair["onset_t"] == pytest.approx(96.54, abs=0.5)
    assert pair["onset_after_arm_s"] == pytest.approx(53.2, abs=0.5)
    assert pair["ramp_end_t"] == pytest.approx(103.3, abs=1.0)
    assert pair["detected_t"] == pytest.approx(105.8, abs=1.0)
    assert pair["peak_shift_m"] == pytest.approx(0.44, abs=0.05)
    assert pair["final_shift_m"] == pytest.approx(0.35, abs=0.05)
    assert pair["baseline_offset_m"] == pytest.approx(-0.14, abs=0.03)
    assert pair["persistent"] is True and pair["shape"] == "ramp"
    assert check["drifting_instance"] == "1" and check["attribution"]["method"] == "gps_altitude"
    assert check["attribution"]["changes_m"]["1"] == pytest.approx(0.41, abs=0.05)
    assert abs(check["attribution"]["changes_m"]["0"]) < 0.1
    assert contract.errors(doc) == []


def test_real_drift_log_replay(real_review):
    replay = FlightReplay(real_review)
    assert replay.frame_at(90.0)["state"] == "nominal"
    assert replay.frame_at(104.5)["state"] == "watch"
    assert replay.frame_at(110.0)["state"] == "drift"
    assert contract.errors(replay.document(1.0), "replay") == []
