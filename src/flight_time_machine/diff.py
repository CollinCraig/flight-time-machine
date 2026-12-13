"""Regression diff cards: compare a candidate flight against a baseline with explicit gates.

Both sides are scorecards (``ftm.scorecard/1``). A log file is analyzed first, so
``ftm diff`` accepts ``.bin``, ``.ulg`` and scorecard ``.json`` files in any mix.

Gates
-----
EKF stability      highest innovation test ratio, EKF failsafe events, airborne time without a position
Recovery time      seconds from the end of the fault until the estimator is healthy and failsafes are clear
Altitude overshoot highest altitude above the controller's target
Landing CEP        CEP50 of the touchdowns

Each gate has an absolute limit on the candidate (``max``) and, where it makes sense, a
limit on how much worse than the baseline the candidate may be (``max_increase``).
"""
from __future__ import annotations

import copy
from dataclasses import astuple
import json
import math
from pathlib import Path

import yaml

from . import __version__
from .scorecard import SCHEMA as SCORECARD_SCHEMA
from .scorecard import AnalyzeOptions, analyze_file, file_sha256

SCHEMA = "ftm.diff/1"
PASS, FAIL, NA = "PASS", "FAIL", "NA"

DEFAULT_GATES: dict[str, dict] = {
    "ekf_max_innovation_ratio": {"max": 1.0, "max_increase": 0.5},
    "ekf_failsafes": {"max": 0},
    "ekf_position_lost_s": {"max": 0.5},
    "recovery_time_s": {"max": 10.0},
    "alt_overshoot_m": {"max": 1.0, "max_increase": 0.5},
    "landing_cep_cm": {"max": 100.0, "max_increase": 50.0},
}

# gate -> (group, label, unit, path of the value inside scorecard["metrics"])
GATE_INFO = {
    "ekf_max_innovation_ratio": ("EKF stability", "Highest innovation test ratio", "ratio",
                                 ("estimator", "max_ratio")),
    "ekf_failsafes": ("EKF stability", "EKF failsafe or divergence events", "count",
                      ("estimator", "ekf_failsafe_count")),
    "ekf_position_lost_s": ("EKF stability", "Airborne time without an absolute position", "s",
                            ("estimator", "position_lost_s")),
    "recovery_time_s": ("Recovery time", "Recovery time after the fault clears", "s",
                        ("fault_recovery", "recovery_time_s")),
    "alt_overshoot_m": ("Altitude overshoot", "Highest altitude above target", "m", ("tracking", "alt_overshoot_m")),
    "landing_cep_cm": ("Landing CEP", "Landing CEP50", "cm", ("landing", "cep50_cm")),
}
GROUPS = ("EKF stability", "Recovery time", "Altitude overshoot", "Landing CEP")

# Informational rows: (label, unit, digits, path).
COMPARED = [
    ("Overall score", "", 1, ("__score__",)),
    ("Air time", "s", 1, ("__flight__", "air_time_s")),
    ("Accelerometer AC RMS, worst axis", "m/s^2", 3, ("vibration", "max_rms_ms2")),
    ("Vibration level, worst axis", "m/s^2", 2, ("vibration", "max_vibe_ms2")),
    ("Clipping events", "count", 0, ("vibration", "clip_count")),
    ("Highest innovation ratio", "ratio", 3, ("estimator", "max_ratio")),
    ("EKF failsafe events", "count", 0, ("estimator", "ekf_failsafe_count")),
    ("Lane switches", "count", 0, ("estimator", "lane_switches")),
    ("Airborne time without a position", "s", 2, ("estimator", "position_lost_s")),
    ("Pack internal resistance", "mOhm", 2, ("battery", "ir_mohm")),
    ("Voltage sag", "V", 3, ("battery", "sag_v")),
    ("Lowest pack voltage", "V", 3, ("battery", "v_min")),
    ("Peak current", "A", 2, ("battery", "peak_current_a")),
    ("Charge consumed", "mAh", 1, ("battery", "consumed_mah")),
    ("Roll RMSE", "deg", 3, ("tracking", "roll_rmse_deg")),
    ("Pitch RMSE", "deg", 3, ("tracking", "pitch_rmse_deg")),
    ("Yaw RMSE", "deg", 3, ("tracking", "yaw_rmse_deg")),
    ("Altitude RMSE", "m", 3, ("tracking", "alt_rmse_m")),
    ("Altitude overshoot", "m", 3, ("tracking", "alt_overshoot_m")),
    ("Landing CEP50", "cm", 2, ("landing", "cep50_cm")),
    ("Touchdown speed", "m/s", 3, ("landing", "touchdown_speed_ms")),
    ("Recovery time", "s", 2, ("fault_recovery", "recovery_time_s")),
]


class DiffError(ValueError):
    """The two inputs cannot be compared."""


def load_gates(path: str | Path | None, overrides: dict | None = None) -> dict:
    gates = copy.deepcopy(DEFAULT_GATES)
    if path:
        path = Path(path)
        text = path.read_text(encoding="utf-8")
        data = json.loads(text) if path.suffix.lower() == ".json" else yaml.safe_load(text)
        if not isinstance(data, dict):
            raise DiffError(f"gates file {path.name} must hold one mapping")
        for name, limits in data.items():
            if name not in GATE_INFO:
                raise DiffError(f"unknown gate {name!r}: choose from {', '.join(GATE_INFO)}")
            if not isinstance(limits, dict) or not limits or limits.keys() - {"max", "max_increase"}:
                raise DiffError(f"{path.name}: invalid {name}")
            for key, value in limits.items():
                try:
                    if isinstance(value, bool):
                        raise ValueError
                    gates[name][key] = _finite_float(value)
                except (TypeError, ValueError, OverflowError):
                    raise DiffError(f"{path.name}: invalid {name}.{key}") from None
    for name, limits in (overrides or {}).items():
        gates[name].update(limits)
    return gates


def _finite_float(text: str | float | int) -> float:
    value = float(text)
    if not math.isfinite(value):
        raise ValueError(f"non-finite number {text}")
    return value


def _log_file(card: dict, source: str) -> str:
    log = card.get("log")
    name = log.get("file") if isinstance(log, dict) else None
    if not isinstance(name, str) or not name.strip():
        raise DiffError(f"{source}: invalid log.file")
    return name


def load_side(path: str | Path, options: AnalyzeOptions | None = None) -> dict:
    """A scorecard from a scorecard JSON file or from a log (analyzed on the spot)."""
    path = Path(path)
    if not path.is_file():
        raise DiffError(f"file not found: {path.name}")
    if path.suffix.lower() == ".json":
        try:
            data = json.loads(path.read_text(encoding="utf-8"), parse_float=_finite_float,
                              parse_constant=_finite_float)
        except ValueError as error:
            raise DiffError(f"{path.name}: {error}") from None
        if not isinstance(data, dict) or data.get("schema") != SCORECARD_SCHEMA:
            raise DiffError(f"{path.name} is not a scorecard (expected schema {SCORECARD_SCHEMA})")
    else:
        data = analyze_file(path, options).scorecard
    metrics = data.get("metrics")
    if not isinstance(metrics, dict) or not metrics or not all(isinstance(m, dict) for m in metrics.values()):
        raise DiffError(f"{path.name}: invalid metrics")
    if data.get("status") == NA and not any(
        group.get("available") for name, group in metrics.items() if name != "fault_recovery"
    ):
        raise DiffError(f"{path.name}: status=NA, available subsystems=0")
    for _, _, _, (section, field) in GATE_INFO.values():
        value = metrics.get(section, {}).get(field)
        if value is None:
            continue
        try:
            valid = not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)
        except OverflowError:
            valid = False
        if not valid:
            raise DiffError(f"{path.name}: invalid {section}.{field}")
    _log_file(data, path.name)
    return data


def _batch_key(baseline: Path, options: AnalyzeOptions, gates_path):
    """Snapshot the dependencies of a reusable baseline, including optional file absence."""
    paths = [baseline]
    if baseline.name and baseline.suffix.lower() != ".json":
        paths.append(baseline.with_suffix(".run.json"))
    paths.extend(Path(p) for p in (options.thresholds_path, options.companion_jsonl, gates_path) if p)
    return astuple(options), [(p, file_sha256(p) if p.is_file() else None) for p in paths]


def compare_many(baseline, candidates, options: AnalyzeOptions, gates_path=None):
    """Yield cards in input order. Only this iterator holds the previous baseline."""
    baseline = Path(baseline)
    previous = None
    for candidate in candidates:
        key = _batch_key(baseline, options, gates_path)
        gates = load_gates(gates_path)
        if key != previous:
            base = load_side(baseline, options)
        side = load_side(candidate, options)
        if key != _batch_key(baseline, options, gates_path):
            raise DiffError("baseline or comparison settings changed during analysis, retry with stable inputs")
        previous = key
        yield compare(base, side, gates)


def _value(scorecard: dict, path: tuple):
    if path == ("__score__",):
        return scorecard.get("score")
    node = scorecard.get("flight") if path[0] == "__flight__" else scorecard.get("metrics", {}).get(path[0])
    for key in path[1:]:
        if not isinstance(node, dict):
            return None
        node = node.get(key)
    return node if isinstance(node, (int, float)) and not isinstance(node, bool) else None


def evaluate_gate(name: str, limits: dict, baseline: dict, candidate: dict) -> dict:
    group, label, unit, path = GATE_INFO[name]
    base, cand = _value(baseline, path), _value(candidate, path)
    result = {"gate": name, "group": group, "label": label, "unit": unit, "baseline": base, "candidate": cand,
              "delta": round(cand - base, 4) if base is not None and cand is not None else None,
              "max": limits.get("max"), "max_increase": limits.get("max_increase"), "status": PASS, "reason": ""}
    if name == "recovery_time_s":
        recovery = candidate.get("metrics", {}).get("fault_recovery", {})
        if not recovery.get("available"):
            result.update(status=NA, reason="the candidate has no fault window, so there is nothing to recover from")
            return result
        if not recovery.get("recovered"):
            result.update(status=FAIL, reason="the vehicle did not recover before touchdown")
            return result
    if cand is None:
        result.update(status=NA, reason="the candidate log does not have this measurement")
        return result
    reasons = []
    if limits.get("max") is not None and cand > limits["max"]:
        reasons.append(f"candidate {cand:g} {unit} is above the limit {limits['max']:g} {unit}")
    if limits.get("max_increase") is not None and base is not None and cand - base > limits["max_increase"]:
        reasons.append(f"candidate is {cand - base:g} {unit} worse than the baseline "
                       f"(allowed {limits['max_increase']:g} {unit})")
    if reasons:
        result.update(status=FAIL, reason="; ".join(reasons))
    else:
        parts = []
        if limits.get("max") is not None:
            parts.append(f"within the limit {limits['max']:g} {unit}")
        if limits.get("max_increase") is not None and base is not None:
            parts.append(f"change {cand - base:+.3g} {unit} is within {limits['max_increase']:g} {unit}")
        result["reason"] = ", ".join(parts)
    return result


def _side_summary(scorecard: dict) -> dict:
    return {
        "file": scorecard["log"]["file"], "sha256": scorecard["log"].get("sha256"),
        "bytes": scorecard["log"].get("bytes"), "firmware": scorecard["log"].get("firmware"),
        "autopilot": scorecard["log"].get("autopilot"), "status": scorecard["status"], "score": scorecard["score"],
        "fault_window": scorecard.get("fault_window"), "flight": scorecard.get("flight"),
        "subsystems": {name: {"status": sub["status"], "score": sub["score"]}
                       for name, sub in scorecard["subsystems"].items()},
    }


def compare(baseline: dict, candidate: dict, gates: dict | None = None) -> dict:
    """Build the diff card from two scorecards."""
    _log_file(baseline, "baseline")
    candidate_file = _log_file(candidate, "candidate")
    gates = gates or copy.deepcopy(DEFAULT_GATES)
    results = [evaluate_gate(name, gates[name], baseline, candidate) for name in GATE_INFO]
    groups = {}
    for group in GROUPS:
        members = [r for r in results if r["group"] == group]
        graded = [r["status"] for r in members if r["status"] != NA]
        groups[group] = FAIL if FAIL in graded else PASS if graded else NA
    failed = [r for r in results if r["status"] == FAIL]
    graded_count = sum(r["status"] != NA for r in results)
    if not graded_count:
        raise DiffError(f"{candidate_file}: 0 graded gates")
    rows = []
    for label, unit, digits, path in COMPARED:
        base, cand = _value(baseline, path), _value(candidate, path)
        rows.append({"label": label, "unit": unit, "digits": digits, "baseline": base, "candidate": cand,
                     "delta": round(cand - base, 6) if base is not None and cand is not None else None})
    return {
        "schema": SCHEMA,
        "generator": {"name": "flight-time-machine", "version": __version__},
        "verdict": FAIL if failed else PASS,
        "summary": (f"{len(failed)} of {graded_count} gates failed: "
                    + "; ".join(f"{r['label']} ({r['reason']})" for r in failed)) if failed else
                   f"all {graded_count} graded gates passed",
        "groups": groups,
        "gates": results,
        "gate_limits": gates,
        "baseline": _side_summary(baseline),
        "candidate": _side_summary(candidate),
        "comparison": rows,
        "fault_recovery": candidate.get("metrics", {}).get("fault_recovery"),
        "series": {"baseline": baseline.get("series"), "candidate": candidate.get("series")},
        "landings": {
            "baseline": baseline.get("metrics", {}).get("landing", {}).get("landings", []),
            "candidate": candidate.get("metrics", {}).get("landing", {}).get("landings", []),
        },
    }


def write_json(card: dict, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(card, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return path
