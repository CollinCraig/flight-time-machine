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

The verdict fails closed. A gate whose candidate value is missing or not a finite number
fails (unless the gate is ``optional`` or ``allow_na`` is set), a limit that is not a finite
number is rejected, and a comparison in which too few gates were graded is ``NO_DATA``,
never ``PASS``.
"""
from __future__ import annotations

import copy
from dataclasses import astuple
import json
import math
from pathlib import Path

import yaml

from . import __version__
from .guards import MAX_JSON_DEPTH, json_depth_exceeds, printable
from .ingest.model import damage_notes
from .scorecard import SCHEMA as SCORECARD_SCHEMA
from .scorecard import AnalyzeOptions, analyze_file, file_sha256

SCHEMA = "ftm.diff/1"
PASS, FAIL, NA = "PASS", "FAIL", "NA"
NO_DATA = "NO_DATA"      # a verdict only: too few gates could be graded
SCORECARD_STATUSES = ("PASS", "WARN", "FAIL", "NA")
LIMIT_KEYS = ("max", "max_increase")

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


def _finite(value) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:       # an integer too large for a float (JSON has no size limit for integers)
        return False


def _delta(base, cand, digits: int):
    """Candidate minus baseline, or None when either is missing or the difference is not a finite number.

    Two finite values far enough apart differ by infinity, and a card with infinity in it cannot
    be written as JSON: the write failed with exit 2 and hid a FAIL verdict.
    """
    if base is None or cand is None:
        return None
    delta = cand - base
    return round(delta, digits) if _finite(delta) else None


def _checked_limits(name: str, limits, source: str) -> dict:
    """One gate's settings, validated. A limit that is not a finite number can never fail, so it is refused."""
    if name not in GATE_INFO:
        raise DiffError(f"unknown gate {name!r} in {source}: choose from {', '.join(GATE_INFO)}")
    if not isinstance(limits, dict):
        raise DiffError(f"gate {name} in {source} must be a mapping such as {{max: 1.0}}")
    out = {}
    for key, value in limits.items():
        if key in LIMIT_KEYS:
            if not _finite(value):
                raise DiffError(f"gate {name} in {source}: {key} must be a finite number, got {value!r}")
            out[key] = float(value)
        elif key == "optional":
            if not isinstance(value, bool):
                raise DiffError(f"gate {name} in {source}: optional must be true or false, got {value!r}")
            out[key] = value
        else:
            raise DiffError(f"gate {name} in {source}: unknown setting {key!r} (use max, max_increase, optional)")
    return out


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
            if not isinstance(limits, dict) or not limits or limits.keys() - {*LIMIT_KEYS, "optional"}:
                raise DiffError(f"{path.name}: invalid {name}")
            for key, value in limits.items():
                try:
                    if key == "optional":
                        if not isinstance(value, bool):
                            raise ValueError
                        gates[name][key] = value
                        continue
                    if isinstance(value, bool):
                        raise ValueError
                    gates[name][key] = _finite_float(value)
                except (TypeError, ValueError, OverflowError):
                    raise DiffError(f"{path.name}: invalid {name}.{key}") from None
    for name, limits in (overrides or {}).items():
        checked = _checked_limits(name, limits, "the gate overrides")
        gates[name].update(checked)
    return gates


def _finite_float(text: str | float | int) -> float:
    value = float(text)
    if not math.isfinite(value):
        raise ValueError(f"non-finite number {text}")
    return value


def _check_scorecard_fields(data: dict, source: str) -> None:
    """The fields a person reads on the terminal: a known status, a numeric score, a plain file name.

    A scorecard file can come from anyone. Its status and score are printed, and its log name
    is printed and written into reports, so control characters there could fake a verdict.
    """
    if data.get("status") not in SCORECARD_STATUSES:
        raise DiffError(f"{source}: invalid status (expected one of {', '.join(SCORECARD_STATUSES)})")
    score = data.get("score")
    if score is not None and not _finite(score):
        raise DiffError(f"{source}: invalid score")
    log = data.get("log")
    if isinstance(log, dict) and isinstance(log.get("file"), str):
        log["file"] = printable(log["file"]).replace("\n", "?").replace("\t", "?")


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
        except RecursionError:
            raise DiffError(f"{path.name}: nested too deeply to be a scorecard") from None
        except ValueError as error:
            raise DiffError(f"{path.name}: {error}") from None
        if not isinstance(data, dict) or data.get("schema") != SCORECARD_SCHEMA:
            raise DiffError(f"{path.name} is not a scorecard (expected schema {SCORECARD_SCHEMA})")
        if json_depth_exceeds(data):
            raise DiffError(f"{path.name}: nested more than {MAX_JSON_DEPTH} levels deep, which no scorecard is")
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
    if path.suffix.lower() == ".json":
        _check_scorecard_fields(data, path.name)
    return data


def _batch_key(baseline: Path, options: AnalyzeOptions, gates_path):
    """Snapshot the dependencies of a reusable baseline, including optional file absence."""
    paths = [baseline]
    if baseline.name and baseline.suffix.lower() != ".json":
        paths.append(baseline.with_suffix(".run.json"))
    paths.extend(Path(p) for p in (options.thresholds_path, options.companion_jsonl, gates_path) if p)
    return astuple(options), [(p, file_sha256(p) if p.is_file() else None) for p in paths]


def compare_many(baseline, candidates, options: AnalyzeOptions, gates_path=None, *, allow_na: bool = False,
                 require_graded: int | None = None):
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
        yield compare(base, side, gates, allow_na=allow_na, require_graded=require_graded)


def _value(scorecard: dict, path: tuple):
    if path == ("__score__",):
        return scorecard.get("score")
    node = scorecard.get("flight") if path[0] == "__flight__" else scorecard.get("metrics", {}).get(path[0])
    for key in path[1:]:
        if not isinstance(node, dict):
            return None
        node = node.get(key)
    return node if _finite(node) else None      # NaN and infinity are no measurement


def evaluate_gate(name: str, limits: dict, baseline: dict, candidate: dict, *, allow_na: bool = False) -> dict:
    """Grade one gate. ``no_data`` marks a gate that had no finite candidate value to grade."""
    group, label, unit, path = GATE_INFO[name]
    for key in LIMIT_KEYS:
        if limits.get(key) is not None and not _finite(limits[key]):
            raise DiffError(f"gate {name}: {key} must be a finite number, got {limits[key]!r}")
    base, cand = _value(baseline, path), _value(candidate, path)
    result = {"gate": name, "group": group, "label": label, "unit": unit, "baseline": base, "candidate": cand,
              "delta": _delta(base, cand, 4),
              "max": limits.get("max"), "max_increase": limits.get("max_increase"), "status": PASS, "reason": "",
              "no_data": False}
    if name == "recovery_time_s":
        recovery = candidate.get("metrics", {}).get("fault_recovery")
        recovery = recovery if isinstance(recovery, dict) else {}
        if not recovery.get("available"):
            result.update(status=NA, reason="the candidate has no fault window, so there is nothing to recover from")
            return result
        if not recovery.get("recovered"):
            result.update(status=FAIL, reason="the vehicle did not recover before touchdown")
            return result
    if cand is None:
        if allow_na or limits.get("optional"):
            result.update(status=NA, no_data=True, reason="the candidate log does not have this measurement")
        else:
            result.update(status=FAIL, no_data=True,
                          reason="no data: the candidate has no finite value for this measurement")
        return result
    reasons = []
    # Written as "not within" so that a value that cannot be compared can never pass.
    if limits.get("max") is not None and not cand <= limits["max"]:
        reasons.append(f"candidate {cand:g} {unit} is above the limit {limits['max']:g} {unit}")
    if limits.get("max_increase") is not None and base is not None and not cand - base <= limits["max_increase"]:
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
        "damage": damage_notes(scorecard["log"].get("notes")),
        "bytes": scorecard["log"].get("bytes"), "firmware": scorecard["log"].get("firmware"),
        "autopilot": scorecard["log"].get("autopilot"), "status": scorecard["status"], "score": scorecard["score"],
        "fault_window": scorecard.get("fault_window"), "flight": scorecard.get("flight"),
        "subsystems": {name: {"status": sub["status"], "score": sub["score"]}
                       for name, sub in scorecard["subsystems"].items()},
    }


def compare(baseline: dict, candidate: dict, gates: dict | None = None, *, allow_na: bool = False,
            require_graded: int | None = None) -> dict:
    """Build the diff card from two scorecards.

    A candidate in which no gate has data cannot be compared at all: that is an error
    (``DiffError``), not a verdict. Otherwise the verdict is ``FAIL`` when a gate fails,
    ``NO_DATA`` when fewer than ``require_graded`` gates could be graded (default: at least
    one), and ``PASS`` only otherwise. Without ``allow_na`` a gate with no candidate data
    fails, so a candidate that lost part of its data never passes.
    """
    _log_file(baseline, "baseline")
    candidate_file = _log_file(candidate, "candidate")
    gates = gates or copy.deepcopy(DEFAULT_GATES)
    required = 1 if require_graded is None else int(require_graded)
    if not 1 <= required <= len(GATE_INFO):
        raise DiffError(f"the number of gates that must be graded is 1 to {len(GATE_INFO)}, got {require_graded}")
    for side, name in ((baseline, "baseline"), (candidate, "candidate")):
        if not isinstance(side.get("metrics"), dict):
            raise DiffError(f"the {name} scorecard has no metrics")
    results = [evaluate_gate(name, gates[name], baseline, candidate, allow_na=allow_na) for name in GATE_INFO]
    groups = {}
    for group in GROUPS:
        members = [r for r in results if r["group"] == group]
        graded = [r["status"] for r in members if r["status"] != NA]
        groups[group] = FAIL if FAIL in graded else PASS if graded else NA
    failed = [r for r in results if r["status"] == FAIL]
    graded = len([r for r in results if r["status"] != NA])
    missing = [r["gate"] for r in results if r["no_data"]]
    if not any(r["status"] != NA and not r["no_data"] for r in results):
        raise DiffError(f"{candidate_file}: 0 graded gates")     # nothing was measured: not a verdict, an error
    if failed:
        verdict = FAIL
        summary = (f"{len(failed)} of {graded} gates failed: "
                   + "; ".join(f"{r['label']} ({r['reason']})" for r in failed))
    elif graded < required:
        verdict = NO_DATA
        summary = (f"no verdict: {graded} of {len(results)} gates could be graded and at least {required} "
                   f"{'is' if required == 1 else 'are'} required")
    else:
        verdict, summary = PASS, f"all {graded} graded gates passed"
    rows = []
    for label, unit, digits, path in COMPARED:
        base, cand = _value(baseline, path), _value(candidate, path)
        rows.append({"label": label, "unit": unit, "digits": digits, "baseline": base, "candidate": cand,
                     "delta": _delta(base, cand, 6)})
    return {
        "schema": SCHEMA,
        "generator": {"name": "flight-time-machine", "version": __version__},
        "verdict": verdict,
        "summary": summary,
        "graded": graded,
        "required_graded": required,
        "no_data_gates": missing,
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
