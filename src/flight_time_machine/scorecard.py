"""Build the flight health scorecard: metrics, per-subsystem checks, and an overall verdict."""
from __future__ import annotations

import dataclasses
import hashlib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import __version__
from .ingest import load_log
from .ingest import companion as companion_reader
from .ingest.model import FlightLog
from .metrics import battery, companion_sync, estimator, landing, phases, tracking, vibration
from .profiles import LOWER_IS_WORSE, BatteryProfile, battery_profile, load_thresholds

SCHEMA = "ftm.scorecard/1"
PASS, WARN, FAIL, NA = "PASS", "WARN", "FAIL", "NA"
_RANK = {NA: 0, PASS: 1, WARN: 2, FAIL: 3}
SUBSYSTEM_TITLES = {
    "vibration": "IMU vibration", "estimator": "Estimator health", "battery": "Battery",
    "tracking": "Control tracking", "landing": "Landing accuracy", "companion": "Companion sync",
}


def worst(statuses) -> str:
    statuses = list(statuses)
    return max(statuses, key=lambda s: _RANK[s]) if statuses else NA


def grade(value: float | None, warn: float, fail: float, lower_is_worse: bool = False) -> tuple[str, float | None]:
    """Status and a 0 to 100 score for one value. 100 is ideal, 70 sits at warn, 40 at fail."""
    if value is None or not math.isfinite(value):
        return NA, None
    if lower_is_worse:
        # Mirror the value around the warn level so the same "higher is worse" ramp applies.
        gap = max(warn - fail, 1e-9)
        if value >= warn:
            score = min(100.0, 70.0 + 30.0 * min(1.0, (value - warn) / (2.0 * gap)))
            return PASS, score
        if value >= fail:
            return WARN, 40.0 + 30.0 * (value - fail) / gap
        return FAIL, max(0.0, 40.0 - 40.0 * (fail - value) / gap)
    if value < warn:
        return PASS, 100.0 - 30.0 * max(0.0, value) / warn if warn > 0 else 100.0
    if value < fail:
        return WARN, 70.0 - 30.0 * (value - warn) / max(fail - warn, 1e-9)
    return FAIL, max(0.0, 40.0 - 40.0 * (value - fail) / max(fail, 1e-9))


def make_check(metric: str, label: str, value, unit: str, levels: dict, digits: int = 3) -> dict:
    lower = metric in LOWER_IS_WORSE
    status, score = grade(value, levels["warn"], levels["fail"], lower)
    return {
        "metric": metric, "label": label, "unit": unit,
        "value": (int(round(value)) if digits == 0 else round(float(value), digits))
                 if value is not None and math.isfinite(value) else None,
        "warn": levels["warn"], "fail": levels["fail"],
        "direction": "lower is worse" if lower else "higher is worse",
        "status": status, "score": round(score, 1) if score is not None else None,
    }


def _subsystem(name: str, checks: list[dict], summary: str, available: bool, reason: str = "") -> dict:
    graded = [c for c in checks if c["status"] != NA]
    status = worst(c["status"] for c in graded) if available and graded else NA
    scores = [c["score"] for c in graded if c["score"] is not None]
    return {
        "title": SUBSYSTEM_TITLES[name], "status": status,
        "score": round(min(scores), 1) if scores and status != NA else None,
        "checks": checks, "summary": summary if available else (reason or "not available in this log"),
    }


@dataclass
class AnalyzeOptions:
    battery_profile: str = "auto"
    cells: int | None = None
    capacity_mah: float | None = None
    thresholds_path: str | None = None
    companion_jsonl: str | None = None
    companion_offset_s: float | None = None
    fault_window: tuple[float, float] | None = None


@dataclass
class Analysis:
    scorecard: dict
    log: FlightLog
    flight: phases.Flight | None
    spectra: dict = field(default_factory=dict)       # imu name -> axis -> (freq, amplitude)
    battery_profile: BatteryProfile | None = None


def file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _f(value, digits=2):
    return "n/a" if value is None else f"{value:.{digits}f}"


SERIES_POINTS = 400


def _series_block(t, values, t0: float, t1: float, origin: float) -> dict | None:
    """A decimated copy of one signal, on a time axis that starts at arming."""
    keep = (t >= t0) & (t <= t1)
    t, values = t[keep], values[keep]
    if len(t) < 2:
        return None
    step = max(1, int(math.ceil(len(t) / SERIES_POINTS)))
    if step > 1:
        # Keep the largest magnitude in each bucket so short spikes survive the decimation.
        usable = len(t) - len(t) % step
        tb, vb = t[:usable].reshape(-1, step), values[:usable].reshape(-1, step)
        pick = np.nanargmax(np.abs(np.where(np.isfinite(vb), vb, 0.0)), axis=1)
        rows = np.arange(len(tb))
        t, values = tb[rows, pick], vb[rows, pick]
    return {"t": [round(float(x - origin), 3) for x in t],
            "v": [round(float(x), 4) if math.isfinite(x) else None for x in values]}


def build_series(log: FlightLog, flight: phases.Flight | None) -> dict:
    """Small time series stored in the scorecard so diff cards can overlay two flights."""
    if flight is None:
        return {}
    t0, t1, out = flight.t_arm, flight.t_disarm, {}
    ekf = log.get("ekf")
    if ekf is not None and len(ekf["t"]):
        ratios = np.vstack([ekf[name] for name in ("vel", "pos", "hgt", "mag") if name in ekf])
        if len(ratios):
            highest = np.nanmax(np.where(np.isfinite(ratios), ratios, -np.inf), axis=0)
            highest = np.where(np.isfinite(highest), highest, np.nan)
            block = _series_block(ekf["t"], highest, t0, t1, t0)
            if block:
                out["ekf_max_ratio"] = block
    alt = log.get("alt")
    if alt is not None and len(alt["t"]):
        block = _series_block(alt["t"], alt["alt"], t0, t1, t0)
        if block:
            out["altitude"] = block
        airborne = (alt["t"] >= flight.t_takeoff) & (alt["t"] <= flight.t_touchdown)
        block = _series_block(alt["t"][airborne], (alt["alt"] - alt["des_alt"])[airborne], t0, t1, t0)
        if block:
            out["alt_error"] = block
    batt = log.get("batt")
    if batt is not None and len(batt["t"]):
        block = _series_block(batt["t"], batt["volt"], t0, t1, t0)
        if block:
            out["voltage"] = block
    return out


def analyze_log(log: FlightLog, options: AnalyzeOptions | None = None) -> Analysis:
    """Compute every metric on a loaded log and grade it."""
    options = options or AnalyzeOptions()
    thresholds = load_thresholds(options.thresholds_path)
    profile = battery_profile(options.battery_profile, options.cells, options.capacity_mah)
    flights = phases.find_flights(log)
    flight = phases.primary_flight(log, flights)

    vib = vibration.analyze(log, flight)
    spectra = vib.pop("spectra", {})
    est_levels = thresholds["estimator"]["innovation_ratio"]
    est = estimator.analyze(log, flight, warn=est_levels["warn"], fail=est_levels["fail"])
    bat = battery.analyze(log, flight, profile)
    trk = tracking.analyze(log, flight)

    timeline = companion_reader.load(options.companion_jsonl) if options.companion_jsonl else None
    comp = companion_sync.analyze(log, timeline, flights, options.companion_offset_s)
    lnd = landing.analyze(log, flights, comp.get("touchdown_targets"))

    if options.fault_window is not None:
        fault_window = fit_fault_window(options.fault_window, log)
        if fault_window is None:
            start, end = options.fault_window
            raise ValueError(f"the fault window {start:g} s to {end:g} s does not overlap the log "
                             f"({log.t_start:.1f} s to {log.t_end:.1f} s)")
    else:
        fault_window = phases.detect_fault_window(log, flight)
    recovery = estimator.recovery(log, fault_window, flight, settle_ratio=est_levels["warn"])

    subsystems: dict[str, dict] = {}

    # ---- vibration
    t = thresholds["vibration"]
    checks = [
        make_check("accel_rms_ms2", "Accelerometer AC RMS, worst axis", vib.get("max_rms_ms2"), "m/s^2",
                   t["accel_rms_ms2"]),
        make_check("vibe_level_ms2", "Autopilot vibration level, worst axis", vib.get("max_vibe_ms2"), "m/s^2",
                   t["vibe_level_ms2"]),
        make_check("clip_count", "Accelerometer clipping events", vib.get("clip_count"), "count", t["clip_count"], 0),
    ]
    summary = ""
    if vib.get("available"):
        first = vib["imus"][0] if vib.get("imus") else None
        if first:
            summary = (f"IMU {first['imu']} at {first['sample_rate_hz']:.0f} Hz: RMS x/y/z "
                       f"{first['rms_ms2']['x']:.3f}/{first['rms_ms2']['y']:.3f}/{first['rms_ms2']['z']:.3f} m/s^2")
            if "dominant_hz" in first:
                summary += f", strongest line {first['dominant_hz']:.1f} Hz ({first['dominant_amp_ms2']:.3f} m/s^2)"
            summary += f", {vib.get('clip_count', 0)} clips"
        else:
            summary = f"autopilot vibration level up to {_f(vib.get('max_vibe_ms2'))} m/s^2, no raw IMU stream"
    subsystems["vibration"] = _subsystem("vibration", checks, summary, vib.get("available", False), vib.get("reason", ""))

    # ---- estimator
    t = thresholds["estimator"]
    checks = []
    if est.get("available"):
        for name, ratio in est["ratios"].items():
            checks.append(make_check(f"{name}_innovation_ratio", f"{ratio['label'].capitalize()} innovation ratio, max",
                                     ratio["max"], "ratio", t["innovation_ratio"]))
        checks += [
            make_check("seconds_above_fail", "Time above the rejection limit", est["seconds_above_fail"], "s",
                       t["seconds_above_fail"], 2),
            make_check("lane_switches", "Lane (core) switches", est["lane_switches"], "count", t["lane_switches"], 0),
            make_check("ekf_failsafes", "EKF failsafe events", est["ekf_failsafe_count"], "count",
                       t["ekf_failsafes"], 0),
            make_check("position_lost_s", "Time airborne without an absolute position", est.get("position_lost_s"),
                       "s", t["position_lost_s"], 2),
        ]
        summary = (f"{est['estimator']}: max innovation ratio {est['max_ratio']:.2f}, "
                   f"{est['lane_switches']} lane switches, {est['ekf_failsafe_count']} EKF failsafe events")
    subsystems["estimator"] = _subsystem("estimator", checks, summary if est.get("available") else "",
                                         est.get("available", False), est.get("reason", ""))

    # ---- battery
    checks = []
    if bat.get("available"):
        t = dict(bat["thresholds"])
        for metric, levels in thresholds.get("battery", {}).items():   # explicit overrides win over the profile
            t.setdefault(metric, {}).update(levels)
        checks = [
            make_check("pack_ir_mohm", "Pack internal resistance (dV/dI)", bat.get("ir_mohm"), "mOhm",
                       t["pack_ir_mohm"], 2),
            make_check("sag_v", "Voltage sag, resting to lowest loaded", bat.get("sag_v"), "V", t["sag_v"]),
            make_check("min_cell_v", "Lowest cell voltage under load", bat.get("min_cell_v"), "V", t["min_cell_v"]),
            make_check("usage_pct", "Rated capacity consumed", bat.get("usage_pct"), "%", t["usage_pct"], 1),
        ]
        summary = (f"{bat['cells']}S {bat['chemistry']} ({bat['profile']}): IR {_f(bat.get('ir_mohm'), 1)} mOhm, "
                   f"sag {_f(bat.get('sag_v'))} V, min {bat['v_min']:.2f} V ({bat['min_cell_v']:.2f} V/cell), "
                   f"peak {_f(bat.get('peak_current_a'), 1)} A, {_f(bat.get('consumed_mah'), 0)} mAh")
    subsystems["battery"] = _subsystem("battery", checks, summary if bat.get("available") else "",
                                       bat.get("available", False), bat.get("reason", ""))

    # ---- tracking
    t = thresholds["tracking"]
    checks = [
        make_check("roll_rmse_deg", "Roll tracking RMSE", trk.get("roll_rmse_deg"), "deg", t["roll_rmse_deg"]),
        make_check("pitch_rmse_deg", "Pitch tracking RMSE", trk.get("pitch_rmse_deg"), "deg", t["pitch_rmse_deg"]),
        make_check("yaw_rmse_deg", "Yaw tracking RMSE", trk.get("yaw_rmse_deg"), "deg", t["yaw_rmse_deg"]),
        make_check("alt_rmse_m", "Altitude tracking RMSE", trk.get("alt_rmse_m"), "m", t["alt_rmse_m"]),
    ]
    summary = (f"RMSE roll {_f(trk.get('roll_rmse_deg'))} deg, pitch {_f(trk.get('pitch_rmse_deg'))} deg, "
               f"yaw {_f(trk.get('yaw_rmse_deg'))} deg, altitude {_f(trk.get('alt_rmse_m'), 3)} m")
    subsystems["tracking"] = _subsystem("tracking", checks, summary, trk.get("available", False), trk.get("reason", ""))

    # ---- landing
    t = thresholds["landing"]
    checks = [
        make_check("cep50_cm", "Landing CEP50", lnd.get("cep50_cm"), "cm", t["cep50_cm"], 1),
        make_check("touchdown_speed_ms", "Touchdown descent speed", lnd.get("touchdown_speed_ms"), "m/s",
                   t["touchdown_speed_ms"]),
    ]
    summary = ""
    if lnd.get("available"):
        summary = (f"{lnd['landing_count']} landing(s), CEP50 {lnd['cep50_cm']:.1f} cm against "
                   f"{str(lnd['reference']).replace('_', ' ')}, touchdown at {_f(lnd.get('touchdown_speed_ms'))} m/s")
    subsystems["landing"] = _subsystem("landing", checks, summary, lnd.get("available", False), lnd.get("reason", ""))

    # ---- companion
    t = thresholds["companion"]
    checks = [
        make_check("sync_jitter_ms", "Clock sync residual jitter", comp.get("sync_jitter_ms"), "ms",
                   t["sync_jitter_ms"]),
        make_check("latency_p95_ms", "Capture to publish latency, p95", comp.get("latency_p95_ms"), "ms",
                   t["latency_p95_ms"], 1),
        make_check("dropped_frame_pct", "Dropped camera frames", comp.get("dropped_frame_pct"), "%",
                   t["dropped_frame_pct"], 2),
    ]
    summary = ""
    if comp.get("available"):
        summary = f"{comp['records']} records, sync: {comp['sync_method']}"
        if comp.get("sync_jitter_ms") is not None:
            summary += f", jitter {comp['sync_jitter_ms']:.2f} ms, drift {comp.get('clock_drift_ppm', 0):.0f} ppm"
        if comp.get("frame_rate_hz"):
            summary += f", {comp['frame_rate_hz']:.1f} fps"
    companion_available = bool(comp.get("available"))
    subsystems["companion"] = _subsystem("companion", checks, summary, companion_available, comp.get("reason", ""))
    if companion_available and not comp.get("synced"):
        subsystems["companion"]["status"] = worst([subsystems["companion"]["status"], WARN])
        subsystems["companion"]["summary"] += f" (not synced: {comp.get('reason', 'unknown reason')})"

    graded = {name: sub for name, sub in subsystems.items() if sub["status"] != NA}
    overall = worst(sub["status"] for sub in graded.values()) if graded else NA
    scores = [sub["score"] for sub in graded.values() if sub["score"] is not None]

    path = Path(log.path)
    scorecard = {
        "schema": SCHEMA,
        "generator": {"name": "flight-time-machine", "version": __version__},
        "log": {
            "file": path.name, "bytes": path.stat().st_size if path.is_file() else None,
            "sha256": file_sha256(path) if path.is_file() else None,
            "autopilot": log.autopilot, "firmware": log.firmware,
            "duration_s": round(log.duration_s, 2), "notes": log.notes,
        },
        "status": overall,
        "score": round(min(scores), 1) if scores else None,
        "flight": flight.as_dict() if flight else None,
        "flight_count": len(flights),
        "subsystems": subsystems,
        "metrics": {"vibration": vib, "estimator": est, "battery": bat, "tracking": trk, "landing": lnd,
                    "companion": comp, "fault_recovery": recovery},
        "fault_window": [round(fault_window[0], 3), round(fault_window[1], 3)] if fault_window else None,
        "events": [e.as_dict() for e in log.events if e.kind != "text"][:200],
        "messages": [e.as_dict() for e in log.events if e.kind == "text"][-40:],
        "thresholds": thresholds,
        "battery_profile": {"name": profile.name, "description": profile.description},
        "series": build_series(log, flight),
    }
    return Analysis(scorecard=sanitize(scorecard), log=log, flight=flight, spectra=spectra,
                    battery_profile=profile)


def fit_fault_window(window, log: FlightLog) -> tuple[float, float] | None:
    """A fault window cut to the time the log covers, or None when the two do not overlap.

    The window comes from the user or from a file next to the log, and the recovery metric
    samples it every 50 ms: an end at 20,000,000 s used to allocate 14 GB.
    """
    start, end = (float(value) for value in window)
    if not (math.isfinite(start) and math.isfinite(end)):
        return None
    start, end = max(start, log.t_start), min(end, log.t_end)
    return (start, end) if start < end else None


def _recorded_fault_window(path: Path) -> tuple[float, float] | None:
    """The fault window from the run record ``ftm replay`` writes next to a log, if there is one.

    A link fault changes no simulator parameter, so the log alone cannot show its window.
    """
    record = path.with_suffix(".run.json")
    if not record.is_file():
        return None
    try:
        window = json.loads(record.read_text(encoding="utf-8")).get("fault_window") or {}
        start, end = window.get("start"), window.get("end")
    except (OSError, ValueError, AttributeError, RecursionError):
        return None
    # The record is a file next to the log, not part of it: only a real window is taken from it.
    for value in (start, end):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        try:
            if not math.isfinite(value):
                return None
        except OverflowError:
            return None
    return (float(start), float(end)) if start < end else None


def analyze_file(path: str | Path, options: AnalyzeOptions | None = None) -> Analysis:
    options = options or AnalyzeOptions()
    log = load_log(path)
    if options.fault_window is None and phases.detect_fault_window(log, phases.primary_flight(log)) is None:
        recorded = _recorded_fault_window(Path(path))
        if recorded:
            fitted = fit_fault_window(recorded, log)
            if fitted is None:
                log.notes.append(f"the run record's fault window ({recorded[0]:g} s to {recorded[1]:g} s) "
                                 f"does not overlap the log and was ignored")
            else:
                options = dataclasses.replace(options, fault_window=fitted)
    return analyze_log(log, options)


def write_json(scorecard: dict, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(scorecard, indent=2, allow_nan=False, default=_json_default) + "\n", encoding="utf-8")
    return path


def _json_default(value):
    if hasattr(value, "item"):
        return value.item()
    raise TypeError(f"not JSON serializable: {type(value).__name__}")


def sanitize(obj):
    """Replace NaN and infinity with None so the receipt is strict JSON."""
    if isinstance(obj, dict):
        return {k: sanitize(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [sanitize(v) for v in obj]
    if hasattr(obj, "item") and not isinstance(obj, (str, bytes)):
        obj = obj.item()
    if isinstance(obj, float) and not math.isfinite(obj):
        return None
    return obj
