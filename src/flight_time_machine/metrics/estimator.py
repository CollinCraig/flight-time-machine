"""Estimator health: innovation test ratios, threshold breaches, lane switches, failsafes."""
from __future__ import annotations

import numpy as np

from ..guards import bounded_grid
from ..ingest.model import FlightLog, window
from .phases import Flight

RATIOS = ("vel", "pos", "hgt", "mag")
RATIO_LABELS = {"vel": "velocity", "pos": "position", "hgt": "height", "mag": "compass"}
SS_HORIZ_POS_ABS = 0x10   # ESTIMATOR_POS_HORIZ_ABS, the same bit in ArduPilot XKF4.SS and PX4 solution_status_flags
EKF_FAILSAFES = ("EKFCHECK", "FAILSAFE_EKFINAV", "EKF_PRIMARY", "FAILSAFE_DEADRECKON")


def breaches(t: np.ndarray, values: np.ndarray, threshold: float) -> tuple[int, float]:
    """Count the separate excursions above ``threshold`` and the total time spent there."""
    if len(t) < 2:
        return 0, 0.0
    above = np.nan_to_num(values, nan=0.0) > threshold
    count = int(above[0]) + int(np.sum(above[1:] & ~above[:-1]))
    dt = np.diff(t, append=t[-1])
    return count, float(np.sum(dt[above]))


def analyze(log: FlightLog, flight: Flight | None, warn: float = 0.5, fail: float = 1.0) -> dict:
    ekf = log.get("ekf")
    if ekf is None:
        return {"available": False, "reason": "no estimator innovation stream in the log"}
    t0, t1 = (flight.t_arm, flight.t_disarm) if flight else (log.t_start, log.t_end)
    data = window(ekf, t0, t1)
    if len(data["t"]) < 2:
        return {"available": False, "reason": "no estimator samples while armed"}
    out: dict = {"available": True, "window_s": [round(t0, 2), round(t1, 2)], "ratios": {},
                 "estimator": next((n.split(": ", 1)[1] for n in log.notes if n.startswith("estimator: ")), "")}
    worst = 0.0
    total_fail_s = 0.0
    for name in RATIOS:
        values = data.get(name)
        if values is None or not np.isfinite(values).any():
            continue
        warn_n, warn_s = breaches(data["t"], values, warn)
        fail_n, fail_s = breaches(data["t"], values, fail)
        peak = float(np.nanmax(values))
        worst = max(worst, peak)
        total_fail_s = max(total_fail_s, fail_s)
        out["ratios"][name] = {
            "label": RATIO_LABELS[name], "max": round(peak, 4), "mean": round(float(np.nanmean(values)), 4),
            "p95": round(float(np.nanpercentile(values, 95)), 4),
            "t_max": round(float(data["t"][int(np.nanargmax(values))]), 2),
            "breaches_above_warn": warn_n, "seconds_above_warn": round(warn_s, 2),
            "breaches_above_fail": fail_n, "seconds_above_fail": round(fail_s, 2),
        }
    out["max_ratio"] = round(worst, 4)
    out["seconds_above_fail"] = round(total_fail_s, 2)

    lane = [e for e in log.events_of("lane_switch") if t0 <= e.t <= t1]
    out["lane_switches"] = len(lane)
    out["lane_switch_times"] = [round(e.t, 2) for e in lane]

    failsafes = [e for e in log.events_of("failsafe") if t0 <= e.t <= t1 and e.detail in EKF_FAILSAFES]
    out["ekf_failsafes"] = [e.as_dict() for e in failsafes]
    out["ekf_failsafe_count"] = len(failsafes)

    ss = data.get("ss")
    if ss is not None and np.isfinite(ss).any() and flight is not None:
        air = (data["t"] >= flight.t_takeoff) & (data["t"] <= flight.t_touchdown)
        lost = air & ((ss.astype(np.int64) & SS_HORIZ_POS_ABS) == 0)
        dt = np.diff(data["t"], append=data["t"][-1])
        out["position_lost_s"] = round(float(np.sum(dt[lost])), 2)
    else:
        out["position_lost_s"] = None
    return out


def healthy_mask(log: FlightLog, t: np.ndarray, settle_ratio: float) -> np.ndarray:
    """True at the times in ``t`` where the estimator and its position source look healthy."""
    ekf = log.get("ekf")
    ok = np.ones(len(t), dtype=bool)
    if ekf is not None:
        index = np.clip(np.searchsorted(ekf["t"], t, side="right") - 1, 0, len(ekf["t"]) - 1)
        for name in RATIOS:
            if name in ekf:
                ok &= np.nan_to_num(ekf[name][index], nan=0.0) <= settle_ratio
        ss = ekf.get("ss")
        if ss is not None and np.isfinite(ss).any():
            ok &= (ss[index].astype(np.int64) & SS_HORIZ_POS_ABS) != 0
    gps = log.get("gps")
    if gps is not None:
        index = np.clip(np.searchsorted(gps["t"], t, side="right") - 1, 0, len(gps["t"]) - 1)
        ok &= gps["status"][index] >= 3
    return ok


def recovery(log: FlightLog, fault_window: tuple[float, float] | None, flight: Flight | None,
             settle_ratio: float = 0.5, hold_s: float = 1.0) -> dict:
    """Seconds from the end of a fault until the estimator is healthy again and stays so for ``hold_s``."""
    if fault_window is None:
        return {"available": False, "reason": "no fault window (none found in the log and none given)"}
    start, end = fault_window
    t_stop = flight.t_touchdown if flight else log.t_end
    out: dict = {"available": True, "fault_start_s": round(start, 3), "fault_end_s": round(end, 3),
                 "fault_duration_s": round(end - start, 3), "settle_ratio": settle_ratio, "hold_s": hold_s}
    grid = bounded_grid(end, max(t_stop, end + hold_s), 0.05, "fault recovery")
    ok = healthy_mask(log, grid, settle_ratio)
    need = int(round(hold_s / 0.05))
    recovered = None
    run = 0
    for i, good in enumerate(ok):
        run = run + 1 if good else 0
        if run >= need:
            recovered = float(grid[i - need + 1])
            break
    out["estimator_recovery_s"] = round(recovered - end, 2) if recovered is not None else None
    during = bounded_grid(start, end, 0.05, "fault window")
    out["unhealthy_s_during_fault"] = round(float(np.sum(~healthy_mask(log, during, settle_ratio)) * 0.05), 2)

    failsafes = [e for e in log.events_of("failsafe") if start <= e.t <= end + 30.0]
    clears = [e for e in log.events_of("failsafe_clear") if e.t >= start]
    out["failsafes"] = [e.as_dict() for e in failsafes]
    if failsafes:
        out["time_to_failsafe_s"] = round(failsafes[0].t - start, 2)
    cleared = True
    if failsafes:
        if clears and clears[-1].t >= failsafes[-1].t:
            out["failsafe_clear_after_fault_end_s"] = round(clears[-1].t - end, 2)
        else:
            cleared = False   # a failsafe was raised and never withdrawn
    # Headline: the vehicle has recovered when the estimator is healthy and every failsafe is withdrawn.
    out["recovered"] = recovered is not None and cleared
    if out["recovered"]:
        out["recovery_time_s"] = round(max(recovered - end, out.get("failsafe_clear_after_fault_end_s", 0.0), 0.0), 2)
    else:
        out["recovery_time_s"] = None
    modes = [e for e in log.events_of("mode") if start <= e.t <= end + 30.0]
    out["mode_changes"] = [{"t": round(e.t, 2), "mode": e.detail} for e in modes]

    # Position drift against simulator truth, when the log has it (SITL only).
    sim, pos = log.get("sim"), log.get("pos")
    if sim is not None and pos is not None:
        span = bounded_grid(start, min(end + 5.0, t_stop), 0.1, "position drift")
        if len(span):
            lat0 = np.radians(np.interp(span, sim["t"], sim["lat"]))
            north = np.radians(np.interp(span, pos["t"], pos["lat"]) - np.interp(span, sim["t"], sim["lat"])) * 6371000.0
            east = (np.radians(np.interp(span, pos["t"], pos["lon"]) - np.interp(span, sim["t"], sim["lon"]))
                    * 6371000.0 * np.cos(lat0))
            out["max_position_drift_m"] = round(float(np.nanmax(np.hypot(north, east))), 2)
    return out
