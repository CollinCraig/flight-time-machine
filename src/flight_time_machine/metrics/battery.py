"""Battery health: internal resistance from dV/dI, voltage sag, cell voltage, charge used."""
from __future__ import annotations

import numpy as np

from ..ingest.model import FlightLog, window
from ..profiles import BatteryProfile
from .phases import Flight

MIN_CURRENT_SPAN_A = 3.0   # below this spread of current the resistance estimate is not trustworthy


def _consumed_mah(t: np.ndarray, curr: np.ndarray, logged: np.ndarray | None) -> np.ndarray:
    if logged is not None and np.isfinite(logged).sum() > len(logged) // 2:
        mah = np.nan_to_num(logged, nan=0.0)
        return mah - mah[0]
    dt = np.diff(t, prepend=t[0])
    return np.cumsum(np.nan_to_num(curr, nan=0.0) * dt) / 3.6


def resistance_regression(volt, curr, mah) -> tuple[float, float, float, float]:
    """Fit V = V0 - R*I - k*Q. Returns (R ohm, V0, k in V per mAh, r squared).

    The charge term Q takes out the slow fall of the resting voltage with state of charge,
    which would otherwise be mistaken for resistance in a flight that climbs first and
    hovers later.
    """
    a = np.column_stack([np.ones(len(curr)), curr, mah])
    coef, *_ = np.linalg.lstsq(a, volt, rcond=None)
    fitted = a @ coef
    ss_res = float(np.sum((volt - fitted) ** 2))
    ss_tot = float(np.sum((volt - volt.mean()) ** 2))
    return float(-coef[1]), float(coef[0]), float(-coef[2]), (1.0 - ss_res / ss_tot) if ss_tot > 0 else 0.0


def resistance_steps(t, volt, curr, lag_s: float = 0.5, min_step_a: float = 2.0) -> tuple[float, int]:
    """Median of -dV/dI over load steps: pairs of samples ``lag_s`` apart whose current differs enough."""
    if len(t) < 4:
        return float("nan"), 0
    dt = float(np.median(np.diff(t)))
    lag = max(1, int(round(lag_s / dt))) if dt > 0 else 1
    if lag >= len(t):
        return float("nan"), 0
    d_i = curr[lag:] - curr[:-lag]
    d_v = volt[lag:] - volt[:-lag]
    keep = np.abs(d_i) >= min_step_a
    if keep.sum() < 3:
        return float("nan"), int(keep.sum())
    ratio = -d_v[keep] / d_i[keep]
    ratio = ratio[np.isfinite(ratio) & (ratio > 0) & (ratio < 2.0)]
    return (float(np.median(ratio)) if len(ratio) >= 3 else float("nan")), int(len(ratio))


def resistance_binned(volt, curr, mah, soc_slope: float, bins: int = 8) -> tuple[float, list[dict]]:
    """Slope of the mean voltage against the mean current over equal-width current bins.

    Every bin counts once, so a long hover does not outweigh the brief high-current moments.
    ``soc_slope`` (V per mAh, from the regression) takes the state-of-charge trend out first.
    """
    corrected = volt + soc_slope * mah
    lo, hi = float(np.min(curr)), float(np.max(curr))
    if hi - lo < MIN_CURRENT_SPAN_A:
        return float("nan"), []
    edges = np.linspace(lo, hi, bins + 1)
    rows = []
    for i in range(bins):
        keep = (curr >= edges[i]) & ((curr <= edges[i + 1]) if i == bins - 1 else (curr < edges[i + 1]))
        if keep.sum() >= 3:
            rows.append({"current_a": round(float(curr[keep].mean()), 3),
                         "voltage_v": round(float(corrected[keep].mean()), 4), "samples": int(keep.sum())})
    if len(rows) < 3:
        return float("nan"), rows
    x = np.array([r["current_a"] for r in rows])
    y = np.array([r["voltage_v"] for r in rows])
    return -float(np.polyfit(x, y, 1)[0]), rows


def analyze(log: FlightLog, flight: Flight | None, profile: BatteryProfile) -> dict:
    batt = log.get("batt")
    if batt is None:
        return {"available": False, "reason": "no battery stream in the log"}
    t0, t1 = (flight.t_arm, flight.t_disarm) if flight else (log.t_start, log.t_end)
    data = window(batt, t0, t1)
    volt, curr = data["volt"], data["curr"]
    good = np.isfinite(volt) & (volt > 0.5)
    if good.sum() < 10:
        return {"available": False, "reason": "too few battery samples while armed"}
    has_current = bool(np.isfinite(curr[good]).sum() > good.sum() // 2 and np.nanmax(curr[good]) > 0.2)
    t, volt = data["t"][good], volt[good]
    curr = np.nan_to_num(curr[good], nan=0.0)
    mah = _consumed_mah(t, curr, data["mah"][good] if "mah" in data else None)

    v_peak = float(np.nanmax(batt["volt"]))
    cells = profile.resolve_cells(v_peak)
    out: dict = {
        "available": True, "profile": profile.name, "chemistry": profile.chemistry, "cells": cells,
        "cells_source": "profile" if profile.cells else "detected from the highest voltage",
        "capacity_mah": profile.capacity_mah, "samples": int(len(t)),
        "v_max": round(float(volt.max()), 3), "v_min": round(float(volt.min()), 3),
        "min_cell_v": round(float(volt.min()) / cells, 3),
        "t_v_min": round(float(t[int(np.argmin(volt))]), 2),
        "thresholds": profile.thresholds(cells),
    }
    notes = []
    expected_full = cells * profile.cell_full_v
    if profile.cells and v_peak > expected_full + 0.3:
        notes.append(f"highest voltage {v_peak:.2f} V is above a full {cells}S pack ({expected_full:.1f} V): "
                     "check --cells or the battery profile")
    elif profile.cells and v_peak < (cells - 1) * profile.cell_full_v + 0.2:
        notes.append(f"highest voltage {v_peak:.2f} V looks like fewer than {cells} cells: "
                     "check --cells or the battery profile")
    if not has_current:
        out.update(has_current=False, ir_mohm=None, sag_v=None, peak_current_a=None, consumed_mah=None,
                   ir_quality="no current sensor data", notes=notes)
        return out

    span = float(np.percentile(curr, 97.5) - np.percentile(curr, 2.5))
    out.update(has_current=True, peak_current_a=round(float(curr.max()), 2),
               mean_current_a=round(float(curr.mean()), 2), consumed_mah=round(float(mah[-1]), 1),
               current_span_a=round(span, 2))
    if profile.capacity_mah:
        out["usage_pct"] = round(100.0 * float(mah[-1]) / profile.capacity_mah, 1)

    r_reg, v0, soc_slope, r2 = resistance_regression(volt, curr, mah)
    r_step, n_steps = resistance_steps(t, volt, curr)
    r_bin, rows = resistance_binned(volt, curr, mah, soc_slope)
    estimates = {"regression": r_reg, "load_steps": r_step, "binned": r_bin}
    valid = [v for v in estimates.values() if np.isfinite(v) and 0 < v < 2.0]
    out["ir_methods_mohm"] = {k: (round(v * 1000.0, 2) if np.isfinite(v) else None) for k, v in estimates.items()}
    out["ir_regression_r2"] = round(r2, 4)
    out["ir_load_steps_used"] = n_steps
    out["ir_bins"] = rows
    out["ir_fit"] = {"v0": round(v0, 4), "soc_slope_v_per_mah": soc_slope}
    if span < MIN_CURRENT_SPAN_A or not valid:
        out["ir_mohm"] = None
        out["ir_quality"] = f"current only varied by {span:.1f} A: not enough load change to measure resistance"
    else:
        out["ir_mohm"] = round(float(np.median(valid)) * 1000.0, 2)
        out["ir_mohm_per_cell"] = round(out["ir_mohm"] / cells, 2)
        spread = (max(valid) - min(valid)) / max(float(np.median(valid)), 1e-9)
        out["ir_quality"] = "good" if spread < 0.25 and r2 > 0.8 else "fair" if spread < 0.6 else "poor"
    logged = data.get("res")
    if logged is not None:
        logged = logged[good]
        usable = logged[np.isfinite(logged) & (logged > 0)]
        if len(usable):
            out["autopilot_ir_mohm"] = round(float(np.median(usable[len(usable) // 2:])) * 1000.0, 2)

    # Sag: resting voltage against the lowest voltage under load.
    idle = curr <= max(1.0, 0.05 * float(curr.max()))
    early_idle = idle & (t <= (flight.t_takeoff if flight else t[0] + 5.0))
    if early_idle.sum() >= 3:
        v_rest, rest_source = float(np.median(volt[early_idle])), "measured at idle before takeoff"
    else:
        v_rest, rest_source = float(v0), "extrapolated to zero current"
    heavy = curr >= np.percentile(curr, 95)
    out.update(v_rest=round(v_rest, 3), v_rest_source=rest_source,
               v_loaded=round(float(volt[heavy].mean()), 3), sag_v=round(v_rest - float(volt.min()), 3),
               sag_at_peak_v=round(v_rest - float(volt[heavy].mean()), 3),
               sag_pct=round(100.0 * (v_rest - float(volt.min())) / v_rest, 2) if v_rest > 0 else None)
    if profile.max_continuous_a and float(curr.max()) > profile.max_continuous_a:
        notes.append(f"peak current {float(curr.max()):.1f} A is above the {profile.max_continuous_a:g} A "
                     f"continuous rating assumed for {profile.name}")
    out["notes"] = notes
    return out
