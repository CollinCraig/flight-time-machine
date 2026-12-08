"""Control tracking: attitude and altitude error against the controller's own targets."""
from __future__ import annotations

import numpy as np

from ..ingest.model import FlightLog, window
from .phases import Flight


def wrap180(deg: np.ndarray) -> np.ndarray:
    return (deg + 180.0) % 360.0 - 180.0


def _stats(error: np.ndarray) -> dict | None:
    error = error[np.isfinite(error)]
    if len(error) < 5:
        return None
    return {"rmse": round(float(np.sqrt(np.mean(error ** 2))), 4), "max_abs": round(float(np.max(np.abs(error))), 4),
            "bias": round(float(np.mean(error)), 4), "samples": int(len(error))}


def analyze(log: FlightLog, flight: Flight | None) -> dict:
    t0, t1 = (flight.t_takeoff, flight.t_touchdown) if flight else (log.t_start, log.t_end)
    out: dict = {"available": False, "window_s": [round(t0, 2), round(t1, 2)]}
    att = log.get("att")
    if att is not None:
        data = window(att, t0, t1)
        for axis in ("roll", "pitch", "yaw"):
            error = data[axis] - data[f"des_{axis}"]
            stats = _stats(wrap180(error) if axis == "yaw" else error)
            if stats:
                out[f"{axis}_rmse_deg"] = stats["rmse"]
                out[f"{axis}_max_err_deg"] = stats["max_abs"]
                out["available"] = True
    alt = log.get("alt")
    if alt is not None:
        data = window(alt, t0, t1)
        error = data["alt"] - data["des_alt"]
        stats = _stats(error)
        if stats:
            finite = error[np.isfinite(error)]
            out.update(alt_rmse_m=stats["rmse"], alt_max_err_m=stats["max_abs"],
                       alt_overshoot_m=round(float(max(0.0, finite.max())), 4),
                       alt_undershoot_m=round(float(max(0.0, -finite.min())), 4),
                       max_alt_m=round(float(np.nanmax(data["alt"])), 3))
            out["available"] = True
    if not out["available"]:
        out["reason"] = "no attitude or altitude target stream in the log"
    return out
