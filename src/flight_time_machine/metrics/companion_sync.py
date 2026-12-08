"""Align a companion computer timeline to the flight log clock and score the result."""
from __future__ import annotations

import numpy as np

from ..ingest.companion import CompanionTimeline
from ..ingest.model import FlightLog
from .phases import Flight


def fit_clock(companion_t: np.ndarray, fc_t: np.ndarray) -> dict:
    """Fit fc_t = intercept + slope * (companion_t - x0). Two passes, so a few bad pairs do not matter."""
    x0 = float(companion_t[0])
    x, y = companion_t - x0, fc_t
    keep = np.ones(len(x), dtype=bool)
    slope, intercept = 1.0, float(np.median(y - x))
    for _ in range(2):
        if keep.sum() >= 3 and float(np.ptp(x[keep])) > 1.0:
            slope, intercept = (float(v) for v in np.polyfit(x[keep], y[keep], 1))
        else:
            slope, intercept = 1.0, float(np.median(y[keep] - x[keep]))
        residual = y - (intercept + slope * x)
        centre = float(np.median(residual[keep]))
        mad = float(np.median(np.abs(residual[keep] - centre)))
        keep = np.abs(residual - centre) <= max(6.0 * 1.4826 * mad, 1e-4)
    residual = y[keep] - (intercept + slope * x[keep])
    return {
        "x0": x0, "slope": slope, "intercept": intercept, "pairs_used": int(keep.sum()),
        "pairs_rejected": int((~keep).sum()),
        "jitter_ms": float(np.std(residual)) * 1000.0 if len(residual) else 0.0,
        "max_residual_ms": float(np.max(np.abs(residual))) * 1000.0 if len(residual) else 0.0,
        "drift_ppm": (slope - 1.0) * 1e6,
    }


def to_fc_time(fit: dict, companion_t) -> np.ndarray:
    return fit["intercept"] + fit["slope"] * (np.asarray(companion_t, dtype=float) - fit["x0"])


def analyze(log: FlightLog, timeline: CompanionTimeline | None, flights: list[Flight],
            manual_offset_s: float | None = None) -> dict:
    if timeline is None:
        return {"available": False, "reason": "no companion timeline given"}
    records = timeline.records
    if not records:
        return {"available": False, "reason": "the companion timeline has no usable records",
                "skipped_lines": timeline.skipped_lines}
    out: dict = {"available": True, "records": len(records), "skipped_lines": timeline.skipped_lines, "types": {}}
    for record in records:
        key = record.kind or "untyped"
        out["types"][key] = out["types"].get(key, 0) + 1

    paired = [(r.t, r.fc_t) for r in records if r.fc_t is not None]
    fit = None
    if len(paired) >= 3:
        fit = fit_clock(np.array([p[0] for p in paired]), np.array([p[1] for p in paired]))
        out.update(sync_method="paired autopilot timestamps", synced=True,
                   sync_pairs=fit["pairs_used"], sync_pairs_rejected=fit["pairs_rejected"],
                   sync_jitter_ms=round(fit["jitter_ms"], 3), sync_max_residual_ms=round(fit["max_residual_ms"], 3),
                   clock_drift_ppm=round(fit["drift_ppm"], 2),
                   clock_offset_s=round(fit["intercept"] - fit["x0"] * fit["slope"], 6))
    elif manual_offset_s is not None:
        fit = {"x0": 0.0, "slope": 1.0, "intercept": float(manual_offset_s)}
        out.update(sync_method="manual offset", synced=True, sync_jitter_ms=None,
                   clock_offset_s=round(float(manual_offset_s), 6))
    else:
        out.update(sync_method="none", synced=False, sync_jitter_ms=None,
                   reason="no record carries an autopilot timestamp (fc_boot_ms) and no --companion-offset was given")

    if fit is not None:
        fc_times = to_fc_time(fit, [r.t for r in records])
        out["span_fc_s"] = [round(float(fc_times[0]), 3), round(float(fc_times[-1]), 3)]
        overlap = min(float(fc_times[-1]), log.t_end) - max(float(fc_times[0]), log.t_start)
        out["overlap_with_log_s"] = round(max(0.0, overlap), 2)
        if overlap <= 0:
            out["synced"] = False
            out["reason"] = "the aligned companion timeline does not overlap the flight log"

    frames = timeline.of("frame")
    if len(frames) >= 2:
        interval = np.diff(np.array([r.t for r in frames]))
        out["frame_count"] = len(frames)
        out["frame_rate_hz"] = round(float(1.0 / np.median(interval)), 2) if np.median(interval) > 0 else None
        out["frame_interval_jitter_ms"] = round(float(np.std(interval)) * 1000.0, 3)
        ids = [r.frame_id for r in frames if r.frame_id is not None]
        if len(ids) >= 2:
            expected = ids[-1] - ids[0] + 1
            dropped = max(0, expected - len(set(ids)))
            out["dropped_frames"] = dropped
            out["dropped_frame_pct"] = round(100.0 * dropped / expected, 2) if expected > 0 else 0.0

    latency = [r.latency_ms for r in records if r.latency_ms is not None]
    latency += [(r.t - r.t_capture) * 1000.0 for r in records if r.latency_ms is None and r.t_capture is not None]
    if latency:
        values = np.array(latency)
        out.update(latency_samples=len(values), latency_mean_ms=round(float(values.mean()), 2),
                   latency_p95_ms=round(float(np.percentile(values, 95)), 2),
                   latency_max_ms=round(float(values.max()), 2))

    detections = timeline.of("detection", "landing_target")
    out["detection_count"] = len(detections)
    if frames and detections:
        out["detection_rate_pct"] = round(100.0 * min(1.0, len(detections) / len(frames)), 1)
    targets = [r for r in detections if r.x is not None and r.y is not None]
    if targets:
        radial = np.hypot([r.x for r in targets], [r.y for r in targets])
        out["target_offset_m"] = {"mean": round(float(radial.mean()), 3), "max": round(float(radial.max()), 3),
                                  "last": round(float(radial[-1]), 3), "samples": len(targets)}
        if fit is not None and out.get("synced"):
            target_fc = to_fc_time(fit, [r.t for r in targets])
            out["touchdown_targets"] = {}
            for flight in flights:
                before = np.where((target_fc <= flight.t_touchdown) & (target_fc >= flight.t_touchdown - 3.0))[0]
                if len(before):
                    record = targets[int(before[-1])]
                    out["touchdown_targets"][round(flight.t_touchdown, 2)] = {
                        "north_m": float(record.x), "east_m": float(record.y),
                        "note": "companion landing target offset, last detection before touchdown",
                        "age_s": round(float(flight.t_touchdown - target_fc[before[-1]]), 3)}
    return out
