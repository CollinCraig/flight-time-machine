"""Step through a reviewed flight one frame at a time, seeing only what was known at each moment.

A frame at time ``t`` holds the last barometer samples at or before ``t``, the smoothed
difference the drift check had computed by then, the triage state and the events since the
previous frame. Nothing in a frame looks ahead: the excursion is a trailing mean and a drift
only shows once its detection time has passed. So a scrubber in a viewer, a test, or an agent
asking "what did the check know at 100 s" all get the same answer.

Frames are a pure function of the log, the options and the step: no clock, no randomness.
"""
from __future__ import annotations

import math

import numpy as np

from ..guards import bounded_grid
from .baro import STATUS_CLEAR, STATUS_DRIFT
from .report import CHECK_ID, Review

SCHEMA = "ftm.flight_review.replay/1"
MAX_FRAMES = 100_000
STATES = ("no_check", "outside", "baseline", "nominal", "watch", "drift")


def _held(t_query: float, t: np.ndarray, values: np.ndarray, stale_s: float):
    """The last value at or before ``t_query``, or None when there is none or it is older than ``stale_s``."""
    i = int(np.searchsorted(t, t_query, side="right")) - 1
    if i < 0 or t_query - t[i] > stale_s:
        return None
    value = float(values[i])
    return round(value, 4) if math.isfinite(value) else None


def _stale_limit(t: np.ndarray) -> float:
    """Samples older than three sample periods (and at least 1 s) are not shown as current."""
    if len(t) < 2:
        return 1.0
    dt = np.diff(t)
    dt = dt[dt > 0]
    return max(1.0, 3.0 * float(np.median(dt))) if len(dt) else 1.0


class FlightReplay:
    """A deterministic frame cursor over a ``Review``."""

    def __init__(self, review: Review):
        self.review = review
        self.log = review.log
        self.check = review.baro
        self.t_start, self.t_end = self.log.t_start, self.log.t_end
        intervals = self.log.armed_intervals()
        self.intervals = intervals
        self.t_arm = intervals[0][0] if intervals else None
        self.events = sorted(review.document["events"], key=lambda e: e["t"])
        self.sensors = list(self.check.instances)
        self._baro = {s: self.log.get(f"baro{s}") for s in self.sensors}
        self._stale = {s: _stale_limit(stream["t"]) for s, stream in self._baro.items()}

    def _state(self, t: float, excursions: dict) -> str:
        check = self.check
        if check.status not in (STATUS_DRIFT, STATUS_CLEAR) or check.window is None:
            return "no_check"
        start, end = check.window
        if t < start or t > end:
            return "outside"
        if t < start + check.options.baseline_s:
            return "baseline"
        if any(p.detected_t is not None and p.detected_t <= t for p in check.pairs):
            return "drift"
        for pair in check.pairs:
            value = excursions.get(pair.instance)
            if value is not None and pair.threshold_m and abs(value) >= 0.5 * pair.threshold_m:
                return "watch"
        return "nominal"

    def frame_at(self, t: float, since: float | None = None) -> dict:
        """The frame at time ``t``. ``since`` is the previous frame's time: events in (since, t] are listed."""
        t = float(t)
        alts = {s: _held(t, stream["t"], stream["alt"], self._stale[s]) for s, stream in self._baro.items()}
        diffs, excursions = {}, {}
        for pair in self.check.pairs:
            if len(pair.trace_t) == 0:
                continue
            stale = _stale_limit(pair.trace_t)
            diffs[pair.instance] = _held(t, pair.trace_t, pair.trace_diff, stale)
            excursions[pair.instance] = _held(t, pair.trace_t, pair.trace_excursion, stale)
        armed = any(a <= t <= b for a, b in self.intervals)
        events = [e for e in self.events if (since is None or e["t"] > since) and e["t"] <= t]
        findings = [f"{CHECK_ID}:{p.reference}:{p.instance}" for p in self.check.pairs
                    if p.detected_t is not None and p.detected_t <= t]
        return {"t": round(t, 3), "t_since_arm": None if self.t_arm is None else round(t - self.t_arm, 3),
                "armed": armed, "mode": self.log.mode_at(t), "baro_alt_m": alts, "baro_diff_m": diffs,
                "excursion_m": excursions, "state": self._state(t, excursions), "events": events,
                "findings": findings}

    def times(self, step_s: float) -> np.ndarray:
        if not (isinstance(step_s, (int, float)) and math.isfinite(step_s) and step_s > 0):
            raise ValueError(f"replay step must be a finite number of seconds above zero, got {step_s!r}")
        # Enough frames that the last one is at or after the end of the log, so every event lands in a frame.
        span = max(self.t_end - self.t_start, 0.0)
        count = math.ceil(span / step_s - 1e-9) + 1 if math.isfinite(span / step_s) else math.inf
        index = bounded_grid(0.0, float(count), 1.0, "replay frames", MAX_FRAMES)
        return self.t_start + index * step_s     # start + i * step: no error builds up over a long flight

    def frames(self, step_s: float = 1.0) -> list[dict]:
        out, previous = [], None
        for t in self.times(step_s):
            out.append(self.frame_at(float(t), previous))
            previous = float(t)
        return out

    def document(self, step_s: float = 1.0) -> dict:
        frames = self.frames(step_s)
        return {"schema": SCHEMA, "version": self.review.document["version"],
                "flight_id": self.review.document["flight"]["id"], "step_s": step_s,
                "t_start": round(self.t_start, 3), "t_end": round(self.t_end, 3),
                "frame_count": len(frames), "frames": frames}
