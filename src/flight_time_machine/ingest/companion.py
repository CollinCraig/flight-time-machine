"""Companion computer timeline (JSON Lines) reader.

One JSON object per line. Recognised keys (all optional except a timestamp):

``t``            companion clock, seconds (monotonic or UNIX epoch). ``t_us`` / ``t_ms`` also work.
``type``         ``frame``, ``detection`` or ``landing_target`` (free text is kept).
``fc_boot_ms``   autopilot boot time in ms captured at the same instant (from TIMESYNC,
                 SYSTEM_TIME or any stamped MAVLink message). ``fc_time_us`` and
                 ``time_boot_ms`` are accepted too. These pairs are what makes a sync possible.
``frame_id``     camera frame counter, used to count dropped frames.
``t_capture``    companion clock at image capture, for the capture-to-publish latency.
``latency_ms``   latency reported by the companion itself.
``x``, ``y``     landing target offset from the vehicle in metres (north, east).
``confidence``   detector confidence, 0 to 1.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class CompanionRecord:
    t: float
    kind: str = ""
    fc_t: float | None = None       # autopilot boot time in seconds, when the record carries one
    frame_id: int | None = None
    t_capture: float | None = None
    latency_ms: float | None = None
    x: float | None = None
    y: float | None = None
    confidence: float | None = None


@dataclass
class CompanionTimeline:
    path: str
    records: list[CompanionRecord] = field(default_factory=list)
    skipped_lines: int = 0

    def of(self, *kinds: str) -> list[CompanionRecord]:
        return [r for r in self.records if r.kind in kinds]


def _number(obj: dict, *names: str, scale: float = 1.0) -> float | None:
    """The first of ``names`` that holds a finite number.

    ``json`` reads ``NaN`` and ``Infinity``, and integers of any size. A non-finite time would
    reach the clock fit, and an integer too large for a float raised and lost the whole file
    instead of one line.
    """
    for name in names:
        value = obj.get(name)
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            try:
                number = float(value) * scale
            except OverflowError:
                continue
            if math.isfinite(number):
                return number
    return None


def parse_record(obj: dict) -> CompanionRecord | None:
    t = _number(obj, "t", "timestamp", "ts")
    if t is None:
        t = _number(obj, "t_us", "timestamp_us", scale=1e-6)
    if t is None:
        t = _number(obj, "t_ms", "timestamp_ms", scale=1e-3)
    if t is None:
        return None
    fc_t = _number(obj, "fc_boot_ms", "time_boot_ms", scale=1e-3)
    if fc_t is None:
        fc_t = _number(obj, "fc_time_us", "fc_boot_us", scale=1e-6)
    frame_id = _number(obj, "frame_id", "frame", "seq")
    return CompanionRecord(
        t=t, kind=str(obj.get("type", obj.get("kind", ""))), fc_t=fc_t,
        frame_id=int(frame_id) if frame_id is not None else None,
        t_capture=_number(obj, "t_capture", "capture_t"),
        latency_ms=_number(obj, "latency_ms"),
        x=_number(obj, "x", "north", "x_m"), y=_number(obj, "y", "east", "y_m"),
        confidence=_number(obj, "confidence", "conf", "score"),
    )


def load(path: str | Path) -> CompanionTimeline:
    path = Path(path)
    timeline = CompanionTimeline(path=str(path))
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except json.JSONDecodeError:
                timeline.skipped_lines += 1
                continue
            record = parse_record(obj) if isinstance(obj, dict) else None
            if record is None:
                timeline.skipped_lines += 1
            else:
                timeline.records.append(record)
    timeline.records.sort(key=lambda r: r.t)
    return timeline
