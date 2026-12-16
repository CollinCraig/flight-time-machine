"""Log readers. ``load_log`` picks the reader from the file extension, then from the file content."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from ..guards import MAX_LOG_SPAN_S
from .model import Event, FlightLog

ARDUPILOT_SUFFIXES = (".bin",)
PX4_SUFFIXES = (".ulg", ".ulog")


def _reader_for(path: Path):
    suffix = path.suffix.lower()
    if suffix in ARDUPILOT_SUFFIXES:
        from . import ardupilot
        return ardupilot
    if suffix in PX4_SUFFIXES:
        from . import px4
        return px4
    with open(path, "rb") as handle:
        head = handle.read(8)
    if head.startswith(b"ULog"):
        from . import px4
        return px4
    if head[:2] == b"\xa3\x95":
        from . import ardupilot
        return ardupilot
    raise ValueError(f"unsupported log type {suffix!r}: expected an ArduPilot .bin or a PX4 .ulg file")


def load_log(path: str | Path) -> FlightLog:
    """Read an ArduPilot DataFlash ``.bin`` or a PX4 ``.ulg`` file.

    A file with no flight data in it is an error, not an empty flight. The readers skip bytes
    they cannot parse, so a file of noise with the right name used to come back as a log with
    no streams, grade ``NA`` and end with exit 0 and a written report.
    """
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"log file not found: {path.name}")
    reader = _reader_for(path)
    try:
        log = reader.load(path)
    except (ValueError, OSError):
        raise
    except Exception as error:     # the parser libraries raise many types on damaged records
        raise ValueError(f"{path.name}: cannot read this log ({type(error).__name__}: {error})") from error
    if not log.events and not log.params and not any(len(s.get("t", ())) for s in log.streams.values()):
        raise ValueError(f"{path.name}: no flight data records found. The file is empty, damaged, or not a "
                         f"flight log")
    _check_time_span(log, path.name)
    return log


def _check_time_span(log: FlightLog, name: str) -> None:
    """Refuse a log whose timestamps cover more than 24 hours of autopilot time.

    Metrics resample the flight on fixed time grids, so one record with a far-off timestamp
    used to make a 1.3 KB file allocate gigabytes. Every stream, event and parameter change counts.
    """
    lows, highs = [], []
    for stream in log.streams.values():
        t = np.asarray(stream.get("t", ()), dtype=float)
        if len(t):
            if not np.isfinite(t).all():
                raise ValueError(f"{name}: damaged log: a timestamp is not a finite number")
            lows.append(float(t.min()))
            highs.append(float(t.max()))
    others = [float(event.t) for event in log.events] + [float(change[0]) for change in log.param_changes]
    if not all(math.isfinite(t) for t in others):
        raise ValueError(f"{name}: damaged log: a timestamp is not a finite number")
    times = lows + highs + others
    if not times:
        return
    span = max(times) - min(times)
    if span > MAX_LOG_SPAN_S:
        raise ValueError(f"{name}: the timestamps cover {span / 3600.0:,.1f} hours, above the limit of "
                         f"{MAX_LOG_SPAN_S / 3600.0:.0f} hours. The log is damaged or holds more than one session")


__all__ = ["Event", "FlightLog", "load_log"]
