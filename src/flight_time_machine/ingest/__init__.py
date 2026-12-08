"""Log readers. ``load_log`` picks the reader from the file extension, then from the file content."""
from __future__ import annotations

from pathlib import Path

from .model import Event, FlightLog

ARDUPILOT_SUFFIXES = (".bin",)
PX4_SUFFIXES = (".ulg", ".ulog")


def load_log(path: str | Path) -> FlightLog:
    """Read an ArduPilot DataFlash ``.bin`` or a PX4 ``.ulg`` file."""
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"log file not found: {path.name}")
    suffix = path.suffix.lower()
    if suffix in ARDUPILOT_SUFFIXES:
        from . import ardupilot
        return ardupilot.load(path)
    if suffix in PX4_SUFFIXES:
        from . import px4
        return px4.load(path)
    with open(path, "rb") as handle:
        head = handle.read(8)
    if head.startswith(b"ULog"):
        from . import px4
        return px4.load(path)
    if head[:2] == b"\xa3\x95":
        from . import ardupilot
        return ardupilot.load(path)
    raise ValueError(f"unsupported log type {suffix!r}: expected an ArduPilot .bin or a PX4 .ulg file")


__all__ = ["Event", "FlightLog", "load_log"]
