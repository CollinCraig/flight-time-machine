"""Limits and filters for input that ``ftm`` did not create.

A flight log, a scorecard or a run record can come from anyone. These helpers keep such a
file from asking for gigabytes of memory, from writing terminal control sequences to the
screen, and from nesting deep enough to crash the interpreter. Program lookups never use the
current directory, so a folder of downloaded files cannot plant a compiler or ``wsl.exe``.
"""
from __future__ import annotations

import math
import os
import re
from pathlib import Path

import numpy as np

MAX_GRID_POINTS = 2_000_000       # one resampled time axis: 16 MB of float64
MAX_LOG_SPAN_S = 24 * 3600.0      # autopilot time covered by one log
MAX_JSON_DEPTH = 32               # a scorecard nests 6 levels deep

_ASCII_CONTROL = re.compile(r"[\x00-\x08\x0b-\x1f\x7f]")


def bounded_grid(start: float, stop: float, step: float, what: str = "time span",
                 limit: int = MAX_GRID_POINTS) -> np.ndarray:
    """``np.arange(start, stop, step)``, refused when it would hold more than ``limit`` points."""
    count = (stop - start) / step
    if not math.isfinite(count):
        raise ValueError(f"{what}: the time span is not a finite number of seconds")
    if count > limit:
        raise ValueError(f"{what}: {stop - start:.0f} s at {step:g} s resolution is {count:,.0f} points, "
                         f"above the limit of {limit:,}")
    return np.arange(start, stop, step)


def log_text(value) -> str:
    """A string read from a log: printable ASCII only, everything else becomes ``?``."""
    if isinstance(value, bytes):
        value = value.decode("ascii", "replace")
    return "".join(ch if 32 <= ord(ch) < 127 else "?" for ch in str(value)).strip()


def printable(text: str) -> str:
    """Text that is safe to print on a terminal: no escape sequences, no bidi or zero-width controls.

    Newlines and tabs are kept. Any other control or format character becomes ``?``.
    """
    text = str(text)
    if text.isascii():
        return _ASCII_CONTROL.sub("?", text)
    return "".join(ch if ch.isprintable() or ch in "\n\t" else "?" for ch in text)


def json_depth_exceeds(value, limit: int = MAX_JSON_DEPTH) -> bool:
    """True when lists and objects in ``value`` nest deeper than ``limit``. Never recurses."""
    stack = [(value, 1)]
    while stack:
        node, depth = stack.pop()
        if isinstance(node, dict):
            children = node.values()
        elif isinstance(node, (list, tuple)):
            children = node
        else:
            continue
        if depth > limit:
            return True
        stack.extend((child, depth + 1) for child in children if isinstance(child, (dict, list, tuple)))
    return False


def _same_dir(a: Path, b: Path) -> bool:
    try:
        return os.path.samefile(a, b)
    except OSError:
        return os.path.normcase(os.path.abspath(a)) == os.path.normcase(os.path.abspath(b))


def find_program(name: str) -> str | None:
    """The absolute path of ``name`` from PATH, or None.

    Unlike ``shutil.which`` on Windows, this never looks in the current directory, and it skips
    empty, relative and current-directory entries of PATH on every platform. On Windows only
    ``.exe`` files are taken, since those are what CreateProcess starts directly.
    """
    cwd = Path.cwd()
    names = [name] if os.name != "nt" or Path(name).suffix else [name + ".exe"]
    for entry in os.environ.get("PATH", "").split(os.pathsep):
        entry = entry.strip().strip('"')
        if not entry or not os.path.isabs(entry):
            continue
        folder = Path(entry)
        if not folder.is_dir() or _same_dir(folder, cwd):
            continue
        for candidate in (folder / n for n in names):
            if candidate.is_file() and os.access(candidate, os.X_OK):
                return str(candidate)
    return None


def windows_system_program(name: str) -> str | None:
    """``%SystemRoot%\\System32\\<name>`` (or ``Sysnative`` from 32-bit Python), when it exists."""
    root = _windows_directory()
    if root is None:
        return None
    for folder in ("System32", "Sysnative"):
        candidate = root / folder / name
        if candidate.is_file():
            return str(candidate)
    return None


def _windows_directory() -> Path | None:
    try:
        import ctypes

        buffer = ctypes.create_unicode_buffer(260)
        if ctypes.windll.kernel32.GetSystemWindowsDirectoryW(buffer, 260):
            return Path(buffer.value)
    except (AttributeError, OSError, ImportError):
        pass
    root = os.environ.get("SystemRoot")
    return Path(root) if root and os.path.isabs(root) else None
