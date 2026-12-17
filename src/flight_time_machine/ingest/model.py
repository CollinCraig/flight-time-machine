"""The normalized flight log that every metric reads.

A ``FlightLog`` holds named streams. A stream is a dictionary of equal-length numpy
arrays; the key ``t`` is time in seconds on the autopilot boot clock. Readers for
ArduPilot DataFlash and PX4 ULog fill the same stream names so the metrics do not
care which autopilot wrote the file.

Stream names and fields (all optional, a missing stream means "not logged"):

==============  ==========================================================================
``imu<N>``      ax ay az (m/s^2), gx gy gz (rad/s) for IMU instance N
``vibe<N>``     x y z (m/s^2 vibration level), clip (cumulative clipping count)
``att``         roll pitch yaw, des_roll des_pitch des_yaw (deg)
``alt``         alt, des_alt (m above the takeoff point), crt, des_crt (m/s climb rate)
``ekf``         vel pos hgt mag (innovation test ratios, 1.0 = rejection limit), primary
``batt``        volt (V), curr (A), mah (consumed)
``baro<N>``     alt (m above that sensor's ground reading), press (Pa), temp (degC), healthy (1, 0 or NaN)
                for barometer instance N, keyed by the sensor ID the log gives
``pos``         lat lon (deg), alt (m AMSL), rel_alt (m above home)
``local``       n e d (m from the EKF origin), vn ve vd (m/s)
``gps``         status (fix type), nsats, hdop, lat lon alt, spd
``land_target`` x y (m, target offset north/east), valid (0 or 1)
``flow``        qual, flow_x, flow_y
``sim``         lat lon alt (simulator truth, SITL logs only)
``guided``      n e alt (position targets commanded in GUIDED mode)
==============  ==========================================================================
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

Stream = dict[str, np.ndarray]

# A reader's note when part of the file is not records it could decode ("2,048 bytes of the log are ...").
DAMAGE_NOTE = "bytes of the log are not valid records"


def damage_notes(notes) -> list[str]:
    """The notes that report damage to the log file. ``notes`` may come from a scorecard file: anything else is ignored."""
    if not isinstance(notes, list):
        return []
    return [note for note in notes if isinstance(note, str) and DAMAGE_NOTE in note]


@dataclass
class Event:
    t: float
    kind: str          # arm, disarm, mode, error, failsafe, text, takeoff, land, lane_switch
    detail: str = ""
    code: float | None = None

    def as_dict(self) -> dict:
        return {"t": round(self.t, 3), "kind": self.kind, "detail": self.detail, "code": self.code}


@dataclass
class FlightLog:
    path: str
    autopilot: str                     # "ardupilot" or "px4"
    firmware: str = ""
    streams: dict[str, Stream] = field(default_factory=dict)
    params: dict[str, float] = field(default_factory=dict)
    param_changes: list[tuple[float, str, float]] = field(default_factory=list)
    events: list[Event] = field(default_factory=list)
    mission: list[dict] = field(default_factory=list)
    home: tuple[float, float, float] | None = None   # lat, lon, alt AMSL
    notes: list[str] = field(default_factory=list)

    def get(self, name: str) -> Stream | None:
        stream = self.streams.get(name)
        if stream is None or len(stream.get("t", ())) == 0:
            return None
        return stream

    def has(self, name: str) -> bool:
        return self.get(name) is not None

    def instances(self, prefix: str) -> list[str]:
        """Names of the streams ``prefix0``, ``prefix1``... that hold data, in order."""
        names = [n for n in self.streams if n.startswith(prefix) and n[len(prefix):].isdigit() and self.has(n)]
        return sorted(names, key=lambda n: int(n[len(prefix):]))

    @property
    def t_start(self) -> float:
        starts = [s["t"][0] for s in self.streams.values() if len(s.get("t", ()))]
        return float(min(starts)) if starts else 0.0

    @property
    def t_end(self) -> float:
        ends = [s["t"][-1] for s in self.streams.values() if len(s.get("t", ()))]
        return float(max(ends)) if ends else 0.0

    @property
    def duration_s(self) -> float:
        return self.t_end - self.t_start

    def events_of(self, *kinds: str) -> list[Event]:
        return [e for e in self.events if e.kind in kinds]

    def armed_intervals(self) -> list[tuple[float, float]]:
        """(arm time, disarm time) pairs. An open interval ends at the end of the log."""
        out, start = [], None
        for event in sorted(self.events_of("arm", "disarm"), key=lambda e: e.t):
            if event.kind == "arm" and start is None:
                start = event.t
            elif event.kind == "disarm" and start is not None:
                out.append((start, event.t))
                start = None
        if start is not None:
            out.append((start, self.t_end))
        return out

    def mode_at(self, t: float) -> str:
        name = ""
        for event in self.events_of("mode"):
            if event.t <= t:
                name = event.detail
        return name


def make_stream(rows: list[tuple], names: tuple[str, ...]) -> Stream:
    """Turn a list of row tuples into a stream sorted by time, without repeated timestamps going backwards."""
    if not rows:
        return {name: np.zeros(0) for name in names}
    data = np.asarray(rows, dtype=float)
    order = np.argsort(data[:, 0], kind="stable")
    data = data[order]
    return {name: data[:, i].copy() for i, name in enumerate(names)}


def window(stream: Stream, t0: float, t1: float) -> Stream:
    """The part of a stream with t0 <= t <= t1."""
    t = stream["t"]
    keep = (t >= t0) & (t <= t1)
    return {name: values[keep] for name, values in stream.items()}


def sample_rate(t: np.ndarray) -> float:
    """Median sample rate in Hz. Zero when there are fewer than two distinct samples."""
    if len(t) < 2:
        return 0.0
    dt = np.diff(t)
    dt = dt[dt > 0]
    return float(1.0 / np.median(dt)) if len(dt) else 0.0


def interp(t_new: np.ndarray, t: np.ndarray, values: np.ndarray) -> np.ndarray:
    """Linear interpolation that returns NaN outside the source time range."""
    if len(t) == 0:
        return np.full(len(t_new), np.nan)
    return np.interp(t_new, t, values, left=np.nan, right=np.nan)
