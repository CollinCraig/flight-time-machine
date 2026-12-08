"""Find the flights inside a log: arming, takeoff, touchdown and disarming times."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..ingest.model import FlightLog

AIRBORNE_ALT_M = 0.3


@dataclass
class Flight:
    t_arm: float
    t_disarm: float
    t_takeoff: float
    t_touchdown: float
    max_alt_m: float
    touchdown_source: str

    @property
    def air_time_s(self) -> float:
        return max(0.0, self.t_touchdown - self.t_takeoff)

    def as_dict(self) -> dict:
        return {"t_arm": round(self.t_arm, 3), "t_takeoff": round(self.t_takeoff, 3),
                "t_touchdown": round(self.t_touchdown, 3), "t_disarm": round(self.t_disarm, 3),
                "air_time_s": round(self.air_time_s, 2), "max_alt_m": round(self.max_alt_m, 2),
                "touchdown_source": self.touchdown_source}


def _touchdown_from_altitude(t: np.ndarray, alt: np.ndarray, t_end: float) -> float | None:
    """Last moment the vehicle was still above its final resting height."""
    keep = np.isfinite(alt)
    t, alt = t[keep], alt[keep]
    if len(t) < 3:
        return None
    tail = alt[t >= t[-1] - 0.5]
    rest = float(np.median(tail)) if len(tail) else float(alt[-1])
    above = np.where(alt > rest + 0.10)[0]
    if not len(above) or above[-1] + 1 >= len(t):
        return None
    return float(t[above[-1] + 1])


def find_flights(log: FlightLog) -> list[Flight]:
    """Every armed interval in which the vehicle left the ground, in time order."""
    intervals = log.armed_intervals()
    alt = log.get("alt")
    if not intervals and alt is not None:
        # No arming record at all: treat the span above the airborne threshold as one flight.
        above = np.where(alt["alt"] > AIRBORNE_ALT_M)[0]
        if len(above):
            intervals = [(float(alt["t"][above[0]]), float(alt["t"][-1]))]
    flights = []
    for t_arm, t_disarm in intervals:
        takeoffs = [e.t for e in log.events_of("takeoff") if t_arm <= e.t <= t_disarm]
        lands = [e.t for e in log.events_of("land") if t_arm <= e.t <= t_disarm]
        max_alt, t_takeoff, t_touchdown, source = 0.0, None, None, ""
        if alt is not None:
            keep = (alt["t"] >= t_arm) & (alt["t"] <= t_disarm)
            ta, aa = alt["t"][keep], alt["alt"][keep]
            if len(ta) and np.isfinite(aa).any():
                max_alt = float(np.nanmax(aa))
                above = np.where(aa > AIRBORNE_ALT_M)[0]
                if len(above):
                    t_takeoff = float(ta[above[0]])
                t_touchdown = _touchdown_from_altitude(ta, aa, t_disarm)
                source = "altitude"
        if takeoffs:
            t_takeoff = takeoffs[0] if t_takeoff is None else min(t_takeoff, takeoffs[0])
        if t_touchdown is None and lands:
            t_touchdown, source = lands[-1], "land detector"
        if t_takeoff is None or (alt is not None and max_alt < 1.0):
            continue   # armed but never flew
        if t_touchdown is None:
            t_touchdown, source = t_disarm, "disarm"
        flights.append(Flight(t_arm, t_disarm, t_takeoff, min(t_touchdown, t_disarm), max_alt, source))
    return flights


def primary_flight(log: FlightLog) -> Flight | None:
    """The flight with the highest altitude (the longest one when altitude is not logged)."""
    flights = find_flights(log)
    if not flights:
        return None
    return max(flights, key=lambda f: (f.max_alt_m, f.air_time_s))


def detect_fault_window(log: FlightLog, flight: Flight | None) -> tuple[float, float] | None:
    """A simulator fault window, read from the log's own parameter records.

    A fault injector changes ``SIM_*`` parameters in flight and puts them back. The window
    runs from the first such change to the last one. Real vehicle logs have none.
    """
    if flight is None:
        return None
    times = [t for t, name, _value in log.param_changes
             if name.startswith("SIM_") and name != "SIM_SPEEDUP" and flight.t_takeoff <= t <= flight.t_disarm]
    if len(times) < 2:
        return None
    return float(min(times)), float(max(times))
