"""Landing accuracy: touchdown detection, radial error, CEP50 and touchdown descent speed."""
from __future__ import annotations

import numpy as np

from ..ingest.model import FlightLog
from .phases import Flight, find_flights

EARTH_RADIUS_M = 6371000.0
REFERENCE_ORDER = ("companion_target", "landing_target", "takeoff_point", "gps_raw")


def offset_m(lat0: float, lon0: float, lat: float, lon: float) -> tuple[float, float]:
    """North and east distance in metres from (lat0, lon0) to (lat, lon)."""
    north = np.radians(lat - lat0) * EARTH_RADIUS_M
    east = np.radians(lon - lon0) * EARTH_RADIUS_M * np.cos(np.radians(lat0))
    return float(north), float(east)


def cep50(radial_errors: list[float | None]) -> float | None:
    """Circular error probable: the radius that holds half of the touchdowns."""
    values = [r for r in radial_errors if r is not None and np.isfinite(r)]
    return float(np.median(values)) if values else None


def _at(stream, name: str, t: float) -> float:
    return float(np.interp(t, stream["t"], stream[name]))


def _touchdown_speed(log: FlightLog, t_touch: float) -> float | None:
    """Mean descent rate over the last second before touchdown (positive = descending)."""
    alt = log.get("alt")
    if alt is None:
        return None
    keep = (alt["t"] >= t_touch - 1.0) & (alt["t"] <= t_touch)
    if "crt" in alt and np.isfinite(alt["crt"][keep]).sum() >= 2:
        return float(-np.nanmean(alt["crt"][keep]))
    if keep.sum() >= 2:
        t, a = alt["t"][keep], alt["alt"][keep]
        return float(-(a[-1] - a[0]) / (t[-1] - t[0])) if t[-1] > t[0] else None
    return None


def one_landing(log: FlightLog, flight: Flight, companion_target: dict | None = None) -> dict:
    """Radial error of one touchdown against every reference the data offers."""
    result: dict = {"t_touchdown": round(flight.t_touchdown, 2), "touchdown_source": flight.touchdown_source}
    speed = _touchdown_speed(log, flight.t_touchdown)
    result["touchdown_speed_ms"] = round(speed, 3) if speed is not None else None

    errors: dict[str, dict] = {}
    if companion_target is not None:
        errors["companion_target"] = dict(companion_target)
    target = log.get("land_target")
    if target is not None:
        keep = ((target["t"] <= flight.t_touchdown) & (target["t"] >= flight.t_touchdown - 3.0)
                & (target["valid"] > 0) & np.isfinite(target["x"]) & np.isfinite(target["y"]))
        if keep.any():
            errors["landing_target"] = {"north_m": float(target["x"][keep][-1]),
                                        "east_m": float(target["y"][keep][-1]),
                                        "note": "last valid landing target offset before touchdown"}
    pos = log.get("pos")
    local = log.get("local")
    if pos is not None and pos["t"][0] <= flight.t_arm + 2.0:
        north, east = offset_m(_at(pos, "lat", flight.t_arm), _at(pos, "lon", flight.t_arm),
                               _at(pos, "lat", flight.t_touchdown), _at(pos, "lon", flight.t_touchdown))
        errors["takeoff_point"] = {"north_m": north, "east_m": east,
                                   "note": "estimated position at touchdown against the position at arming"}
    elif local is not None:
        errors["takeoff_point"] = {
            "north_m": _at(local, "n", flight.t_touchdown) - _at(local, "n", flight.t_arm),
            "east_m": _at(local, "e", flight.t_touchdown) - _at(local, "e", flight.t_arm),
            "note": "local position at touchdown against the position at arming"}
    gps = log.get("gps")
    if gps is not None:
        keep = gps["status"] >= 3
        fix = {k: v[keep] for k, v in gps.items()}
        if len(fix["t"]) >= 2 and fix["t"][0] <= flight.t_arm + 2.0:
            north, east = offset_m(_at(fix, "lat", flight.t_arm), _at(fix, "lon", flight.t_arm),
                                   _at(fix, "lat", flight.t_touchdown), _at(fix, "lon", flight.t_touchdown))
            errors["gps_raw"] = {"north_m": north, "east_m": east,
                                 "note": "raw GPS fix at touchdown against the fix at arming"}
    sim = log.get("sim")
    if sim is not None and sim["t"][0] <= flight.t_arm + 2.0:
        north, east = offset_m(_at(sim, "lat", flight.t_arm), _at(sim, "lon", flight.t_arm),
                               _at(sim, "lat", flight.t_touchdown), _at(sim, "lon", flight.t_touchdown))
        errors["sim_truth"] = {"north_m": north, "east_m": east,
                               "note": "simulator truth position (SITL logs only)"}

    for entry in errors.values():
        entry["north_m"], entry["east_m"] = round(entry["north_m"], 4), round(entry["east_m"], 4)
        entry["radial_cm"] = round(float(np.hypot(entry["north_m"], entry["east_m"])) * 100.0, 2)
    result["errors"] = errors
    for name in REFERENCE_ORDER:
        if name in errors:
            result["reference"] = name
            result["radial_error_cm"] = errors[name]["radial_cm"]
            result["north_m"], result["east_m"] = errors[name]["north_m"], errors[name]["east_m"]
            break
    return result


def analyze(log: FlightLog, flights: list[Flight] | None = None, companion_targets: dict | None = None) -> dict:
    """``companion_targets`` maps a touchdown time (rounded to 0.01 s) to a companion target offset."""
    flights = find_flights(log) if flights is None else flights
    if not flights:
        return {"available": False, "reason": "no flight with a touchdown in the log"}
    landings = [one_landing(log, flight, (companion_targets or {}).get(round(flight.t_touchdown, 2)))
                for flight in flights]
    radial = [landing.get("radial_error_cm") for landing in landings]
    if all(r is None for r in radial):
        return {"available": False, "reason": "no position stream to locate the touchdown", "landings": landings}
    speeds = [landing["touchdown_speed_ms"] for landing in landings if landing.get("touchdown_speed_ms") is not None]
    count = len(landings)
    return {
        "available": True, "landings": landings, "landing_count": count,
        "reference": landings[-1].get("reference"),
        "cep50_cm": round(cep50(radial), 2),
        "max_radial_error_cm": round(max(r for r in radial if r is not None), 2),
        "touchdown_speed_ms": round(max(speeds), 3) if speeds else None,
        "note": ("one landing in this log, so CEP50 equals its radial error" if count == 1 else
                 f"CEP50 is the median radial error over {count} touchdowns"),
    }
