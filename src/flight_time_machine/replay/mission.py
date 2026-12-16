"""Mission plans: the timeline that the SITL runner flies.

A plan is a list of position targets on a clock that starts at arming. It can be written
by hand (YAML or JSON), taken from a built-in preset, or extracted from a flight log so a
real flight can be flown again in the simulator.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from ..guards import bounded_grid
from ..ingest.model import FlightLog
from .sitl import DEFAULT_HOME

MAX_PLAN_TARGETS = 50_000     # a 24 h log resampled every 2 s is 43,200 targets

# Parameters copied from a source log into the replay so the simulated airframe matches.
CARRY_OVER = (
    "SIM_FRM_BAT_VOLT", "SIM_FRM_BAT_CAP", "SIM_FRM_BAT_RES", "SIM_BATT_VOLTAGE", "SIM_BATT_CAP_AH",
    "SIM_BATT_RES_OHM", "SIM_VIB_FREQ_X", "SIM_VIB_FREQ_Y", "SIM_VIB_FREQ_Z", "SIM_ACC1_RND", "SIM_ACC2_RND",
    "SIM_ACC3_RND", "SIM_WIND_SPD", "SIM_WIND_DIR", "SIM_WIND_TURB", "LOG_BITMASK", "BATT_CAPACITY",
    "BATT_LOW_VOLT", "BATT_CRT_VOLT", "MOT_BAT_VOLT_MAX", "MOT_BAT_VOLT_MIN",
)


class MissionError(ValueError):
    """A mission plan is malformed or cannot be extracted."""


@dataclass
class Waypoint:
    t: float       # seconds after arming
    north: float   # metres from home
    east: float
    alt: float     # metres above home

    def as_dict(self) -> dict:
        return {"t": round(self.t, 3), "north": round(self.north, 3), "east": round(self.east, 3),
                "alt": round(self.alt, 3)}


@dataclass
class MissionPlan:
    name: str
    takeoff_alt_m: float = 15.0
    speed_ms: float = 5.0
    waypoints: list[Waypoint] = field(default_factory=list)
    end_t: float = 60.0                  # seconds after arming at which the end action is commanded
    end_action: str = "rtl"              # "rtl" or "land"
    home: tuple[float, float, float, float] = DEFAULT_HOME   # lat, lon, alt AMSL, yaw
    startup_params: dict[str, float] = field(default_factory=dict)
    preflight_params: dict[str, float] = field(default_factory=dict)
    source: str = "hand-written"

    def validate(self) -> "MissionPlan":
        if self.takeoff_alt_m <= 0:
            raise MissionError("takeoff_alt_m must be positive")
        if self.end_action not in ("rtl", "land"):
            raise MissionError("end_action must be rtl or land")
        times = [w.t for w in self.waypoints]
        if times != sorted(times):
            raise MissionError("waypoints must be in time order")
        if times and self.end_t <= times[-1]:
            raise MissionError("end_t must come after the last waypoint")
        if self.end_t <= 0:
            raise MissionError("end_t must be positive")
        return self

    @classmethod
    def from_dict(cls, data: dict) -> "MissionPlan":
        home = data.get("home") or {}
        if isinstance(home, dict):
            home = (float(home.get("lat", DEFAULT_HOME[0])), float(home.get("lon", DEFAULT_HOME[1])),
                    float(home.get("alt_m", DEFAULT_HOME[2])), float(home.get("yaw_deg", DEFAULT_HOME[3])))
        else:
            home = tuple(float(v) for v in home)
        end = data.get("end") or {}
        plan = cls(
            name=str(data.get("name", "mission")),
            takeoff_alt_m=float(data.get("takeoff_alt_m", 15.0)),
            speed_ms=float(data.get("speed_ms", 5.0)),
            waypoints=[Waypoint(float(w["t"]), float(w.get("north", 0.0)), float(w.get("east", 0.0)),
                                float(w.get("alt", data.get("takeoff_alt_m", 15.0))))
                       for w in data.get("waypoints", [])],
            end_t=float(end.get("t", data.get("end_t", 60.0))),
            end_action=str(end.get("action", data.get("end_action", "rtl"))).lower(),
            home=home,
            startup_params={str(k): float(v) for k, v in (data.get("startup_params") or {}).items()},
            preflight_params={str(k): float(v) for k, v in (data.get("preflight_params") or {}).items()},
            source=str(data.get("source", "hand-written")),
        )
        return plan.validate()

    def as_dict(self) -> dict:
        lat, lon, alt, yaw = self.home
        return {
            "name": self.name, "source": self.source, "takeoff_alt_m": self.takeoff_alt_m,
            "speed_ms": self.speed_ms,
            "home": {"lat": lat, "lon": lon, "alt_m": alt, "yaw_deg": yaw},
            "waypoints": [w.as_dict() for w in self.waypoints],
            "end": {"t": round(self.end_t, 3), "action": self.end_action},
            "startup_params": self.startup_params, "preflight_params": self.preflight_params,
        }

    def save(self, path: str | Path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.suffix.lower() == ".json":
            path.write_text(json.dumps(self.as_dict(), indent=2) + "\n", encoding="utf-8")
        else:
            path.write_text(yaml.safe_dump(self.as_dict(), sort_keys=False), encoding="utf-8")
        return path


# A 4S pack and an airframe vibration model, so the scorecard has something real to measure:
# the simulator default is an ideal 3S source at a constant 12.6 V with no vibration at all.
SIM_AIRFRAME_4S = {
    "SIM_FRM_BAT_VOLT": 16.8, "SIM_FRM_BAT_CAP": 5.2, "SIM_FRM_BAT_RES": 0.024,
    "BATT_CAPACITY": 5200, "BATT_LOW_VOLT": 14.4, "BATT_CRT_VOLT": 14.0,
    "MOT_BAT_VOLT_MAX": 16.8, "MOT_BAT_VOLT_MIN": 13.2,
    "SIM_VIB_FREQ_X": 60, "SIM_VIB_FREQ_Y": 80, "SIM_VIB_FREQ_Z": 110,
    "SIM_ACC1_RND": 1.5, "SIM_ACC2_RND": 1.5,
    "SIM_WIND_SPD": 2.0, "SIM_WIND_DIR": 135,
    "LOG_BITMASK": 442366,   # the Copter default (180222) plus IMU_FAST, for a 400 Hz accelerometer record
}

PRESETS: dict[str, dict] = {
    "nominal-box": {
        "source": "preset",
        "takeoff_alt_m": 15.0, "speed_ms": 5.0,
        "waypoints": [
            {"t": 14.0, "north": 20.0, "east": 0.0, "alt": 15.0},
            {"t": 26.0, "north": 20.0, "east": 20.0, "alt": 15.0},
            {"t": 38.0, "north": 0.0, "east": 20.0, "alt": 15.0},
            {"t": 50.0, "north": 0.0, "east": 0.0, "alt": 15.0},
        ],
        "end": {"t": 60.0, "action": "rtl"},
        "startup_params": SIM_AIRFRAME_4S,
    },
    "hover": {
        "source": "preset",
        "takeoff_alt_m": 5.0, "speed_ms": 3.0, "waypoints": [],
        "end": {"t": 20.0, "action": "land"},
        "startup_params": SIM_AIRFRAME_4S,
    },
}


def preset_names() -> list[str]:
    return sorted(PRESETS)


def load_plan(name_or_path: str) -> MissionPlan:
    """Load a preset by name or a YAML/JSON plan file."""
    if name_or_path in PRESETS:
        return MissionPlan.from_dict(dict(PRESETS[name_or_path], name=name_or_path))
    path = Path(name_or_path)
    if not path.is_file():
        raise MissionError(f"unknown mission {name_or_path!r}: not a preset ({', '.join(preset_names())}) "
                           "and not a file")
    text = path.read_text(encoding="utf-8")
    data = json.loads(text) if path.suffix.lower() == ".json" else yaml.safe_load(text)
    if not isinstance(data, dict):
        raise MissionError(f"mission file {path.name} must hold one mapping")
    data.setdefault("name", path.stem)
    return MissionPlan.from_dict(data)


def _flight_arm_time(log: FlightLog) -> tuple[float, float]:
    """The armed interval that contains the highest altitude."""
    intervals = log.armed_intervals()
    if not intervals:
        raise MissionError("the log has no arming event, so there is no flight to replay")
    alt = log.get("alt")
    if alt is None:
        return max(intervals, key=lambda iv: iv[1] - iv[0])

    t, values = alt["t"], alt["alt"]
    if len(t) > 1 and np.any(np.diff(t) < 0):
        order = np.argsort(t, kind="stable")
        t, values = t[order], values[order]

    def peak(iv):
        # A slice of the sorted stream: one rescan per armed interval was quadratic.
        part = values[np.searchsorted(t, iv[0], "left"):np.searchsorted(t, iv[1], "right")]
        return float(np.nanmax(part)) if len(part) and np.isfinite(part).any() else -1.0
    return max(intervals, key=peak)


def plan_from_log(log: FlightLog, name: str | None = None, resample_s: float = 2.0) -> MissionPlan:
    """Extract the flown timeline from a log.

    Position targets come from, in order of preference: the GUIDED targets the autopilot
    logged (ArduPilot ``GUIP``), or the flown trajectory resampled every ``resample_s``
    seconds. The end action is the first RTL or LAND mode change of the flight.
    """
    t_arm, t_disarm = _flight_arm_time(log)
    alt = log.get("alt")
    if alt is None:
        raise MissionError("the log has no altitude stream, so there is no flight to replay")
    in_flight = (alt["t"] >= t_arm) & (alt["t"] <= t_disarm)
    if not in_flight.any() or float(np.nanmax(alt["alt"][in_flight])) < 1.0:
        raise MissionError("the vehicle never climbed above 1 m in this log")

    end_t, end_action = t_disarm - t_arm, "land"
    for event in log.events_of("mode"):
        if t_arm < event.t <= t_disarm and event.detail.upper() in ("RTL", "LAND", "SMART_RTL", "AUTO_RTL",
                                                                   "AUTO_LAND"):
            end_t = event.t - t_arm
            end_action = "rtl" if "RTL" in event.detail.upper() else "land"
            break

    waypoints: list[Waypoint] = []
    source = ""
    guided = log.get("guided")
    if guided is not None:
        last = None
        for i in range(len(guided["t"])):
            t_rel = float(guided["t"][i] - t_arm)
            if not 0.0 < t_rel < end_t:
                continue
            target = (float(guided["n"][i]), float(guided["e"][i]), abs(float(guided["d"][i])))
            if not all(np.isfinite(target)):
                continue
            if last is not None and max(abs(a - b) for a, b in zip(target, last)) < 0.05:
                continue
            if target[2] < 0.5 and (abs(target[0]) + abs(target[1])) < 0.05:
                continue  # the takeoff target itself, handled by takeoff_alt_m
            waypoints.append(Waypoint(t_rel, target[0], target[1], target[2]))
            last = target
        if waypoints:
            source = "GUIDED targets (GUIP)"
    local = log.get("local")
    if not waypoints and local is not None:
        # Reference the trajectory to the vehicle position at arming.
        i0 = int(np.searchsorted(local["t"], t_arm))
        i0 = min(i0, len(local["t"]) - 1)
        n0, e0 = float(local["n"][i0]), float(local["e"][i0])
        # Start once the climb is over: first time the altitude reaches 90 percent of the cruise level.
        cruise = float(np.nanpercentile(alt["alt"][in_flight], 90))
        above = np.where(in_flight & (alt["alt"] >= 0.9 * cruise))[0]
        t_first = float(alt["t"][above[0]] - t_arm) if len(above) else 5.0
        for t_rel in bounded_grid(t_first, end_t - 0.5, resample_s, "replay timeline", limit=MAX_PLAN_TARGETS):
            t_abs = t_arm + float(t_rel)
            north = float(np.interp(t_abs, local["t"], local["n"])) - n0
            east = float(np.interp(t_abs, local["t"], local["e"])) - e0
            height = float(np.interp(t_abs, alt["t"], alt["alt"]))
            waypoints.append(Waypoint(float(t_rel), north, east, max(height, 1.0)))
        source = f"flown trajectory resampled every {resample_s:g} s"

    # Cruise altitude: the commanded altitude at the first target, else the 90th percentile flown.
    des = alt["des_alt"][in_flight]
    des = des[np.isfinite(des)]
    if waypoints:
        takeoff_alt = waypoints[0].alt
    elif len(des):
        takeoff_alt = float(np.nanmax(des))
    else:
        takeoff_alt = float(np.nanpercentile(alt["alt"][in_flight], 90))

    params = log.params
    if "WP_SPD" in params:
        speed = float(params["WP_SPD"])
    elif "WPNAV_SPEED" in params:
        speed = float(params["WPNAV_SPEED"]) / 100.0
    elif "MPC_XY_CRUISE" in params:
        speed = float(params["MPC_XY_CRUISE"])
    else:
        speed = 5.0

    home = DEFAULT_HOME
    if log.home is not None:
        yaw = DEFAULT_HOME[3]
        att = log.get("att")
        if att is not None:
            yaw = float(np.interp(t_arm, att["t"], att["yaw"])) % 360.0
        home = (log.home[0], log.home[1], log.home[2], yaw)

    plan = MissionPlan(
        name=name or f"replay-{Path(log.path).stem}",
        takeoff_alt_m=round(max(takeoff_alt, 1.0), 2), speed_ms=round(speed, 2), waypoints=waypoints,
        end_t=round(end_t, 3), end_action=end_action, home=home,
        startup_params={k: float(params[k]) for k in CARRY_OVER if k in params},
        source=f"{log.autopilot} log, {source or 'no position targets'}",
    )
    return plan.validate()
