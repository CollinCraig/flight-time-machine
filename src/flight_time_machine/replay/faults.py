"""Scripted fault profiles for the SITL runner.

A profile says what goes wrong, when (seconds after arming, on the simulation clock) and
for how long. Parameter faults name ArduPilot SITL ``SIM_*`` parameters. Their names
changed between releases, so a profile can list ``alternatives``: the runner reads the
parameter list of the live binary and uses the first alternative that it fully supports.
The parameter values in force before the fault are read from the vehicle and restored
when the window ends.

Profiles are plain dictionaries, so they load from YAML or JSON files as well as from the
built-in presets below.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from .link import LinkProfile


class FaultError(ValueError):
    """A fault profile is malformed or not supported by the vehicle."""


@dataclass
class FaultProfile:
    name: str
    description: str = ""
    onset_after_arm_s: float = 30.0
    duration_s: float = 10.0
    # Each alternative is {"set": {name: absolute value}, "delta": {name: change from the healthy value}}.
    alternatives: list[dict] = field(default_factory=list)
    startup_params: dict[str, float] = field(default_factory=dict)   # need a reboot: go into the defaults file
    preflight_params: dict[str, float] = field(default_factory=dict)  # set over MAVLink before arming
    link: LinkProfile | None = None
    resume_guided: bool = True        # after the fault clears, take the vehicle back to GUIDED and its last target
    recovery_settle_s: float = 3.0    # wait this long after the fault clears before resuming

    @property
    def end_after_arm_s(self) -> float:
        return self.onset_after_arm_s + self.duration_s

    def validate(self) -> "FaultProfile":
        if not self.name:
            raise FaultError("fault profile needs a name")
        if self.onset_after_arm_s < 0 or self.duration_s <= 0:
            raise FaultError("onset_after_arm_s must be >= 0 and duration_s must be > 0")
        if not self.alternatives and self.link is None:
            raise FaultError(f"fault profile {self.name!r} injects nothing: give params, alternatives or link")
        for alt in self.alternatives:
            if not alt.get("set") and not alt.get("delta"):
                raise FaultError(f"fault profile {self.name!r} has an empty alternative")
        return self

    @classmethod
    def from_dict(cls, data: dict) -> "FaultProfile":
        data = dict(data)
        alternatives = [dict(a) for a in data.get("alternatives", [])]
        # Shorthand: top-level "params" (absolute) and "delta" make one alternative.
        if data.get("params") or data.get("delta"):
            alternatives.insert(0, {"set": dict(data.get("params", {})), "delta": dict(data.get("delta", {}))})
        for alt in alternatives:
            alt["set"] = {str(k): float(v) for k, v in (alt.get("set") or {}).items()}
            alt["delta"] = {str(k): float(v) for k, v in (alt.get("delta") or {}).items()}
        link = data.get("link")
        profile = cls(
            name=str(data.get("name", "")), description=str(data.get("description", "")),
            onset_after_arm_s=float(data.get("onset_after_arm_s", 30.0)),
            duration_s=float(data.get("duration_s", 10.0)), alternatives=alternatives,
            startup_params={str(k): float(v) for k, v in (data.get("startup_params") or {}).items()},
            preflight_params={str(k): float(v) for k, v in (data.get("preflight_params") or {}).items()},
            link=LinkProfile.from_dict(link) if link else None,
            resume_guided=bool(data.get("resume_guided", True)),
            recovery_settle_s=float(data.get("recovery_settle_s", 3.0)),
        )
        return profile.validate()

    def as_dict(self) -> dict:
        return {
            "name": self.name, "description": self.description, "onset_after_arm_s": self.onset_after_arm_s,
            "duration_s": self.duration_s, "alternatives": self.alternatives,
            "startup_params": self.startup_params, "preflight_params": self.preflight_params,
            "link": self.link.as_dict() if self.link else None, "resume_guided": self.resume_guided,
            "recovery_settle_s": self.recovery_settle_s,
        }

    def resolve(self, vehicle_params: dict[str, float]) -> tuple[dict[str, float], dict[str, float]]:
        """Pick the alternative the vehicle supports. Returns (fault values, healthy values to restore)."""
        if not self.alternatives:
            return {}, {}
        for alt in self.alternatives:
            names = list(alt["set"]) + list(alt["delta"])
            if all(name in vehicle_params for name in names):
                restore = {name: float(vehicle_params[name]) for name in names}
                values = dict(alt["set"])
                values.update({name: restore[name] + change for name, change in alt["delta"].items()})
                return values, restore
        tried = [sorted(list(a["set"]) + list(a["delta"])) for a in self.alternatives]
        raise FaultError(f"fault profile {self.name!r}: this vehicle supports none of the parameter sets {tried}")


_MAG_OFFSET = {f"SIM_MAG{i}_OFS_X": 200.0 for i in (1, 2, 3)}

PRESETS: dict[str, dict] = {
    "gps-dropout": {
        "description": "The only GPS stops sending data mid-flight, then comes back.",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "alternatives": [
            {"set": {"SIM_GPS1_ENABLE": 0}},    # Copter 4.6 and later (verified on 4.7.2 and 4.8.0-dev)
            {"set": {"SIM_GPS1_DISABLE": 1}},
            {"set": {"SIM_GPS_DISABLE": 1}},    # Copter 4.5 and earlier
        ],
    },
    "optical-flow-dropout": {
        "description": "The optical flow sensor stops producing data mid-flight, then comes back.",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "startup_params": {"SIM_FLOW_ENABLE": 1, "FLOW_TYPE": 10, "RNGFND1_TYPE": 100, "RNGFND1_MAX": 40.0,
                           "RNGFND1_ORIENT": 25},
        "alternatives": [{"set": {"SIM_FLOW_ENABLE": 0}}],
    },
    "compass-interference": {
        "description": "A 200 mGauss offset appears on the X axis of every compass, as from a current loop.",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "alternatives": [{"delta": _MAG_OFFSET}, {"delta": {"SIM_MAG_OFS_X": 200.0}}],
    },
    "compass-failure": {
        "description": "Every compass stops updating mid-flight (stale readings), then recovers.",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "alternatives": [{"set": {f"SIM_MAG{i}_FAIL": 1 for i in (1, 2, 3)}}, {"set": {"SIM_MAG1_FAIL": 1}}],
    },
    "battery-sag": {
        "description": "The resting pack voltage steps down by 1.6 V, then steps back.",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "alternatives": [{"delta": {"SIM_BATT_VOLTAGE": -1.6}}],
    },
    "battery-resistance-sag": {
        "description": "Pack internal resistance rises to 120 mOhm, so the voltage sags under load.",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "alternatives": [{"set": {"SIM_BATT_RES_OHM": 0.12}}],
    },
    "link-blackout": {
        "description": "Total MAVLink loss in both directions. The ground station failsafe is armed (RTL).",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "preflight_params": {"FS_GCS_ENABLE": 1},
        "link": {"blackout": True, "seed": 7},
        "resume_guided": False,
    },
    "link-degraded": {
        "description": "30 percent packet loss and 400 ms of added latency in both directions.",
        "onset_after_arm_s": 30.0, "duration_s": 12.0,
        "link": {"drop_rate": 0.3, "latency_ms": 400.0, "seed": 7},
    },
}


def preset_names() -> list[str]:
    return sorted(PRESETS)


def load_profile(name_or_path: str, onset_s: float | None = None, duration_s: float | None = None) -> FaultProfile:
    """Load a preset by name, or a YAML/JSON profile file. Optional overrides replace the window."""
    if name_or_path in PRESETS:
        data = dict(PRESETS[name_or_path], name=name_or_path)
    else:
        path = Path(name_or_path)
        if not path.is_file():
            raise FaultError(f"unknown fault profile {name_or_path!r}: not a preset "
                             f"({', '.join(preset_names())}) and not a file")
        text = path.read_text(encoding="utf-8")
        data = json.loads(text) if path.suffix.lower() == ".json" else yaml.safe_load(text)
        if not isinstance(data, dict):
            raise FaultError(f"fault profile file {path.name} must hold one mapping")
        data.setdefault("name", path.stem)
    if onset_s is not None:
        data["onset_after_arm_s"] = onset_s
    if duration_s is not None:
        data["duration_s"] = duration_s
    return FaultProfile.from_dict(data)
