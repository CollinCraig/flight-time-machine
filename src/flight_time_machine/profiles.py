"""Battery chemistry profiles and the default scorecard thresholds.

Every threshold has a ``warn`` and a ``fail`` level. They are defaults for a small
multirotor and can be overridden from a YAML or JSON file (``ftm analyze --thresholds``).
"""
from __future__ import annotations

import copy
import json
import math
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class BatteryProfile:
    name: str
    chemistry: str            # "lipo" or "liion"
    cells: int | None         # None: detect from the highest voltage in the log
    capacity_mah: float | None
    description: str
    cell_full_v: float
    cell_nominal_v: float
    cell_warn_v: float        # lowest loaded cell voltage before a warning
    cell_fail_v: float
    ir_warn_mohm_per_cell: float
    ir_fail_mohm_per_cell: float
    harness_mohm: float       # leads, connector and power module, added once per pack
    sag_warn_v_per_cell: float
    sag_fail_v_per_cell: float
    usage_warn_pct: float     # share of the rated capacity consumed
    usage_fail_pct: float
    max_continuous_a: float | None = None

    def with_overrides(self, cells: int | None = None, capacity_mah: float | None = None) -> "BatteryProfile":
        data = dict(self.__dict__)
        if cells:
            data["cells"] = int(cells)
        if capacity_mah:
            data["capacity_mah"] = float(capacity_mah)
        return BatteryProfile(**data)

    def resolve_cells(self, max_voltage: float) -> int:
        """Cell count: the profile's own, or the smallest count that explains the highest voltage seen."""
        if self.cells:
            return self.cells
        if not math.isfinite(max_voltage) or max_voltage <= 0:
            return 4
        return max(1, math.ceil(max_voltage / (self.cell_full_v + 0.05) - 1e-9))

    def thresholds(self, cells: int) -> dict:
        return {
            "pack_ir_mohm": {"warn": round(cells * self.ir_warn_mohm_per_cell + self.harness_mohm, 1),
                             "fail": round(cells * self.ir_fail_mohm_per_cell + self.harness_mohm, 1)},
            "sag_v": {"warn": round(cells * self.sag_warn_v_per_cell, 2),
                      "fail": round(cells * self.sag_fail_v_per_cell, 2)},
            "min_cell_v": {"warn": self.cell_warn_v, "fail": self.cell_fail_v},
            "usage_pct": {"warn": self.usage_warn_pct, "fail": self.usage_fail_pct},
        }


_LIPO = dict(chemistry="lipo", cell_full_v=4.20, cell_nominal_v=3.70, cell_warn_v=3.50, cell_fail_v=3.30,
             ir_warn_mohm_per_cell=8.0, ir_fail_mohm_per_cell=15.0, harness_mohm=4.0,
             sag_warn_v_per_cell=0.30, sag_fail_v_per_cell=0.50, usage_warn_pct=80.0, usage_fail_pct=95.0)
_LIION = dict(chemistry="liion", cell_full_v=4.20, cell_nominal_v=3.60, cell_warn_v=3.00, cell_fail_v=2.75,
              ir_warn_mohm_per_cell=30.0, ir_fail_mohm_per_cell=45.0, harness_mohm=4.0,
              sag_warn_v_per_cell=0.55, sag_fail_v_per_cell=0.80, usage_warn_pct=85.0, usage_fail_pct=97.0)

BATTERY_PROFILES: dict[str, BatteryProfile] = {
    "auto": BatteryProfile(name="auto", cells=None, capacity_mah=None,
                           description="LiPo limits, cell count detected from the log", **_LIPO),
    "lipo-4s": BatteryProfile(
        name="lipo-4s", cells=4, capacity_mah=5200.0,
        description="4S LiPo pouch pack, 3300 to 5200 mAh class (set --capacity-mah for a 3300 mAh pack). "
                    "Low resistance, small sag, must stay above 3.3 V per cell under load.", **_LIPO),
    "liion-4s-21700": BatteryProfile(
        name="liion-4s-21700", cells=4, capacity_mah=4500.0, max_continuous_a=45.0,
        description="4S1P 21700 Li-ion pack, 4500 mAh class. Several times the resistance of a LiPo, so a "
                    "deeper sag is normal, and the cells may be drawn lower (2.75 V per cell under load).",
        **_LIION),
    "lipo": BatteryProfile(name="lipo", cells=None, capacity_mah=None,
                           description="Generic LiPo, cell count from --cells or detected", **_LIPO),
    "liion": BatteryProfile(name="liion", cells=None, capacity_mah=None,
                            description="Generic Li-ion, cell count from --cells or detected", **_LIION),
}


def battery_profile(name: str, cells: int | None = None, capacity_mah: float | None = None) -> BatteryProfile:
    if name not in BATTERY_PROFILES:
        raise ValueError(f"unknown battery profile {name!r}: choose from {', '.join(sorted(BATTERY_PROFILES))}")
    return BATTERY_PROFILES[name].with_overrides(cells, capacity_mah)


# For every metric a higher value is worse, except those listed in LOWER_IS_WORSE.
DEFAULT_THRESHOLDS: dict[str, dict[str, dict[str, float]]] = {
    "vibration": {
        "accel_rms_ms2": {"warn": 3.0, "fail": 6.0},     # AC RMS of the raw accelerometer, worst axis
        "vibe_level_ms2": {"warn": 30.0, "fail": 60.0},  # autopilot vibration level, worst axis (ArduPilot VIBE)
        "clip_count": {"warn": 1.0, "fail": 100.0},      # accelerometer clipping events in flight
    },
    "estimator": {
        "innovation_ratio": {"warn": 0.5, "fail": 1.0},  # 1.0 is the point where the EKF rejects the measurement
        "seconds_above_fail": {"warn": 0.5, "fail": 2.0},
        "lane_switches": {"warn": 1.0, "fail": 3.0},
        "ekf_failsafes": {"warn": 1.0, "fail": 1.0},
        "position_lost_s": {"warn": 0.5, "fail": 2.0},
    },
    "battery": {},   # filled in from the battery profile and the cell count
    "tracking": {
        "roll_rmse_deg": {"warn": 3.0, "fail": 6.0},
        "pitch_rmse_deg": {"warn": 3.0, "fail": 6.0},
        "yaw_rmse_deg": {"warn": 5.0, "fail": 10.0},
        "alt_rmse_m": {"warn": 0.5, "fail": 1.5},
    },
    "landing": {
        "cep50_cm": {"warn": 100.0, "fail": 300.0},
        "touchdown_speed_ms": {"warn": 1.0, "fail": 2.0},
    },
    "companion": {
        "sync_jitter_ms": {"warn": 20.0, "fail": 100.0},
        "latency_p95_ms": {"warn": 150.0, "fail": 400.0},
        "dropped_frame_pct": {"warn": 2.0, "fail": 10.0},
    },
}
LOWER_IS_WORSE = {"min_cell_v"}
# The battery limits come from the battery profile (BatteryProfile.thresholds), so the table above
# has no names for them. These are the names an override file may use.
BATTERY_METRICS = ("pack_ir_mohm", "sag_v", "min_cell_v", "usage_pct")
LEVELS = ("warn", "fail")


def load_thresholds(path: str | Path | None) -> dict:
    """The default thresholds, with any values from ``path`` (YAML or JSON) laid over them."""
    thresholds = copy.deepcopy(DEFAULT_THRESHOLDS)
    if not path:
        return thresholds
    path = Path(path)
    text = path.read_text(encoding="utf-8")
    data = json.loads(text) if path.suffix.lower() == ".json" else yaml.safe_load(text)
    if not isinstance(data, dict):
        raise ValueError(f"thresholds file {path.name} must hold one mapping")
    # A name this tool does not know was ignored before, so a misspelled override left the
    # looser default in force and the flight could pass a limit its owner believed was stricter.
    # Every name and every value is checked, and the file is refused as a whole.
    for subsystem, metrics in data.items():
        if subsystem not in DEFAULT_THRESHOLDS:
            raise ValueError(f"thresholds file {path.name}: unknown subsystem {subsystem!r}, choose from "
                             f"{', '.join(DEFAULT_THRESHOLDS)}")
        if not isinstance(metrics, dict):
            raise ValueError(f"thresholds for {subsystem!r} must be a mapping")
        known = BATTERY_METRICS if subsystem == "battery" else tuple(DEFAULT_THRESHOLDS[subsystem])
        for metric, levels in metrics.items():
            if metric not in known:
                raise ValueError(f"thresholds file {path.name}: unknown {subsystem} metric {metric!r}, choose from "
                                 f"{', '.join(known)}")
            if not isinstance(levels, dict) or not levels:
                raise ValueError(f"thresholds for {subsystem}.{metric} must be a mapping with warn and/or fail")
            slot = thresholds[subsystem].setdefault(metric, {})
            for level, value in levels.items():
                if level not in LEVELS:
                    raise ValueError(f"thresholds for {subsystem}.{metric}: unknown level {level!r}, use warn or fail")
                if isinstance(value, bool) or not isinstance(value, (int, float)):
                    raise ValueError(f"thresholds for {subsystem}.{metric}.{level} must be a number, got {value!r}")
                try:
                    number = float(value)
                except OverflowError:
                    number = math.inf
                if not math.isfinite(number):     # a limit that is not a finite number can never grade a value
                    raise ValueError(f"thresholds for {subsystem}.{metric}.{level} must be a finite number, "
                                     f"got {value!r}")
                slot[level] = number
    return thresholds
