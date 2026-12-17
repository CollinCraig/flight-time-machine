"""Synthetic two-barometer flights shaped like a reference SITL flight, for the Flight Review tests.

The reference log is not in the repository. These writers rebuild its
shape from the measurements in it: 10 Hz barometers from 4.54 s to 154.94 s (1,505 samples per
sensor), a ground pressure calibration at 20.04 s that moves the difference by about 0.2 m,
arming at 43.34 s, a climb to 24 m, a hover, a descent from 130 s and disarming at 151.87 s.
Barometer 1 then climbs about 0.37 m against barometer 0 from 96.5 s over about 6.8 s and keeps
the offset until landing. GPS altitude (5 Hz) follows the true altitude.

Noise comes from a seeded generator, so every file is the same on every run.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field, replace
from pathlib import Path

from dataflash import US, DataFlash

from flight_time_machine.ingest.ulog_writer import ULogWriter

FIELD_ELEVATION_M = 584.0
SEA_LEVEL_PA = 101325.0


@dataclass(frozen=True)
class BaroFlight:
    """What to put in a synthetic flight. The defaults are the reference flight's shape."""

    t_first: float = 4.5399
    samples: int = 1505
    rate_hz: float = 10.004
    t_calibration: float | None = 20.0395
    calibration_jump_m: float = -0.19        # change in (baro1 - baro0) at the calibration
    pre_offset_m: float = 0.05               # (baro1 - baro0) before the calibration
    t_arm: float | None = 43.3368
    t_disarm: float | None = 151.8717
    noise_m: float = 0.12                    # per sensor, so the difference spreads about 0.17 m
    ids: tuple[int, ...] = (0, 1)
    primary: int | None = 0
    drift_instance: int | None = 1
    drift_onset: float = 96.54
    drift_ramp_s: float = 6.8
    drift_shift_m: float = 0.37
    drift_return_t: float | None = None      # the offset ramps back to zero from here (not persistent)
    glitch: tuple[float, float, float] | None = None   # (start, length s, metres) on drift_instance
    unhealthy: tuple[float, float] | None = None       # H=0 and garbage altitude in this time range
    gps: bool = True
    with_instance_column: bool = True
    seed: int = 2026
    extra: dict = field(default_factory=dict)

    def times(self) -> list[float]:
        return [self.t_first + i / self.rate_hz for i in range(self.samples)]


CLEAN = BaroFlight(drift_instance=None)
DRIFT_REFERENCE = BaroFlight()


def true_altitude(t: float) -> float:
    """Climb 48 to 58 s to 24 m, hover, descend 130 to 150 s."""
    if t < 48.0:
        return 0.0
    if t < 58.0:
        return 24.0 * (t - 48.0) / 10.0
    if t < 130.0:
        return 24.0
    if t < 150.0:
        return 24.0 * (150.0 - t) / 20.0
    return 0.0


def drift_offset(spec: BaroFlight, t: float) -> float:
    if spec.drift_instance is None or t < spec.drift_onset:
        return 0.0
    ramp = spec.drift_ramp_s
    level = spec.drift_shift_m if ramp <= 0 else spec.drift_shift_m * min(1.0, (t - spec.drift_onset) / ramp)
    if spec.drift_return_t is not None and t >= spec.drift_return_t:
        back = 1.0 if ramp <= 0 else min(1.0, (t - spec.drift_return_t) / ramp)
        level *= 1.0 - back
    return level


def sensor_altitudes(spec: BaroFlight) -> dict[int, list[tuple[float, float, bool]]]:
    """(t, altitude, healthy) per sensor ID."""
    rng = random.Random(spec.seed)
    out: dict[int, list] = {sid: [] for sid in spec.ids}
    for t in spec.times():
        truth = true_altitude(t)
        calibrated = spec.t_calibration is None or t >= spec.t_calibration
        for k, sid in enumerate(spec.ids):
            alt = truth + rng.gauss(0.0, spec.noise_m)
            if k > 0:      # every other sensor carries the inter-sensor offset of the real log
                alt += spec.pre_offset_m + (spec.calibration_jump_m if calibrated else 0.0)
            if sid == spec.drift_instance:
                alt += drift_offset(spec, t)
                if spec.glitch and spec.glitch[0] <= t < spec.glitch[0] + spec.glitch[1]:
                    alt += spec.glitch[2]
            healthy = True
            if spec.unhealthy and k > 0 and spec.unhealthy[0] <= t < spec.unhealthy[1]:
                alt, healthy = 500.0, False
            out[sid].append((t, alt, healthy))
    return out


def _pressure(alt_amsl: float) -> float:
    return SEA_LEVEL_PA * (1.0 - 0.0065 * alt_amsl / 288.15) ** (1.0 / 0.190263)


def write_dataflash(path: str | Path, spec: BaroFlight = DRIFT_REFERENCE) -> Path:
    df = DataFlash()
    df.define(0x81, "PARM", "QNff", "TimeUS,Name,Value,Default")
    df.define(0x82, "ARM", "QB", "TimeUS,ArmState")
    df.define(0x85, "MSG", "QZ", "TimeUS,Message")
    df.define(0x88, "GPS", "QBBfLLff", "TimeUS,Status,NSats,HDop,Lat,Lng,Alt,Spd")
    if spec.with_instance_column:
        df.define(0x89, "BARO", "QBfffB", "TimeUS,I,Alt,Press,Temp,H")
    else:
        df.define(0x89, "BARO", "Qfff", "TimeUS,Alt,Press,Temp")
    df.add("MSG", int(spec.t_first * US), "ArduCopter V4.7.2 (synthetic)")
    if spec.primary is not None:
        df.add("PARM", int(spec.t_first * US), "BARO_PRIMARY", float(spec.primary), 0.0)
    df.add("PARM", int(spec.t_first * US), "BARO1_GND_PRESS", 94502.8, 0.0)
    for name, value in spec.extra.items():
        df.add("PARM", int(spec.t_first * US), name, float(value), 0.0)

    rows = []
    for sid, samples in sensor_altitudes(spec).items():
        for t, alt, healthy in samples:
            rows.append((t, 0, sid, alt, healthy))
    if spec.gps:
        for i in range(int((spec.times()[-1] - spec.t_first) * 5.0)):
            t = spec.t_first + 0.003 + i / 5.0
            rows.append((t, 1, 0, true_altitude(t), True))
    if spec.t_calibration is not None:
        rows.append((spec.t_calibration, 2, 0, 0.0, True))
    if spec.t_arm is not None:
        rows.append((spec.t_arm, 3, 1, 0.0, True))
    if spec.t_disarm is not None:
        rows.append((spec.t_disarm, 3, 0, 0.0, True))
    for t, kind, sid, alt, healthy in sorted(rows, key=lambda r: (r[0], r[1], r[2])):
        us = int(round(t * US))
        if kind == 0:
            press = _pressure(FIELD_ELEVATION_M + alt)
            if spec.with_instance_column:
                df.add("BARO", us, sid, alt, press, 25.0, 1 if healthy else 0)
            else:
                df.add("BARO", us, alt, press, 25.0)
        elif kind == 1:
            status = 6 if t >= 41.6 else 1
            df.add("GPS", us, status, 14, 0.7, 0, 0, FIELD_ELEVATION_M + alt, 0.0)
        elif kind == 2:
            df.add("PARM", us, "BARO1_GND_PRESS", 101324.4, 0.0)
        else:
            df.add("ARM", us, sid)
    return df.save(path)


def write_ulog(path: str | Path, spec: BaroFlight = DRIFT_REFERENCE) -> Path:
    """The same flight as a PX4 ULog: one ``sensor_baro`` topic per sensor ID, pressures from the altitudes."""
    writer = ULogWriter(sys_name="PX4", ver_sw="synthetic")
    topics = {sid: writer.add_topic("sensor_baro", [("uint32_t", "device_id"), ("float", "pressure"),
                                                    ("float", "temperature"), ("uint32_t", "error_count")],
                                    multi_id=sid) for sid in spec.ids}
    status = writer.add_topic("vehicle_status", [("uint8_t", "arming_state"), ("uint8_t", "nav_state")])
    gps = writer.add_topic("sensor_gps", [("double", "latitude_deg"), ("double", "longitude_deg"),
                                          ("double", "altitude_msl_m"), ("uint8_t", "fix_type")])
    for sid, samples in sensor_altitudes(replace(spec, t_calibration=None, calibration_jump_m=0.0)).items():
        for t, alt, healthy in samples:
            writer.log(topics[sid], int(round(t * US)), 1000 + sid, _pressure(FIELD_ELEVATION_M + alt), 25.0,
                       0 if healthy else 1)
    end = spec.times()[-1]
    for i in range(int((end - spec.t_first) * 2.0)):
        t = spec.t_first + i / 2.0
        armed = spec.t_arm is not None and spec.t_arm <= t < (spec.t_disarm or math.inf)
        writer.log(status, int(round(t * US)), 2 if armed else 1, 3)
    if spec.gps:
        for i in range(int((end - spec.t_first) * 5.0)):
            t = spec.t_first + 0.003 + i / 5.0
            writer.log(gps, int(round(t * US)), 47.0, 8.0, FIELD_ELEVATION_M + true_altitude(t), 3)
    return writer.write(path)
