"""PX4 ULog (.ulg) reader built on pyulog."""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from pyulog import ULog

from ..guards import log_text
from .model import Event, FlightLog, interp

# vehicle_status.nav_state values (PX4 main line).
NAV_STATES = {
    0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "AUTO_MISSION", 4: "AUTO_LOITER", 5: "AUTO_RTL",
    10: "ACRO", 12: "DESCEND", 13: "TERMINATION", 14: "OFFBOARD", 15: "STAB", 17: "AUTO_TAKEOFF",
    18: "AUTO_LAND", 19: "AUTO_FOLLOW_TARGET", 20: "AUTO_PRECLAND", 21: "ORBIT", 22: "AUTO_VTOL_TAKEOFF",
}
ARMING_STATE_ARMED = 2


def _topic(ulog: ULog, name: str, multi_id: int = 0):
    for data in ulog.data_list:
        if data.name == name and data.multi_id == multi_id:
            return data.data
    return None


def _seconds(data) -> np.ndarray:
    return np.asarray(data["timestamp"], dtype=float) / 1e6


def _col(data, name, default=np.nan) -> np.ndarray:
    if name in data:
        return np.asarray(data[name], dtype=float)
    return np.full(len(data["timestamp"]), default, dtype=float)


def quat_to_euler_deg(q0, q1, q2, q3):
    """Hamilton quaternion (w, x, y, z) to roll, pitch, yaw in degrees (aerospace 3-2-1 order)."""
    roll = np.arctan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2))
    pitch = np.arcsin(np.clip(2.0 * (q0 * q2 - q3 * q1), -1.0, 1.0))
    yaw = np.arctan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)


def _edges(log: FlightLog, t: np.ndarray, flag: np.ndarray, on: str, off: str, detail: str) -> None:
    """Add an event at every change of a boolean signal. The first sample only counts when it is true."""
    flag = flag.astype(bool)
    for i in range(len(flag)):
        if i == 0:
            if flag[0]:
                log.events.append(Event(float(t[0]), on, detail))
        elif flag[i] != flag[i - 1]:
            log.events.append(Event(float(t[i]), on if flag[i] else off, detail))


def load(path: str | Path) -> FlightLog:
    """Read a ULog file into a FlightLog. Topics that are not logged are skipped."""
    path = Path(path)
    ulog = ULog(str(path))
    log = FlightLog(path=str(path), autopilot="px4")
    info = ulog.msg_info_dict
    # Every string from the file is reduced to printable ASCII: a hostile sys_name could otherwise
    # carry terminal escape sequences into the printed scorecard.
    log.firmware = " ".join(log_text(info[k]) for k in ("sys_name", "ver_sw_release_str", "ver_sw")
                            if k in info).strip() or "PX4"
    s = log.streams

    imu = _topic(ulog, "sensor_combined")
    if imu is not None:
        s["imu0"] = {"t": _seconds(imu)}
        for axis, i in (("x", 0), ("y", 1), ("z", 2)):
            s["imu0"][f"a{axis}"] = _col(imu, f"accelerometer_m_s2[{i}]")
            s["imu0"][f"g{axis}"] = _col(imu, f"gyro_rad[{i}]")

    for inst in range(4):
        status = _topic(ulog, "vehicle_imu_status", inst)
        if status is None:
            continue
        clip = sum(_col(status, f"accel_clipping[{i}]", 0.0) for i in range(3))
        metric = _col(status, "accel_vibration_metric", np.nan)
        s[f"vibe{inst}"] = {"t": _seconds(status), "x": metric, "y": metric, "z": metric, "clip": clip}

    att = _topic(ulog, "vehicle_attitude")
    if att is not None:
        t = _seconds(att)
        roll, pitch, yaw = quat_to_euler_deg(*(_col(att, f"q[{i}]") for i in range(4)))
        des = {"roll": np.full(len(t), np.nan), "pitch": np.full(len(t), np.nan), "yaw": np.full(len(t), np.nan)}
        sp = _topic(ulog, "vehicle_attitude_setpoint")
        if sp is not None:
            ts = _seconds(sp)
            if "q_d[0]" in sp:
                d_roll, d_pitch, d_yaw = quat_to_euler_deg(*(_col(sp, f"q_d[{i}]") for i in range(4)))
            else:
                d_roll, d_pitch, d_yaw = (np.degrees(_col(sp, k)) for k in ("roll_body", "pitch_body", "yaw_body"))
            des["roll"], des["pitch"] = interp(t, ts, d_roll), interp(t, ts, d_pitch)
            # Yaw wraps, so interpolate its sine and cosine.
            ys, yc = interp(t, ts, np.sin(np.radians(d_yaw))), interp(t, ts, np.cos(np.radians(d_yaw)))
            des["yaw"] = np.degrees(np.arctan2(ys, yc))
        s["att"] = {"t": t, "roll": roll, "pitch": pitch, "yaw": yaw, "des_roll": des["roll"],
                    "des_pitch": des["pitch"], "des_yaw": des["yaw"]}

    lpos = _topic(ulog, "vehicle_local_position")
    if lpos is not None:
        t = _seconds(lpos)
        s["local"] = {"t": t, "n": _col(lpos, "x"), "e": _col(lpos, "y"), "d": _col(lpos, "z"),
                      "vn": _col(lpos, "vx"), "ve": _col(lpos, "vy"), "vd": _col(lpos, "vz")}
        des_alt = np.full(len(t), np.nan)
        sp = _topic(ulog, "vehicle_local_position_setpoint")
        if sp is not None:
            des_alt = -interp(t, _seconds(sp), _col(sp, "z"))
        s["alt"] = {"t": t, "alt": -_col(lpos, "z"), "des_alt": des_alt, "crt": -_col(lpos, "vz"),
                    "des_crt": np.full(len(t), np.nan), "thr": np.full(len(t), np.nan)}
        if "ref_lat" in lpos and len(t):
            log.home = (float(lpos["ref_lat"][0]), float(lpos["ref_lon"][0]), float(_col(lpos, "ref_alt", 0.0)[0]))

    gpos = _topic(ulog, "vehicle_global_position")
    if gpos is not None:
        t = _seconds(gpos)
        alt = _col(gpos, "alt")
        s["pos"] = {"t": t, "lat": _col(gpos, "lat"), "lon": _col(gpos, "lon"), "alt": alt,
                    "rel_alt": alt - (log.home[2] if log.home else alt[0] if len(alt) else 0.0)}

    batt = _topic(ulog, "battery_status")
    if batt is not None:
        t = _seconds(batt)
        volt = _col(batt, "voltage_v") if "voltage_v" in batt else _col(batt, "voltage_filtered_v")
        s["batt"] = {"t": t, "volt": volt, "curr": _col(batt, "current_a"), "mah": _col(batt, "discharged_mah"),
                     "res": np.full(len(t), np.nan), "volt_rest": np.full(len(t), np.nan)}
        if "cell_count" in batt and len(t):
            log.params.setdefault("FTM_CELL_COUNT", float(batt["cell_count"][0]))

    _load_baro(ulog, log)
    _load_estimator(ulog, log)

    gps = _topic(ulog, "sensor_gps") or _topic(ulog, "vehicle_gps_position")
    if gps is not None:
        t = _seconds(gps)
        if "latitude_deg" in gps:
            lat, lon, alt = _col(gps, "latitude_deg"), _col(gps, "longitude_deg"), _col(gps, "altitude_msl_m")
        else:
            lat, lon, alt = _col(gps, "lat") / 1e7, _col(gps, "lon") / 1e7, _col(gps, "alt") / 1e3
        s["gps"] = {"t": t, "status": _col(gps, "fix_type"), "nsats": _col(gps, "satellites_used"),
                    "hdop": _col(gps, "hdop"), "lat": lat, "lon": lon, "alt": alt, "spd": _col(gps, "vel_m_s")}

    target = _topic(ulog, "landing_target_pose")
    if target is not None:
        t = _seconds(target)
        if "x_abs" in target:
            valid = _col(target, "abs_pos_valid", 1.0)
            # Absolute target position in the local frame: turn it into an offset from the vehicle.
            x, y = _col(target, "x_abs"), _col(target, "y_abs")
            if "local" in s:
                x = x - interp(t, s["local"]["t"], s["local"]["n"])
                y = y - interp(t, s["local"]["t"], s["local"]["e"])
        else:
            valid, x, y = _col(target, "rel_pos_valid", 1.0), _col(target, "x_rel"), _col(target, "y_rel")
        s["land_target"] = {"t": t, "x": x, "y": y, "valid": valid}

    status = _topic(ulog, "vehicle_status")
    if status is not None:
        t = _seconds(status)
        _edges(log, t, _col(status, "arming_state", 0.0) == ARMING_STATE_ARMED, "arm", "disarm", "vehicle_status")
        nav = _col(status, "nav_state", -1.0)
        for i in range(len(nav)):
            if i == 0 or nav[i] != nav[i - 1]:
                log.events.append(Event(float(t[i]), "mode", NAV_STATES.get(int(nav[i]), str(int(nav[i]))), nav[i]))
        if "failsafe" in status:
            _edges(log, t, _col(status, "failsafe", 0.0) > 0, "failsafe", "failsafe_clear", "vehicle_status.failsafe")

    landed = _topic(ulog, "vehicle_land_detected")
    if landed is not None:
        flag = _col(landed, "landed", 1.0) > 0
        t = _seconds(landed)
        for i in range(1, len(flag)):
            if flag[i] != flag[i - 1]:
                log.events.append(Event(float(t[i]), "land" if flag[i] else "takeoff", "vehicle_land_detected"))

    damaged = 0
    for name, value in ulog.initial_parameters.items():
        number = _param_value(value)
        if number is None:
            damaged += 1
        else:
            log.params[log_text(name)] = number
    for timestamp, name, value in ulog.changed_parameters:
        number = _param_value(value)
        if number is None:
            damaged += 1
            continue
        log.param_changes.append((timestamp / 1e6, log_text(name), number))
        log.params[log_text(name)] = number
    if damaged:
        log.notes.append(f"{damaged} parameter record(s) had no numeric value and were skipped")
    for message in ulog.logged_messages:
        log.events.append(Event(message.timestamp / 1e6, "text", log_text(message.message)))
    log.events.sort(key=lambda e: e.t)
    return log


def _param_value(value) -> float | None:
    """A parameter value as a finite float, or None. One damaged record must not lose the whole log."""
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


# International Standard Atmosphere, the model PX4 uses to turn pressure into altitude.
_ISA_T0_K, _ISA_LAPSE_K_PER_M, _ISA_EXPONENT, _ISA_P0_PA = 288.15, 0.0065, 0.190263, 101325.0


def _isa_altitude(press: np.ndarray) -> np.ndarray:
    with np.errstate(invalid="ignore", divide="ignore"):
        ratio = np.where(press > 0, press / _ISA_P0_PA, np.nan)
        return (_ISA_T0_K / _ISA_LAPSE_K_PER_M) * (1.0 - np.power(ratio, _ISA_EXPONENT))


def pressure_altitude(press_pa: np.ndarray, ref_pa: float) -> np.ndarray:
    """Height in metres above the level where the pressure is ``ref_pa``.

    Both pressures become ISA altitudes above mean sea level first and the difference is taken
    after, so the result is right at any field elevation, not just near sea level.
    """
    press = np.asarray(press_pa, dtype=float)
    if not (math.isfinite(ref_pa) and ref_pa > 0):
        return np.full(len(press), np.nan)
    return _isa_altitude(press) - float(_isa_altitude(np.array([ref_pa]))[0])


def _load_baro(ulog: ULog, log: FlightLog) -> None:
    """One ``baro<N>`` stream per ``sensor_baro`` instance.

    Every instance is kept under its own multi ID. Each altitude is measured from that sensor's
    first valid pressure, as ArduPilot measures BARO.Alt from each sensor's ground reading, so two
    healthy sensors start near zero and only a change in their difference means something.
    """
    for inst in range(4):
        baro = _topic(ulog, "sensor_baro", inst)
        if baro is None:
            continue
        t, press = _seconds(baro), _col(baro, "pressure")
        valid = press[np.isfinite(press) & (press > 0)]
        ref = float(valid[0]) if len(valid) else math.nan
        errors = _col(baro, "error_count", np.nan)
        healthy = np.where(np.isnan(errors), np.nan, (errors == 0).astype(float))
        log.streams[f"baro{inst}"] = {"t": t, "alt": pressure_altitude(press, ref), "press": press,
                                      "temp": _col(baro, "temperature"), "healthy": healthy}


def _load_estimator(ulog: ULog, log: FlightLog) -> None:
    """Innovation test ratios of the primary EKF2 instance, and its lane switches."""
    selector = _topic(ulog, "estimator_selector_status")
    primary_t = primary = None
    if selector is not None and "primary_instance" in selector:
        primary_t, primary = _seconds(selector), _col(selector, "primary_instance", 0.0)
        for i in range(1, len(primary)):
            if primary[i] != primary[i - 1]:
                log.events.append(Event(float(primary_t[i]), "lane_switch",
                                        f"instance {int(primary[i - 1])} to {int(primary[i])}", primary[i]))

    def lane_filter(t: np.ndarray, inst: int) -> np.ndarray:
        if primary is None:
            return np.full(len(t), inst == 0)
        index = np.clip(np.searchsorted(primary_t, t, side="right") - 1, 0, len(primary) - 1)
        return primary[index] == inst

    parts = []
    for inst in range(4):
        status = _topic(ulog, "estimator_status", inst)
        ratios = _topic(ulog, "estimator_innovation_test_ratios", inst)
        if status is not None and "vel_test_ratio" in status:
            t = _seconds(status)
            cols = [_col(status, f"{k}_test_ratio") for k in ("vel", "pos", "hgt", "mag")]
            source = "estimator_status"
        elif ratios is not None:
            t = _seconds(ratios)
            vel = np.fmax(_col(ratios, "gps_hvel[0]"), _col(ratios, "gps_vvel"))
            pos = _col(ratios, "gps_hpos[0]")
            hgt = np.fmax(_col(ratios, "baro_vpos"), _col(ratios, "gps_vpos"))
            mag = np.fmax(np.fmax(_col(ratios, "mag_field[0]"), _col(ratios, "mag_field[1]")),
                          np.fmax(_col(ratios, "mag_field[2]"), _col(ratios, "heading")))
            cols = [vel, pos, hgt, mag]
            source = "estimator_innovation_test_ratios"
        else:
            continue
        keep = lane_filter(t, inst)
        if keep.any():
            parts.append((t[keep], [c[keep] for c in cols], np.full(int(keep.sum()), float(inst))))
    if not parts:
        return
    t = np.concatenate([p[0] for p in parts])
    order = np.argsort(t, kind="stable")
    stream = {"t": t[order]}
    for i, name in enumerate(("vel", "pos", "hgt", "mag")):
        stream[name] = np.concatenate([p[1][i] for p in parts])[order]
    stream["primary"] = np.concatenate([p[2] for p in parts])[order]
    log.streams["ekf"] = stream
    log.notes.append(f"estimator: EKF2 ({source})")
