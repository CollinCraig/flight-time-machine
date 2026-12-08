"""Deterministic synthetic flights for the tests.

``write_px4_flight`` builds a complete PX4 ULog with known ground truth (vibration lines,
pack resistance, a compass innovation spike, a touchdown offset), so the tests can check
the numbers the analysis reports, not just that it runs.
"""
from __future__ import annotations

import json
import math
import random
from pathlib import Path

from flight_time_machine.ingest.ulog_writer import ULogWriter

TRUTH = {
    "t_arm": 5.0, "t_takeoff": 7.0, "t_disarm": 72.0, "cruise_alt_m": 10.0,
    "vibration_hz": {"x": 55.0, "z": 90.0}, "vibration_amp": {"x": 0.5, "z": 0.8},
    "pack_resistance_ohm": 0.030, "rest_voltage": 16.6, "cells": 4,
    "mag_spike_ratio": 0.7, "mag_spike_t": 40.0,
    "touchdown_north_m": 0.12, "touchdown_east_m": -0.05,
    "companion_offset_s": 1000.0, "companion_latency_ms": 42.0, "companion_dropped_frames": 3,
}
HOME = (47.397742, 8.545594, 488.0)


def _altitude(t: float) -> float:
    """Trapezoid profile: climb 7 to 12 s, cruise, descend 60 to 70 s."""
    if t < 7.0:
        return 0.0
    if t < 12.0:
        return 10.0 * (t - 7.0) / 5.0
    if t < 60.0:
        return 10.0
    if t < 70.0:
        return 10.0 * (70.0 - t) / 10.0
    return 0.0


def _target_altitude(t: float) -> float:
    return _altitude(t + 0.15)   # the setpoint leads the vehicle slightly


def _north(t: float) -> float:
    if t < 15.0:
        return 0.0
    if t < 25.0:
        return 20.0 * (t - 15.0) / 10.0
    if t < 40.0:
        return 20.0
    if t < 55.0:
        return 20.0 - (20.0 - TRUTH["touchdown_north_m"]) * (t - 40.0) / 15.0
    return TRUTH["touchdown_north_m"]


def _east(t: float) -> float:
    return TRUTH["touchdown_east_m"] * min(1.0, max(0.0, (t - 40.0) / 15.0))


def _quat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> tuple[float, float, float, float]:
    r, p, y = (math.radians(v) / 2.0 for v in (roll_deg, pitch_deg, yaw_deg))
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def write_px4_flight(path: str | Path, with_lane_switch: bool = False) -> Path:
    rng = random.Random(20240607)
    writer = ULogWriter(sys_name="PX4", ver_sw="0123456789abcdef")
    writer.params.update({"BAT1_N_CELLS": 4, "MPC_XY_CRUISE": 5.0, "MPC_Z_VEL_MAX_UP": 3.0})

    imu = writer.add_topic("sensor_combined", [("float", "gyro_rad", 3), ("float", "accelerometer_m_s2", 3)])
    imu_status = writer.add_topic("vehicle_imu_status", [("uint32_t", "accel_clipping", 3),
                                                         ("float", "accel_vibration_metric")])
    attitude = writer.add_topic("vehicle_attitude", [("float", "q", 4)])
    attitude_sp = writer.add_topic("vehicle_attitude_setpoint", [("float", "q_d", 4)])
    local = writer.add_topic("vehicle_local_position", [
        ("double", "ref_lat"), ("double", "ref_lon"), ("float", "x"), ("float", "y"), ("float", "z"),
        ("float", "vx"), ("float", "vy"), ("float", "vz"), ("float", "ref_alt")])
    local_sp = writer.add_topic("vehicle_local_position_setpoint", [("float", "x"), ("float", "y"), ("float", "z")])
    global_pos = writer.add_topic("vehicle_global_position", [("double", "lat"), ("double", "lon"), ("float", "alt")])
    battery = writer.add_topic("battery_status", [("float", "voltage_v"), ("float", "current_a"),
                                                  ("float", "discharged_mah"), ("uint8_t", "cell_count")])
    estimator = writer.add_topic("estimator_status", [("float", "vel_test_ratio"), ("float", "pos_test_ratio"),
                                                      ("float", "hgt_test_ratio"), ("float", "mag_test_ratio")])
    estimator_1 = writer.add_topic("estimator_status", [("float", "vel_test_ratio"), ("float", "pos_test_ratio"),
                                                        ("float", "hgt_test_ratio"), ("float", "mag_test_ratio")],
                                   multi_id=1) if with_lane_switch else None
    selector = writer.add_topic("estimator_selector_status", [("uint8_t", "primary_instance")])
    gps = writer.add_topic("sensor_gps", [("double", "latitude_deg"), ("double", "longitude_deg"),
                                          ("double", "altitude_msl_m"), ("float", "hdop"), ("float", "vel_m_s"),
                                          ("uint8_t", "fix_type"), ("uint8_t", "satellites_used")])
    target = writer.add_topic("landing_target_pose", [("float", "x_rel"), ("float", "y_rel"),
                                                      ("bool", "rel_pos_valid")])
    status = writer.add_topic("vehicle_status", [("uint8_t", "arming_state"), ("uint8_t", "nav_state"),
                                                 ("bool", "failsafe")])
    landed = writer.add_topic("vehicle_land_detected", [("bool", "landed")])

    lat_per_m = 1.0 / 111320.0
    lon_per_m = 1.0 / (111320.0 * math.cos(math.radians(HOME[0])))
    end_s, mah = 74.0, 0.0

    for i in range(int(end_s * 250)):                      # 250 Hz IMU
        t = i / 250.0
        flying = TRUTH["t_takeoff"] <= t < 70.0
        ax = ay = 0.0
        az = -9.80665
        if flying:
            ax += TRUTH["vibration_amp"]["x"] * math.sin(2.0 * math.pi * TRUTH["vibration_hz"]["x"] * t)
            az += TRUTH["vibration_amp"]["z"] * math.sin(2.0 * math.pi * TRUTH["vibration_hz"]["z"] * t)
        noise = [rng.gauss(0.0, 0.02) for _ in range(6)]
        writer.log(imu, int(t * 1e6), [noise[0] * 0.1, noise[1] * 0.1, noise[2] * 0.1],
                   [ax + noise[3], ay + noise[4], az + noise[5]])

    for i in range(int(end_s * 50)):                       # 50 Hz attitude and position
        t = i / 50.0
        us = int(t * 1e6)
        flying = TRUTH["t_takeoff"] <= t < 70.0
        roll_sp = 4.0 * math.sin(0.5 * t) if flying else 0.0
        pitch_sp = 3.0 * math.sin(0.33 * t) if flying else 0.0
        roll = roll_sp + (0.5 * math.sin(2.1 * t) if flying else 0.0)       # 0.5 deg peak tracking error
        pitch = pitch_sp + (0.4 * math.sin(1.7 * t) if flying else 0.0)
        writer.log(attitude, us, list(_quat(roll, pitch, 30.0 + (1.0 if flying else 0.0))))
        writer.log(attitude_sp, us, list(_quat(roll_sp, pitch_sp, 30.0)))
        alt, alt_next = _altitude(t), _altitude(t + 0.02)
        north, east = _north(t), _east(t)
        writer.log(local, us, HOME[0], HOME[1], north, east, -alt, (_north(t + 0.02) - north) / 0.02,
                   (_east(t + 0.02) - east) / 0.02, -(alt_next - alt) / 0.02, HOME[2])
        writer.log(local_sp, us, north, east, -_target_altitude(t))

    for i in range(int(end_s * 10)):                       # 10 Hz
        t = i / 10.0
        us = int(t * 1e6)
        flying = TRUTH["t_takeoff"] <= t < 70.0
        north, east, alt = _north(t), _east(t), _altitude(t)
        writer.log(global_pos, us, HOME[0] + north * lat_per_m, HOME[1] + east * lon_per_m, HOME[2] + alt)
        current = 0.6 if not flying else 18.0 + 6.0 * math.sin(0.8 * t) + (8.0 if 15.0 <= t < 25.0 else 0.0)
        mah += current * 0.1 / 3.6
        volt = TRUTH["rest_voltage"] - TRUTH["pack_resistance_ohm"] * current - 0.0004 * mah
        writer.log(battery, us, volt, current, mah, TRUTH["cells"])
        spike = TRUTH["mag_spike_ratio"] if abs(t - TRUTH["mag_spike_t"]) < 0.25 else 0.0
        ratios = [0.05 + 0.02 * math.sin(t), 0.04, 0.03, max(0.08, spike)]
        writer.log(estimator, us, *ratios)
        if estimator_1 is not None:
            writer.log(estimator_1, us, 0.06, 0.05, 0.04, 0.09)
        writer.log(imu_status, us, [0, 0, 0], 0.9 if flying else 0.02)
        if 55.0 <= t < 70.0:
            writer.log(target, us, -north, -east, True)

    for i in range(int(end_s * 5)):                        # 5 Hz GPS
        t = i / 5.0
        north, east = _north(t), _east(t)
        writer.log(gps, int(t * 1e6), HOME[0] + north * lat_per_m, HOME[1] + east * lon_per_m,
                   HOME[2] + _altitude(t), 0.7, 0.0, 3, 14)

    for i in range(int(end_s * 2)):                        # 2 Hz status
        t = i / 2.0
        us = int(t * 1e6)
        armed = TRUTH["t_arm"] <= t < TRUTH["t_disarm"]
        nav = 4 if t < TRUTH["t_takeoff"] else 17 if t < 12.0 else 14 if t < 60.0 else 18
        writer.log(status, us, 2 if armed else 1, nav, False)
        writer.log(landed, us, not TRUTH["t_takeoff"] <= t < 70.0)
        writer.log(selector, us, 1 if with_lane_switch and t >= 30.0 else 0)

    writer.log_text(int(TRUTH["t_arm"] * 1e6), "Armed by external command")
    writer.log_text(int(TRUTH["t_takeoff"] * 1e6), "Takeoff detected")
    writer.log_text(int(70.0 * 1e6), "Landing detected")
    return writer.write(path)


def write_companion_timeline(path: str | Path) -> Path:
    """A companion log for the synthetic flight: 20 fps camera, sync pairs, landing target detections."""
    rng = random.Random(77)
    offset = TRUTH["companion_offset_s"]
    lines = []
    frame_id = 0
    dropped = {400, 401, 900}                              # three frames never arrive
    for i in range(int(72.0 * 20)):
        fc_t = 2.0 + i / 20.0
        frame_id += 1
        if frame_id in dropped:
            continue
        t = fc_t + offset + rng.uniform(-0.0004, 0.0004)
        lines.append({"t": round(t, 6), "type": "frame", "frame_id": frame_id,
                      "t_capture": round(t - TRUTH["companion_latency_ms"] / 1000.0, 6)})
        if i % 20 == 0:                                    # one clock pair per second
            lines.append({"t": round(t, 6), "type": "timesync", "fc_boot_ms": round(fc_t * 1000.0, 3)})
        if 55.0 <= fc_t < 70.0 and i % 2 == 0:
            lines.append({"t": round(t + 0.001, 6), "type": "landing_target", "x": round(-_north(fc_t), 4),
                          "y": round(-_east(fc_t), 4), "confidence": 0.93})
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    body = "\n".join(json.dumps(line) for line in lines)
    path.write_text(body + "\nthis line is not JSON and must be skipped\n", encoding="utf-8")
    return path
