"""ArduPilot DataFlash (.bin) reader built on pymavlink's DFReader."""
from __future__ import annotations

import math
from collections import defaultdict
from contextlib import contextmanager
from pathlib import Path

from pymavlink import DFReader, mavutil

from .model import Event, FlightLog, make_stream

# AP_Logger LogErrorSubsystem values that matter for a health verdict.
ERR_SUBSYSTEMS = {
    2: "RADIO", 3: "COMPASS", 5: "FAILSAFE_RADIO", 6: "FAILSAFE_BATT", 7: "FAILSAFE_GPS",
    8: "FAILSAFE_GCS", 9: "FAILSAFE_FENCE", 10: "FLIGHT_MODE", 11: "GPS", 12: "CRASH_CHECK",
    13: "FLIP", 15: "PARACHUTES", 16: "EKFCHECK", 17: "FAILSAFE_EKFINAV", 18: "BARO", 19: "CPU",
    20: "FAILSAFE_ADSB", 21: "TERRAIN", 22: "NAVIGATION", 23: "FAILSAFE_TERRAIN", 24: "EKF_PRIMARY",
    25: "THRUST_LOSS_CHECK", 26: "FAILSAFE_SENSORS", 27: "FAILSAFE_LEAK", 28: "PILOT_INPUT",
    29: "FAILSAFE_VIBE", 30: "INTERNAL_ERROR", 31: "FAILSAFE_DEADRECKON",
}
EV_ARMED, EV_DISARMED, EV_LAND_COMPLETE_MAYBE, EV_LAND_COMPLETE, EV_NOT_LANDED = 10, 11, 17, 18, 28

WANTED = [
    "IMU", "IMU2", "IMU3", "VIBE", "ATT", "CTUN", "XKF1", "XKF4", "NKF1", "NKF4", "BAT", "BAT2", "CURR",
    "POS", "GPS", "MODE", "ARM", "EV", "ERR", "MSG", "PARM", "PL", "OF", "SIM", "GUIP", "CMD", "ORGN",
]


def _open(path: Path):
    """A DataFlash reader. The file is opened as a binary log whatever its name is."""
    return DFReader.DFReader_binary(str(path), zero_time_base=False)


def _f(msg, name, default=math.nan):
    value = getattr(msg, name, None)
    if value is None:
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _text(value) -> str:
    if isinstance(value, bytes):
        value = value.decode("ascii", "replace")
    return "".join(ch if 32 <= ord(ch) < 127 else "?" for ch in str(value)).strip()


def load(path: str | Path) -> FlightLog:
    """Read a DataFlash log into a FlightLog. Unknown and missing message types are skipped."""
    path = Path(path)
    # Release the memory map before the next comparison, even on a parse error.
    with _reader(path) as reader:
        return _read_flight(path, reader)


@contextmanager
def _reader(path: Path):
    reader = _open(path)
    try:
        yield reader
    finally:
        close = getattr(reader, "close", None)
        if close is not None:
            close()


def _read_flight(path: Path, reader) -> FlightLog:
    log = FlightLog(path=str(path), autopilot="ardupilot")
    rows: dict[str, list] = defaultdict(list)
    seen_params: set[str] = set()
    armed = None
    ekf_kind = None  # "XKF" (EKF3) wins over "NKF" (EKF2) when both are logged

    while True:
        msg = reader.recv_match(type=WANTED)
        if msg is None:
            break
        kind = msg.get_type()
        t = _f(msg, "TimeUS", 0.0) / 1e6

        if kind in ("IMU", "IMU2", "IMU3"):
            inst = int(_f(msg, "I", {"IMU": 0, "IMU2": 1, "IMU3": 2}[kind]))
            rows[f"imu{inst}"].append((t, msg.AccX, msg.AccY, msg.AccZ, msg.GyrX, msg.GyrY, msg.GyrZ))
        elif kind == "VIBE":
            if hasattr(msg, "Clip0"):  # older logs: one record carries all three clip counters
                for inst in range(3):
                    rows[f"vibe{inst}"].append((t, msg.VibeX, msg.VibeY, msg.VibeZ, _f(msg, f"Clip{inst}", 0.0)))
            else:
                inst = int(_f(msg, "IMU", 0))
                rows[f"vibe{inst}"].append((t, msg.VibeX, msg.VibeY, msg.VibeZ, _f(msg, "Clip", 0.0)))
        elif kind == "ATT":
            rows["att"].append((t, msg.Roll, msg.Pitch, msg.Yaw, msg.DesRoll, msg.DesPitch, msg.DesYaw))
        elif kind == "CTUN":
            rows["alt"].append((t, _f(msg, "Alt"), _f(msg, "DAlt"), _f(msg, "CRt"), _f(msg, "DCRt"),
                                _f(msg, "ThO")))
        elif kind in ("XKF4", "NKF4"):
            family = kind[:3]
            if ekf_kind is None or (family == "XKF" and ekf_kind == "NKF"):
                if ekf_kind != family:
                    rows["ekf_all"].clear()
                ekf_kind = family
            if family == ekf_kind:
                rows["ekf_all"].append((t, _f(msg, "C", 0.0), msg.SV, msg.SP, msg.SH, msg.SM, _f(msg, "PI", 0.0),
                                        _f(msg, "FS", 0.0), _f(msg, "TS", 0.0), _f(msg, "SS", 0.0)))
        elif kind in ("XKF1", "NKF1"):
            rows[f"local_{kind[:3]}"].append((t, _f(msg, "C", 0.0), msg.PN, msg.PE, msg.PD, msg.VN, msg.VE, msg.VD))
        elif kind in ("BAT", "BAT2", "CURR"):
            inst = int(_f(msg, "Inst", _f(msg, "Instance", _f(msg, "I", 1.0 if kind == "BAT2" else 0.0))))
            if inst == 0:
                rows["batt"].append((t, msg.Volt, _f(msg, "Curr"), _f(msg, "CurrTot"), _f(msg, "Res"),
                                     _f(msg, "VoltR")))
        elif kind == "POS":
            rows["pos"].append((t, msg.Lat, msg.Lng, msg.Alt, _f(msg, "RelHomeAlt")))
        elif kind == "GPS":
            if int(_f(msg, "I", 0.0)) == 0:
                rows["gps"].append((t, msg.Status, _f(msg, "NSats"), _f(msg, "HDop"), msg.Lat, msg.Lng, msg.Alt,
                                    _f(msg, "Spd")))
        elif kind == "PL":
            rows["land_target"].append((t, _f(msg, "pX"), _f(msg, "pY"), _f(msg, "TAcq", 1.0)))
        elif kind == "OF":
            rows["flow"].append((t, _f(msg, "Qual"), _f(msg, "flowX"), _f(msg, "flowY")))
        elif kind == "SIM":
            rows["sim"].append((t, msg.Lat, msg.Lng, msg.Alt))
        elif kind == "GUIP":
            rows["guided"].append((t, _f(msg, "pX"), _f(msg, "pY"), _f(msg, "pZ"), _f(msg, "Type", 0.0)))
        elif kind == "MODE":
            number = int(_f(msg, "ModeNum", _f(msg, "Mode", -1)))
            name = mavutil.mode_mapping_acm.get(number, str(number))
            log.events.append(Event(t, "mode", name, number))
        elif kind == "ARM":
            state = bool(int(_f(msg, "ArmState", 0)))
            if state != armed:
                log.events.append(Event(t, "arm" if state else "disarm", "ARM record"))
                armed = state
        elif kind == "EV":
            code = int(_f(msg, "Id", -1))
            if code == EV_ARMED and armed is not True:
                log.events.append(Event(t, "arm", "EV 10"))
                armed = True
            elif code == EV_DISARMED and armed is not False:
                log.events.append(Event(t, "disarm", "EV 11"))
                armed = False
            elif code == EV_LAND_COMPLETE:
                log.events.append(Event(t, "land", "LAND_COMPLETE", code))
            elif code == EV_LAND_COMPLETE_MAYBE:
                log.events.append(Event(t, "land_maybe", "LAND_COMPLETE_MAYBE", code))
            elif code == EV_NOT_LANDED:
                log.events.append(Event(t, "takeoff", "NOT_LANDED", code))
        elif kind == "ERR":
            subsystem, code = int(_f(msg, "Subsys", -1)), int(_f(msg, "ECode", 0))
            name = ERR_SUBSYSTEMS.get(subsystem, f"SUBSYS_{subsystem}")
            failsafe = name.startswith("FAILSAFE") or name in ("EKFCHECK", "CRASH_CHECK", "THRUST_LOSS_CHECK")
            if code != 0:
                log.events.append(Event(t, "failsafe" if failsafe else "error", name, code))
            elif failsafe:
                log.events.append(Event(t, "failsafe_clear", name, code))
        elif kind == "MSG":
            text = _text(msg.Message)
            log.events.append(Event(t, "text", text))
            if not log.firmware and ("Copter" in text or "Plane" in text or "Rover" in text or "Sub" in text):
                log.firmware = text
        elif kind == "PARM":
            name, value = _text(msg.Name), _f(msg, "Value")
            if name in seen_params and log.params.get(name) != value:
                log.param_changes.append((t, name, value))
            seen_params.add(name)
            log.params[name] = value
        elif kind == "CMD":
            log.mission.append({"t": t, "index": int(_f(msg, "CNum", 0)), "command": int(_f(msg, "CId", 0)),
                                "p1": _f(msg, "Prm1", 0.0), "lat": _f(msg, "Lat", 0.0), "lon": _f(msg, "Lng", 0.0),
                                "alt": _f(msg, "Alt", 0.0), "frame": int(_f(msg, "Frame", 0))})
        elif kind == "ORGN":
            if int(_f(msg, "Type", 0)) == 1 or log.home is None:
                log.home = (float(msg.Lat), float(msg.Lng), float(msg.Alt))

    s = log.streams
    for name in [n for n in rows if n.startswith("imu")]:
        s[name] = make_stream(rows[name], ("t", "ax", "ay", "az", "gx", "gy", "gz"))
    for name in [n for n in rows if n.startswith("vibe")]:
        s[name] = make_stream(rows[name], ("t", "x", "y", "z", "clip"))
    s["att"] = make_stream(rows["att"], ("t", "roll", "pitch", "yaw", "des_roll", "des_pitch", "des_yaw"))
    s["alt"] = make_stream(rows["alt"], ("t", "alt", "des_alt", "crt", "des_crt", "thr"))
    s["batt"] = make_stream(rows["batt"], ("t", "volt", "curr", "mah", "res", "volt_rest"))
    s["pos"] = make_stream(rows["pos"], ("t", "lat", "lon", "alt", "rel_alt"))
    s["gps"] = make_stream(rows["gps"], ("t", "status", "nsats", "hdop", "lat", "lon", "alt", "spd"))
    s["land_target"] = make_stream(rows["land_target"], ("t", "x", "y", "valid"))
    s["flow"] = make_stream(rows["flow"], ("t", "qual", "flow_x", "flow_y"))
    s["sim"] = make_stream(rows["sim"], ("t", "lat", "lon", "alt"))
    s["guided"] = make_stream(rows["guided"], ("t", "n", "e", "d", "type"))

    # EKF: keep the rows written by whichever core was primary at that moment.
    ekf = make_stream(rows["ekf_all"], ("t", "core", "vel", "pos", "hgt", "mag", "primary", "fs", "ts", "ss"))
    if len(ekf["t"]):
        keep = ekf["core"] == ekf["primary"]
        if not keep.any():
            keep = ekf["core"] == ekf["core"][0]
        s["ekf"] = {name: values[keep] for name, values in ekf.items()}
        log.notes.append(f"estimator: {'EKF3 (XKF4)' if ekf_kind == 'XKF' else 'EKF2 (NKF4)'}")
        primary = s["ekf"]["primary"]
        for i in range(1, len(primary)):
            if primary[i] != primary[i - 1]:
                log.events.append(Event(float(s["ekf"]["t"][i]), "lane_switch",
                                        f"core {int(primary[i - 1])} to {int(primary[i])}", float(primary[i])))
    local_rows = rows["local_XKF"] or rows["local_NKF"]
    local = make_stream(local_rows, ("t", "core", "n", "e", "d", "vn", "ve", "vd"))
    if len(local["t"]):
        keep = local["core"] == local["core"][0]
        s["local"] = {name: values[keep] for name, values in local.items() if name != "core"}

    # The units scaling is done by pymavlink (mm to m, cdeg to deg) through the FMT multipliers.
    log.events.sort(key=lambda e: e.t)
    if log.home is None and len(s["pos"]["t"]):
        log.home = (float(s["pos"]["lat"][0]), float(s["pos"]["lon"][0]), float(s["pos"]["alt"][0]))
    return log


FORMAT_RECORDS = ("FMT", "FMTU", "UNIT", "MULT")


def trim(path: str | Path, out: str | Path, keep: list[str] | None = None) -> dict:
    """Copy a DataFlash log, keeping only the record types the analysis reads.

    Records are copied byte for byte, so the result is still a normal DataFlash log; it is
    just smaller (simulator and ESC telemetry records are often most of a file). Returns
    the byte counts and the record types that were dropped.
    """
    path, out = Path(path), Path(out)
    wanted = set(keep or WANTED) | set(FORMAT_RECORDS)
    kept = bytearray()
    dropped: dict[str, int] = defaultdict(int)
    with _reader(path) as reader:
        while True:
            msg = reader.recv_match()
            if msg is None:
                break
            kind = msg.get_type()
            raw = msg.get_msgbuf()
            if kind in wanted:
                kept += raw
            else:
                dropped[kind] += len(raw)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(bytes(kept))
    return {"bytes_in": path.stat().st_size, "bytes_out": len(kept),
            "dropped": dict(sorted(dropped.items(), key=lambda item: -item[1]))}
