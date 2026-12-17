"""ArduPilot DataFlash (.bin) reader built on pymavlink's DFReader."""
from __future__ import annotations

import contextlib
import io
import math
import os
import struct
import sys
from collections import defaultdict
from contextlib import contextmanager
from pathlib import Path

from pymavlink import DFReader, mavutil

from ..guards import log_text
from .model import DAMAGE_NOTE, Event, FlightLog, make_stream

# AP_Logger LogErrorSubsystem values that matter for a health verdict.
ERR_SUBSYSTEMS = {
    2: "RADIO", 3: "COMPASS", 5: "FAILSAFE_RADIO", 6: "FAILSAFE_BATT", 7: "FAILSAFE_GPS",
    8: "FAILSAFE_GCS", 9: "FAILSAFE_FENCE", 10: "FLIGHT_MODE", 11: "GPS", 12: "CRASH_CHECK",
    13: "FLIP", 15: "PARACHUTES", 16: "EKFCHECK", 17: "FAILSAFE_EKFINAV", 18: "BARO", 19: "CPU",
    20: "FAILSAFE_ADSB", 21: "TERRAIN", 22: "NAVIGATION", 23: "FAILSAFE_TERRAIN", 24: "EKF_PRIMARY",
    25: "THRUST_LOSS_CHECK", 26: "FAILSAFE_SENSORS", 27: "FAILSAFE_LEAK", 28: "PILOT_INPUT",
    29: "FAILSAFE_VIBE", 30: "INTERNAL_ERROR", 31: "FAILSAFE_DEADRECKON",
}
# A BARO record names its sensor in the I column. ArduPilot supports up to three; anything far above
# that is a damaged record, not a sensor.
MAX_BARO_INSTANCES = 8
EV_ARMED, EV_DISARMED, EV_LAND_COMPLETE_MAYBE, EV_LAND_COMPLETE, EV_NOT_LANDED = 10, 11, 17, 18, 28

WANTED = [
    "IMU", "IMU2", "IMU3", "VIBE", "ATT", "CTUN", "XKF1", "XKF4", "NKF1", "NKF4", "BAT", "BAT2", "CURR",
    "POS", "GPS", "MODE", "ARM", "EV", "ERR", "MSG", "PARM", "PL", "OF", "SIM", "GUIP", "CMD", "ORGN", "BARO",
]


# A damaged log is refused when more than this share of it is not valid records. pymavlink itself
# ignores up to 528 bytes of trailing garbage (a block-based log ends with up to 249 bytes of padding).
MAX_UNPARSED_FRACTION = 0.01
TRAILING_ALLOWANCE = 528


class DamagedLogError(ValueError):
    """The log cannot be read safely: a record that does not advance, or too many bytes that are not records."""


SHORT_FMT = "damaged log: a FMT record declares a message shorter than its 3-byte header"


class _Retry(Exception):
    """pymavlink skipping a record it could not decode, raised where it would call itself again."""


class _CheckedFormats(dict):
    """The reader's format table. A definition with a Length under the 3-byte header is refused as it is added.

    Every path that learns a format stores it here: the legacy indexer, the fast (Cython) indexer's
    FMT pass and ``_parse_next``. So no indexer can step by a Length under 3, whether or not the
    format string decodes. ``_parse_next`` catches errors while it adds a FMT, so the refusal is
    also kept in ``damage`` and raised again there.

    A type defined again with another name, Length or format string is kept in ``redefined``:
    the index of such a type mixes records of both layouts, so none of them is counted as valid.
    """

    damage: str | None = None

    def __init__(self, *args):
        super().__init__(*args)
        self.redefined: set[int] = set()

    def __setitem__(self, mtype, fmt):
        length = getattr(fmt, "len", None)
        if not isinstance(length, int) or length < 3:
            self.damage = SHORT_FMT
            raise DamagedLogError(SHORT_FMT)
        old = self.get(mtype)
        if old is not None and (old.name, old.len, old.format) != (fmt.name, fmt.len, fmt.format):
            self.redefined.add(mtype)
        super().__setitem__(mtype, fmt)


class _ProgressReader(DFReader.DFReader_binary):
    """``DFReader_binary`` that refuses a short FMT definition and any read that does not move forward.

    pymavlink trusts the Length a FMT record declares. A Length under the 3-byte record header
    moves the read position back onto the same record, or (legacy indexer) adds 0 to it, and the
    reader then loops forever: a 181-byte file used to hang ``ftm analyze``, ``trim``, ``diff`` and
    ``plan``, and a 185-byte one whose short type has the format "I" still hung the legacy indexer.

    pymavlink also retries after a record it cannot decode by calling ``_parse_next`` again, one
    stack frame per bad record, so a run of them ended in a RecursionError. Here every retry is a
    step of a loop that must move the read position forward.
    """

    _parsing = False

    @property
    def formats(self):
        return self._formats

    @formats.setter
    def formats(self, table):
        self._formats = table if isinstance(table, _CheckedFormats) else _CheckedFormats(table)

    def _parse_next(self):
        if self._parsing:            # pymavlink retrying after a bad record: let the loop below do it
            raise _Retry
        self._parsing = True
        try:
            while True:
                before = self.offset
                try:
                    message = super()._parse_next()
                except _Retry:
                    message = None
                    retry = True
                else:
                    retry = False
                if self._formats.damage:
                    raise DamagedLogError(self._formats.damage)
                if message is not None and message.fmt.len < 3:
                    raise DamagedLogError(SHORT_FMT)
                if (retry or message is not None) and self.offset <= before:
                    raise DamagedLogError("damaged log: a record does not move the read position forward")
                if not retry:
                    return message
        finally:
            self._parsing = False


def _open(path: Path):
    """A DataFlash reader. The file is opened as a binary log whatever its name is."""
    return _ProgressReader(str(path), zero_time_base=False)


@contextmanager
def _quiet():
    """Silence pymavlink while it reads.

    pymavlink prints one line per damaged byte, from Python and from its C indexer, and some
    of it goes to stdout. 300 KB of zero padding used to write 8 MB to stderr. The damage is
    measured from the index instead (``_unparsed_bytes``) and reported once.
    """
    sink = _Discard()
    with contextlib.redirect_stdout(sink), contextlib.redirect_stderr(sink), _stderr_fd_silenced():
        yield


class _Discard(io.TextIOBase):
    """A text stream that keeps nothing."""

    def write(self, text: str) -> int:
        return len(text)


@contextmanager
def _stderr_fd_silenced():
    """Point file descriptor 2 at the null device, for text written by compiled code."""
    try:
        sys.__stderr__.flush()
    except (AttributeError, OSError, ValueError):
        pass
    try:
        saved = os.dup(2)
    except OSError:          # no stderr at all (pythonw): nothing to silence
        yield
        return
    null = os.open(os.devnull, os.O_WRONLY)
    try:
        os.dup2(null, 2)
        yield
    finally:
        os.dup2(saved, 2)
        os.close(saved)
        os.close(null)


def _unparsed_bytes(reader) -> int:
    """Bytes of the file that are not a record pymavlink decodes.

    The index lists every record that starts with the header and a known type. A record of a
    type whose FMT Length does not match its format string never decodes (pymavlink skips it),
    a type defined twice with different layouts cannot be trusted, and a record cut off by the
    end of the file is not a record either: none of them is covered.
    """
    index, size = getattr(reader, "offsets", None), getattr(reader, "data_len", None)
    if not isinstance(index, list) or not isinstance(size, int):
        return 0          # not a pymavlink reader (a test double): nothing to measure
    redefined = getattr(reader.formats, "redefined", ())
    covered = 0
    for mtype, offsets in enumerate(index):
        fmt = reader.formats.get(mtype)
        if not offsets or fmt is None or mtype in redefined or not _decodes(fmt):
            continue
        whole = len(offsets)
        while whole and offsets[whole - 1] + fmt.len > size:     # the offsets of a type are in file order
            whole -= 1
        covered += whole * fmt.len
    return max(0, size - covered)


def _decodes(fmt) -> bool:
    """Whether a record of this format can be unpacked: its body is exactly as long as its format string."""
    try:
        return int(fmt.len) - 3 == struct.calcsize(fmt.msg_struct)
    except (struct.error, TypeError, ValueError):
        return False


def _records(reader, type=None):
    """The reader's records in order. A record that does not end after the previous one is an error.

    After a record it cannot decode, pymavlink scans on to the next record, while the index
    still points at that one: a type the analysis reads would be read twice.
    """
    last = -1
    while True:
        msg = reader.recv_match(type=type)
        if msg is None:
            return
        offset = getattr(reader, "offset", None)
        if isinstance(offset, int):
            if offset <= last:     # e.g. a record pymavlink cannot decode sent it back to one it had read
                raise DamagedLogError("damaged log: the reader went back to a record it had already read")
            last = offset
        yield msg


def _f(msg, name, default=math.nan):
    value = getattr(msg, name, None)
    if value is None:
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


_text = log_text


def load(path: str | Path) -> FlightLog:
    """Read a DataFlash log into a FlightLog. Unknown and missing message types are skipped."""
    path = Path(path)
    # Release the memory map before the next comparison, even on a parse error.
    with _reader(path) as reader:
        log = _read_flight(path, reader)
    unparsed = reader.unparsed_bytes
    if unparsed:
        log.notes.append(f"{unparsed:,} {DAMAGE_NOTE} and were skipped")
    return log


@contextmanager
def _reader(path: Path):
    """An open reader, with pymavlink silenced and a damaged file refused.

    The reader gets an ``unparsed_bytes`` attribute: the bytes that are not records. More
    than 1 percent of the file (and more than the trailing padding pymavlink tolerates) is
    an error, not a log with a few skipped bytes.
    """
    try:
        with _quiet():
            reader = _open(path)
            try:
                reader.unparsed_bytes = unparsed = _unparsed_bytes(reader)
                size = reader.data_len if isinstance(getattr(reader, "data_len", None), int) else 0
                if unparsed > max(TRAILING_ALLOWANCE, MAX_UNPARSED_FRACTION * size):
                    raise DamagedLogError(f"damaged log: {unparsed:,} of {size:,} bytes "
                                          f"({100.0 * unparsed / max(size, 1):.1f} percent) are not valid records")
                yield reader
            finally:
                close = getattr(reader, "close", None)
                if close is not None:
                    close()
    except DamagedLogError as error:
        raise DamagedLogError(f"{path.name}: {error}") from None


def _read_flight(path: Path, reader) -> FlightLog:
    log = FlightLog(path=str(path), autopilot="ardupilot")
    rows: dict[str, list] = defaultdict(list)
    seen_params: set[str] = set()
    armed = None
    ekf_kind = None  # "XKF" (EKF3) wins over "NKF" (EKF2) when both are logged

    for msg in _records(reader, WANTED):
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
        elif kind == "BARO":
            # One stream per sensor, keyed by the instance the record names. A log with one barometer
            # has no I column, so that sensor is instance 0. Health is NaN when the log has no H column.
            inst = int(_f(msg, "I", 0.0))
            if 0 <= inst < MAX_BARO_INSTANCES:
                rows[f"baro{inst}"].append((t, _f(msg, "Alt"), _f(msg, "Press"), _f(msg, "Temp"), _f(msg, "H")))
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
    for name in [n for n in rows if n.startswith("baro")]:
        s[name] = make_stream(rows[name], ("t", "alt", "press", "temp", "healthy"))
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
    the byte counts, the record types that were dropped and ``unparsed_bytes``: the bytes of
    the input that are not records, so not copied.
    """
    path, out = Path(path), Path(out)
    wanted = set(keep or WANTED) | set(FORMAT_RECORDS)
    kept = bytearray()
    dropped: dict[str, int] = defaultdict(int)
    with _reader(path) as reader:
        for msg in _records(reader):
            kind = msg.get_type()
            raw = msg.get_msgbuf()
            if kind in wanted:
                kept += raw
            else:
                dropped[_text(kind)] += len(raw)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(bytes(kept))
    return {"bytes_in": path.stat().st_size, "bytes_out": len(kept),
            "dropped": dict(sorted(dropped.items(), key=lambda item: -item[1])),
            "unparsed_bytes": int(getattr(reader, "unparsed_bytes", 0) or 0)}
