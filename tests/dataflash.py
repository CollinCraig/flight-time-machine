"""A minimal ArduPilot DataFlash writer for hostile and edge-case test logs.

Each record is ``A3 95 <type>`` and the packed fields. ``FMT`` records describe the types,
as an autopilot writes them, so pymavlink reads these files like real logs.
"""
from __future__ import annotations

import struct
from pathlib import Path

HEAD = b"\xa3\x95"
US = 1_000_000
_STRUCT = {"Q": "Q", "q": "q", "f": "f", "d": "d", "B": "B", "b": "b", "H": "H", "h": "h", "I": "I", "i": "i",
           "L": "i", "e": "i", "E": "I", "c": "h", "C": "H", "M": "B", "n": "4s", "N": "16s", "Z": "64s"}


def fmt_record(type_id: int, length: int, name: bytes, fmt: bytes, columns: bytes) -> bytes:
    return HEAD + bytes([0x80]) + struct.pack("<BB4s16s64s", type_id, length, name, fmt, columns)


class DataFlash:
    def __init__(self):
        self.buf = bytearray(fmt_record(0x80, 89, b"FMT", b"BBnNZ", b"Type,Length,Name,Format,Columns"))
        self.types: dict[str, tuple[int, struct.Struct]] = {}

    def define(self, type_id: int, name: str, fmt: str, columns: str) -> None:
        packer = struct.Struct("<" + "".join(_STRUCT[c] for c in fmt))
        self.types[name] = (type_id, packer)
        self.buf += fmt_record(type_id, 3 + packer.size, name.encode(), fmt.encode(), columns.encode())

    def add(self, name: str, *values) -> None:
        type_id, packer = self.types[name]
        self.buf += HEAD + bytes([type_id]) + packer.pack(*(v.encode() if isinstance(v, str) else v for v in values))

    def save(self, path: str | Path) -> Path:
        path = Path(path)
        path.write_bytes(bytes(self.buf))
        return path


def copter() -> DataFlash:
    """A writer with the record types a small copter flight needs."""
    df = DataFlash()
    df.define(0x81, "PARM", "QNff", "TimeUS,Name,Value,Default")
    df.define(0x82, "ARM", "QB", "TimeUS,ArmState")
    df.define(0x83, "CTUN", "Qfffff", "TimeUS,Alt,DAlt,CRt,DCRt,ThO")
    df.define(0x84, "GPS", "QBBfLLff", "TimeUS,Status,NSats,HDop,Lat,Lng,Alt,Spd")
    df.define(0x85, "MSG", "QZ", "TimeUS,Message")
    df.define(0x86, "IMU", "Qffffff", "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ")
    df.define(0x87, "XKF1", "QBfffffff", "TimeUS,C,Roll,PN,PE,PD,VN,VE,VD")
    return df


def zero_length_fmt(path: str | Path, length: int = 0, fmt: bytes = b"", body: bytes = b"") -> Path:
    """A FMT record that gives type 0x90 a Length under the 3-byte header, then one such record.

    With the defaults it is 181 bytes. ``fmt`` gives the type a format string and ``body`` the
    bytes after the record's header, so the record is visited by the indexers but never decodes.
    """
    data = fmt_record(0x80, 89, b"FMT", b"BBnNZ", b"Type,Length,Name,Format,Columns")
    data += fmt_record(0x90, length, b"", fmt, b"")
    data += HEAD + bytes([0x90]) + body
    path = Path(path)
    path.write_bytes(data)
    return path


def long_span(path: str | Path, span_s: float) -> Path:
    """A tiny flight whose last altitude samples arrive ``span_s`` seconds after the first ones."""
    df = copter()
    df.add("MSG", 1 * US, "ArduCopter V4.8.0-dev (test)")
    df.add("PARM", 1 * US, "SIM_GPS_DISABLE", 0.0, 0.0)
    df.add("ARM", 10 * US, 1)
    for t, alt in ((10.0, 0.0), (11.0, 5.0), (12.0, 5.0), (12.5, 5.0), (13.0, 5.0)):
        df.add("CTUN", int(t * US), alt, 5.0, 0.0, 0.0, 0.5)
        df.add("GPS", int(t * US), 0, 0, 9.9, 0, 0, 0.0, 0.0)
        df.add("IMU", int(t * US), 0.0, 0.0, 0.0, 0.0, 0.0, -9.8)
        df.add("XKF1", int(t * US), 0, 0.0, 1.0, 2.0, -alt, 0.0, 0.0, 0.0)
    df.add("PARM", 12 * US, "SIM_GPS_DISABLE", 1.0, 0.0)          # fault on
    df.add("PARM", int(12.5 * US), "SIM_GPS_DISABLE", 0.0, 0.0)   # fault off
    for t, alt in ((span_s, 5.0), (span_s + 1, 0.0), (span_s + 1.2, 0.0)):
        df.add("CTUN", int(t * US), alt, alt, 0.0, 0.0, 0.5)
        df.add("IMU", int(t * US), 0.0, 0.0, 0.0, 0.0, 0.0, -9.8)
        df.add("XKF1", int(t * US), 0, 0.0, 1.0, 2.0, -alt, 0.0, 0.0, 0.0)
    df.add("ARM", int((span_s + 2) * US), 0)
    return df.save(path)


def arm_flood(path: str | Path, pairs: int) -> Path:
    """``pairs`` arm and disarm records, 24 bytes each, with one altitude sample."""
    df = copter()
    df.add("MSG", 1 * US, "ArduCopter V4.8.0-dev (test)")
    df.add("CTUN", 5 * US, 0.0, 0.0, 0.0, 0.0, 0.0)
    for i in range(pairs):
        df.add("ARM", (10 + 2 * i) * US, 1)
        df.add("ARM", (11 + 2 * i) * US, 0)
    return df.save(path)
