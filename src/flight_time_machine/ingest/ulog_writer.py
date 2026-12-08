"""A small PX4 ULog writer.

It writes the subset of the ULog format that a flight log needs: the file header, the
flag bits message, info and parameter messages, format definitions, subscriptions and
data records. It exists so tests and examples can build a valid ``.ulg`` file without a
PX4 toolchain; pyulog reads the result like any PX4 log.

Format reference: the PX4 "ULog File Format" page (public PX4 user guide).
"""
from __future__ import annotations

import struct
from pathlib import Path

MAGIC = b"ULog\x01\x12\x35"
VERSION = 1

_STRUCT = {
    "int8_t": "b", "uint8_t": "B", "int16_t": "h", "uint16_t": "H", "int32_t": "i", "uint32_t": "I",
    "int64_t": "q", "uint64_t": "Q", "float": "f", "double": "d", "bool": "?",
}


def _message(kind: bytes, payload: bytes) -> bytes:
    return struct.pack("<HB", len(payload), kind[0]) + payload


class Topic:
    """One message format. ``fields`` is a list of (type, name) or (type, name, array length).

    The first field of every topic is ``uint64_t timestamp`` (microseconds); it is added
    for you. Order the remaining fields from the widest type to the narrowest, as PX4
    does, so no padding is needed inside a record.
    """

    def __init__(self, name: str, fields: list[tuple], multi_id: int = 0):
        self.name, self.multi_id = name, multi_id
        self.fields = [("uint64_t", "timestamp", 1)] + [(f[0], f[1], f[2] if len(f) > 2 else 1) for f in fields]
        self.struct = struct.Struct("<" + "".join(f"{n}{_STRUCT[t]}" if n > 1 else _STRUCT[t]
                                                 for t, _name, n in self.fields))
        self.width = sum(n for _t, _name, n in self.fields)

    def format_text(self) -> str:
        parts = [f"{t}[{n}] {name}" if n > 1 else f"{t} {name}" for t, name, n in self.fields]
        return f"{self.name}:" + ";".join(parts) + ";"


class ULogWriter:
    """Collect records, then write them in timestamp order."""

    def __init__(self, sys_name: str = "PX4", ver_sw: str = "synthetic", start_us: int = 0):
        self.info = {"char[%d] sys_name": sys_name, "char[%d] ver_sw": ver_sw,
                     "char[%d] ver_sw_release_str": "v1.15.0-ftm-synthetic"}
        self.params: dict[str, float | int] = {}
        self.topics: list[Topic] = []
        self.records: list[tuple[int, int, bytes]] = []
        self.text: list[tuple[int, int, str]] = []
        self.start_us = start_us

    def add_topic(self, name: str, fields: list[tuple], multi_id: int = 0) -> int:
        self.topics.append(Topic(name, fields, multi_id))
        return len(self.topics) - 1

    def log(self, topic_id: int, timestamp_us: int, *values) -> None:
        """Append one record. ``values`` are the fields after the timestamp, arrays flattened."""
        topic = self.topics[topic_id]
        flat = [int(timestamp_us)]
        for value in values:
            if isinstance(value, (list, tuple)):
                flat.extend(value)
            else:
                flat.append(value)
        if len(flat) != topic.width:
            raise ValueError(f"{topic.name}: expected {topic.width} values, got {len(flat)}")
        self.records.append((int(timestamp_us), topic_id, topic.struct.pack(*flat)))

    def log_text(self, timestamp_us: int, text: str, level: int = 6) -> None:
        self.text.append((int(timestamp_us), level, text))

    def write(self, path: str | Path) -> Path:
        path = Path(path)
        out = bytearray()
        out += MAGIC + bytes([VERSION]) + struct.pack("<Q", self.start_us)
        out += _message(b"B", bytes(8) + bytes(8) + bytes(24))  # no compat or incompat flags, no appended data
        for key, value in self.info.items():
            raw = value.encode("ascii")
            key_raw = (key % len(raw)).encode("ascii")
            out += _message(b"I", bytes([len(key_raw)]) + key_raw + raw)
        for name, value in self.params.items():
            if isinstance(value, int):
                key_raw, raw = f"int32_t {name}".encode("ascii"), struct.pack("<i", value)
            else:
                key_raw, raw = f"float {name}".encode("ascii"), struct.pack("<f", value)
            out += _message(b"P", bytes([len(key_raw)]) + key_raw + raw)
        written = set()
        for topic in self.topics:
            if topic.name not in written:
                out += _message(b"F", topic.format_text().encode("ascii"))
                written.add(topic.name)
        for msg_id, topic in enumerate(self.topics):
            out += _message(b"A", struct.pack("<BH", topic.multi_id, msg_id) + topic.name.encode("ascii"))
        merged = [(ts, 0, _message(b"D", struct.pack("<H", tid) + raw)) for ts, tid, raw in self.records]
        merged += [(ts, 1, _message(b"L", struct.pack("<BQ", ord("0") + level, ts) + text.encode("ascii")))
                   for ts, level, text in self.text]
        merged.sort(key=lambda item: (item[0], item[1]))
        for _ts, _rank, raw in merged:
            out += raw
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(bytes(out))
        return path
