"""FTM HIL bridge wire protocol (version 1).

The same framing runs on the Arduino UNO R4 WiFi (``hil_bridge/firmware/ftm_hil_bridge``)
and here. All multi-byte fields are little endian.

Frame layout::

    offset  size  field
    0       1     SYNC1    0xA5
    1       1     SYNC2    0x5A
    2       1     VERSION  0x01
    3       1     TYPE     message type (host to device below 0x80, device to host from 0x80)
    4       2     SEQ      per-sender counter, wraps at 65535
    6       4     TIME_MS  sender clock in milliseconds (host: stream time, device: millis())
    10      1     LEN      payload length, 0 to 64
    11      LEN   PAYLOAD
    11+LEN  2     CRC      CRC-16/CCITT-FALSE over bytes 2 .. 10+LEN (everything after the sync)

Units: acceleration in milli-g, angular rate in tenths of a degree per second, voltage
in millivolts, current in centiamps, resistance in milliohms.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

SYNC1, SYNC2 = 0xA5, 0x5A
VERSION = 1
HEADER_LEN = 11
MAX_PAYLOAD = 64
BAUD = 115200

# Host to device.
MSG_HEARTBEAT = 0x01
MSG_IMU_INJECT = 0x10
MSG_GPS_FAULT = 0x11
MSG_BATT_SIM = 0x12
MSG_REPLAY_SAMPLE = 0x13
MSG_CLEAR_FAULTS = 0x1F
MSG_REQUEST_STATUS = 0x20
# Device to host.
MSG_ACK = 0x80
MSG_STATUS = 0x81
MSG_IMU_STATE = 0x82
MSG_FAULT_EVENT = 0x83

MSG_NAMES = {
    MSG_HEARTBEAT: "HEARTBEAT", MSG_IMU_INJECT: "IMU_INJECT", MSG_GPS_FAULT: "GPS_FAULT",
    MSG_BATT_SIM: "BATT_SIM", MSG_REPLAY_SAMPLE: "REPLAY_SAMPLE", MSG_CLEAR_FAULTS: "CLEAR_FAULTS",
    MSG_REQUEST_STATUS: "REQUEST_STATUS", MSG_ACK: "ACK", MSG_STATUS: "STATUS", MSG_IMU_STATE: "IMU_STATE",
    MSG_FAULT_EVENT: "FAULT_EVENT",
}

ACK_OK, ACK_BAD_LENGTH, ACK_UNSUPPORTED, ACK_DENIED, ACK_BAD_VALUE = 0, 1, 2, 3, 4
ACK_NAMES = {ACK_OK: "OK", ACK_BAD_LENGTH: "BAD_LENGTH", ACK_UNSUPPORTED: "UNSUPPORTED", ACK_DENIED: "DENIED",
             ACK_BAD_VALUE: "BAD_VALUE"}

GPS_OK, GPS_DROPOUT, GPS_GLITCH = 0, 1, 2

# STATUS.flags bits.
ST_IMU_OK, ST_SIM_STOP, ST_WATCHDOG, ST_REPLAY, ST_GPS_FAULT, ST_BATT_SIM, ST_IMU_INJECT = (1 << i for i in range(7))
# REPLAY_SAMPLE.flags and IMU_STATE.flags bits.
RS_ARMED, RS_FAULT = 1, 2
IS_CLIPPED, IS_REPLAY = 1, 2
# FAULT_EVENT.kind values.
EV_GPS_FAULT_BEGIN, EV_GPS_FAULT_END, EV_SIM_STOP, EV_WATCHDOG, EV_SIM_STOP_RELEASED, EV_WATCHDOG_RECOVERED = range(1, 7)

WATCHDOG_MS = 1500        # the device drops every injection after this much host silence
STATUS_PERIOD_MS = 500
IMU_PERIOD_MS = 20
TX_GAP_MS = 6             # minimum spacing of device frames (UNO R4 WiFi USB bridge pacing)


def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE: polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def xorshift32(state: int) -> int:
    """The deterministic generator used for injected noise, identical in the firmware."""
    state &= 0xFFFFFFFF
    state ^= (state << 13) & 0xFFFFFFFF
    state ^= state >> 17
    state ^= (state << 5) & 0xFFFFFFFF
    return state & 0xFFFFFFFF


class ProtocolError(ValueError):
    """A frame or payload is malformed."""


@dataclass(frozen=True)
class Frame:
    type: int
    seq: int
    time_ms: int
    payload: bytes = b""

    @property
    def name(self) -> str:
        return MSG_NAMES.get(self.type, f"0x{self.type:02X}")

    def encode(self) -> bytes:
        return encode_frame(self.type, self.seq, self.time_ms, self.payload)


def encode_frame(msg_type: int, seq: int, time_ms: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ProtocolError(f"payload of {len(payload)} bytes is above the {MAX_PAYLOAD} byte limit")
    body = struct.pack("<BBHIB", VERSION, msg_type & 0xFF, seq & 0xFFFF, time_ms & 0xFFFFFFFF, len(payload)) + payload
    return bytes((SYNC1, SYNC2)) + body + struct.pack("<H", crc16_ccitt(body))


class FrameParser:
    """Streaming decoder. Feed it bytes in any chunking; it resynchronises after garbage."""

    def __init__(self):
        self._buffer = bytearray()
        self.frames_ok = 0
        self.crc_errors = 0
        self.bytes_dropped = 0
        self.seq_gaps = 0
        self._last_seq: int | None = None

    def push(self, data: bytes) -> None:
        """Add received bytes without decoding them yet."""
        self._buffer += data

    def next_frame(self) -> Frame | None:
        """The next complete, CRC-valid frame in the buffer, or None when more bytes are needed.

        This is the firmware's ``ftm_parser_next``: it stops at the first good frame, so the
        caller can act on it before any later bytes are looked at.
        """
        buf = self._buffer
        while True:
            start = buf.find(bytes((SYNC1, SYNC2)))
            if start < 0:
                # Keep a trailing SYNC1: its partner may be the next byte to arrive.
                keep = 1 if buf.endswith(bytes((SYNC1,))) else 0
                self.bytes_dropped += len(buf) - keep
                del buf[:len(buf) - keep]
                return None
            if start:
                self.bytes_dropped += start
                del buf[:start]
            if len(buf) < HEADER_LEN:
                return None
            length = buf[10]
            if buf[2] != VERSION or length > MAX_PAYLOAD:
                self.bytes_dropped += 1
                del buf[:1]   # not a real header: look for the next sync
                continue
            total = HEADER_LEN + length + 2
            if len(buf) < total:
                return None
            body = bytes(buf[2:HEADER_LEN + length])
            (crc,) = struct.unpack_from("<H", buf, HEADER_LEN + length)
            if crc != crc16_ccitt(body):
                self.crc_errors += 1
                self.bytes_dropped += 1
                del buf[:1]
                continue
            _version, msg_type, seq, time_ms, _length = struct.unpack_from("<BBHIB", body)
            if self._last_seq is not None and seq != (self._last_seq + 1) & 0xFFFF:
                self.seq_gaps += 1
            self._last_seq = seq
            self.frames_ok += 1
            del buf[:total]
            return Frame(msg_type, seq, time_ms, bytes(body[9:]))

    def feed(self, data: bytes) -> list[Frame]:
        """Add received bytes and return every frame they complete."""
        self.push(data)
        out: list[Frame] = []
        while (frame := self.next_frame()) is not None:
            out.append(frame)
        return out


def _clamp_i16(value: float) -> int:
    return max(-32768, min(32767, int(round(value))))


def _clamp_u16(value: float) -> int:
    return max(0, min(65535, int(round(value))))


@dataclass(frozen=True)
class Heartbeat:
    host_state: int = 0     # 0 idle, 1 replay running
    FORMAT = "<BB"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.host_state & 0xFF, 0)

    @classmethod
    def unpack(cls, payload: bytes) -> "Heartbeat":
        return cls(struct.unpack(cls.FORMAT, payload)[0])


@dataclass(frozen=True)
class ImuInject:
    """Bias, noise and clipping laid over the IMU stream."""
    bias_accel_mg: tuple[int, int, int] = (0, 0, 0)
    bias_gyro_ddps: tuple[int, int, int] = (0, 0, 0)
    noise_accel_mg: int = 0     # uniform noise, +/- this amplitude
    noise_gyro_ddps: int = 0
    clip_accel_mg: int = 0      # 0 = no clipping, else samples saturate at +/- this value
    seed: int = 1
    FORMAT = "<6h4H"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, *(_clamp_i16(v) for v in self.bias_accel_mg),
                           *(_clamp_i16(v) for v in self.bias_gyro_ddps), _clamp_u16(self.noise_accel_mg),
                           _clamp_u16(self.noise_gyro_ddps), _clamp_u16(self.clip_accel_mg), _clamp_u16(self.seed))

    @classmethod
    def unpack(cls, payload: bytes) -> "ImuInject":
        v = struct.unpack(cls.FORMAT, payload)
        return cls(tuple(v[0:3]), tuple(v[3:6]), v[6], v[7], v[8], v[9])


@dataclass(frozen=True)
class GpsFault:
    mode: int = GPS_OK
    glitch_north_dm: int = 0    # decimetres
    glitch_east_dm: int = 0
    duration_ms: int = 0        # 0 = until cleared
    FORMAT = "<BBhhH"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.mode & 0xFF, 0, _clamp_i16(self.glitch_north_dm),
                           _clamp_i16(self.glitch_east_dm), _clamp_u16(self.duration_ms))

    @classmethod
    def unpack(cls, payload: bytes) -> "GpsFault":
        mode, _pad, north, east, duration = struct.unpack(cls.FORMAT, payload)
        return cls(mode, north, east, duration)


@dataclass(frozen=True)
class BattSim:
    """Simulated pack: V = rest - I * R - extra sag. ``use_host_rest`` replaces the A0 potentiometer."""
    use_host_rest: bool = False
    cells: int = 4
    rest_mv: int = 16800
    resistance_mohm: int = 0
    load_ca: int = 0            # centiamps
    extra_sag_mv: int = 0
    FORMAT = "<BB4H"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, 1 if self.use_host_rest else 0, self.cells & 0xFF, _clamp_u16(self.rest_mv),
                           _clamp_u16(self.resistance_mohm), _clamp_u16(self.load_ca), _clamp_u16(self.extra_sag_mv))

    @classmethod
    def unpack(cls, payload: bytes) -> "BattSim":
        flags, cells, rest, res, load, sag = struct.unpack(cls.FORMAT, payload)
        return cls(bool(flags & 1), cells, rest, res, load, sag)


@dataclass(frozen=True)
class ReplaySample:
    """One sample of a recorded flight, fed to the device as its sensor source."""
    accel_mg: tuple[int, int, int] = (0, 0, -1000)
    gyro_ddps: tuple[int, int, int] = (0, 0, 0)
    batt_mv: int = 0
    batt_ca: int = 0
    gps_fix: int = 3
    flags: int = 0
    FORMAT = "<6h2HBB"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, *(_clamp_i16(v) for v in self.accel_mg),
                           *(_clamp_i16(v) for v in self.gyro_ddps), _clamp_u16(self.batt_mv),
                           _clamp_u16(self.batt_ca), self.gps_fix & 0xFF, self.flags & 0xFF)

    @classmethod
    def unpack(cls, payload: bytes) -> "ReplaySample":
        v = struct.unpack(cls.FORMAT, payload)
        return cls(tuple(v[0:3]), tuple(v[3:6]), v[6], v[7], v[8], v[9])


@dataclass(frozen=True)
class Ack:
    acked_type: int
    acked_seq: int
    result: int
    FORMAT = "<BHB"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.acked_type & 0xFF, self.acked_seq & 0xFFFF, self.result & 0xFF)

    @classmethod
    def unpack(cls, payload: bytes) -> "Ack":
        return cls(*struct.unpack(cls.FORMAT, payload))

    @property
    def ok(self) -> bool:
        return self.result == ACK_OK


@dataclass(frozen=True)
class Status:
    flags: int = 0
    gps_mode: int = GPS_OK
    batt_mv: int = 0
    pot_mv: int = 0
    rx_ok: int = 0
    rx_crc_errors: int = 0
    rx_seq_gaps: int = 0
    fw_major: int = 1
    fw_minor: int = 0
    FORMAT = "<BB5HBB"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.flags & 0xFF, self.gps_mode & 0xFF, _clamp_u16(self.batt_mv),
                           _clamp_u16(self.pot_mv), self.rx_ok & 0xFFFF, self.rx_crc_errors & 0xFFFF,
                           self.rx_seq_gaps & 0xFFFF, self.fw_major & 0xFF, self.fw_minor & 0xFF)

    @classmethod
    def unpack(cls, payload: bytes) -> "Status":
        return cls(*struct.unpack(cls.FORMAT, payload))


@dataclass(frozen=True)
class ImuState:
    accel_mg: tuple[int, int, int] = (0, 0, 0)
    gyro_ddps: tuple[int, int, int] = (0, 0, 0)
    clip_count: int = 0
    flags: int = 0
    FORMAT = "<6hHBB"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, *(_clamp_i16(v) for v in self.accel_mg),
                           *(_clamp_i16(v) for v in self.gyro_ddps), self.clip_count & 0xFFFF, self.flags & 0xFF, 0)

    @classmethod
    def unpack(cls, payload: bytes) -> "ImuState":
        v = struct.unpack(cls.FORMAT, payload)
        return cls(tuple(v[0:3]), tuple(v[3:6]), v[6], v[7])


@dataclass(frozen=True)
class FaultEvent:
    kind: int
    detail: int = 0
    FORMAT = "<BBH"

    def pack(self) -> bytes:
        return struct.pack(self.FORMAT, self.kind & 0xFF, self.detail & 0xFF, 0)

    @classmethod
    def unpack(cls, payload: bytes) -> "FaultEvent":
        kind, detail, _pad = struct.unpack(cls.FORMAT, payload)
        return cls(kind, detail)


PAYLOADS = {
    MSG_HEARTBEAT: Heartbeat, MSG_IMU_INJECT: ImuInject, MSG_GPS_FAULT: GpsFault, MSG_BATT_SIM: BattSim,
    MSG_REPLAY_SAMPLE: ReplaySample, MSG_ACK: Ack, MSG_STATUS: Status, MSG_IMU_STATE: ImuState,
    MSG_FAULT_EVENT: FaultEvent,
}
PAYLOAD_SIZES = {msg: struct.calcsize(cls.FORMAT) for msg, cls in PAYLOADS.items()}
PAYLOAD_SIZES.update({MSG_CLEAR_FAULTS: 0, MSG_REQUEST_STATUS: 0})


def decode_payload(frame: Frame):
    """The typed payload of a frame, or None for the messages that carry none."""
    cls = PAYLOADS.get(frame.type)
    if cls is None:
        if frame.type in PAYLOAD_SIZES and not frame.payload:
            return None
        raise ProtocolError(f"unknown message type 0x{frame.type:02X}")
    if len(frame.payload) != PAYLOAD_SIZES[frame.type]:
        raise ProtocolError(f"{frame.name}: payload is {len(frame.payload)} bytes, expected {PAYLOAD_SIZES[frame.type]}")
    return cls.unpack(frame.payload)
