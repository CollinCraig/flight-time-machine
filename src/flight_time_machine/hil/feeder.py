"""Replay-stream feeder: turn a flight log into a deterministic stream of bridge frames."""
from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field

import numpy as np

from ..guards import bounded_grid
from ..ingest.model import FlightLog
from ..metrics.phases import Flight, detect_fault_window, primary_flight
from . import protocol as p
from .bridge import HilBridge

GRAVITY = 9.80665
MAX_FEED_SAMPLES = 500_000    # 2.8 hours at 50 Hz; every sample becomes one frame object


@dataclass
class FeedPlan:
    rate_hz: float
    samples: list[tuple[int, p.ReplaySample]]                 # (stream ms, sample)
    commands: list[tuple[int, int, object]] = field(default_factory=list)   # (stream ms, message type, payload)
    source: str = ""

    @property
    def duration_ms(self) -> int:
        return self.samples[-1][0] if self.samples else 0

    def items(self) -> list[tuple[int, int, object]]:
        """Every message of the stream as (stream ms, message type, payload), in send order.

        A command due at the same millisecond as a sample goes first.
        """
        rows = [(t, 1, p.MSG_REPLAY_SAMPLE, s) for t, s in self.samples]
        rows += [(t, 0, kind, payload) for t, kind, payload in self.commands]
        rows.sort(key=lambda row: (row[0], row[1]))
        return [(t, kind, payload) for t, _rank, kind, payload in rows]

    def frames(self) -> list[tuple[int, bytes]]:
        """The stream as (stream ms, frame bytes), numbered from sequence 0.

        The bytes depend only on the plan, so two runs of the same log give the same stream.
        """
        out = []
        for seq, (t, kind, payload) in enumerate(self.items()):
            raw = payload.pack() if payload is not None else b""
            out.append((t, p.encode_frame(kind, seq & 0xFFFF, t, raw)))
        return out

    def digest(self) -> str:
        sha = hashlib.sha256()
        for _t, raw in self.frames():
            sha.update(raw)
        return sha.hexdigest()


def _interp(t_new, stream, name, default=0.0):
    if stream is None or name not in stream or not len(stream["t"]):
        return np.full(len(t_new), default)
    values = stream[name]
    keep = np.isfinite(values)
    if not keep.any():
        return np.full(len(t_new), default)
    return np.interp(t_new, stream["t"][keep], values[keep])


def build_feed(log: FlightLog, rate_hz: float = 50.0, flight: Flight | None = None,
               fault_window: tuple[float, float] | None = None, gps_fault: bool = True,
               max_seconds: float | None = None) -> FeedPlan:
    """Resample the flight's IMU, battery and GPS state at ``rate_hz`` into replay samples.

    The stream covers the flight from arming to disarming. When the log has a fault window
    (or one is given), a GPS dropout command is scheduled at its start and a clear at its end.
    """
    flight = flight or primary_flight(log)
    imus = log.instances("imu")
    if flight is None or not imus:
        raise ValueError("the log needs an arming event and an IMU stream to build a replay feed")
    t0, t1 = flight.t_arm, flight.t_disarm
    if max_seconds is not None:
        t1 = min(t1, t0 + max_seconds)
    step = 1.0 / rate_hz
    t = bounded_grid(t0, t1, step, "replay feed (shorten it with --max-seconds or lower --rate)",
                     limit=MAX_FEED_SAMPLES)
    imu, batt, gps = log.streams[imus[0]], log.get("batt"), log.get("gps")
    accel = [_interp(t, imu, f"a{axis}") / GRAVITY * 1000.0 for axis in "xyz"]
    gyro = [np.degrees(_interp(t, imu, f"g{axis}")) * 10.0 for axis in "xyz"]
    volt = _interp(t, batt, "volt") * 1000.0
    curr = _interp(t, batt, "curr") * 100.0
    if gps is not None and len(gps["t"]):
        index = np.clip(np.searchsorted(gps["t"], t, side="right") - 1, 0, len(gps["t"]) - 1)
        fix = gps["status"][index]
    else:
        fix = np.full(len(t), 3.0)
    window = fault_window or detect_fault_window(log, flight)
    samples = []
    for i in range(len(t)):
        flags = p.RS_ARMED
        if window and window[0] <= t[i] < window[1]:
            flags |= p.RS_FAULT
        sample = p.ReplaySample(
            tuple(int(round(a[i])) for a in accel), tuple(int(round(g[i])) for g in gyro),
            int(round(volt[i])), int(round(max(curr[i], 0.0))), int(fix[i]) if math.isfinite(fix[i]) else 0, flags)
        samples.append((int(round((t[i] - t0) * 1000.0)), sample))
    commands = []
    if window and gps_fault:
        start, end = (int(round((w - t0) * 1000.0)) for w in window)
        if 0 <= start < samples[-1][0]:
            commands.append((start, p.MSG_GPS_FAULT, p.GpsFault(p.GPS_DROPOUT)))
            commands.append((min(end, samples[-1][0]), p.MSG_GPS_FAULT, p.GpsFault(p.GPS_OK)))
    return FeedPlan(rate_hz=rate_hz, samples=samples, commands=commands,
                    source=f"{log.autopilot} log, IMU {imus[0][3:]}, {len(samples)} samples at {rate_hz:g} Hz")


def run_feed(bridge: HilBridge, plan: FeedPlan, progress=None) -> dict:
    """Play a feed plan through a bridge at its own pace and report what the device did with it.

    Every scheduled command is checked against its acknowledgement. The result is ``clean``
    only when the link had no errors and the device accepted every command and every sample:
    a device that refuses the stream (SIM STOP latched, for example) is never reported clean.
    """
    bridge.host_state = 1
    bridge.heartbeat()
    bridge.wait(50)
    start_ms = bridge.transport.clock_ms()
    items = plan.items()
    sent = commands = 0
    bridge.watched.clear()
    refused_before = dict(bridge.refused_by_type)
    clip_start = bridge.last_imu.clip_count if bridge.last_imu else 0
    for stream_ms, kind, payload in items:
        due = start_ms + stream_ms
        while bridge.transport.clock_ms() < due:
            bridge.wait(min(5, due - bridge.transport.clock_ms()))
        # Frames carry the stream time and the bridge's own sequence counter, so the device
        # sees one unbroken sequence across samples, commands and heartbeats.
        is_command = kind != p.MSG_REPLAY_SAMPLE
        bridge.send(kind, payload if payload is not None else b"", time_ms=stream_ms, watch=is_command)
        sent += 1
        commands += is_command
        if progress and sent % 500 == 0:
            progress(sent, len(items))
    bridge.wait(120)
    status = bridge.request_status()
    bridge.host_state = 0
    results = list(bridge.watched.values())
    bridge.watched.clear()
    acked = sum(1 for result in results if result == p.ACK_OK)
    unacked = sum(1 for result in results if result is None)
    denied = len(results) - acked - unacked
    samples_refused = (bridge.refused_by_type.get(p.MSG_REPLAY_SAMPLE, 0)
                       - refused_before.get(p.MSG_REPLAY_SAMPLE, 0))
    link_clean = (status.rx_crc_errors == 0 and bridge.parser.crc_errors == 0 and status.rx_seq_gaps == 0)
    return {
        "clean": link_clean and denied == 0 and unacked == 0 and samples_refused == 0,
        "frames_sent": sent, "commands_sent": commands, "commands_acked": acked,
        "commands_denied": denied, "commands_unacked": unacked, "samples_refused": samples_refused,
        "stream_ms": plan.duration_ms, "stream_sha256": plan.digest(),
        "source": plan.source, "transport": getattr(bridge.transport, "label", ""),
        "device_rx_ok": status.rx_ok, "device_crc_errors": status.rx_crc_errors,
        "device_seq_gaps": status.rx_seq_gaps, "host_crc_errors": bridge.parser.crc_errors,
        "host_seq_gaps": bridge.parser.seq_gaps, "imu_states_received": bridge.stats.imu_states,
        "clip_count": (bridge.last_imu.clip_count - clip_start) & 0xFFFF if bridge.last_imu else 0,
        "final_status_flags": status.flags, "final_batt_mv": status.batt_mv,
        "events": bridge.stats.as_dict()["events"],
    }
