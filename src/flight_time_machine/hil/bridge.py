"""Host side of the HIL bridge: transports, the command/acknowledge layer and telemetry capture."""
from __future__ import annotations

import time
from dataclasses import dataclass, field

from . import protocol as p
from .device import MockDevice


class BridgeError(RuntimeError):
    """The bridge link failed or the device refused a command."""


class LoopbackTransport:
    """An in-memory link to a ``MockDevice`` with a simulated clock.

    Time only moves when ``wait`` is called, one millisecond at a time, so every run of a
    test or a dry-run replay produces exactly the same bytes. ``corrupt`` lets a test flip
    bits in the host-to-device or device-to-host direction.
    """

    def __init__(self, device: MockDevice | None = None):
        self.device = device or MockDevice()
        self.now_ms = 0
        self._rx = bytearray()
        self.corrupt_to_device = None    # callable(bytes) -> bytes
        self.corrupt_to_host = None
        self.label = "loopback (mock device)"

    def clock_ms(self) -> int:
        return self.now_ms

    def write(self, data: bytes) -> None:
        if self.corrupt_to_device:
            data = self.corrupt_to_device(data)
        self.device.receive(data)

    def read(self) -> bytes:
        data, self._rx = bytes(self._rx), bytearray()
        return data

    def wait(self, ms: int) -> None:
        for _ in range(int(ms)):
            self.now_ms += 1
            out = self.device.tick(self.now_ms)
            if out:
                self._rx += self.corrupt_to_host(out) if self.corrupt_to_host else out

    def close(self) -> None:
        pass


class SerialTransport:
    """A real serial port, opened directly at 115200 baud.

    The UNO R4 WiFi resets into its bootloader when its port is opened at 1200 baud, so the
    port is never touched at any other rate. The board also restarts the sketch when the
    port opens; ``boot_settle_s`` waits for it.
    """

    def __init__(self, port: str, baud: int = p.BAUD, boot_settle_s: float = 1.5):
        try:
            import serial
        except ImportError as error:  # pragma: no cover
            raise BridgeError("pyserial is needed for a real serial port") from error
        self.label = f"serial {port} at {baud} baud"
        try:
            self._serial = serial.Serial(port=port, baudrate=baud, timeout=0, write_timeout=0.5)
        except serial.SerialException as error:
            raise BridgeError(f"cannot open {port}: {error}") from None
        self._t0 = time.monotonic()
        time.sleep(boot_settle_s)
        self._serial.reset_input_buffer()

    def clock_ms(self) -> int:
        return int((time.monotonic() - self._t0) * 1000)

    def write(self, data: bytes) -> None:
        self._serial.write(data)

    def read(self) -> bytes:
        waiting = self._serial.in_waiting
        return self._serial.read(waiting) if waiting else b""

    def wait(self, ms: int) -> None:
        time.sleep(ms / 1000.0)

    def close(self) -> None:
        self._serial.close()


@dataclass
class BridgeStats:
    tx_frames: int = 0
    rx_frames: int = 0
    acks_ok: int = 0
    acks_refused: int = 0
    retries: int = 0
    timeouts: int = 0
    imu_states: int = 0
    events: list[tuple[int, int, int]] = field(default_factory=list)   # (device ms, kind, detail)

    def as_dict(self) -> dict:
        data = dict(self.__dict__)
        data["events"] = [{"t_ms": t, "kind": k, "detail": d} for t, k, d in self.events]
        return data


class HilBridge:
    HEARTBEAT_MS = 500

    def __init__(self, transport):
        self.transport = transport
        self.parser = p.FrameParser()
        self.stats = BridgeStats()
        self.seq = 0
        self.status: p.Status | None = None
        self.last_imu: p.ImuState | None = None
        self.imu_log: list[tuple[int, p.ImuState]] = []
        self.keep_imu_log = False
        self._acks: dict[tuple[int, int], p.Ack] = {}
        self.acks_seen = 0
        # Acknowledgement results of frames sent with ``send(..., watch=True)``: (type, seq) -> result or None.
        self.watched: dict[tuple[int, int], int | None] = {}
        self.refused_by_type: dict[int, int] = {}     # message type -> acknowledgements that were not OK
        self._last_heartbeat_ms = -10 ** 9
        self.host_state = 0

    # ---- transmit ------------------------------------------------------------------------------
    def send(self, msg_type: int, payload=b"", time_ms: int | None = None, watch: bool = False) -> int:
        """Send one frame. ``payload`` is bytes or a payload dataclass. Returns the sequence number used.

        With ``watch`` the acknowledgement is recorded in ``watched`` when it arrives, so a
        stream can keep its timing and still learn whether each command was accepted.
        """
        raw = payload if isinstance(payload, (bytes, bytearray)) else payload.pack()
        seq = self.seq
        self.seq = (self.seq + 1) & 0xFFFF
        if watch:
            self.watched[(msg_type, seq)] = None
        stamp = self.transport.clock_ms() if time_ms is None else time_ms
        self.transport.write(p.encode_frame(msg_type, seq, stamp, bytes(raw)))
        self.stats.tx_frames += 1
        return seq

    def heartbeat(self) -> None:
        self.send(p.MSG_HEARTBEAT, p.Heartbeat(self.host_state))
        self._last_heartbeat_ms = self.transport.clock_ms()

    # ---- receive -------------------------------------------------------------------------------
    def poll(self) -> list[p.Frame]:
        frames = self.parser.feed(self.transport.read())
        for frame in frames:
            self.stats.rx_frames += 1
            try:
                payload = p.decode_payload(frame)
            except p.ProtocolError:
                continue
            if frame.type == p.MSG_ACK:
                key = (payload.acked_type, payload.acked_seq)
                self.acks_seen += 1
                if key in self.watched:
                    self.watched[key] = payload.result
                    continue
                if not payload.ok:
                    self.refused_by_type[payload.acked_type] = self.refused_by_type.get(payload.acked_type, 0) + 1
                self._acks[key] = payload
                if len(self._acks) > 64:   # acknowledgements nobody waited for
                    del self._acks[next(iter(self._acks))]
            elif frame.type == p.MSG_STATUS:
                self.status = payload
            elif frame.type == p.MSG_IMU_STATE:
                self.last_imu = payload
                self.stats.imu_states += 1
                if self.keep_imu_log:
                    self.imu_log.append((frame.time_ms, payload))
            elif frame.type == p.MSG_FAULT_EVENT:
                self.stats.events.append((frame.time_ms, payload.kind, payload.detail))
        return frames

    def wait(self, ms: int, step_ms: int = 2) -> None:
        """Let ``ms`` pass while reading telemetry and keeping the device watchdog fed."""
        end = self.transport.clock_ms() + ms
        while self.transport.clock_ms() < end:
            if self.transport.clock_ms() - self._last_heartbeat_ms >= self.HEARTBEAT_MS:
                self.heartbeat()
            self.transport.wait(min(step_ms, max(1, end - self.transport.clock_ms())))
            self.poll()

    # ---- commands ------------------------------------------------------------------------------
    def command(self, msg_type: int, payload=b"", timeout_ms: int = 250, retries: int = 2,
                check: bool = True) -> p.Ack:
        """Send a command and wait for its acknowledgement, resending on a timeout."""
        for attempt in range(retries + 1):
            seq = self.send(msg_type, payload)
            deadline = self.transport.clock_ms() + timeout_ms
            while self.transport.clock_ms() < deadline:
                self.transport.wait(2)
                self.poll()
                ack = self._acks.pop((msg_type, seq), None)
                if ack is not None:
                    if ack.ok:
                        self.stats.acks_ok += 1
                    else:
                        self.stats.acks_refused += 1
                        if check:
                            raise BridgeError(f"{p.MSG_NAMES.get(msg_type, msg_type)} refused: "
                                              f"{p.ACK_NAMES.get(ack.result, ack.result)}")
                    return ack
            if attempt < retries:
                self.stats.retries += 1
        self.stats.timeouts += 1
        raise BridgeError(f"no acknowledgement for {p.MSG_NAMES.get(msg_type, msg_type)} "
                          f"after {retries + 1} attempts")

    def request_status(self, timeout_ms: int = 300) -> p.Status:
        self.status = None
        self.send(p.MSG_REQUEST_STATUS)
        deadline = self.transport.clock_ms() + timeout_ms
        while self.transport.clock_ms() < deadline and self.status is None:
            self.transport.wait(2)
            self.poll()
        if self.status is None:
            raise BridgeError("the device did not answer a status request")
        return self.status

    def inject_imu(self, inject: p.ImuInject) -> p.Ack:
        return self.command(p.MSG_IMU_INJECT, inject)

    def gps_fault(self, fault: p.GpsFault) -> p.Ack:
        return self.command(p.MSG_GPS_FAULT, fault)

    def battery_sim(self, batt: p.BattSim) -> p.Ack:
        return self.command(p.MSG_BATT_SIM, batt)

    def clear_faults(self) -> p.Ack:
        return self.command(p.MSG_CLEAR_FAULTS)

    def close(self) -> None:
        self.transport.close()
