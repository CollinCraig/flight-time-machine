"""A bit-exact Python model of the bridge firmware.

``MockDevice`` follows the same rules as ``ftm_hil_bridge.ino``: the same parser, the same
acknowledgements, the same noise generator, watchdog, SIM STOP latch and transmit pacing.
It is the far end of the loopback transport, so the whole host stack can be tested, and a
replay can be dry-run, without hardware.
"""
from __future__ import annotations

from collections import deque

from . import protocol as p

REPLAY_TIMEOUT_MS = 500     # the replay source counts as active while samples keep arriving
TX_QUEUE_FRAMES = 16
POT_MIN_MV, POT_SPAN_MV = 12800, 4000   # the A0 potentiometer maps to 12.80 V .. 16.80 V, as on the bench


def _i16(value: int) -> int:
    return max(-32768, min(32767, value))


class MockDevice:
    FW_MAJOR, FW_MINOR = 1, 1

    def __init__(self):
        self.parser = p.FrameParser()
        self.now_ms = 0
        self.tx_seq = 0
        self.inject: p.ImuInject | None = None
        self.rng = 1
        self.gps_mode = p.GPS_OK
        self.gps_until_ms = 0
        self.batt: p.BattSim | None = None
        self.replay: p.ReplaySample | None = None
        self.replay_ms = -10 ** 9
        self.sim_stop_pressed = False       # the D2 input; tests set this
        self.sim_stop_latched = False
        self.watchdog_armed = False
        self.watchdog_expired = False
        self.last_host_ms = 0
        self.clip_count = 0
        self.imu_ok = True
        self.sensor_accel_mg = (0, 0, 1000)   # what the real LSM6DSOX would read lying flat
        self.sensor_gyro_ddps = (0, 0, 0)
        self.pot_mv = 15500
        self._queue: deque[bytes] = deque()
        self._last_tx_ms = -10 ** 9
        self._next_imu_ms = p.IMU_PERIOD_MS
        self._next_status_ms = p.STATUS_PERIOD_MS
        self.tx_dropped = 0

    # ---- transmit side -------------------------------------------------------------------------
    def _queue_frame(self, msg_type: int, payload: bytes, droppable: bool = False) -> None:
        if len(self._queue) >= TX_QUEUE_FRAMES:
            if droppable:
                self.tx_dropped += 1
                return
            self._queue.popleft()
            self.tx_dropped += 1
        self._queue.append(p.encode_frame(msg_type, self.tx_seq, self.now_ms, payload))
        self.tx_seq = (self.tx_seq + 1) & 0xFFFF

    def _ack(self, frame: p.Frame, result: int) -> None:
        self._queue_frame(p.MSG_ACK, p.Ack(frame.type, frame.seq, result).pack())

    def _event(self, kind: int, detail: int = 0) -> None:
        self._queue_frame(p.MSG_FAULT_EVENT, p.FaultEvent(kind, detail).pack())

    # ---- state ---------------------------------------------------------------------------------
    def replay_active(self) -> bool:
        return self.replay is not None and self.now_ms - self.replay_ms <= REPLAY_TIMEOUT_MS

    def _clear_injections(self) -> None:
        """Drop everything the host put in place of the hardware: injections and the replay source."""
        self.inject = None
        self.batt = None
        self.replay = None
        if self.gps_mode != p.GPS_OK:
            self.gps_mode, self.gps_until_ms = p.GPS_OK, 0
            self._event(p.EV_GPS_FAULT_END)

    def battery_mv(self) -> int:
        replaying = self.replay_active()
        if self.batt is not None and self.batt.use_host_rest:
            rest = self.batt.rest_mv
        elif replaying and self.replay.batt_mv > 0:
            rest = self.replay.batt_mv
        else:
            rest = self.pot_mv
        if self.batt is None:
            return rest
        load = self.batt.load_ca if self.batt.load_ca > 0 else (self.replay.batt_ca if replaying else 0)
        sag = (load * self.batt.resistance_mohm) // 100 + self.batt.extra_sag_mv
        return max(0, rest - sag)

    def status(self) -> p.Status:
        flags = 0
        flags |= p.ST_IMU_OK if self.imu_ok else 0
        flags |= p.ST_SIM_STOP if self.sim_stop_latched else 0
        flags |= p.ST_WATCHDOG if self.watchdog_expired else 0
        flags |= p.ST_REPLAY if self.replay_active() else 0
        flags |= p.ST_GPS_FAULT if self.gps_mode != p.GPS_OK else 0
        flags |= p.ST_BATT_SIM if self.batt is not None else 0
        flags |= p.ST_IMU_INJECT if self.inject is not None else 0
        return p.Status(flags, self.gps_mode, self.battery_mv(), self.pot_mv, self.parser.frames_ok,
                        self.parser.crc_errors, self.parser.seq_gaps, self.FW_MAJOR, self.FW_MINOR)

    # ---- receive side --------------------------------------------------------------------------
    def receive(self, data: bytes) -> None:
        # Exactly the firmware loop: one byte in, then every frame it completes is handled before
        # the parser looks further. A STATUS reply therefore reports the counters as they stood
        # when its request was decoded, not after the rest of the chunk.
        for i in range(len(data)):
            self.parser.push(data[i:i + 1])
            while (frame := self.parser.next_frame()) is not None:
                self._handle(frame)

    def _handle(self, frame: p.Frame) -> None:
        self.last_host_ms = self.now_ms
        self.watchdog_armed = True
        if self.watchdog_expired:
            self.watchdog_expired = False
            self._event(p.EV_WATCHDOG_RECOVERED)
        kind = frame.type
        expected = p.PAYLOAD_SIZES.get(kind)
        if expected is None or kind >= 0x80:
            self._ack(frame, p.ACK_UNSUPPORTED)
            return
        if len(frame.payload) != expected:
            self._ack(frame, p.ACK_BAD_LENGTH)
            return
        if kind == p.MSG_HEARTBEAT:
            return
        if kind == p.MSG_REQUEST_STATUS:
            self._queue_frame(p.MSG_STATUS, self.status().pack())
            return
        if kind == p.MSG_REPLAY_SAMPLE:
            if self.sim_stop_latched:
                self._ack(frame, p.ACK_DENIED)     # SIM STOP also stops the replay source
                return
            self.replay, self.replay_ms = p.ReplaySample.unpack(frame.payload), self.now_ms
            return
        if kind == p.MSG_CLEAR_FAULTS:
            if self.sim_stop_pressed:
                self._ack(frame, p.ACK_DENIED)
                return
            self._clear_injections()
            if self.sim_stop_latched:
                self.sim_stop_latched = False
                self._event(p.EV_SIM_STOP_RELEASED)
            self._ack(frame, p.ACK_OK)
            return
        if self.sim_stop_latched:
            self._ack(frame, p.ACK_DENIED)
            return
        if kind == p.MSG_IMU_INJECT:
            self.inject = p.ImuInject.unpack(frame.payload)
            self.rng = self.inject.seed or 1
            self._ack(frame, p.ACK_OK)
        elif kind == p.MSG_GPS_FAULT:
            fault = p.GpsFault.unpack(frame.payload)
            if fault.mode > p.GPS_GLITCH:
                self._ack(frame, p.ACK_BAD_VALUE)
                return
            previous = self.gps_mode
            self.gps_mode = fault.mode
            self.gps_until_ms = self.now_ms + fault.duration_ms if fault.mode != p.GPS_OK and fault.duration_ms else 0
            if fault.mode != p.GPS_OK:
                self._event(p.EV_GPS_FAULT_BEGIN, fault.mode)
            elif previous != p.GPS_OK:
                self._event(p.EV_GPS_FAULT_END)
            self._ack(frame, p.ACK_OK)
        elif kind == p.MSG_BATT_SIM:
            batt = p.BattSim.unpack(frame.payload)
            if not 1 <= batt.cells <= 12:
                self._ack(frame, p.ACK_BAD_VALUE)
                return
            self.batt = batt
            self._ack(frame, p.ACK_OK)

    # ---- periodic work -------------------------------------------------------------------------
    def _noise(self, amplitude: int) -> int:
        if amplitude <= 0:
            return 0
        self.rng = p.xorshift32(self.rng)
        return self.rng % (2 * amplitude + 1) - amplitude

    def _imu_sample(self) -> p.ImuState:
        replaying = self.replay_active()
        accel = list(self.replay.accel_mg if replaying else self.sensor_accel_mg)
        gyro = list(self.replay.gyro_ddps if replaying else self.sensor_gyro_ddps)
        flags = p.IS_REPLAY if replaying else 0
        inject = self.inject
        if inject is not None:
            clipped = False
            for i in range(3):
                value = accel[i] + inject.bias_accel_mg[i] + self._noise(inject.noise_accel_mg)
                if inject.clip_accel_mg > 0 and abs(value) > inject.clip_accel_mg:
                    value = inject.clip_accel_mg if value > 0 else -inject.clip_accel_mg
                    clipped = True
                accel[i] = _i16(value)
            for i in range(3):
                gyro[i] = _i16(gyro[i] + inject.bias_gyro_ddps[i] + self._noise(inject.noise_gyro_ddps))
            if clipped:
                self.clip_count = (self.clip_count + 1) & 0xFFFF
                flags |= p.IS_CLIPPED
        return p.ImuState(tuple(accel), tuple(gyro), self.clip_count, flags)

    def tick(self, now_ms: int) -> bytes:
        """Advance the device clock to ``now_ms`` and return the bytes it puts on the wire."""
        self.now_ms = now_ms
        if self.sim_stop_pressed and not self.sim_stop_latched:
            self.sim_stop_latched = True
            self._clear_injections()
            self._event(p.EV_SIM_STOP)
        if self.watchdog_armed and not self.watchdog_expired and now_ms - self.last_host_ms > p.WATCHDOG_MS:
            self.watchdog_expired = True
            self._clear_injections()
            self._event(p.EV_WATCHDOG)
        if self.gps_mode != p.GPS_OK and self.gps_until_ms and now_ms >= self.gps_until_ms:
            self.gps_mode, self.gps_until_ms = p.GPS_OK, 0
            self._event(p.EV_GPS_FAULT_END)
        if now_ms >= self._next_imu_ms:
            self._next_imu_ms += p.IMU_PERIOD_MS
            if self._next_imu_ms <= now_ms:
                self._next_imu_ms = now_ms + p.IMU_PERIOD_MS
            self._queue_frame(p.MSG_IMU_STATE, self._imu_sample().pack(), droppable=True)
        if now_ms >= self._next_status_ms:
            self._next_status_ms += p.STATUS_PERIOD_MS
            if self._next_status_ms <= now_ms:
                self._next_status_ms = now_ms + p.STATUS_PERIOD_MS
            self._queue_frame(p.MSG_STATUS, self.status().pack())
        if self._queue and now_ms - self._last_tx_ms >= p.TX_GAP_MS:
            self._last_tx_ms = now_ms
            return self._queue.popleft()
        return b""
