"""Bridge self-test: a scripted conversation that exercises every message type.

It runs against the loopback mock (no hardware, fully deterministic) and against a real
board. The SIM STOP step needs a hand on the button, so on real hardware it is skipped.
"""
from __future__ import annotations

from . import protocol as p
from .bridge import BridgeError, HilBridge, LoopbackTransport


def run_selftest(bridge: HilBridge, log=None) -> list[dict]:
    """Run every step. Returns one ``{"step", "ok", "detail"}`` row per step."""
    rows: list[dict] = []
    loopback = isinstance(bridge.transport, LoopbackTransport)
    tolerance = 0 if loopback else 150   # a real accelerometer is noisy and never perfectly level

    def step(name: str, check) -> None:
        try:
            detail = check()
            row = {"step": name, "ok": True, "detail": detail or ""}
        except (AssertionError, BridgeError, p.ProtocolError) as error:
            row = {"step": name, "ok": False, "detail": str(error) or type(error).__name__}
        rows.append(row)
        if log:
            log(f"  {'ok  ' if row['ok'] else 'FAIL'} {name}: {row['detail']}")

    def status_request():
        status = bridge.request_status()
        assert status.fw_major == 1, f"unexpected firmware major version {status.fw_major}"
        return (f"firmware {status.fw_major}.{status.fw_minor}, flags 0x{status.flags:02X}, "
                f"pack {status.batt_mv} mV, IMU {'present' if status.flags & p.ST_IMU_OK else 'MISSING'}")

    def telemetry():
        before = bridge.stats.imu_states
        bridge.wait(400)
        got = bridge.stats.imu_states - before
        assert got >= 10, f"only {got} IMU_STATE frames in 400 ms (expected about 20)"
        assert bridge.parser.crc_errors == 0, f"{bridge.parser.crc_errors} CRC errors from the device"
        return f"{got} IMU_STATE frames in 400 ms, 0 CRC errors"

    def imu_bias():
        bridge.wait(60)
        base = bridge.last_imu.accel_mg[0]
        bridge.inject_imu(p.ImuInject(bias_accel_mg=(250, 0, 0), seed=42))
        bridge.wait(120)
        shift = bridge.last_imu.accel_mg[0] - base
        assert abs(shift - 250) <= tolerance, f"X accel moved {shift} mg, expected 250"
        assert bridge.request_status().flags & p.ST_IMU_INJECT, "STATUS does not show the injection"
        return f"X accel moved {shift:+d} mg for a 250 mg bias"

    def imu_noise_and_clip():
        bridge.inject_imu(p.ImuInject(noise_accel_mg=40, noise_gyro_ddps=15, clip_accel_mg=600, seed=7))
        start = bridge.last_imu.clip_count
        bridge.keep_imu_log, bridge.imu_log = True, []
        bridge.wait(300)
        bridge.keep_imu_log = False
        samples = [state for _t, state in bridge.imu_log]
        assert samples, "no IMU_STATE frames while injecting"
        peak = max(max(abs(v) for v in state.accel_mg) for state in samples)
        assert peak <= 600, f"an axis reached {peak} mg, above the 600 mg clip level"
        clips = (bridge.last_imu.clip_count - start) & 0xFFFF
        if loopback:   # a level 1 g Z axis must clip at 600 mg
            assert clips > 0 and any(state.flags & p.IS_CLIPPED for state in samples), "no clipping was reported"
        spread = len({state.gyro_ddps for state in samples})
        assert spread > 1, "gyro noise injection produced no variation"
        return f"{len(samples)} samples, peak {peak} mg, {clips} clipped samples, {spread} distinct gyro readings"

    def gps_fault():
        events = len(bridge.stats.events)
        bridge.gps_fault(p.GpsFault(p.GPS_DROPOUT, duration_ms=200))
        bridge.wait(60)
        assert bridge.request_status().gps_mode == p.GPS_DROPOUT, "the dropout is not active"
        bridge.wait(300)
        assert bridge.request_status().gps_mode == p.GPS_OK, "the timed dropout did not end"
        kinds = [kind for _t, kind, _d in bridge.stats.events[events:]]
        assert p.EV_GPS_FAULT_BEGIN in kinds and p.EV_GPS_FAULT_END in kinds, f"fault events seen: {kinds}"
        return "200 ms dropout began and ended on the device clock"

    def battery_sag():
        bridge.battery_sim(p.BattSim(use_host_rest=True, cells=4, rest_mv=16800, resistance_mohm=24, load_ca=3000))
        bridge.wait(40)
        volts = bridge.request_status().batt_mv
        assert volts == 16080, f"pack reads {volts} mV, expected 16080 (16800 mV rest, 30 A through 24 mOhm)"
        return "16800 mV rest, 30 A through 24 mOhm reads 16080 mV"

    def bad_value():
        ack = bridge.command(p.MSG_BATT_SIM, p.BattSim(cells=0), check=False)
        assert ack.result == p.ACK_BAD_VALUE, f"got {p.ACK_NAMES.get(ack.result, ack.result)}"
        ack = bridge.command(p.MSG_GPS_FAULT, b"\x01", check=False)
        assert ack.result == p.ACK_BAD_LENGTH, f"got {p.ACK_NAMES.get(ack.result, ack.result)}"
        ack = bridge.command(0x55, b"", check=False)
        assert ack.result == p.ACK_UNSUPPORTED, f"got {p.ACK_NAMES.get(ack.result, ack.result)}"
        return "BAD_VALUE, BAD_LENGTH and UNSUPPORTED are all reported"

    def clear():
        bridge.clear_faults()
        bridge.wait(40)
        flags = bridge.request_status().flags
        active = flags & (p.ST_IMU_INJECT | p.ST_BATT_SIM | p.ST_GPS_FAULT)
        assert not active, f"injections still active, flags 0x{flags:02X}"
        return "every injection is off"

    def corrupted_frame():
        transport = bridge.transport
        state = {"armed": True}

        def flip(data: bytes) -> bytes:
            if state["armed"] and len(data) > 12 and data[3] == p.MSG_IMU_INJECT:
                state["armed"] = False
                return data[:12] + bytes((data[12] ^ 0x40,)) + data[13:]
            return data

        before = bridge.request_status().rx_crc_errors
        retries = bridge.stats.retries
        transport.corrupt_to_device = flip
        try:
            bridge.inject_imu(p.ImuInject(bias_accel_mg=(10, 0, 0)))
        finally:
            transport.corrupt_to_device = None
        after = bridge.request_status().rx_crc_errors
        assert after == before + 1, f"device CRC error count went from {before} to {after}"
        assert bridge.stats.retries == retries + 1, "the command was not resent"
        bridge.clear_faults()
        return "one flipped bit was rejected by the CRC and the command was resent"

    def sim_stop():
        device = bridge.transport.device
        bridge.inject_imu(p.ImuInject(bias_accel_mg=(100, 0, 0)))
        device.sim_stop_pressed = True
        bridge.wait(30)
        flags = bridge.request_status().flags
        assert flags & p.ST_SIM_STOP and not flags & p.ST_IMU_INJECT, f"flags 0x{flags:02X} after SIM STOP"
        ack = bridge.command(p.MSG_IMU_INJECT, p.ImuInject(), check=False)
        assert ack.result == p.ACK_DENIED, "an injection was accepted while SIM STOP is latched"
        ack = bridge.command(p.MSG_CLEAR_FAULTS, check=False)
        assert ack.result == p.ACK_DENIED, "the latch cleared while the button was still held"
        device.sim_stop_pressed = False
        bridge.clear_faults()
        assert not bridge.request_status().flags & p.ST_SIM_STOP, "the latch did not clear"
        return "latched, refused injections, cleared only after release"

    def watchdog():
        bridge.inject_imu(p.ImuInject(bias_accel_mg=(100, 0, 0)))
        events = len(bridge.stats.events)
        bridge.transport.wait(p.WATCHDOG_MS + 250)   # deliberate host silence: no heartbeats
        bridge.poll()
        kinds = [kind for _t, kind, _d in bridge.stats.events[events:]]
        assert p.EV_WATCHDOG in kinds, f"no watchdog event after {p.WATCHDOG_MS + 250} ms of silence ({kinds})"
        flags = bridge.request_status().flags
        assert not flags & p.ST_IMU_INJECT, "the injection survived the watchdog"
        bridge.wait(60)
        kinds = [kind for _t, kind, _d in bridge.stats.events[events:]]
        assert p.EV_WATCHDOG_RECOVERED in kinds, "no recovery event when the host came back"
        return f"injection dropped after {p.WATCHDOG_MS} ms of host silence, recovered on the next frame"

    bridge.heartbeat()
    bridge.wait(80)
    step("status request", status_request)
    step("telemetry stream", telemetry)
    step("IMU bias injection", imu_bias)
    step("IMU noise and clip injection", imu_noise_and_clip)
    step("GPS fault trigger", gps_fault)
    step("battery sag simulation", battery_sag)
    step("rejected commands", bad_value)
    step("clear faults", clear)
    if loopback:
        step("CRC rejection and resend", corrupted_frame)
        step("SIM STOP latch", sim_stop)
    step("host watchdog", watchdog)
    step("final clear", clear)
    return rows
