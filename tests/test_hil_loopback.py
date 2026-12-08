"""Full mock-serial loopback: host bridge <-> MockDevice over an in-memory link, plus firmware parity."""
from __future__ import annotations

import os
import random
import shutil
import subprocess
import uuid
from pathlib import Path

import pytest

from flight_time_machine.hil import (BridgeError, HilBridge, LoopbackTransport, MockDevice, build_feed, run_feed,
                                     run_selftest)
from flight_time_machine.hil import protocol as p
from flight_time_machine.ingest import load_log

FIRMWARE = Path(__file__).resolve().parents[1] / "hil_bridge" / "firmware"


def make_bridge() -> HilBridge:
    bridge = HilBridge(LoopbackTransport())
    bridge.heartbeat()
    bridge.wait(60)
    return bridge


def test_selftest_passes_every_step():
    rows = run_selftest(HilBridge(LoopbackTransport()))
    assert [row["step"] for row in rows if not row["ok"]] == []
    assert len(rows) == 12


def test_loopback_is_deterministic():
    def session() -> bytes:
        transport = LoopbackTransport()
        captured = bytearray()
        original = transport.read
        transport.read = lambda: (lambda data: (captured.extend(data), data)[1])(original())
        run_selftest(HilBridge(transport))
        return bytes(captured)
    first, second = session(), session()
    assert len(first) > 5000 and first == second


def test_status_and_telemetry_rates():
    bridge = make_bridge()
    status = bridge.request_status()
    assert (status.fw_major, status.fw_minor) == (1, 0)
    assert status.flags == p.ST_IMU_OK and status.batt_mv == status.pot_mv == 15500
    before = bridge.stats.imu_states
    bridge.wait(1000)
    assert 48 <= bridge.stats.imu_states - before <= 52          # 50 Hz IMU_STATE
    assert bridge.last_imu.accel_mg == (0, 0, 1000) and bridge.last_imu.flags == 0
    assert bridge.parser.crc_errors == 0 and bridge.parser.seq_gaps == 0


def test_imu_bias_noise_and_clip_are_exact():
    bridge = make_bridge()
    inject = p.ImuInject(bias_accel_mg=(100, -50, 0), bias_gyro_ddps=(5, 0, -5), noise_accel_mg=30,
                         noise_gyro_ddps=10, clip_accel_mg=900, seed=1234)
    assert bridge.inject_imu(inject).ok
    bridge.keep_imu_log, bridge.imu_log = True, []
    bridge.wait(400)
    samples = [state for _t, state in bridge.imu_log]
    assert len(samples) >= 18
    # Recompute the device's noise stream on the host: same generator, same seed, same order.
    rng = 1234

    def noise(amplitude):
        nonlocal rng
        rng = p.xorshift32(rng)
        return rng % (2 * amplitude + 1) - amplitude
    for state in samples:
        accel = [0 + 100 + noise(30), 0 - 50 + noise(30), 1000 + 0 + noise(30)]
        clipped = accel[2] > 900
        accel[2] = min(accel[2], 900)
        gyro = [5 + noise(10), noise(10), -5 + noise(10)]
        assert state.accel_mg == tuple(accel) and state.gyro_ddps == tuple(gyro)
        assert bool(state.flags & p.IS_CLIPPED) == clipped
    assert samples[-1].clip_count == sum(1 for s in samples if s.flags & p.IS_CLIPPED)
    assert samples[-1].clip_count > 0


def test_gps_fault_modes_and_timed_expiry():
    bridge = make_bridge()
    assert bridge.gps_fault(p.GpsFault(p.GPS_GLITCH, 150, -80)).ok
    assert bridge.request_status().gps_mode == p.GPS_GLITCH
    assert bridge.gps_fault(p.GpsFault(p.GPS_OK)).ok
    assert bridge.gps_fault(p.GpsFault(p.GPS_DROPOUT, duration_ms=120)).ok
    bridge.wait(200)
    assert bridge.request_status().gps_mode == p.GPS_OK
    kinds = [(kind, detail) for _t, kind, detail in bridge.stats.events]
    assert kinds == [(p.EV_GPS_FAULT_BEGIN, p.GPS_GLITCH), (p.EV_GPS_FAULT_END, 0),
                     (p.EV_GPS_FAULT_BEGIN, p.GPS_DROPOUT), (p.EV_GPS_FAULT_END, 0)]
    with pytest.raises(BridgeError, match="BAD_VALUE"):
        bridge.gps_fault(p.GpsFault(7))


@pytest.mark.parametrize("rest_mv, mohm, load_ca, extra_mv, expected", [
    (16800, 24, 3000, 0, 16080),        # 30 A through 24 mOhm
    (16800, 120, 2500, 0, 13800),       # an aged pack
    (16000, 0, 0, 1600, 14400),         # a plain 1.6 V step
    (12000, 500, 6000, 0, 0),           # never below zero
])
def test_battery_sag_model(rest_mv, mohm, load_ca, extra_mv, expected):
    bridge = make_bridge()
    bridge.battery_sim(p.BattSim(True, 4, rest_mv, mohm, load_ca, extra_mv))
    assert bridge.request_status().batt_mv == expected


def test_battery_sag_uses_the_replayed_current():
    bridge = make_bridge()
    bridge.battery_sim(p.BattSim(use_host_rest=False, cells=4, resistance_mohm=30))
    bridge.send(p.MSG_REPLAY_SAMPLE, p.ReplaySample(batt_mv=16000, batt_ca=2000))
    status = bridge.request_status()
    assert status.flags & p.ST_REPLAY and status.batt_mv == 16000 - 600


def test_sim_stop_latches_and_blocks_injection():
    bridge = make_bridge()
    device = bridge.transport.device
    bridge.inject_imu(p.ImuInject(bias_accel_mg=(500, 0, 0)))
    bridge.gps_fault(p.GpsFault(p.GPS_DROPOUT))
    device.sim_stop_pressed = True
    bridge.wait(20)
    device.sim_stop_pressed = False                              # a short press still latches
    status = bridge.request_status()
    assert status.flags & p.ST_SIM_STOP
    assert not status.flags & (p.ST_IMU_INJECT | p.ST_GPS_FAULT | p.ST_BATT_SIM)
    for message, payload in ((p.MSG_IMU_INJECT, p.ImuInject()), (p.MSG_GPS_FAULT, p.GpsFault(p.GPS_DROPOUT)),
                             (p.MSG_BATT_SIM, p.BattSim())):
        assert bridge.command(message, payload, check=False).result == p.ACK_DENIED
    assert bridge.clear_faults().ok
    assert not bridge.request_status().flags & p.ST_SIM_STOP
    assert bridge.inject_imu(p.ImuInject()).ok
    kinds = [kind for _t, kind, _d in bridge.stats.events]
    assert p.EV_SIM_STOP in kinds and p.EV_SIM_STOP_RELEASED in kinds


def test_watchdog_drops_injection_and_replay_after_host_silence():
    bridge = make_bridge()
    bridge.inject_imu(p.ImuInject(bias_accel_mg=(300, 0, 0)))
    bridge.send(p.MSG_REPLAY_SAMPLE, p.ReplaySample())
    bridge.transport.wait(p.WATCHDOG_MS - 100)                   # silent, but still inside the limit
    bridge.poll()
    assert p.EV_WATCHDOG not in [kind for _t, kind, _d in bridge.stats.events]
    bridge.transport.wait(300)
    bridge.poll()
    assert p.EV_WATCHDOG in [kind for _t, kind, _d in bridge.stats.events]
    assert bridge.status.flags & p.ST_WATCHDOG or bridge.request_status() is not None
    status = bridge.request_status()                             # the host is back
    assert not status.flags & (p.ST_IMU_INJECT | p.ST_WATCHDOG | p.ST_REPLAY)
    bridge.wait(40)
    assert p.EV_WATCHDOG_RECOVERED in [kind for _t, kind, _d in bridge.stats.events]


def test_heartbeats_keep_the_watchdog_quiet():
    bridge = make_bridge()
    bridge.inject_imu(p.ImuInject(bias_accel_mg=(300, 0, 0)))
    bridge.wait(4000)                                            # bridge.wait sends heartbeats
    assert bridge.request_status().flags & p.ST_IMU_INJECT
    assert bridge.stats.events == []


def test_corrupted_command_is_resent_and_lost_link_times_out():
    bridge = make_bridge()
    transport = bridge.transport
    hits = {"n": 0}

    def corrupt_first(data: bytes) -> bytes:
        hits["n"] += 1
        return data[:-1] + bytes((data[-1] ^ 0x01,)) if hits["n"] == 1 else data
    transport.corrupt_to_device = corrupt_first
    assert bridge.battery_sim(p.BattSim(True, 4, 16000, 10, 1000)).ok
    assert bridge.stats.retries == 1
    transport.corrupt_to_device = None
    assert bridge.request_status().rx_crc_errors == 1

    transport.corrupt_to_device = lambda data: b""               # the cable is unplugged
    with pytest.raises(BridgeError, match="no acknowledgement"):
        bridge.clear_faults()
    assert bridge.stats.timeouts == 1


def test_corrupted_telemetry_is_counted_by_the_host():
    bridge = make_bridge()
    state = {"n": 0}

    def flip_some(data: bytes) -> bytes:
        state["n"] += 1
        return data[:5] + bytes((data[5] ^ 0x80,)) + data[6:] if state["n"] % 10 == 0 else data
    bridge.transport.corrupt_to_host = flip_some
    bridge.wait(1000)
    assert bridge.parser.crc_errors >= 4
    assert bridge.stats.imu_states > 30                          # the rest of the stream still decodes


def test_unknown_and_malformed_commands_are_refused():
    bridge = make_bridge()
    assert bridge.command(0x42, b"abc", check=False).result == p.ACK_UNSUPPORTED
    assert bridge.command(p.MSG_ACK, p.Ack(1, 2, 0), check=False).result == p.ACK_UNSUPPORTED
    assert bridge.command(p.MSG_IMU_INJECT, b"\x00" * 19, check=False).result == p.ACK_BAD_LENGTH
    assert bridge.command(p.MSG_BATT_SIM, p.BattSim(cells=13), check=False).result == p.ACK_BAD_VALUE
    assert bridge.request_status().flags == p.ST_IMU_OK


def test_tx_queue_overflow_drops_telemetry_but_never_an_ack():
    device = MockDevice()
    for i in range(40):                                          # 40 commands arrive before a single tick
        device.receive(p.encode_frame(p.MSG_BATT_SIM, i, 0, p.BattSim(True, 4, 16000, 10, 100).pack()))
    assert device.tx_dropped == 24
    parser = p.FrameParser()
    frames = []
    for ms in range(1, 400):
        frames += parser.feed(device.tick(ms))
    acks = [p.decode_payload(f).acked_seq for f in frames if f.type == p.MSG_ACK]
    assert acks == list(range(24, 40))                           # the newest 16 survive, in order


def test_replay_feed_from_a_real_log(sitl_fixture):
    log = load_log(sitl_fixture)
    plan = build_feed(log, rate_hz=50.0, max_seconds=20.0, fault_window=(log.t_start + 50.0, log.t_start + 55.0))
    assert len(plan.samples) == 1000 and plan.duration_ms == 19980
    assert [kind for _t, kind, _payload in plan.commands] == [p.MSG_GPS_FAULT, p.MSG_GPS_FAULT]
    first = plan.samples[0][1]
    assert 850 < abs(first.accel_mg[2]) < 1150                   # one g on the Z axis while on the ground
    assert 15000 < first.batt_mv <= 16800 and first.gps_fix >= 3
    assert plan.digest() == build_feed(log, rate_hz=50.0, max_seconds=20.0,
                                       fault_window=(log.t_start + 50.0, log.t_start + 55.0)).digest()

    bridge = HilBridge(LoopbackTransport())
    bridge.keep_imu_log = True
    result = run_feed(bridge, plan)
    assert result["frames_sent"] == 1002 and result["commands_acked"] == 2
    assert result["device_crc_errors"] == 0 and result["device_seq_gaps"] == 0
    assert result["host_crc_errors"] == 0 and result["host_seq_gaps"] == 0
    assert result["final_status_flags"] & p.ST_REPLAY
    replayed = [state for _t, state in bridge.imu_log if state.flags & p.IS_REPLAY]
    assert len(replayed) > 900
    sent = {sample.accel_mg for _t, sample in plan.samples}
    assert all(state.accel_mg in sent for state in replayed)     # the device echoes exactly what was fed
    kinds = [event["kind"] for event in result["events"]]
    assert kinds.count(p.EV_GPS_FAULT_BEGIN) == 1 and kinds.count(p.EV_GPS_FAULT_END) == 1


def test_replay_feed_with_injection_reports_clipping(sitl_fixture):
    plan = build_feed(load_log(sitl_fixture), max_seconds=5.0, gps_fault=False)
    bridge = make_bridge()
    bridge.inject_imu(p.ImuInject(noise_accel_mg=50, clip_accel_mg=700, seed=3))
    result = run_feed(bridge, plan)
    assert result["clip_count"] > 200
    assert result["final_status_flags"] & p.ST_IMU_INJECT


def test_feed_needs_a_flight():
    from flight_time_machine.ingest.model import FlightLog
    with pytest.raises(ValueError, match="arming event"):
        build_feed(FlightLog(path="empty.bin", autopilot="ardupilot"))


# ---- firmware parity: the C core the sketch runs, compiled on this machine, against MockDevice ----------
class RecordingDevice(MockDevice):
    """A MockDevice that writes down everything done to it, as a script for the C harness."""

    def __init__(self):
        object.__setattr__(self, "script", [])
        object.__setattr__(self, "expected", [])
        super().__init__()

    def __setattr__(self, name, value):
        if name == "sim_stop_pressed" and getattr(self, name, None) is not None and value != getattr(self, name):
            self.script.append(f"P {int(bool(value))}")
        elif name == "pot_mv" and hasattr(self, "pot_mv"):
            self.script.append(f"V {int(value)}")
        elif name == "sensor_accel_mg" and hasattr(self, "sensor_gyro_ddps"):
            self.script.append("A %d %d %d %d %d %d" % (*value, *self.sensor_gyro_ddps))
        elif name == "imu_ok" and hasattr(self, "imu_ok"):
            self.script.append(f"I {int(bool(value))}")
        object.__setattr__(self, name, value)

    def receive(self, data: bytes) -> None:
        for i in range(0, len(data), 180):
            self.script.append("R " + data[i:i + 180].hex())
        super().receive(data)

    def tick(self, now_ms: int) -> bytes:
        self.script.append(f"T {now_ms}")
        out = super().tick(now_ms)
        if out:
            self.expected.append(f"{now_ms} {out.hex()}")
        return out


def _compiler():
    """A C compiler as (argv prefix, kind), or None. On Windows the compiler inside WSL is used."""
    for name in ("cc", "gcc", "clang"):
        if shutil.which(name):
            return [name], "native"
    if os.name == "nt" and shutil.which("wsl.exe"):
        distro = os.environ.get("FTM_WSL_DISTRO")
        prefix = ["wsl.exe"] + (["-d", distro] if distro else [])
        try:
            probe = subprocess.run(prefix + ["--exec", "gcc", "--version"], capture_output=True, timeout=60)
        except (OSError, subprocess.TimeoutExpired):
            return None
        if probe.returncode == 0:
            return prefix, "wsl"
    return None


def _run_harness(script: list[str], tmp_path: Path) -> list[str]:
    compiler = _compiler()
    if compiler is None:
        pytest.skip("no C compiler on this machine (cc, gcc, clang, or gcc inside WSL)")
    prefix, kind = compiler
    flags = ["-std=c99", "-Wall", "-Wextra", "-Werror", "-O1", "-I", "ftm_hil_bridge"]
    text = "\n".join(script) + "\n"
    if kind == "native":
        binary = tmp_path / "ftm_core_harness"
        subprocess.run(prefix + flags + ["-o", str(binary), "host_test/ftm_core_harness.c"], cwd=FIRMWARE,
                       check=True, capture_output=True, timeout=120)
        run = subprocess.run([str(binary)], input=text, capture_output=True, text=True, check=True, timeout=120)
    else:
        binary = f"/tmp/ftm-core-harness-{uuid.uuid4().hex[:12]}"
        base = prefix + ["--cd", str(FIRMWARE), "--exec"]
        try:
            subprocess.run(base + ["gcc"] + flags + ["-o", binary, "host_test/ftm_core_harness.c"], check=True,
                           capture_output=True, timeout=180)
            run = subprocess.run(prefix + ["--exec", binary], input=text, capture_output=True, text=True,
                                 check=True, timeout=180)
        finally:
            subprocess.run(prefix + ["--exec", "rm", "-f", binary], capture_output=True, timeout=60)
    return run.stdout.split("\n")


def _assert_parity(device: RecordingDevice, tmp_path: Path) -> None:
    lines = [line.strip() for line in _run_harness(device.script, tmp_path) if line.strip()]
    assert lines[-1] == (f"END {device.parser.frames_ok & 0xFFFF} {device.parser.crc_errors & 0xFFFF} "
                         f"{device.parser.seq_gaps & 0xFFFF} {device.tx_dropped}")
    produced = lines[:-1]
    assert len(produced) == len(device.expected)
    for got, want in zip(produced, device.expected):
        assert got == want, f"firmware core and MockDevice disagree:\n  C:      {got}\n  Python: {want}"


def test_firmware_core_matches_mock_device_on_the_selftest(tmp_path):
    device = RecordingDevice()
    rows = run_selftest(HilBridge(LoopbackTransport(device)))
    assert all(row["ok"] for row in rows)
    assert len(device.expected) > 200
    _assert_parity(device, tmp_path)


def test_firmware_core_matches_mock_device_on_a_replay(tmp_path, sitl_fixture):
    device = RecordingDevice()
    bridge = HilBridge(LoopbackTransport(device))
    bridge.heartbeat()
    bridge.wait(40)
    bridge.inject_imu(p.ImuInject(bias_accel_mg=(20, -10, 5), noise_accel_mg=60, noise_gyro_ddps=25,
                                  clip_accel_mg=1100, seed=99))
    bridge.battery_sim(p.BattSim(use_host_rest=False, cells=4, resistance_mohm=40, extra_sag_mv=120))
    run_feed(bridge, build_feed(load_log(sitl_fixture), max_seconds=8.0,
                                fault_window=(46.0, 49.0)))
    _assert_parity(device, tmp_path)


def test_firmware_core_matches_mock_device_under_fuzz(tmp_path):
    rng = random.Random(20260101)
    device = RecordingDevice()
    now, seq = 0, 0
    sizes = dict(p.PAYLOAD_SIZES)
    for _ in range(6000):
        roll = rng.random()
        if roll < 0.45:
            now += rng.choice((1, 1, 1, 2, 3, 5, 7, 20, 40)) if rng.random() < 0.98 else rng.randint(400, 2500)
            device.tick(now)
        elif roll < 0.80:
            kind = rng.choice(list(sizes) + [0x33, 0x7F, 0xEE])
            length = sizes.get(kind, 0) if rng.random() < 0.9 else rng.randint(0, 64)
            payload = bytes(rng.randrange(256) for _ in range(length))
            if kind == p.MSG_BATT_SIM and length == 10 and rng.random() < 0.8:
                payload = bytes((payload[0], rng.randint(1, 12))) + payload[2:]
            if kind == p.MSG_GPS_FAULT and length == 8 and rng.random() < 0.8:
                payload = bytes((rng.randint(0, 2),)) + payload[1:]
            frame = bytearray(p.encode_frame(kind, seq, now, payload))
            seq = (seq + rng.choice((1, 1, 1, 1, 2))) & 0xFFFF
            if rng.random() < 0.08:
                frame[rng.randrange(len(frame))] ^= 1 << rng.randrange(8)
            if rng.random() < 0.05:
                frame = frame[:rng.randrange(1, len(frame))]       # a truncated frame
            device.receive(bytes(frame))
        elif roll < 0.90:
            junk = bytes(rng.choice((0xA5, 0x5A, 0x01, rng.randrange(256))) for _ in range(rng.randint(1, 90)))
            device.receive(junk)
        elif roll < 0.94:
            device.sim_stop_pressed = not device.sim_stop_pressed
        elif roll < 0.97:
            device.sensor_gyro_ddps = tuple(rng.randint(-3000, 3000) for _ in range(3))
            device.sensor_accel_mg = tuple(rng.randint(-4000, 4000) for _ in range(3))
        elif roll < 0.99:
            device.pot_mv = rng.randint(12800, 16800)
        else:
            device.imu_ok = not device.imu_ok
    assert device.parser.crc_errors > 20 and device.parser.frames_ok > 1000
    _assert_parity(device, tmp_path)
