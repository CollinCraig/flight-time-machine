"""Full mock-serial loopback: host bridge <-> MockDevice over an in-memory link, plus firmware parity."""
from __future__ import annotations

import os
from pathlib import Path

import pytest

from flight_time_machine.hil import (BridgeError, HilBridge, LoopbackTransport, MockDevice, build_feed, run_feed,
                                     run_selftest)
from flight_time_machine.hil import parity
from flight_time_machine.hil import protocol as p
from flight_time_machine.hil.parity import RecordingDevice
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
    assert (status.fw_major, status.fw_minor) == (1, 1)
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


def test_sim_stop_stops_the_replay_source():
    bridge = make_bridge()
    device = bridge.transport.device
    sample = p.ReplaySample(accel_mg=(111, 222, -333), gyro_ddps=(40, 50, 60), batt_mv=11000, batt_ca=900)
    bridge.send(p.MSG_REPLAY_SAMPLE, sample)
    bridge.wait(40)
    assert bridge.last_imu.accel_mg == (111, 222, -333) and bridge.request_status().batt_mv == 11000
    device.sim_stop_pressed = True
    bridge.wait(30)
    device.sim_stop_pressed = False
    status = bridge.request_status()
    assert status.flags & p.ST_SIM_STOP and not status.flags & p.ST_REPLAY
    assert status.batt_mv == status.pot_mv == 15500              # the potentiometer, not the replayed pack
    bridge.wait(40)
    assert bridge.last_imu.accel_mg == (0, 0, 1000) and bridge.last_imu.flags == 0
    # While latched, new samples are refused and change nothing.
    assert bridge.command(p.MSG_REPLAY_SAMPLE, sample, check=False).result == p.ACK_DENIED
    bridge.wait(40)
    assert not device.replay_active() and bridge.last_imu.accel_mg == (0, 0, 1000)
    assert bridge.request_status().batt_mv == 15500
    # Releasing the latch does not bring the old sample back; a new one is accepted again.
    assert bridge.clear_faults().ok
    bridge.wait(40)
    assert bridge.last_imu.accel_mg == (0, 0, 1000)
    bridge.send(p.MSG_REPLAY_SAMPLE, sample)
    bridge.wait(40)
    assert bridge.last_imu.accel_mg == (111, 222, -333) and bridge.last_imu.flags & p.IS_REPLAY


def test_feed_is_not_clean_when_the_device_refuses_it(sitl_fixture):
    log = load_log(sitl_fixture)
    plan = build_feed(log, max_seconds=20.0, fault_window=(log.t_start + 50.0, log.t_start + 55.0))
    assert len(plan.commands) == 2
    clean = run_feed(make_bridge(), plan)
    assert clean["clean"] and (clean["commands_sent"], clean["commands_acked"]) == (2, 2)
    assert clean["commands_denied"] == clean["commands_unacked"] == clean["samples_refused"] == 0

    bridge = make_bridge()
    device = bridge.transport.device
    device.sim_stop_pressed = True
    bridge.wait(20)
    device.sim_stop_pressed = False                              # latched: every fault command is refused
    refused = run_feed(bridge, plan)
    assert not refused["clean"]
    assert (refused["commands_sent"], refused["commands_acked"], refused["commands_denied"]) == (2, 0, 2)
    assert refused["samples_refused"] > 100 and not refused["final_status_flags"] & (p.ST_REPLAY | p.ST_GPS_FAULT)
    assert refused["device_crc_errors"] == 0 and refused["device_seq_gaps"] == 0

    lossy = make_bridge()
    lossy.transport.corrupt_to_device = (                         # the link loses every fault command
        lambda data: b"" if len(data) > 3 and data[3] == p.MSG_GPS_FAULT else data)
    lost = run_feed(lossy, plan)
    assert not lost["clean"] and lost["commands_unacked"] == 2 and lost["commands_denied"] == 0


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
def _assert_parity(device: RecordingDevice, tmp_path) -> None:
    """Skip without a C compiler, unless FTM_REQUIRE_COMPILER is set (CI), where that is a failure."""
    if parity.find_compiler() is None and not os.environ.get("FTM_REQUIRE_COMPILER"):
        pytest.skip("no C compiler on this machine (cc, gcc, clang, or gcc inside WSL)")
    assert parity.check_parity(device, tmp_path, firmware=FIRMWARE) == len(device.expected)


def test_recording_device_checks_the_sim_stop_property():
    """The fuzz property has teeth: a model that keeps replaying while latched is caught."""
    class Leaky(RecordingDevice):
        def _clear_injections(self):
            replay = self.replay
            super()._clear_injections()
            self.replay = replay                                  # the old behaviour: SIM STOP left the replay on

    def press(device):
        device.receive(p.encode_frame(p.MSG_REPLAY_SAMPLE, 0, 0, p.ReplaySample(accel_mg=(5, 6, 7)).pack()))
        device.sim_stop_pressed = True
        for ms in range(1, 60):
            device.tick(ms)
    good = RecordingDevice()
    press(good)
    assert good.latched_frames >= 2 and good.replay_stopped == 1
    with pytest.raises(parity.ParityError, match="SIM STOP is latched"):
        press(Leaky())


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


def test_firmware_core_matches_mock_device_on_a_stopped_replay(tmp_path, sitl_fixture):
    """SIM STOP in the middle of a replay: the C core must stop the replay source exactly like the model."""
    device = RecordingDevice()
    bridge = HilBridge(LoopbackTransport(device))
    bridge.heartbeat()
    bridge.wait(40)
    bridge.battery_sim(p.BattSim(use_host_rest=False, cells=4, resistance_mohm=40))
    plan = build_feed(load_log(sitl_fixture), max_seconds=3.0, gps_fault=False)
    half = len(plan.samples) // 2
    for index, (_t, sample) in enumerate(plan.samples):
        if index == half:
            device.sim_stop_pressed = True
        bridge.send(p.MSG_REPLAY_SAMPLE, sample)
        bridge.wait(20)
    assert device.replay_stopped == 1 and device.replay_refusals >= half - 2
    assert device.latched_frames > 50 and not device.replay_active()
    _assert_parity(device, tmp_path)


def test_firmware_core_matches_mock_device_under_fuzz(tmp_path):
    device = parity.fuzz_device(6000, seed=20260101)
    assert device.parser.crc_errors > 20 and device.parser.frames_ok > 1000
    # The run must reach the SIM STOP cases, or the property check proves nothing.
    assert device.replay_stopped >= 3 and device.replay_refusals >= 10 and device.latched_frames >= 500
    _assert_parity(device, tmp_path)
