"""``ftm selftest``: a fast offline check that this installation still fails closed.

Every check has a stable id and runs without hardware, a simulator or a flight log. The
firmware check compiles the C99 core shipped with the package and compares it with the Python
model; it is skipped (not failed) when there is no C compiler. It never compiles sources from the
current directory.
"""
from __future__ import annotations

import copy

FUZZ_OPERATIONS = 500


def _scorecard(name: str) -> dict:
    """The smallest scorecard the diff accepts: a healthy flight with every gate measurable."""
    return {
        "schema": "ftm.scorecard/1", "log": {"file": name + ".bin"}, "status": "PASS", "score": 95.0,
        "subsystems": {},
        "metrics": {"estimator": {"max_ratio": 0.2, "ekf_failsafe_count": 0, "position_lost_s": 0.0},
                    "tracking": {"alt_overshoot_m": 0.1}, "landing": {"cep50_cm": 12.0}},
    }


def check_protocol() -> str:
    from .hil import protocol as p
    assert p.crc16_ccitt(b"123456789") == 0x29B1, "CRC-16/CCITT-FALSE check value is wrong"
    raw = p.encode_frame(p.MSG_GPS_FAULT, 7, 1234, p.GpsFault(p.GPS_DROPOUT, duration_ms=50).pack())
    parser = p.FrameParser()
    frames = parser.feed(raw[:5] + raw[5:])
    assert len(frames) == 1 and p.decode_payload(frames[0]).duration_ms == 50, "a frame did not round-trip"
    damaged = bytearray(raw)
    damaged[9] ^= 0x10
    assert p.FrameParser().feed(bytes(damaged)) == [], "a corrupted frame was accepted"
    return "CRC check value, frame round trip, corrupted frame rejected"


def check_loopback() -> str:
    from .hil import HilBridge, LoopbackTransport, run_selftest
    rows = run_selftest(HilBridge(LoopbackTransport()))
    failed = [row["step"] for row in rows if not row["ok"]]
    assert not failed, "failed steps: " + ", ".join(failed)
    return f"{len(rows)} of {len(rows)} bridge steps passed on the mock device"


def check_sim_stop() -> str:
    from .hil import HilBridge, LoopbackTransport
    from .hil import protocol as p
    bridge = HilBridge(LoopbackTransport())
    device = bridge.transport.device
    bridge.heartbeat()
    bridge.wait(60)
    sample = p.ReplaySample(accel_mg=(111, 222, -333), batt_mv=11000)
    bridge.send(p.MSG_REPLAY_SAMPLE, sample)
    bridge.wait(40)
    assert bridge.last_imu.accel_mg == (111, 222, -333), "the replay source did not start"
    device.sim_stop_pressed = True
    bridge.wait(30)
    device.sim_stop_pressed = False
    refused = bridge.command(p.MSG_REPLAY_SAMPLE, sample, check=False)
    assert refused.result == p.ACK_DENIED, "a replay sample was accepted while SIM STOP is latched"
    bridge.wait(40)
    status = bridge.request_status()
    assert status.flags & p.ST_SIM_STOP and not status.flags & p.ST_REPLAY, f"flags 0x{status.flags:02X}"
    assert bridge.last_imu.accel_mg == tuple(device.sensor_accel_mg), "replayed values are still reported"
    assert status.batt_mv == device.pot_mv, "the replayed pack voltage is still reported"
    return "SIM STOP stopped the replay source and refused new samples"


def check_feed_refusal() -> str:
    from .hil import FeedPlan, HilBridge, LoopbackTransport, run_feed
    from .hil import protocol as p
    plan = FeedPlan(rate_hz=50.0, samples=[(20 * i, p.ReplaySample(accel_mg=(0, 0, 1000))) for i in range(25)],
                    commands=[(100, p.MSG_GPS_FAULT, p.GpsFault(p.GPS_DROPOUT)),
                              (300, p.MSG_GPS_FAULT, p.GpsFault(p.GPS_OK))], source="selftest")
    accepted = run_feed(HilBridge(LoopbackTransport()), plan)
    assert accepted["clean"] and accepted["commands_acked"] == 2, f"a healthy feed is not clean: {accepted}"
    bridge = HilBridge(LoopbackTransport())
    bridge.heartbeat()
    bridge.transport.device.sim_stop_pressed = True
    bridge.wait(20)
    bridge.transport.device.sim_stop_pressed = False
    refused = run_feed(bridge, plan)
    assert not refused["clean"] and refused["commands_denied"] == 2, "a refused feed was reported clean"
    return "an accepted feed is clean; a feed refused by SIM STOP is not"


def check_fail_closed() -> str:
    from . import diff
    base = _scorecard("baseline")
    assert diff.compare(base, copy.deepcopy(base))["verdict"] == "PASS", "identical flights do not pass"
    empty = dict(_scorecard("empty"), metrics={})
    for options in ({}, {"allow_na": True}):
        try:
            verdict = diff.compare(base, empty, **options)["verdict"]
        except diff.DiffError:
            continue                                  # a candidate with nothing to grade is an error
        raise AssertionError(f"a candidate without any data gave the verdict {verdict}")
    partial = _scorecard("partial")
    del partial["metrics"]["landing"]
    assert diff.compare(base, partial)["verdict"] == "FAIL", "a candidate that lost a measurement passed"
    assert diff.compare(base, partial, allow_na=True, require_graded=5)["verdict"] == "NO_DATA", \
        "too few graded gates passed"
    broken = _scorecard("nan")
    broken["metrics"]["tracking"]["alt_overshoot_m"] = float("nan")
    broken["metrics"]["landing"]["cep50_cm"] = float("inf")
    card = diff.compare(base, broken)
    assert card["verdict"] == "FAIL" and set(card["no_data_gates"]) == {"alt_overshoot_m", "landing_cep_cm"}, \
        "a candidate with NaN or infinite measurements passed"
    try:
        diff.load_gates(None, {"alt_overshoot_m": {"max": float("nan")}})
    except diff.DiffError:
        pass
    else:
        raise AssertionError("a NaN gate limit was accepted")
    return "missing data, NaN, infinity and a NaN limit can never give PASS"


def check_firmware() -> str:
    from .hil import parity
    device = parity.fuzz_device(FUZZ_OPERATIONS)
    frames = parity.check_parity(device)
    mode = " under ASan and UBSan" if parity.sanitize_requested() else ""
    return f"C99 core equals the Python model on {FUZZ_OPERATIONS} fuzz operations ({frames} frames){mode}"


CHECKS = (
    ("protocol.frames", check_protocol),
    ("hil.loopback", check_loopback),
    ("hil.sim_stop_replay", check_sim_stop),
    ("hil.feed_refusal", check_feed_refusal),
    ("diff.fail_closed", check_fail_closed),
    ("firmware.parity", check_firmware),
)


def run_checks(firmware: bool = True, log=None, require_firmware: bool = False) -> list[dict]:
    """Run every check. Returns one ``{"id", "status", "detail"}`` row each; status is pass, fail or skip.

    With ``require_firmware`` a firmware check that cannot run is a failure, not a skip.
    """
    from .hil import parity
    rows = []
    for check_id, check in CHECKS:
        skip = None
        if check_id == "firmware.parity":
            if not firmware:
                skip = "skipped on request"
            elif parity.firmware_dir() is None:
                skip = "the firmware sources are not installed with this package"
            elif parity.find_compiler() is None:
                skip = "no C compiler on this machine (cc, gcc, clang, or gcc inside WSL)"
        if skip:
            row = {"id": check_id, "status": "fail" if require_firmware else "skip", "detail": skip}
        else:
            try:
                row = {"id": check_id, "status": "pass", "detail": check()}
            except Exception as error:  # a self-test reports every failure instead of stopping at the first
                row = {"id": check_id, "status": "fail", "detail": str(error) or type(error).__name__}
        rows.append(row)
        if log:
            log(f"  {row['status']:<4} {check_id}: {row['detail']}")
    return rows
