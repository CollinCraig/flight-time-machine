"""HIL bridge wire protocol: framing, CRC-16/CCITT, payloads, stream resynchronisation."""
from __future__ import annotations

import random
import re
import struct
from pathlib import Path

import pytest

from flight_time_machine.hil import protocol as p

FIRMWARE = Path(__file__).resolve().parents[1] / "hil_bridge" / "firmware" / "ftm_hil_bridge"


def test_crc16_ccitt_false_check_value():
    assert p.crc16_ccitt(b"123456789") == 0x29B1          # the catalogue check value for CRC-16/CCITT-FALSE
    assert p.crc16_ccitt(b"") == 0xFFFF
    assert p.crc16_ccitt(b"\x00") == 0xE1F0
    # Chaining equals one pass.
    assert p.crc16_ccitt(b"6789", p.crc16_ccitt(b"12345")) == 0x29B1


def test_xorshift32_reference_sequence():
    state, seen = 1, []
    for _ in range(4):
        state = p.xorshift32(state)
        seen.append(state)
    assert seen == [270369, 67634689, 2647435461, 307599695]


def test_frame_layout_is_exact():
    raw = p.encode_frame(p.MSG_GPS_FAULT, 0x1234, 0xA1B2C3D4, p.GpsFault(p.GPS_DROPOUT, duration_ms=500).pack())
    assert raw[0:2] == bytes((0xA5, 0x5A))
    assert raw[2] == 1 and raw[3] == 0x11
    assert raw[4:6] == bytes((0x34, 0x12))                     # little endian sequence
    assert raw[6:10] == bytes((0xD4, 0xC3, 0xB2, 0xA1))        # little endian timestamp
    assert raw[10] == 8 and len(raw) == 11 + 8 + 2
    assert struct.unpack("<H", raw[-2:])[0] == p.crc16_ccitt(raw[2:-2])
    assert raw.hex() == "a55a" "01" "11" "3412" "d4c3b2a1" "08" "0100" "0000" "0000" "f401" "046f"   # golden vector


def test_frame_round_trip_for_every_payload():
    payloads = [
        (p.MSG_HEARTBEAT, p.Heartbeat(1)),
        (p.MSG_IMU_INJECT, p.ImuInject((120, -40, 5), (-300, 0, 77), 25, 12, 1800, 4242)),
        (p.MSG_GPS_FAULT, p.GpsFault(p.GPS_GLITCH, -150, 220, 6000)),
        (p.MSG_BATT_SIM, p.BattSim(True, 4, 16800, 24, 2500, 350)),
        (p.MSG_REPLAY_SAMPLE, p.ReplaySample((12, -7, -1003), (15, -22, 3), 15870, 2231, 3, p.RS_ARMED | p.RS_FAULT)),
        (p.MSG_ACK, p.Ack(p.MSG_BATT_SIM, 77, p.ACK_BAD_VALUE)),
        (p.MSG_STATUS, p.Status(p.ST_IMU_OK | p.ST_REPLAY, p.GPS_DROPOUT, 15500, 15502, 900, 1, 2, 1, 0)),
        (p.MSG_IMU_STATE, p.ImuState((1, 2, -998), (-4, 5, 6), 9, p.IS_CLIPPED)),
        (p.MSG_FAULT_EVENT, p.FaultEvent(p.EV_WATCHDOG, 0)),
    ]
    parser = p.FrameParser()
    stream = b"".join(p.encode_frame(kind, seq, 1000 + seq, payload.pack())
                      for seq, (kind, payload) in enumerate(payloads))
    frames = parser.feed(stream)
    assert [f.type for f in frames] == [kind for kind, _ in payloads]
    assert [f.seq for f in frames] == list(range(len(payloads)))
    for frame, (_kind, payload) in zip(frames, payloads):
        assert p.decode_payload(frame) == payload
        assert len(frame.payload) == p.PAYLOAD_SIZES[frame.type]
    assert (parser.frames_ok, parser.crc_errors, parser.seq_gaps, parser.bytes_dropped) == (len(payloads), 0, 0, 0)


def test_empty_payload_messages():
    parser = p.FrameParser()
    frames = parser.feed(p.encode_frame(p.MSG_CLEAR_FAULTS, 0, 0) + p.encode_frame(p.MSG_REQUEST_STATUS, 1, 5))
    assert [f.name for f in frames] == ["CLEAR_FAULTS", "REQUEST_STATUS"]
    assert all(p.decode_payload(f) is None for f in frames)


def test_values_are_clamped_not_wrapped():
    inject = p.ImuInject.unpack(p.ImuInject(bias_accel_mg=(99999, -99999, 0), noise_accel_mg=70000).pack())
    assert inject.bias_accel_mg == (32767, -32768, 0)
    assert inject.noise_accel_mg == 65535


@pytest.mark.parametrize("chunk", [1, 2, 3, 7, 13, 64, 1000])
def test_parser_is_independent_of_chunking(chunk):
    rng = random.Random(5)
    stream = b"".join(p.encode_frame(p.MSG_REPLAY_SAMPLE, seq, seq * 20, p.ReplaySample(
        tuple(rng.randint(-2000, 2000) for _ in range(3)), tuple(rng.randint(-500, 500) for _ in range(3)),
        rng.randint(12000, 16800), rng.randint(0, 4000), 3, 1).pack()) for seq in range(40))
    parser = p.FrameParser()
    frames = []
    for i in range(0, len(stream), chunk):
        frames += parser.feed(stream[i:i + chunk])
    assert len(frames) == 40 and parser.crc_errors == 0 and parser.seq_gaps == 0


def test_every_single_bit_flip_is_rejected():
    good = p.encode_frame(p.MSG_BATT_SIM, 3, 12345, p.BattSim(True, 4, 16800, 24, 3000, 0).pack())
    for byte in range(2, len(good)):                          # every bit after the sync
        for bit in range(8):
            bad = bytearray(good)
            bad[byte] ^= 1 << bit
            assert p.FrameParser().feed(bytes(bad)) == [], f"flip at byte {byte} bit {bit} was accepted"


def test_resync_after_garbage_and_corruption():
    frames = [p.encode_frame(p.MSG_HEARTBEAT, seq, seq, p.Heartbeat(0).pack()) for seq in range(4)]
    corrupted = bytearray(frames[1])
    corrupted[12] ^= 0xFF
    stream = b"\x00\xa5\x13\x37" + frames[0] + bytes(corrupted) + b"\xa5\x5a\x01" + frames[2] + b"\xff" + frames[3]
    parser = p.FrameParser()
    got = parser.feed(stream)
    assert [f.seq for f in got] == [0, 2, 3]
    # Two rejections: the corrupted frame, and the stray "A5 5A 01" header that swallowed real bytes.
    assert parser.crc_errors == 2
    assert parser.seq_gaps == 1                               # sequence 1 never arrived
    assert parser.bytes_dropped > 0


def test_sync_split_across_reads():
    frame = p.encode_frame(p.MSG_HEARTBEAT, 9, 9, p.Heartbeat(1).pack())
    parser = p.FrameParser()
    assert parser.feed(b"junk" + frame[:1]) == []             # a lone SYNC1 at the end is kept
    assert [f.seq for f in parser.feed(frame[1:])] == [9]


def test_sequence_wraps_without_a_gap():
    parser = p.FrameParser()
    for seq in (65534, 65535, 0, 1):
        parser.feed(p.encode_frame(p.MSG_HEARTBEAT, seq, 0, p.Heartbeat().pack()))
    assert parser.frames_ok == 4 and parser.seq_gaps == 0


def test_oversized_payload_is_refused_and_bad_length_is_reported():
    with pytest.raises(p.ProtocolError):
        p.encode_frame(p.MSG_HEARTBEAT, 0, 0, bytes(65))
    with pytest.raises(p.ProtocolError):
        p.decode_payload(p.Frame(p.MSG_STATUS, 0, 0, b"\x00"))
    with pytest.raises(p.ProtocolError):
        p.decode_payload(p.Frame(0x7E, 0, 0, b""))


def _defines(name: str) -> dict[str, int]:
    text = (FIRMWARE / name).read_text(encoding="utf-8")
    found = {}
    for match in re.finditer(r"^#define\s+(FTM_\w+)\s+\(?(0x[0-9A-Fa-f]+|\d+)[uUlL]*\)?", text, re.MULTILINE):
        found[match.group(1)] = int(match.group(2), 0)
    return found


def test_firmware_header_matches_the_python_protocol():
    c = _defines("ftm_protocol.h")
    assert (c["FTM_SYNC1"], c["FTM_SYNC2"], c["FTM_VERSION"]) == (p.SYNC1, p.SYNC2, p.VERSION)
    assert (c["FTM_HEADER_LEN"], c["FTM_MAX_PAYLOAD"], c["FTM_BAUD"]) == (p.HEADER_LEN, p.MAX_PAYLOAD, p.BAUD)
    for name, value in vars(p).items():
        if name.startswith(("MSG_", "ACK_", "GPS_", "ST_", "IS_", "EV_")) and isinstance(value, int):
            assert c[f"FTM_{name}"] == value, name
    lengths = {"HEARTBEAT": p.MSG_HEARTBEAT, "IMU_INJECT": p.MSG_IMU_INJECT, "GPS_FAULT": p.MSG_GPS_FAULT,
               "BATT_SIM": p.MSG_BATT_SIM, "REPLAY_SAMPLE": p.MSG_REPLAY_SAMPLE, "ACK": p.MSG_ACK,
               "STATUS": p.MSG_STATUS, "IMU_STATE": p.MSG_IMU_STATE, "FAULT_EVENT": p.MSG_FAULT_EVENT}
    for name, msg in lengths.items():
        assert c[f"FTM_LEN_{name}"] == p.PAYLOAD_SIZES[msg], name
    assert c["FTM_WATCHDOG_MS"] == p.WATCHDOG_MS
    assert c["FTM_STATUS_PERIOD_MS"] == p.STATUS_PERIOD_MS
    assert c["FTM_IMU_PERIOD_MS"] == p.IMU_PERIOD_MS
    assert c["FTM_TX_GAP_MS"] == p.TX_GAP_MS


def test_firmware_core_constants_match_the_mock_device():
    from flight_time_machine.hil import device
    c = _defines("ftm_core.h")
    assert (c["FTM_FW_MAJOR"], c["FTM_FW_MINOR"]) == (device.MockDevice.FW_MAJOR, device.MockDevice.FW_MINOR)
    assert c["FTM_TX_QUEUE_FRAMES"] == device.TX_QUEUE_FRAMES
    assert _defines("ftm_protocol.h")["FTM_REPLAY_TIMEOUT_MS"] == device.REPLAY_TIMEOUT_MS
    longest = max(p.PAYLOAD_SIZES[m] for m in (p.MSG_ACK, p.MSG_STATUS, p.MSG_IMU_STATE, p.MSG_FAULT_EVENT))
    assert p.HEADER_LEN + longest + 2 <= c["FTM_TX_SLOT_BYTES"]


def test_sketch_uses_the_bench_pin_map_and_baud():
    sketch = (FIRMWARE / "ftm_hil_bridge.ino").read_text(encoding="utf-8")
    for line in ("#define PIN_SIM_STOP          2", "#define PIN_POT_BATT          A0",
                 "#define PIN_LED_RED           8", "#define PIN_LED_GREEN         9",
                 "#define PIN_SERVO             10"):
        assert line in sketch
    assert "Serial.begin(FTM_BAUD)" in sketch and "1200" in sketch   # the 1200 baud warning stays in the header
    assert "setClock(100000UL)" in sketch
