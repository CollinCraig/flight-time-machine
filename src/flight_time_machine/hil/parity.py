"""Firmware parity: the C99 core the sketch runs, compiled on this machine, against ``MockDevice``.

``RecordingDevice`` writes down everything done to it as a script for the C harness in
``hil_bridge/firmware/host_test``. ``check_parity`` compiles the harness, replays the script
and requires the same bytes at the same milliseconds. Equal output only proves that the two
implementations agree, so ``RecordingDevice`` also checks a safety property on every frame
it queues: while SIM STOP is latched, the device reports its real sensors and nothing else.

Set ``FTM_HARNESS_SANITIZE=1`` to build the harness with AddressSanitizer and
UndefinedBehaviorSanitizer; any report then fails the run.
"""
from __future__ import annotations

import os
import random
import subprocess
import tempfile
import uuid
from pathlib import Path

from ..guards import find_program, windows_system_program
from . import protocol as p
from .device import MockDevice

BASE_FLAGS = ["-std=c99", "-Wall", "-Wextra", "-Werror", "-O1", "-I", "ftm_hil_bridge"]
SANITIZE_FLAGS = ["-g", "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-fno-omit-frame-pointer"]
SANITIZE_ENV = "FTM_HARNESS_SANITIZE"
FIRMWARE_ENV = "FTM_FIRMWARE_DIR"
HARNESS_SOURCE = "host_test/ftm_core_harness.c"
INJECTED_STATUS = p.ST_REPLAY | p.ST_GPS_FAULT | p.ST_BATT_SIM | p.ST_IMU_INJECT


class ParityError(AssertionError):
    """The C core and the Python model disagree, a safety property failed, or the harness did not run."""


class RecordingDevice(MockDevice):
    """A MockDevice that writes down everything done to it, as a script for the C harness."""

    def __init__(self):
        object.__setattr__(self, "script", [])
        object.__setattr__(self, "expected", [])
        object.__setattr__(self, "latched_frames", 0)        # frames checked against the SIM STOP property
        object.__setattr__(self, "replay_refusals", 0)       # REPLAY_SAMPLE frames refused while latched
        object.__setattr__(self, "replay_stopped", 0)        # times SIM STOP cut an active replay source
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
        if self.sim_stop_pressed and not self.sim_stop_latched and self.replay is not None:
            self.replay_stopped += 1
        out = super().tick(now_ms)
        if out:
            self.expected.append(f"{now_ms} {out.hex()}")
        return out

    def _ack(self, frame: p.Frame, result: int) -> None:
        if frame.type == p.MSG_REPLAY_SAMPLE and result == p.ACK_DENIED:
            self.replay_refusals += 1
        super()._ack(frame, result)

    def _queue_frame(self, msg_type: int, payload: bytes, droppable: bool = False) -> None:
        # The safety property, checked on the bytes that go to the wire (and so on the C core
        # too, which must produce the same bytes): a latched SIM STOP means real sensors only.
        if self.sim_stop_latched and msg_type == p.MSG_IMU_STATE:
            state = p.ImuState.unpack(payload)
            if (state.accel_mg != tuple(self.sensor_accel_mg) or state.gyro_ddps != tuple(self.sensor_gyro_ddps)
                    or state.flags):
                raise ParityError(f"SIM STOP is latched at {self.now_ms} ms but IMU_STATE is {state}, "
                                  f"sensors read {self.sensor_accel_mg} {self.sensor_gyro_ddps}")
            self.latched_frames += 1
        elif self.sim_stop_latched and msg_type == p.MSG_STATUS:
            status = p.Status.unpack(payload)
            if status.flags & INJECTED_STATUS or status.batt_mv != self.pot_mv or status.gps_mode != p.GPS_OK:
                raise ParityError(f"SIM STOP is latched at {self.now_ms} ms but STATUS is {status}, "
                                  f"the potentiometer reads {self.pot_mv} mV")
            self.latched_frames += 1
        super()._queue_frame(msg_type, payload, droppable)


def fuzz_device(operations: int = 6000, seed: int = 20260101) -> RecordingDevice:
    """Drive a RecordingDevice with random valid, corrupted, truncated and nonsense input."""
    rng = random.Random(seed)
    device = RecordingDevice()
    now, seq = 0, 0
    sizes = dict(p.PAYLOAD_SIZES)
    for _ in range(operations):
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
    return device


def firmware_dir() -> Path | None:
    """The firmware sources to compile, or None.

    Looked for in ``FTM_FIRMWARE_DIR`` (set on purpose), in the copy shipped inside this package
    (a wheel install), and in ``hil_bridge/firmware`` of the repository checkout this module was
    loaded from (an editable install or a test run). Never under the current directory: the
    self-test compiles and runs what it finds, so a cloned repository or an unpacked log bundle
    must not be able to supply that code.
    """
    here = Path(__file__).resolve()
    places = [here.parent / "firmware"]
    if len(here.parents) > 3 and here.parents[2].name == "src" and (here.parents[3] / "pyproject.toml").is_file():
        places.append(here.parents[3] / "hil_bridge" / "firmware")
    if os.environ.get(FIRMWARE_ENV):
        places.insert(0, Path(os.environ[FIRMWARE_ENV]))
    return next((path.resolve() for path in places if (path / HARNESS_SOURCE).is_file()), None)


def find_compiler():
    """A C compiler as (argv prefix, kind), or None. On Windows the compiler inside WSL is used.

    Every program is named by its absolute path, found on PATH but never in the current
    directory, so a planted ``gcc.exe`` or ``wsl.exe`` next to the user's files is not run.
    """
    for name in ("cc", "gcc", "clang"):
        program = find_program(name)
        if program:
            return [program], "native"
    wsl = windows_system_program("wsl.exe") if os.name == "nt" else None
    if wsl:
        distro = os.environ.get("FTM_WSL_DISTRO")
        prefix = [wsl] + (["-d", distro] if distro else [])
        try:
            probe = subprocess.run(prefix + ["--exec", "gcc", "--version"], capture_output=True, timeout=60)
        except (OSError, subprocess.TimeoutExpired):
            return None
        if probe.returncode == 0:
            return prefix, "wsl"
    return None


def sanitize_requested() -> bool:
    return os.environ.get(SANITIZE_ENV, "").strip().lower() in ("1", "true", "yes", "on")


def _checked(argv, what: str, **kwargs) -> subprocess.CompletedProcess:
    try:
        done = subprocess.run(argv, capture_output=True, text=True, **kwargs)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise ParityError(f"{what} did not run: {error}") from None
    if done.returncode != 0 or (what == "the firmware harness" and done.stderr.strip()):
        raise ParityError(f"{what} failed with status {done.returncode}:\n{done.stderr.strip()[-4000:]}")
    return done


def run_harness(script: list[str], workdir: Path | None = None, sanitize: bool | None = None,
                firmware: Path | None = None) -> list[str]:
    """Compile the C harness, feed it ``script`` and return its output lines.

    Raises ``ParityError`` when the build fails, the harness exits with an error, or it
    writes anything to stderr (a sanitizer report, for example).
    """
    compiler, firmware = find_compiler(), firmware or firmware_dir()
    if compiler is None:
        raise ParityError("no C compiler on this machine (cc, gcc, clang, or gcc inside WSL)")
    if firmware is None:
        raise ParityError("the firmware sources are not installed with this package (set FTM_FIRMWARE_DIR "
                          "to a hil_bridge/firmware folder you trust)")
    prefix, kind = compiler
    flags = BASE_FLAGS + (SANITIZE_FLAGS if (sanitize_requested() if sanitize is None else sanitize) else [])
    text = "\n".join(script) + "\n"
    if kind == "native":
        with tempfile.TemporaryDirectory() as scratch:
            binary = Path(workdir or scratch) / "ftm_core_harness"
            _checked(prefix + flags + ["-o", str(binary), HARNESS_SOURCE], "the firmware harness build",
                     cwd=firmware, timeout=180)
            run = _checked([str(binary)], "the firmware harness", input=text, timeout=180)
    else:
        binary = f"/tmp/ftm-core-harness-{uuid.uuid4().hex[:12]}"
        try:
            _checked(prefix + ["--cd", str(firmware), "--exec", "gcc"] + flags + ["-o", binary, HARNESS_SOURCE],
                     "the firmware harness build", timeout=240)
            run = _checked(prefix + ["--exec", binary], "the firmware harness", input=text, timeout=240)
        finally:
            subprocess.run(prefix + ["--exec", "rm", "-f", binary], capture_output=True, timeout=60)
    return run.stdout.split("\n")


def check_parity(device: RecordingDevice, workdir: Path | None = None, sanitize: bool | None = None,
                 firmware: Path | None = None) -> int:
    """Require the C core to produce exactly what ``device`` produced. Returns the number of frames compared."""
    lines = [line.strip() for line in run_harness(device.script, workdir, sanitize, firmware) if line.strip()]
    end = (f"END {device.parser.frames_ok & 0xFFFF} {device.parser.crc_errors & 0xFFFF} "
           f"{device.parser.seq_gaps & 0xFFFF} {device.tx_dropped}")
    if not lines or lines[-1] != end:
        raise ParityError(f"firmware core counters differ:\n  C:      {lines[-1] if lines else '(no output)'}\n"
                          f"  Python: {end}")
    produced = lines[:-1]
    if len(produced) != len(device.expected):
        raise ParityError(f"the firmware core sent {len(produced)} frames, MockDevice sent {len(device.expected)}")
    for got, want in zip(produced, device.expected):
        if got != want:
            raise ParityError(f"firmware core and MockDevice disagree:\n  C:      {got}\n  Python: {want}")
    return len(produced)
