"""Scripted ground station for one ArduCopter SITL vehicle.

Everything is timed on the autopilot boot clock (``time_boot_ms``), the same clock as
``TimeUS`` in the DataFlash log. The wall clock is only used for stall detection.
"""
from __future__ import annotations

import os
import time

os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402  (the environment variable must be set first)

from .link import LinkImpairment  # noqa: E402

MODES = {"STABILIZE": 0, "ALT_HOLD": 2, "AUTO": 3, "GUIDED": 4, "LOITER": 5, "RTL": 6, "LAND": 9}
MODE_NAMES = {number: name for name, number in MODES.items()}
FORCE_DISARM = 21196
POSITION_ONLY_MASK = 0b0000_1101_1111_1000   # use x, y, z; ignore velocity, acceleration and yaw


class VehicleError(RuntimeError):
    """The vehicle did not do what the script needed."""


def _text(value) -> str:
    return "".join(ch if 32 <= ord(ch) < 127 else "?" for ch in str(value)).strip()


class Vehicle:
    def __init__(self, address: str, alive=lambda: True, stall_s: float = 30.0,
                 impairment: LinkImpairment | None = None, log=lambda text: None):
        self.alive = alive
        self.stall_s = stall_s
        self.impairment = impairment
        self.log = log
        self.link = mavutil.mavlink_connection(address, source_system=255, source_component=190,
                                               autoreconnect=False)
        self.boot_s = 0.0          # harness clock: always follows the simulator
        self.armed = False         # the fields below are the ground station's view, through the impaired link
        self.mode: int | None = None
        self.rel_alt = 0.0
        self.north = self.east = 0.0
        self.texts: list[tuple[float, str]] = []
        self.params: dict[str, float] = {}
        self.ekf_flags = 0
        self.gps_fix = 0
        self._last_rx = time.monotonic()
        self._last_hb_s = -10.0
        self._last_hb_wall = 0.0

    # ---- link plumbing -------------------------------------------------------------------------
    def _send(self, action) -> None:
        """Send through the impairment. ``action`` is a zero-argument callable that writes one message."""
        if self.impairment is None:
            action()
            return
        for due in self.impairment.uplink(self.boot_s, action):
            due()

    def _see(self, msg) -> None:
        """Update the ground station view from one message that made it through the link."""
        kind = msg.get_type()
        if kind == "HEARTBEAT":
            if msg.get_srcSystem() == 1 and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.mode = msg.custom_mode
        elif kind == "GLOBAL_POSITION_INT":
            self.rel_alt = msg.relative_alt / 1000.0
        elif kind == "LOCAL_POSITION_NED":
            self.north, self.east = msg.x, msg.y
        elif kind == "STATUSTEXT":
            self.texts.append((round(self.boot_s, 2), _text(msg.text)))
        elif kind == "PARAM_VALUE":
            self.params[_text(msg.param_id)] = msg.param_value
        elif kind == "EKF_STATUS_REPORT":
            self.ekf_flags = msg.flags
        elif kind == "GPS_RAW_INT":
            self.gps_fix = msg.fix_type

    def pump(self, timeout: float = 0.2, want: str | None = None):
        """Receive one message and keep the heartbeat going. Return the message if its type is ``want``."""
        wall = time.monotonic()
        if self.boot_s - self._last_hb_s >= 1.0 or (self.boot_s <= 0 and wall - self._last_hb_wall >= 1.0):
            self._send(lambda: self.link.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0))
            self._last_hb_s, self._last_hb_wall = self.boot_s, wall
        try:
            msg = self.link.recv_match(blocking=True, timeout=timeout)
        except (OSError, ConnectionError) as error:
            raise VehicleError(f"MAVLink connection lost: {error}") from None
        if msg is None:
            if not self.alive():
                raise VehicleError("the simulator process exited")
            if time.monotonic() - self._last_rx > self.stall_s:
                raise VehicleError(f"no MAVLink for {self.stall_s:g} s")
            return None
        self._last_rx = time.monotonic()
        kind = msg.get_type()
        if kind == "BAD_DATA":
            return None
        boot_ms = getattr(msg, "time_boot_ms", None)
        if boot_ms is not None:
            self.boot_s = max(self.boot_s, boot_ms / 1000.0)
        if self.impairment is None:
            visible = [msg]
        else:
            visible = self.impairment.downlink(self.boot_s, msg)
            late_up, late_down = self.impairment.flush(self.boot_s)
            for action in late_up:
                action()
            visible += late_down
        found = None
        for item in visible:
            self._see(item)
            if want and item.get_type() == want:
                found = item
        return found

    def wait_until(self, boot_s: float) -> None:
        while self.boot_s < boot_s:
            self.pump()

    def sleep(self, seconds: float) -> None:
        self.wait_until(self.boot_s + seconds)

    # ---- start-up and parameters ---------------------------------------------------------------
    def start(self, stream_hz: int = 10) -> None:
        deadline = time.monotonic() + 60
        while self.mode is None:
            self.pump(timeout=0.5)
            if time.monotonic() > deadline:
                raise VehicleError("no heartbeat from the simulator")
        self.link.target_system, self.link.target_component = 1, 1
        self.link.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, stream_hz, 1)
        while self.boot_s <= 0:
            self.pump()

    def fetch_all_params(self, timeout_s: float = 60.0) -> dict[str, float]:
        """Download the full parameter table. This is how fault parameter names are verified."""
        self.params.clear()
        self.link.mav.param_request_list_send(1, 1)
        deadline = time.monotonic() + timeout_s
        count, quiet_since = None, time.monotonic()
        while time.monotonic() < deadline:
            msg = self.pump(timeout=0.5, want="PARAM_VALUE")
            if msg is not None:
                count, quiet_since = msg.param_count, time.monotonic()
                if len(self.params) >= count:
                    break
            elif count is not None and time.monotonic() - quiet_since > 3.0:
                break
        if not self.params:
            raise VehicleError("the vehicle sent no parameters")
        return dict(self.params)

    def get_param(self, name: str) -> float:
        for _ in range(5):
            self.link.mav.param_request_read_send(1, 1, name.encode(), -1)
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                msg = self.pump(timeout=0.1, want="PARAM_VALUE")
                if msg is not None and _text(msg.param_id) == name:
                    return msg.param_value
        raise VehicleError(f"parameter {name} is not readable (wrong name for this firmware?)")

    def set_param(self, name: str, value: float) -> None:
        """Set a parameter and wait for the echo. Parameter traffic bypasses the link impairment on purpose:
        it is the fault injector's own channel, not part of the ground station under test."""
        for _ in range(5):
            self.link.mav.param_set_send(1, 1, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                msg = self.pump(timeout=0.1, want="PARAM_VALUE")
                if (msg is not None and _text(msg.param_id) == name
                        and abs(msg.param_value - value) <= 1e-5 * max(abs(value), 1.0)):
                    return
        raise VehicleError(f"parameter {name} did not accept {value}")

    def set_first_supported(self, candidates: list[tuple[str, float]]) -> str | None:
        """Set the first parameter of ``candidates`` (name, value) that this firmware has."""
        for name, value in candidates:
            if name in self.params:
                self.set_param(name, value)
                return name
        return None

    # ---- commands (through the impaired link) --------------------------------------------------
    def command(self, command: int, *params: float) -> None:
        values = list(params) + [0] * (7 - len(params))
        self._send(lambda: self.link.mav.command_long_send(1, 1, command, 0, *values))

    def set_mode(self, name: str) -> None:
        number = MODES[name]
        self._send(lambda: self.link.mav.set_mode_send(
            1, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, number))

    def mode_name(self) -> str:
        return MODE_NAMES.get(self.mode, str(self.mode))

    def goto_local(self, north: float, east: float, alt: float) -> None:
        self._send(lambda: self.link.mav.set_position_target_local_ned_send(
            0, 1, 1, mavutil.mavlink.MAV_FRAME_LOCAL_NED, POSITION_ONLY_MASK,
            north, east, -alt, 0, 0, 0, 0, 0, 0, 0, 0))

    def arm_in_guided(self, timeout_s: float = 150.0) -> float:
        """Arm as soon as the pre-arm checks allow it. Returns the boot time of arming.

        The time comes from the autopilot's "Arming motors" text, which arrives within one
        telemetry period of the real event; the heartbeat alone is only good to a second.
        """
        deadline = self.boot_s + timeout_s
        while not self.armed:
            if self.boot_s > deadline:
                raise VehicleError(f"could not arm: {[t for _s, t in self.texts[-4:]]}")
            self.set_mode("GUIDED")
            self.sleep(1.0)
            if self.mode == MODES["GUIDED"]:
                self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                end = self.boot_s + 2.0
                while self.boot_s < end and not self.armed:
                    self.pump()
        for stamp, text in reversed(self.texts):
            if "Arming motors" in text:
                return stamp
        return self.boot_s

    def takeoff(self, alt_m: float) -> None:
        self.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt_m)

    def force_disarm(self) -> None:
        self.link.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                        0, FORCE_DISARM, 0, 0, 0, 0, 0)

    def close(self) -> None:
        try:
            self.link.close()
        except OSError:
            pass
