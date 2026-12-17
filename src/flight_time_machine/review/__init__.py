"""Flight Review: replay and triage of one flight log, with a fixed JSON contract.

``review_file`` loads an ArduPilot ``.bin`` or PX4 ``.ulg`` log and runs the checks (today: the
cross-sensor barometer drift check). ``FlightReplay`` steps through the reviewed flight frame by
frame. ``contract.validate`` checks either document against its packaged JSON Schema.
"""
from __future__ import annotations

from .baro import BaroDriftOptions, check_baro
from .replay import FlightReplay
from .report import Review, build_review, review_file

__all__ = ["BaroDriftOptions", "FlightReplay", "Review", "build_review", "check_baro", "review_file"]
