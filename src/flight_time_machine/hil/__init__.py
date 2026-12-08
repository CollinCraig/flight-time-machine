"""Host side of the Flight Time-Machine HIL serial bridge.

``protocol``  frame layout, CRC-16/CCITT, message payloads (mirrors ``ftm_protocol.h``)
``device``    ``MockDevice``, a bit-exact Python model of the firmware
``bridge``    serial and loopback transports, commands with acknowledgement and resend
``feeder``    turns a flight log into a deterministic replay stream
``selftest``  a scripted check of every message type
"""
from .bridge import BridgeError, HilBridge, LoopbackTransport, SerialTransport
from .device import MockDevice
from .feeder import FeedPlan, build_feed, run_feed
from .protocol import Frame, FrameParser, ProtocolError, crc16_ccitt, encode_frame
from .selftest import run_selftest

__all__ = [
    "BridgeError", "HilBridge", "LoopbackTransport", "SerialTransport", "MockDevice", "FeedPlan", "build_feed",
    "run_feed", "Frame", "FrameParser", "ProtocolError", "crc16_ccitt", "encode_frame", "run_selftest",
]
