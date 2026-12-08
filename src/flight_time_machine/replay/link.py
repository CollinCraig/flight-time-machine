"""Deterministic MAVLink link impairment: drop rate, latency and blackout.

The impairment sits between the scripted ground station and the simulator, inside the
driver process, and works on whole MAVLink messages. Every decision comes from a seeded
generator and from simulation time, never from the wall clock, so the same profile and
seed drop the same packets on every run.

Outside the active window the link is transparent.
"""
from __future__ import annotations

import heapq
import random
from dataclasses import dataclass, field


@dataclass
class LinkProfile:
    drop_rate: float = 0.0        # probability that a message is lost, 0 to 1
    latency_ms: float = 0.0       # added one-way delay
    blackout: bool = False        # lose every message in the window (same as drop_rate 1.0)
    seed: int = 1
    direction: str = "both"       # "both", "uplink" (ground to vehicle) or "downlink"

    def __post_init__(self):
        if not 0.0 <= self.drop_rate <= 1.0:
            raise ValueError("drop_rate must be between 0 and 1")
        if self.latency_ms < 0:
            raise ValueError("latency_ms must not be negative")
        if self.direction not in ("both", "uplink", "downlink"):
            raise ValueError("direction must be both, uplink or downlink")

    @classmethod
    def from_dict(cls, data: dict) -> "LinkProfile":
        return cls(drop_rate=float(data.get("drop_rate", 0.0)), latency_ms=float(data.get("latency_ms", 0.0)),
                   blackout=bool(data.get("blackout", False)), seed=int(data.get("seed", 1)),
                   direction=str(data.get("direction", "both")))

    def as_dict(self) -> dict:
        return {"drop_rate": self.drop_rate, "latency_ms": self.latency_ms, "blackout": self.blackout,
                "seed": self.seed, "direction": self.direction}


@dataclass
class LinkStats:
    uplink_seen: int = 0
    uplink_dropped: int = 0
    uplink_delayed: int = 0
    downlink_seen: int = 0
    downlink_dropped: int = 0
    downlink_delayed: int = 0

    def as_dict(self) -> dict:
        return dict(self.__dict__)


@dataclass(order=True)
class _Queued:
    release_s: float
    order: int
    item: object = field(compare=False)


class LinkImpairment:
    """Decide the fate of each message. ``window`` is (start, end) in simulation seconds."""

    def __init__(self, profile: LinkProfile, window: tuple[float, float] | None = None):
        self.profile = profile
        self.window = window
        self.stats = LinkStats()
        self._up_rng = random.Random(profile.seed * 2 + 1)
        self._down_rng = random.Random(profile.seed * 2 + 2)
        self._up_queue: list[_Queued] = []
        self._down_queue: list[_Queued] = []
        self._order = 0
        self._last_release: dict[int, float] = {}

    def active(self, now_s: float) -> bool:
        return self.window is not None and self.window[0] <= now_s < self.window[1]

    def _fate(self, now_s: float, rng: random.Random, direction: str) -> tuple[bool, float]:
        """Return (dropped, delay in seconds) for one message."""
        if not self.active(now_s) or self.profile.direction not in ("both", direction):
            return False, 0.0
        # Always draw, so the random sequence does not depend on the blackout flag.
        draw = rng.random()
        dropped = self.profile.blackout or draw < self.profile.drop_rate
        return dropped, self.profile.latency_ms / 1000.0

    def _push(self, queue: list, now_s: float, delay_s: float, item) -> None:
        # A link is a pipe: a message never overtakes one sent before it. When the delay
        # drops (the window ends), later messages wait behind the ones still in flight.
        release = max(now_s + delay_s, self._last_release.get(id(queue), now_s))
        self._last_release[id(queue)] = release
        self._order += 1
        heapq.heappush(queue, _Queued(release, self._order, item))

    def _pop_due(self, queue: list, now_s: float) -> list:
        due = []
        while queue and queue[0].release_s <= now_s:
            due.append(heapq.heappop(queue).item)
        return due

    def uplink(self, now_s: float, item) -> list:
        """Offer one outgoing message. Returns the messages to put on the wire now, in order."""
        self.stats.uplink_seen += 1
        dropped, delay = self._fate(now_s, self._up_rng, "uplink")
        if dropped:
            self.stats.uplink_dropped += 1
        else:
            if delay > 0:
                self.stats.uplink_delayed += 1
            self._push(self._up_queue, now_s, delay, item)
        return self._pop_due(self._up_queue, now_s)

    def downlink(self, now_s: float, item) -> list:
        """Offer one received message. Returns the messages the ground station sees now, in order."""
        self.stats.downlink_seen += 1
        dropped, delay = self._fate(now_s, self._down_rng, "downlink")
        if dropped:
            self.stats.downlink_dropped += 1
        else:
            if delay > 0:
                self.stats.downlink_delayed += 1
            self._push(self._down_queue, now_s, delay, item)
        return self._pop_due(self._down_queue, now_s)

    def flush(self, now_s: float) -> tuple[list, list]:
        """Release delayed messages that are now due: (uplink items, downlink items)."""
        return self._pop_due(self._up_queue, now_s), self._pop_due(self._down_queue, now_s)
