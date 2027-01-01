"""Time sources.

Flight logic never calls the time module directly; it asks a Clock. In
simulation the clock is advanced by the simulator, which makes every run
deterministic.
"""

from __future__ import annotations

import time
from abc import ABC, abstractmethod


class Clock(ABC):
    """Abstract monotonic clock returning seconds."""

    @abstractmethod
    def now(self) -> float:
        """Return seconds since an arbitrary, fixed epoch."""


class SystemClock(Clock):
    """Wall-clock time from time.monotonic() (for real hardware)."""

    def now(self) -> float:
        return time.monotonic()


class ManualClock(Clock):
    """Clock whose time is set explicitly, used by the simulator and tests."""

    def __init__(self, start: float = 0.0) -> None:
        self._t = float(start)

    def now(self) -> float:
        return self._t

    def set(self, t: float) -> None:
        """Set the current time in seconds."""
        self._t = float(t)

    def advance(self, dt: float) -> None:
        """Advance the clock by dt seconds."""
        self._t += float(dt)
