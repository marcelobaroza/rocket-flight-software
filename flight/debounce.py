"""Time-based debounce helper."""

from __future__ import annotations


class Debounce:
    """True once a condition has held continuously for a required duration.

    Using elapsed time rather than a sample count keeps the behaviour the same
    if the loop rate changes.
    """

    def __init__(self, duration_s: float) -> None:
        self.duration_s = max(0.0, duration_s)
        self._since: float | None = None

    def update(self, condition: bool, time_s: float) -> bool:
        """Feed the current condition and time; return True when debounced."""
        if not condition:
            self._since = None
            return False
        if self._since is None:
            self._since = time_s
        return (time_s - self._since) >= self.duration_s

    def reset(self) -> None:
        """Forget any accumulated time."""
        self._since = None
