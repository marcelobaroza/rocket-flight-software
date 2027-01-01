"""Pyro channel interface.

Only a simulated channel is provided. Real pyro hardware must be added behind
this interface and must default to OFF at boot.
"""

from __future__ import annotations

from abc import ABC, abstractmethod


class PyroChannel(ABC):
    """Abstract deployment output (e-match / ejection charge driver)."""

    def __init__(self, name: str) -> None:
        self.name = name

    @abstractmethod
    def check_continuity(self) -> bool:
        """Return True if an igniter is connected and the circuit is closed."""

    @abstractmethod
    def fire(self, pulse_s: float) -> None:
        """Energise the channel for pulse_s seconds.

        Callers must enforce safety interlocks before calling this method.
        """

    @property
    @abstractmethod
    def fired(self) -> bool:
        """True if the channel has been energised at least once."""


class SimulatedPyroChannel(PyroChannel):
    """Software-only pyro channel that records continuity checks and fires."""

    def __init__(self, name: str, continuous: bool = True) -> None:
        super().__init__(name)
        self.continuous = continuous
        self.continuity_checks = 0
        self.fire_count = 0
        self.fire_times_s: list[float] = []
        self._clock_time_s = 0.0

    def set_time(self, time_s: float) -> None:
        """Record the simulation time used to timestamp fires."""
        self._clock_time_s = time_s

    def check_continuity(self) -> bool:
        self.continuity_checks += 1
        return self.continuous

    def fire(self, pulse_s: float) -> None:
        if pulse_s <= 0.0:
            raise ValueError("pulse_s must be positive")
        self.fire_count += 1
        self.fire_times_s.append(self._clock_time_s)

    @property
    def fired(self) -> bool:
        return self.fire_count > 0
