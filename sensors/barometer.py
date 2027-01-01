"""Barometer interface."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class BarometerReading:
    """One barometer sample.

    Attributes:
        time_s: Sample time from the flight clock, in seconds.
        pressure_pa: Static pressure in pascals.
        temperature_c: Sensor temperature in degrees Celsius, if available.
    """

    time_s: float
    pressure_pa: float
    temperature_c: float | None = None


class Barometer(ABC):
    """Abstract barometric pressure sensor (e.g. BMP388, MS5611)."""

    @abstractmethod
    def read(self) -> BarometerReading:
        """Return the latest pressure sample."""
