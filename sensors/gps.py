"""GPS interface."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class GpsReading:
    """One GPS fix.

    Attributes:
        time_s: Sample time from the flight clock, in seconds.
        latitude_deg: Latitude in degrees, WGS84.
        longitude_deg: Longitude in degrees, WGS84.
        altitude_m: Altitude above mean sea level, metres.
        fix: True if the receiver reports a valid fix.
        satellites: Number of satellites used, if reported.
    """

    time_s: float
    latitude_deg: float
    longitude_deg: float
    altitude_m: float
    fix: bool
    satellites: int | None = None


class Gps(ABC):
    """Abstract GPS receiver.

    GPS is logged for recovery tracking; it is not used for deployment decisions.
    """

    @abstractmethod
    def read(self) -> GpsReading:
        """Return the latest GPS fix."""
