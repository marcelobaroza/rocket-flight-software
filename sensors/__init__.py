"""Hardware abstraction layer for flight sensors.

Every sensor is described by a small abstract interface. Flight code depends
only on these interfaces, so the same software runs against the simulated
sensors in sensors.simulated today and against real drivers (e.g. BMP388,
ICM-42688) on a flight computer later.
"""

from sensors.barometer import Barometer, BarometerReading
from sensors.clock import Clock, ManualClock, SystemClock
from sensors.gps import Gps, GpsReading
from sensors.imu import Imu, ImuReading

__all__ = [
    "Barometer",
    "BarometerReading",
    "Clock",
    "Gps",
    "GpsReading",
    "Imu",
    "ImuReading",
    "ManualClock",
    "SystemClock",
]
