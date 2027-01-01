"""Inertial measurement unit interface."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass(frozen=True)
class ImuReading:
    """One IMU sample in the rocket body frame.

    The body z axis points out of the nose. Accelerations are specific force:
    an IMU at rest on the pad reads about +g on accel_z_mps2, and an IMU in
    free fall reads about zero.

    Attributes:
        time_s: Sample time from the flight clock, in seconds.
        accel_x_mps2: Lateral specific force, body x, m/s^2.
        accel_y_mps2: Lateral specific force, body y, m/s^2.
        accel_z_mps2: Axial specific force, positive toward the nose, m/s^2.
        gyro_x_rps: Rate about body x, rad/s.
        gyro_y_rps: Rate about body y, rad/s.
        gyro_z_rps: Roll rate about the long axis, rad/s.
    """

    time_s: float
    accel_x_mps2: float
    accel_y_mps2: float
    accel_z_mps2: float
    gyro_x_rps: float = 0.0
    gyro_y_rps: float = 0.0
    gyro_z_rps: float = 0.0


class Imu(ABC):
    """Abstract IMU (e.g. ICM-42688, BNO085)."""

    @abstractmethod
    def read(self) -> ImuReading:
        """Return the latest IMU sample."""
