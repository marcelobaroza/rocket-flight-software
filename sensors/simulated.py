"""Simulated sensors with configurable Gaussian noise.

Each simulated sensor reads the truth from a TruthSource supplied by the
simulator. Noise is drawn from a seeded random generator so runs are
repeatable.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Protocol

from sensors.atmosphere import SEA_LEVEL_PRESSURE_PA, pressure_at_altitude
from sensors.barometer import Barometer, BarometerReading
from sensors.clock import Clock
from sensors.gps import Gps, GpsReading
from sensors.imu import Imu, ImuReading

STANDARD_GRAVITY = 9.80665


@dataclass
class TruthState:
    """Ground-truth state produced by the simulator.

    Attributes:
        time_s: Simulation time.
        altitude_m: Altitude above the launch pad.
        velocity_mps: Vertical velocity, positive upward.
        specific_force_mps2: Axial specific force, positive toward the nose.
            Equals +g at rest on the pad.
        tilt_rad: Angle between the rocket axis and vertical. Used to project
            the axial accelerometer onto the vertical.
    """

    time_s: float = 0.0
    altitude_m: float = 0.0
    velocity_mps: float = 0.0
    specific_force_mps2: float = STANDARD_GRAVITY
    tilt_rad: float = 0.0


class TruthSource(Protocol):
    """Anything that can report the current truth state."""

    def truth(self) -> TruthState:
        """Return the current ground-truth state."""
        ...


class SimulatedBarometer(Barometer):
    """Barometer that converts true altitude to pressure and adds noise."""

    def __init__(
        self,
        source: TruthSource,
        clock: Clock,
        noise_std_pa: float = 3.0,
        pad_pressure_pa: float = SEA_LEVEL_PRESSURE_PA,
        pad_altitude_msl_m: float = 0.0,
        rng: random.Random | None = None,
    ) -> None:
        self._source = source
        self._clock = clock
        self.noise_std_pa = noise_std_pa
        self.pad_pressure_pa = pad_pressure_pa
        self.pad_altitude_msl_m = pad_altitude_msl_m
        self._rng = rng or random.Random()

    def read(self) -> BarometerReading:
        truth = self._source.truth()
        altitude_msl = self.pad_altitude_msl_m + truth.altitude_m
        pressure = pressure_at_altitude(
            altitude_msl, self.pad_pressure_pa, self.pad_altitude_msl_m
        )
        pressure += self._rng.gauss(0.0, self.noise_std_pa)
        return BarometerReading(self._clock.now(), pressure, temperature_c=15.0)


class SimulatedImu(Imu):
    """IMU whose axial channel follows the true specific force plus noise."""

    def __init__(
        self,
        source: TruthSource,
        clock: Clock,
        accel_noise_std_mps2: float = 0.3,
        gyro_noise_std_rps: float = 0.01,
        accel_bias_mps2: float = 0.0,
        rng: random.Random | None = None,
    ) -> None:
        self._source = source
        self._clock = clock
        self.accel_noise_std_mps2 = accel_noise_std_mps2
        self.gyro_noise_std_rps = gyro_noise_std_rps
        self.accel_bias_mps2 = accel_bias_mps2
        self._rng = rng or random.Random()

    def read(self) -> ImuReading:
        truth = self._source.truth()
        axial = truth.specific_force_mps2 + self.accel_bias_mps2
        axial += self._rng.gauss(0.0, self.accel_noise_std_mps2)
        lateral_noise = self.accel_noise_std_mps2
        return ImuReading(
            time_s=self._clock.now(),
            accel_x_mps2=self._rng.gauss(0.0, lateral_noise),
            accel_y_mps2=self._rng.gauss(0.0, lateral_noise),
            accel_z_mps2=axial,
            gyro_x_rps=self._rng.gauss(0.0, self.gyro_noise_std_rps),
            gyro_y_rps=self._rng.gauss(0.0, self.gyro_noise_std_rps),
            gyro_z_rps=self._rng.gauss(0.0, self.gyro_noise_std_rps),
        )


class SimulatedGps(Gps):
    """GPS fix around a launch-site coordinate, with noisy altitude."""

    def __init__(
        self,
        source: TruthSource,
        clock: Clock,
        latitude_deg: float = 52.0,
        longitude_deg: float = 5.0,
        pad_altitude_msl_m: float = 0.0,
        noise_std_m: float = 2.5,
        rng: random.Random | None = None,
    ) -> None:
        self._source = source
        self._clock = clock
        self.latitude_deg = latitude_deg
        self.longitude_deg = longitude_deg
        self.pad_altitude_msl_m = pad_altitude_msl_m
        self.noise_std_m = noise_std_m
        self._rng = rng or random.Random()

    def read(self) -> GpsReading:
        truth = self._source.truth()
        # Small horizontal scatter, about noise_std_m converted to degrees.
        deg_per_m = 1.0 / 111_320.0
        lat = self.latitude_deg + self._rng.gauss(0.0, self.noise_std_m) * deg_per_m
        lon = self.longitude_deg + self._rng.gauss(
            0.0, self.noise_std_m
        ) * deg_per_m / max(0.1, math.cos(math.radians(self.latitude_deg)))
        alt = (
            self.pad_altitude_msl_m
            + truth.altitude_m
            + self._rng.gauss(0.0, self.noise_std_m)
        )
        return GpsReading(self._clock.now(), lat, lon, alt, fix=True, satellites=9)
