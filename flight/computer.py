"""Flight computer loop: sensors -> estimation -> phases -> recovery -> logs.

This is the hardware-agnostic core. It talks only to sensor and pyro
interfaces, a clock, and the loggers.
"""

from __future__ import annotations

from dataclasses import dataclass

from estimation.kalman import AltitudeKalmanFilter
from flight.phases import FlightPhase
from flight.state_machine import FlightStateMachine
from flightlog.csv_logger import CsvFlightLogger
from flightlog.events import EventLog
from recovery.dual_deploy import DualDeployRecovery
from sensors.atmosphere import altitude_from_pressure
from sensors.barometer import Barometer
from sensors.clock import Clock
from sensors.gps import Gps
from sensors.imu import Imu

STANDARD_GRAVITY = 9.80665


@dataclass
class ComputerConfig:
    """Settings owned by the flight computer itself."""

    gravity_mps2: float = STANDARD_GRAVITY
    pad_pressure_samples: int = 20


class FlightComputer:
    """One-step flight software executive."""

    def __init__(
        self,
        barometer: Barometer,
        imu: Imu,
        clock: Clock,
        state_machine: FlightStateMachine,
        recovery: DualDeployRecovery,
        estimator: AltitudeKalmanFilter,
        events: EventLog,
        csv_logger: CsvFlightLogger | None = None,
        gps: Gps | None = None,
        config: ComputerConfig | None = None,
    ) -> None:
        self.barometer = barometer
        self.imu = imu
        self.gps = gps
        self.clock = clock
        self.state_machine = state_machine
        self.recovery = recovery
        self.estimator = estimator
        self.events = events
        self.csv_logger = csv_logger
        self.config = config or ComputerConfig()
        self.pad_pressure_pa: float | None = None
        self._last_time_s: float | None = None
        self._pad_samples: list[float] = []
        self._gps_altitude_m: float | None = None

    def arm(self) -> None:
        """Arm recovery and log continuity of both pyro channels."""
        self.recovery.arm()
        continuity = self.recovery.check_continuity()
        now = self.clock.now()
        self.events.record(now, "arm", "recovery armed")
        for name, ok in continuity.items():
            status = "continuous" if ok else "OPEN"
            self.events.record(now, "continuity", f"{name}: {status}")

    def step(self) -> FlightPhase:
        """Run one control cycle and return the current phase."""
        now = self.clock.now()
        dt = 0.0 if self._last_time_s is None else now - self._last_time_s
        self._last_time_s = now

        baro = self.barometer.read()
        imu = self.imu.read()
        if self.gps is not None:
            fix = self.gps.read()
            if fix.fix:
                self._gps_altitude_m = fix.altitude_m

        if (
            self.state_machine.phase is FlightPhase.PAD_ARMED
            and self.pad_pressure_pa is None
        ):
            self._pad_samples.append(baro.pressure_pa)
            if len(self._pad_samples) >= self.config.pad_pressure_samples:
                self.pad_pressure_pa = sum(self._pad_samples) / len(self._pad_samples)

        reference = self.pad_pressure_pa or baro.pressure_pa
        baro_altitude = altitude_from_pressure(baro.pressure_pa, reference)

        # Axial specific force minus gravity gives inertial acceleration while
        # the rocket is near vertical. Tilt is not estimated in this version.
        vertical_accel = imu.accel_z_mps2 - self.config.gravity_mps2

        self.estimator.predict(dt)
        self.estimator.update_accelerometer(vertical_accel)
        self.estimator.update_barometer(baro_altitude)
        estimate = self.estimator.state

        transition = self.state_machine.update(
            time_s=now,
            altitude_m=estimate.altitude_m,
            velocity_mps=estimate.velocity_mps,
            acceleration_mps2=estimate.acceleration_mps2,
            baro_altitude_m=baro_altitude,
            armed=self.recovery.armed,
            main_deployed=self.recovery.main_fired,
        )
        if transition is not None:
            self.events.record(
                now,
                "phase",
                f"{transition.previous.value} -> {transition.current.value} "
                f"({transition.reason})",
            )

        decisions = self.recovery.update(
            time_s=now,
            phase=self.state_machine.phase,
            altitude_m=estimate.altitude_m,
            velocity_mps=estimate.velocity_mps,
            launch_time_s=self.state_machine.launch_time_s,
            apogee_time_s=self.state_machine.apogee_time_s,
        )
        for decision in decisions:
            outcome = "FIRED" if decision.fired else "BLOCKED"
            self.events.record(
                now,
                "deploy",
                f"{decision.channel} {outcome}: {decision.reason} "
                f"at {decision.altitude_m:.1f} m",
            )

        if self.csv_logger is not None:
            self.csv_logger.write(
                {
                    "time_s": f"{now:.3f}",
                    "phase": self.state_machine.phase.value,
                    "baro_altitude_m": f"{baro_altitude:.3f}",
                    "pressure_pa": f"{baro.pressure_pa:.2f}",
                    "accel_z_mps2": f"{imu.accel_z_mps2:.3f}",
                    "est_altitude_m": f"{estimate.altitude_m:.3f}",
                    "est_velocity_mps": f"{estimate.velocity_mps:.3f}",
                    "est_accel_mps2": f"{estimate.acceleration_mps2:.3f}",
                    "armed": int(self.recovery.armed),
                    "drogue_fired": int(self.recovery.drogue_fired),
                    "main_fired": int(self.recovery.main_fired),
                    "gps_altitude_m": ""
                    if self._gps_altitude_m is None
                    else f"{self._gps_altitude_m:.2f}",
                }
            )
        return self.state_machine.phase
