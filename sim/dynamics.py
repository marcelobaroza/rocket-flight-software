"""Simple 1-D vertical flight dynamics."""

from __future__ import annotations

import math
from dataclasses import dataclass

from sensors.simulated import TruthState
from sim.motor import ThrustCurve


@dataclass
class RocketModel:
    """Physical parameters of the simulated rocket."""

    dry_mass_kg: float
    diameter_m: float
    drag_coefficient: float
    gravity_mps2: float = 9.80665
    air_density_kgm3: float = 1.225
    drogue_diameter_m: float = 0.30
    drogue_cd: float = 1.5
    main_diameter_m: float = 0.90
    main_cd: float = 1.5

    @property
    def reference_area_m2(self) -> float:
        """Body cross-sectional area."""
        return math.pi * (self.diameter_m / 2.0) ** 2


class VerticalDynamics:
    """Integrates vertical motion with thrust, drag, gravity and mass change."""

    def __init__(self, model: RocketModel, motor: ThrustCurve) -> None:
        self.model = model
        self.motor = motor
        self.time_s = 0.0
        self.altitude_m = 0.0
        self.velocity_mps = 0.0
        self.ignition_time_s: float | None = None
        self.drogue_deployed = False
        self.main_deployed = False
        self.on_ground = True
        self.landed = False
        self._specific_force = model.gravity_mps2

    def ignite(self) -> None:
        """Start the motor at the current time."""
        self.ignition_time_s = self.time_s

    def deploy_drogue(self) -> None:
        """Open the drogue."""
        self.drogue_deployed = True

    def deploy_main(self) -> None:
        """Open the main parachute."""
        self.main_deployed = True

    def mass_kg(self) -> float:
        """Current mass: dry mass plus the unburned part of the motor."""
        motor_mass = self.motor.total_mass_kg
        propellant = self.motor.propellant_mass_kg
        if self.ignition_time_s is None:
            burned_fraction = 0.0
        else:
            total = self.motor.total_impulse_ns
            delivered = self.motor.impulse_until(self.time_s - self.ignition_time_s)
            burned_fraction = 0.0 if total <= 0.0 else min(1.0, delivered / total)
        return self.model.dry_mass_kg + motor_mass - propellant * burned_fraction

    def thrust_n(self) -> float:
        """Current motor thrust."""
        if self.ignition_time_s is None:
            return 0.0
        return self.motor.thrust_at(self.time_s - self.ignition_time_s)

    def _drag_area(self) -> float:
        """Cd * area of the body plus any deployed parachute."""
        model = self.model
        cd_area = model.drag_coefficient * model.reference_area_m2
        if self.main_deployed:
            cd_area += model.main_cd * math.pi * (model.main_diameter_m / 2.0) ** 2
        elif self.drogue_deployed:
            cd_area += model.drogue_cd * math.pi * (model.drogue_diameter_m / 2.0) ** 2
        return cd_area

    def step(self, dt: float) -> None:
        """Advance the truth state by dt seconds (semi-implicit Euler)."""
        mass = self.mass_kg()
        thrust = self.thrust_n()
        velocity = self.velocity_mps
        drag = (
            0.5
            * self.model.air_density_kgm3
            * self._drag_area()
            * velocity
            * abs(velocity)
        )
        g = self.model.gravity_mps2

        if self.landed or (
            self.on_ground and thrust <= mass * g and self.altitude_m <= 0.0
        ):
            self.velocity_mps = 0.0
            self.altitude_m = 0.0
            self.on_ground = True
            # Supported by the pad: the accelerometer reads +g.
            self._specific_force = g
            self.time_s += dt
            return

        self.on_ground = False
        accel = (thrust - drag) / mass - g
        self.velocity_mps = velocity + accel * dt
        self.altitude_m += self.velocity_mps * dt
        # Specific force excludes gravity: (thrust - drag) / mass.
        self._specific_force = (thrust - drag) / mass

        if self.altitude_m <= 0.0 and self.velocity_mps < 0.0 and self.time_s > 0.5:
            self.altitude_m = 0.0
            self.velocity_mps = 0.0
            self.landed = True
            self.on_ground = True
            self._specific_force = g
        self.time_s += dt

    def truth(self) -> TruthState:
        """Return the current truth state for simulated sensors."""
        return TruthState(
            time_s=self.time_s,
            altitude_m=self.altitude_m,
            velocity_mps=self.velocity_mps,
            specific_force_mps2=self._specific_force,
        )
