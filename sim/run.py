"""Run the full flight software stack against the 1-D simulator.

Usage:
    python -m sim.run
    python -m sim.run --config config/flight_config.yaml --no-show
"""

from __future__ import annotations

import argparse
import json
import random
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from estimation.kalman import AltitudeKalmanFilter
from flight.computer import FlightComputer
from flight.config import load_config
from flight.phases import FlightPhase
from flight.state_machine import FlightStateMachine, StateMachineConfig
from flightlog.csv_logger import CsvFlightLogger
from flightlog.events import EventLog
from recovery.dual_deploy import DualDeployRecovery, RecoveryConfig
from recovery.pyro import SimulatedPyroChannel
from sensors.clock import ManualClock
from sensors.simulated import SimulatedBarometer, SimulatedGps, SimulatedImu
from sim.dynamics import RocketModel, VerticalDynamics
from sim.motor import load_rasp_eng


@dataclass
class FlightSummary:
    """Key results of one simulated flight."""

    apogee_m: float = 0.0
    apogee_time_s: float = 0.0
    max_velocity_mps: float = 0.0
    max_velocity_time_s: float = 0.0
    drogue_time_s: float | None = None
    drogue_altitude_m: float | None = None
    main_time_s: float | None = None
    main_altitude_m: float | None = None
    landing_time_s: float | None = None
    drogue_descent_rate_mps: float | None = None
    main_descent_rate_mps: float | None = None
    final_phase: str = ""
    events: list[str] = field(default_factory=list)

    def as_dict(self) -> dict[str, Any]:
        """Return a JSON-serialisable dictionary."""
        return {
            "apogee_m": round(self.apogee_m, 2),
            "apogee_time_s": round(self.apogee_time_s, 3),
            "max_velocity_mps": round(self.max_velocity_mps, 2),
            "max_velocity_time_s": round(self.max_velocity_time_s, 3),
            "drogue_time_s": None
            if self.drogue_time_s is None
            else round(self.drogue_time_s, 3),
            "drogue_altitude_m": None
            if self.drogue_altitude_m is None
            else round(self.drogue_altitude_m, 2),
            "main_time_s": None
            if self.main_time_s is None
            else round(self.main_time_s, 3),
            "main_altitude_m": None
            if self.main_altitude_m is None
            else round(self.main_altitude_m, 2),
            "landing_time_s": None
            if self.landing_time_s is None
            else round(self.landing_time_s, 3),
            "drogue_descent_rate_mps": None
            if self.drogue_descent_rate_mps is None
            else round(self.drogue_descent_rate_mps, 2),
            "main_descent_rate_mps": None
            if self.main_descent_rate_mps is None
            else round(self.main_descent_rate_mps, 2),
            "final_phase": self.final_phase,
            "events": self.events,
        }


@dataclass
class SimulationResult:
    """Time histories and summary from a run."""

    time_s: list[float]
    altitude_m: list[float]
    velocity_mps: list[float]
    estimated_altitude_m: list[float]
    phases: list[str]
    summary: FlightSummary
    events: EventLog


def _state_machine_config(cfg: dict[str, Any]) -> StateMachineConfig:
    flight = cfg["flight"]
    return StateMachineConfig(**flight)


def run_simulation(
    config_path: str | Path, output_dir: str | Path | None = None
) -> SimulationResult:
    """Run one end-to-end simulated flight."""
    cfg = load_config(config_path)
    root = Path(config_path).resolve().parent.parent
    motor_path = Path(cfg["motor"]["file"])
    if not motor_path.is_absolute():
        motor_path = root / motor_path
    motor = load_rasp_eng(motor_path)

    sim_cfg = cfg["simulation"]
    rocket = cfg["rocket"]
    env = cfg["environment"]
    chute = cfg["parachutes"]
    model = RocketModel(
        dry_mass_kg=float(rocket["dry_mass_kg"]),
        diameter_m=float(rocket["diameter_m"]),
        drag_coefficient=float(rocket["drag_coefficient"]),
        gravity_mps2=float(env["gravity_mps2"]),
        air_density_kgm3=float(env["air_density_kgm3"]),
        drogue_diameter_m=float(chute["drogue_diameter_m"]),
        drogue_cd=float(chute["drogue_cd"]),
        main_diameter_m=float(chute["main_diameter_m"]),
        main_cd=float(chute["main_cd"]),
    )
    dynamics = VerticalDynamics(model, motor)
    clock = ManualClock(0.0)
    rng = random.Random(int(sim_cfg["seed"]))
    sensors = cfg["sensors"]
    barometer = SimulatedBarometer(
        dynamics,
        clock,
        noise_std_pa=float(sensors["barometer_noise_std_pa"]),
        pad_pressure_pa=float(env["pad_pressure_pa"]),
        pad_altitude_msl_m=float(env["pad_altitude_msl_m"]),
        rng=rng,
    )
    imu = SimulatedImu(
        dynamics,
        clock,
        accel_noise_std_mps2=float(sensors["accelerometer_noise_std_mps2"]),
        gyro_noise_std_rps=float(sensors["gyro_noise_std_rps"]),
        accel_bias_mps2=float(sensors["accelerometer_bias_mps2"]),
        rng=rng,
    )
    gps = SimulatedGps(
        dynamics,
        clock,
        pad_altitude_msl_m=float(env["pad_altitude_msl_m"]),
        noise_std_m=float(sensors["gps_noise_std_m"]),
        rng=rng,
    )

    out = Path(output_dir or sim_cfg["output_dir"])
    out.mkdir(parents=True, exist_ok=True)
    events = EventLog()
    csv_logger = CsvFlightLogger(out / "flight.csv")

    rec_cfg = cfg["recovery"]
    drogue = SimulatedPyroChannel(
        "drogue", continuous=bool(rec_cfg["drogue_continuity"])
    )
    main = SimulatedPyroChannel("main", continuous=bool(rec_cfg["main_continuity"]))
    recovery = DualDeployRecovery(
        drogue,
        main,
        RecoveryConfig(
            main_deploy_altitude_m=float(rec_cfg["main_deploy_altitude_m"]),
            drogue_backup_s=float(rec_cfg["drogue_backup_s"]),
            main_backup_after_apogee_s=float(rec_cfg["main_backup_after_apogee_s"]),
            main_backup_max_altitude_m=float(rec_cfg["main_backup_max_altitude_m"]),
            fire_pulse_s=float(rec_cfg["fire_pulse_s"]),
        ),
    )
    est = cfg["estimation"]
    estimator = AltitudeKalmanFilter(
        process_noise_jerk=float(est["process_noise_jerk"]),
        baro_variance=float(est["baro_variance_m2"]),
        accel_variance=float(est["accel_variance"]),
    )
    computer = FlightComputer(
        barometer=barometer,
        imu=imu,
        clock=clock,
        state_machine=FlightStateMachine(_state_machine_config(cfg)),
        recovery=recovery,
        estimator=estimator,
        events=events,
        csv_logger=csv_logger,
        gps=gps,
    )

    dt = float(sim_cfg["dt_s"])
    launch_delay = float(sim_cfg["launch_delay_s"])
    max_time = float(sim_cfg["max_time_s"])
    armed = False
    ignited = False

    times: list[float] = []
    altitudes: list[float] = []
    velocities: list[float] = []
    estimates: list[float] = []
    phases: list[str] = []
    drogue_rates: list[float] = []
    main_rates: list[float] = []

    # Let the pad pressure average settle before arming.
    while dynamics.time_s < max_time:
        if not armed and dynamics.time_s >= 0.3:
            computer.arm() if rec_cfg["armed_at_start"] else None
            armed = True
        if not ignited and dynamics.time_s >= launch_delay:
            dynamics.ignite()
            ignited = True
            events.record(dynamics.time_s, "sim", "motor ignition")

        computer.step()

        if recovery.drogue_fired and not dynamics.drogue_deployed:
            dynamics.deploy_drogue()
        if recovery.main_fired and not dynamics.main_deployed:
            dynamics.deploy_main()

        times.append(dynamics.time_s)
        altitudes.append(dynamics.altitude_m)
        velocities.append(dynamics.velocity_mps)
        estimates.append(estimator.state.altitude_m)
        phases.append(computer.state_machine.phase.value)

        if (
            dynamics.drogue_deployed
            and not dynamics.main_deployed
            and dynamics.velocity_mps < 0
        ):
            drogue_rates.append(-dynamics.velocity_mps)
        if (
            dynamics.main_deployed
            and dynamics.velocity_mps < 0
            and dynamics.altitude_m > 5
        ):
            main_rates.append(-dynamics.velocity_mps)

        dynamics.step(dt)
        clock.set(dynamics.time_s)

        if computer.state_machine.phase is FlightPhase.LANDED and dynamics.landed:
            break

    csv_logger.close()
    events.write(out / "events.log")

    summary = _summarise(
        times,
        altitudes,
        velocities,
        recovery,
        computer,
        events,
        drogue_rates,
        main_rates,
    )
    (out / "summary.json").write_text(
        json.dumps(summary.as_dict(), indent=2) + "\n", encoding="utf-8"
    )
    return SimulationResult(
        times, altitudes, velocities, estimates, phases, summary, events
    )


def _summarise(
    times: list[float],
    altitudes: list[float],
    velocities: list[float],
    recovery: DualDeployRecovery,
    computer: FlightComputer,
    events: EventLog,
    drogue_rates: list[float],
    main_rates: list[float],
) -> FlightSummary:
    apogee_index = max(range(len(altitudes)), key=lambda i: altitudes[i])
    vmax_index = max(range(len(velocities)), key=lambda i: velocities[i])
    summary = FlightSummary(
        apogee_m=altitudes[apogee_index],
        apogee_time_s=times[apogee_index],
        max_velocity_mps=velocities[vmax_index],
        max_velocity_time_s=times[vmax_index],
        final_phase=computer.state_machine.phase.value,
        events=[f"{e.time_s:.3f} {e.kind}: {e.message}" for e in events.events],
    )
    if recovery.drogue_fire_time_s is not None:
        summary.drogue_time_s = recovery.drogue_fire_time_s
        summary.drogue_altitude_m = _altitude_at(
            times, altitudes, recovery.drogue_fire_time_s
        )
    if recovery.main_fire_time_s is not None:
        summary.main_time_s = recovery.main_fire_time_s
        summary.main_altitude_m = _altitude_at(
            times, altitudes, recovery.main_fire_time_s
        )
    landed = [
        t for t in computer.state_machine.transitions if t.current is FlightPhase.LANDED
    ]
    if landed:
        summary.landing_time_s = landed[0].time_s
    if drogue_rates:
        mid = drogue_rates[len(drogue_rates) // 2 :]
        summary.drogue_descent_rate_mps = sum(mid) / len(mid)
    if main_rates:
        mid = main_rates[len(main_rates) // 2 :]
        summary.main_descent_rate_mps = sum(mid) / len(mid)
    return summary


def _altitude_at(times: list[float], altitudes: list[float], time_s: float) -> float:
    index = min(range(len(times)), key=lambda i: abs(times[i] - time_s))
    return altitudes[index]


def main(argv: list[str] | None = None) -> None:
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description="Simulate one rocket flight.")
    parser.add_argument("--config", default="config/flight_config.yaml")
    parser.add_argument("--output", default=None)
    parser.add_argument("--plot", default=None, help="Path to save the plot image.")
    parser.add_argument(
        "--no-show", action="store_true", help="Do not open a plot window."
    )
    args = parser.parse_args(argv)

    result = run_simulation(args.config, args.output)
    summary = result.summary
    print(json.dumps(summary.as_dict(), indent=2))

    from sim.plot import plot_flight

    plot_path = args.plot or str(Path(args.output or "output") / "flight.png")
    plot_flight(result, plot_path, show=not args.no_show)
    print(f"plot saved to {plot_path}")


if __name__ == "__main__":
    main()
