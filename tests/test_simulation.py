"""End-to-end simulated flight and supporting modules."""

from pathlib import Path

from flight.config import load_config
from flight.phases import FlightPhase
from sim.motor import load_rasp_eng
from sim.run import run_simulation
from tools.stability import compute_stability, geometry_from_config

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "config" / "flight_config.yaml"


def test_example_motor_is_h_class() -> None:
    motor = load_rasp_eng(ROOT / "data" / "motors" / "example_h_motor.eng")
    assert 160.0 < motor.total_impulse_ns <= 320.0
    assert motor.thrust_at(10.0) == 0.0


def test_full_simulated_flight(tmp_path: Path) -> None:
    result = run_simulation(CONFIG, tmp_path)
    summary = result.summary
    phases = [t.current for t in _transitions(result)]
    assert FlightPhase.BOOST in phases
    assert FlightPhase.COAST in phases
    assert FlightPhase.APOGEE in phases
    assert FlightPhase.DROGUE_DESCENT in phases
    assert FlightPhase.MAIN_DESCENT in phases
    assert summary.final_phase == FlightPhase.LANDED.value

    assert 300.0 < summary.apogee_m < 900.0
    assert summary.max_velocity_mps > 50.0
    assert summary.drogue_time_s is not None
    assert summary.main_time_s is not None
    assert summary.drogue_time_s < summary.main_time_s
    assert summary.drogue_altitude_m is not None
    assert summary.drogue_altitude_m > 0.9 * summary.apogee_m
    assert summary.main_altitude_m is not None
    assert 140.0 < summary.main_altitude_m <= 185.0

    # Each channel fired once.
    fired = [
        e for e in result.events.events if e.kind == "deploy" and "FIRED" in e.message
    ]
    assert sum("drogue" in e.message for e in fired) == 1
    assert sum("main" in e.message for e in fired) == 1
    assert (tmp_path / "flight.csv").exists()
    assert (tmp_path / "events.log").exists()


def _transitions(result):
    # Reconstruct phase changes from the recorded phase history.
    from flight.state_machine import PhaseTransition

    changes = []
    previous = result.phases[0]
    for phase in result.phases[1:]:
        if phase != previous:
            current = FlightPhase(phase)
            changes.append(PhaseTransition(0.0, FlightPhase(previous), current, ""))
            previous = phase
    return changes


def test_stability_example_is_in_target_range() -> None:
    geometry = geometry_from_config(load_config(CONFIG))
    result = compute_stability(geometry)
    assert 1.0 <= result.margin_calibers <= 2.0
    assert result.cp_from_nose_m > result.cg_from_nose_m
