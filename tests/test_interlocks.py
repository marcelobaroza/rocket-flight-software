"""Tests for recovery safety interlocks."""

from flight.phases import FlightPhase
from recovery.dual_deploy import DualDeployRecovery, RecoveryConfig
from recovery.pyro import SimulatedPyroChannel


def _recovery(
    armed: bool = True, drogue_ok: bool = True, main_ok: bool = True
) -> DualDeployRecovery:
    recovery = DualDeployRecovery(
        SimulatedPyroChannel("drogue", continuous=drogue_ok),
        SimulatedPyroChannel("main", continuous=main_ok),
        RecoveryConfig(
            main_deploy_altitude_m=180.0,
            drogue_backup_s=16.0,
            main_backup_after_apogee_s=40.0,
            main_backup_max_altitude_m=280.0,
        ),
    )
    if armed:
        recovery.arm()
    recovery.check_continuity()
    return recovery


def test_no_deploy_on_pad_even_if_asked_by_backup_conditions() -> None:
    recovery = _recovery()
    decisions = recovery.update(
        time_s=30.0,
        phase=FlightPhase.PAD_ARMED,
        altitude_m=0.0,
        velocity_mps=0.0,
        launch_time_s=0.0,
        apogee_time_s=0.0,
    )
    assert decisions == []
    assert not recovery.drogue.fired
    assert not recovery.main.fired


def test_no_deploy_during_boost() -> None:
    recovery = _recovery()
    recovery.update(2.0, FlightPhase.BOOST, 80.0, 90.0, 1.0, None)
    # Even a long time after launch, boost inhibits firing.
    recovery.update(40.0, FlightPhase.BOOST, 400.0, 50.0, 1.0, None)
    assert not recovery.drogue.fired
    assert not recovery.main.fired


def test_unarmed_blocks_apogee_deploy() -> None:
    recovery = _recovery(armed=False)
    decisions = recovery.update(11.0, FlightPhase.APOGEE, 500.0, 0.0, 1.0, 11.0)
    assert decisions
    assert all(not d.fired for d in decisions)
    assert not recovery.drogue.fired


def test_drogue_fires_once_at_apogee() -> None:
    recovery = _recovery()
    first = recovery.update(11.0, FlightPhase.APOGEE, 500.0, 0.0, 1.0, 11.0)
    second = recovery.update(11.1, FlightPhase.APOGEE, 500.0, -1.0, 1.0, 11.0)
    third = recovery.update(12.0, FlightPhase.DROGUE_DESCENT, 490.0, -10.0, 1.0, 11.0)
    assert any(d.channel == "drogue" and d.fired for d in first)
    assert not any(d.channel == "drogue" and d.fired for d in second + third)
    assert recovery.drogue.fire_count == 1


def test_main_fires_once_at_setpoint_and_not_above_it() -> None:
    recovery = _recovery()
    recovery.update(11.0, FlightPhase.APOGEE, 500.0, 0.0, 1.0, 11.0)
    recovery.update(20.0, FlightPhase.DROGUE_DESCENT, 300.0, -16.0, 1.0, 11.0)
    assert not recovery.main_fired
    recovery.update(32.0, FlightPhase.DROGUE_DESCENT, 179.0, -16.0, 1.0, 11.0)
    assert recovery.main_fired
    recovery.update(33.0, FlightPhase.DROGUE_DESCENT, 160.0, -6.0, 1.0, 11.0)
    recovery.update(34.0, FlightPhase.MAIN_DESCENT, 150.0, -5.0, 1.0, 11.0)
    assert recovery.main.fire_count == 1


def test_open_continuity_blocks_fire() -> None:
    recovery = _recovery(drogue_ok=False)
    decisions = recovery.update(11.0, FlightPhase.APOGEE, 500.0, 0.0, 1.0, 11.0)
    assert any(d.channel == "drogue" and not d.fired for d in decisions)
    assert not recovery.drogue.fired
    assert recovery.continuity["drogue"] is False


def test_continuity_check_is_recorded() -> None:
    drogue = SimulatedPyroChannel("drogue")
    main = SimulatedPyroChannel("main")
    recovery = DualDeployRecovery(drogue, main)
    result = recovery.check_continuity()
    assert result == {"drogue": True, "main": True}
    assert drogue.continuity_checks == 1
    assert main.continuity_checks == 1
