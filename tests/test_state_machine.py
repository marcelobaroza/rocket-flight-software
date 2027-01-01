"""Tests for the flight-phase state machine."""

from flight.phases import FlightPhase
from flight.state_machine import FlightStateMachine, StateMachineConfig


def _machine() -> FlightStateMachine:
    return FlightStateMachine(
        StateMachineConfig(
            launch_accel_mps2=15.0,
            launch_debounce_s=0.04,
            min_boost_s=0.2,
            burnout_accel_mps2=0.0,
            burnout_debounce_s=0.05,
            apogee_velocity_mps=0.5,
            apogee_debounce_s=0.1,
            baro_drop_m=2.0,
            apogee_backup_s=14.0,
            landed_altitude_max_m=8.0,
            landed_speed_mps=1.5,
            landed_debounce_s=0.5,
        )
    )


def _step(
    sm: FlightStateMachine,
    t: float,
    alt: float,
    vel: float,
    acc: float,
    baro: float,
    armed: bool = True,
    main: bool = False,
):
    return sm.update(t, alt, vel, acc, baro, armed, main)


def test_does_not_launch_when_disarmed() -> None:
    sm = _machine()
    for i in range(20):
        _step(sm, i * 0.02, 0.0, 0.0, 40.0, 0.0, armed=False)
    assert sm.phase is FlightPhase.PAD_ARMED


def test_launch_requires_debounce() -> None:
    sm = _machine()
    _step(sm, 0.00, 0, 0, 40, 0)
    assert sm.phase is FlightPhase.PAD_ARMED
    _step(sm, 0.02, 0, 0, 0, 0)  # spike ends before debounce
    _step(sm, 0.04, 0, 0, 40, 0)
    assert sm.phase is FlightPhase.PAD_ARMED
    _step(sm, 0.06, 0, 0, 40, 0)
    _step(sm, 0.09, 0, 0, 40, 0)
    assert sm.phase is FlightPhase.BOOST


def test_full_nominal_sequence() -> None:
    sm = _machine()
    t = 0.0
    for _ in range(10):
        _step(sm, t, 0, 0, 50, 0)
        t += 0.02
    assert sm.phase is FlightPhase.BOOST

    # Burnout.
    for _ in range(10):
        _step(sm, t, 100, 80, -12, 100)
        t += 0.02
    assert sm.phase is FlightPhase.COAST

    # Coast upward.
    for _ in range(20):
        _step(sm, t, 300, 20, -10, 300)
        t += 0.02
    assert sm.phase is FlightPhase.COAST

    # Velocity crosses zero but barometer has not dropped yet.
    for _ in range(10):
        _step(sm, t, 500, -1, -10, 499.5)
        t += 0.02
    assert sm.phase is FlightPhase.COAST

    # Barometer confirms the drop.
    for _ in range(10):
        _step(sm, t, 498, -3, -10, 496)
        t += 0.02
    assert sm.phase in (FlightPhase.APOGEE, FlightPhase.DROGUE_DESCENT)
    assert sm.apogee_reason is not None
    assert "baro" in sm.apogee_reason

    _step(sm, t, 497, -4, -5, 496)
    t += 0.02
    assert sm.phase is FlightPhase.DROGUE_DESCENT

    _step(sm, t, 180, -15, 0, 180, main=True)
    assert sm.phase is FlightPhase.MAIN_DESCENT

    t += 0.02
    for _ in range(40):
        _step(sm, t, 0.2, 0.0, 0.0, 0.2, main=True)
        t += 0.05
    assert sm.phase is FlightPhase.LANDED


def test_apogee_backup_timer() -> None:
    sm = _machine()
    t = 0.0
    for _ in range(10):
        _step(sm, t, 0, 0, 50, 0)
        t += 0.02
    for _ in range(10):
        _step(sm, t, 50, 40, -10, 50)
        t += 0.02
    assert sm.phase is FlightPhase.COAST
    # Velocity stays positive and baro never drops, so only the backup timer
    # can declare apogee.
    while t < 13.5:
        _step(sm, t, 200, 5, -2, 200)
        t += 0.1
    assert sm.phase is FlightPhase.COAST
    while t < 14.3:
        _step(sm, t, 200, 5, -2, 200)
        t += 0.1
    assert sm.phase is FlightPhase.DROGUE_DESCENT
    assert sm.apogee_reason == "apogee: backup timer"
