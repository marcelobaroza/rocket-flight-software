"""Flight-phase state machine with debounced event detection.

Transitions
-----------
PAD/ARMED -> BOOST
    Inertial vertical acceleration above the launch threshold, held for the
    launch debounce time, and only while the flight computer is armed.
BOOST -> COAST
    Motor burnout: inertial acceleration falls below the burnout threshold,
    held for the burnout debounce time, after a minimum boost time.
COAST -> APOGEE
    Estimated vertical velocity changes sign (falls to or below the apogee
    velocity threshold) and stays there for the apogee debounce time, AND the
    barometer confirms that altitude has dropped from its maximum by at least
    the configured amount. If the barometric confirmation never arrives, a
    backup timer measured from launch forces the transition.
APOGEE -> DROGUE_DESCENT
    Immediately on the next update; APOGEE is a one-cycle event state.
DROGUE_DESCENT -> MAIN_DESCENT
    The main channel has fired (reported by the recovery system).
DROGUE_DESCENT or MAIN_DESCENT -> LANDED
    Altitude below the landed ceiling and vertical speed below the landed
    speed threshold, held for the landing debounce time.
"""

from __future__ import annotations

from dataclasses import dataclass

from flight.debounce import Debounce
from flight.phases import FlightPhase


@dataclass(frozen=True)
class StateMachineConfig:
    """Tunable detection thresholds."""

    launch_accel_mps2: float = 20.0
    launch_debounce_s: float = 0.05
    min_boost_s: float = 0.2
    burnout_accel_mps2: float = 0.0
    burnout_debounce_s: float = 0.06
    apogee_velocity_mps: float = 0.0
    apogee_debounce_s: float = 0.10
    baro_drop_m: float = 3.0
    apogee_backup_s: float = 15.0
    landed_altitude_max_m: float = 10.0
    landed_speed_mps: float = 3.0
    landed_debounce_s: float = 1.0


@dataclass(frozen=True)
class PhaseTransition:
    """A recorded phase change."""

    time_s: float
    previous: FlightPhase
    current: FlightPhase
    reason: str


class FlightStateMachine:
    """Detects flight phases from estimated state and barometric altitude."""

    def __init__(self, config: StateMachineConfig | None = None) -> None:
        self.config = config or StateMachineConfig()
        self.phase = FlightPhase.PAD_ARMED
        self.launch_time_s: float | None = None
        self.burnout_time_s: float | None = None
        self.apogee_time_s: float | None = None
        self.apogee_reason: str | None = None
        self.transitions: list[PhaseTransition] = []
        self._max_baro_m = 0.0
        self._was_ascending = False
        self._launch_db = Debounce(self.config.launch_debounce_s)
        self._burnout_db = Debounce(self.config.burnout_debounce_s)
        self._apogee_db = Debounce(self.config.apogee_debounce_s)
        self._landed_db = Debounce(self.config.landed_debounce_s)

    def update(
        self,
        time_s: float,
        altitude_m: float,
        velocity_mps: float,
        acceleration_mps2: float,
        baro_altitude_m: float,
        armed: bool,
        main_deployed: bool = False,
    ) -> PhaseTransition | None:
        """Advance the state machine by one sample.

        Args:
            time_s: Current time.
            altitude_m: Estimated altitude above the pad.
            velocity_mps: Estimated vertical velocity, positive upward.
            acceleration_mps2: Estimated inertial vertical acceleration.
            baro_altitude_m: Barometric altitude above the pad.
            armed: Whether the flight computer is armed.
            main_deployed: Whether the recovery system has fired the main.

        Returns:
            The transition that occurred, or None.
        """
        cfg = self.config
        phase = self.phase

        if phase is FlightPhase.PAD_ARMED:
            launched = self._launch_db.update(
                armed and acceleration_mps2 >= cfg.launch_accel_mps2, time_s
            )
            if launched:
                self.launch_time_s = time_s
                self._max_baro_m = baro_altitude_m
                return self._go(
                    FlightPhase.BOOST, time_s, "launch: acceleration threshold"
                )
            return None

        self._max_baro_m = max(self._max_baro_m, baro_altitude_m)

        if phase is FlightPhase.BOOST:
            assert self.launch_time_s is not None
            boost_long_enough = (time_s - self.launch_time_s) >= cfg.min_boost_s
            burnout = self._burnout_db.update(
                boost_long_enough and acceleration_mps2 <= cfg.burnout_accel_mps2,
                time_s,
            )
            if burnout:
                self.burnout_time_s = time_s
                return self._go(
                    FlightPhase.COAST, time_s, "burnout: acceleration dropped"
                )
            return None

        if phase is FlightPhase.COAST:
            if velocity_mps > cfg.apogee_velocity_mps:
                self._was_ascending = True
            sign_change = (
                self._was_ascending and velocity_mps <= cfg.apogee_velocity_mps
            )
            velocity_ok = self._apogee_db.update(sign_change, time_s)
            baro_confirmed = (self._max_baro_m - baro_altitude_m) >= cfg.baro_drop_m
            assert self.launch_time_s is not None
            backup = (time_s - self.launch_time_s) >= cfg.apogee_backup_s
            if velocity_ok and baro_confirmed:
                return self._apogee(
                    time_s, "apogee: velocity sign change + baro confirmation"
                )
            if backup:
                return self._apogee(time_s, "apogee: backup timer")
            return None

        if phase is FlightPhase.APOGEE:
            return self._go(FlightPhase.DROGUE_DESCENT, time_s, "drogue descent")

        if phase is FlightPhase.DROGUE_DESCENT:
            if main_deployed:
                return self._go(FlightPhase.MAIN_DESCENT, time_s, "main deployed")
            if self._landed(time_s, altitude_m, velocity_mps):
                return self._go(
                    FlightPhase.LANDED, time_s, "landing detected under drogue"
                )
            return None

        if phase is FlightPhase.MAIN_DESCENT:
            if self._landed(time_s, altitude_m, velocity_mps):
                return self._go(FlightPhase.LANDED, time_s, "landing detected")
            return None

        return None

    def _landed(self, time_s: float, altitude_m: float, velocity_mps: float) -> bool:
        cfg = self.config
        low = altitude_m <= cfg.landed_altitude_max_m
        slow = abs(velocity_mps) <= cfg.landed_speed_mps
        return self._landed_db.update(low and slow, time_s)

    def _apogee(self, time_s: float, reason: str) -> PhaseTransition:
        self.apogee_time_s = time_s
        self.apogee_reason = reason
        return self._go(FlightPhase.APOGEE, time_s, reason)

    def _go(
        self, new_phase: FlightPhase, time_s: float, reason: str
    ) -> PhaseTransition:
        transition = PhaseTransition(time_s, self.phase, new_phase, reason)
        self.phase = new_phase
        self.transitions.append(transition)
        return transition
