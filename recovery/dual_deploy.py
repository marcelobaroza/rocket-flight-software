"""Dual-deploy recovery logic with safety interlocks.

Drogue fires at apogee. Main fires when descending through the main deploy
altitude. Backup timers cover missed detections.

Interlocks, checked before every fire:
* the system must be armed;
* nothing fires while the phase is PAD/ARMED;
* nothing fires during BOOST;
* each channel fires at most once;
* a channel with no continuity is not fired;
* the main fires only at or below the main altitude setpoint, unless its
  backup timer has expired and the rocket is below the backup altitude ceiling.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from flight.phases import FlightPhase
from recovery.pyro import PyroChannel


@dataclass(frozen=True)
class RecoveryConfig:
    """Tunable recovery settings."""

    main_deploy_altitude_m: float = 180.0
    drogue_backup_s: float = 16.0
    main_backup_after_apogee_s: float = 45.0
    main_backup_max_altitude_m: float = 300.0
    fire_pulse_s: float = 1.0


@dataclass(frozen=True)
class DeployDecision:
    """Result of one recovery evaluation."""

    channel: str
    fired: bool
    reason: str
    time_s: float
    altitude_m: float


@dataclass
class DualDeployRecovery:
    """Controls drogue and main pyro channels."""

    drogue: PyroChannel
    main: PyroChannel
    config: RecoveryConfig = field(default_factory=RecoveryConfig)
    armed: bool = False
    drogue_fired: bool = False
    main_fired: bool = False
    drogue_fire_time_s: float | None = None
    main_fire_time_s: float | None = None
    continuity: dict[str, bool] = field(default_factory=dict)

    def arm(self) -> None:
        """Arm the recovery system. Arming does not fire anything."""
        self.armed = True

    def disarm(self) -> None:
        """Disarm the recovery system."""
        self.armed = False

    def check_continuity(self) -> dict[str, bool]:
        """Check and remember continuity of both channels."""
        self.continuity = {
            self.drogue.name: self.drogue.check_continuity(),
            self.main.name: self.main.check_continuity(),
        }
        return dict(self.continuity)

    def update(
        self,
        time_s: float,
        phase: FlightPhase,
        altitude_m: float,
        velocity_mps: float,
        launch_time_s: float | None,
        apogee_time_s: float | None,
    ) -> list[DeployDecision]:
        """Evaluate deployment conditions and fire channels if allowed."""
        decisions: list[DeployDecision] = []
        drogue = self._maybe_drogue(time_s, phase, altitude_m, launch_time_s)
        if drogue is not None:
            decisions.append(drogue)
        main = self._maybe_main(
            time_s, phase, altitude_m, velocity_mps, launch_time_s, apogee_time_s
        )
        if main is not None:
            decisions.append(main)
        return decisions

    def _maybe_drogue(
        self,
        time_s: float,
        phase: FlightPhase,
        altitude_m: float,
        launch_time_s: float | None,
    ) -> DeployDecision | None:
        if self.drogue_fired:
            return None
        at_apogee = phase is FlightPhase.APOGEE
        backup = (
            launch_time_s is not None
            and phase is FlightPhase.COAST
            and (time_s - launch_time_s) >= self.config.drogue_backup_s
        )
        # If apogee was detected but the channel did not fire (for example it
        # was inhibited), allow a later attempt during drogue descent only via
        # the backup timer path below.
        late_backup = (
            launch_time_s is not None
            and phase in (FlightPhase.DROGUE_DESCENT, FlightPhase.APOGEE)
            and (time_s - launch_time_s) >= self.config.drogue_backup_s
        )
        if not (at_apogee or backup or late_backup):
            return None
        reason = "drogue at apogee" if at_apogee else "drogue backup timer"
        return self._attempt(self.drogue, "drogue", reason, time_s, phase, altitude_m)

    def _maybe_main(
        self,
        time_s: float,
        phase: FlightPhase,
        altitude_m: float,
        velocity_mps: float,
        launch_time_s: float | None,
        apogee_time_s: float | None,
    ) -> DeployDecision | None:
        if self.main_fired:
            return None
        # The main may fire during drogue descent, at the apogee event, or in
        # coast if apogee was never declared but the rocket is descending
        # through the setpoint. PAD, BOOST, MAIN_DESCENT and LANDED never do.
        if phase not in (
            FlightPhase.DROGUE_DESCENT,
            FlightPhase.APOGEE,
            FlightPhase.COAST,
        ):
            return None
        descending = velocity_mps < 0.0
        at_setpoint = (
            descending
            and altitude_m <= self.config.main_deploy_altitude_m
            and phase
            in (FlightPhase.DROGUE_DESCENT, FlightPhase.COAST, FlightPhase.APOGEE)
        )
        backup = False
        if apogee_time_s is not None:
            backup = (
                (time_s - apogee_time_s) >= self.config.main_backup_after_apogee_s
                and altitude_m <= self.config.main_backup_max_altitude_m
                and descending
            )
        elif launch_time_s is not None and phase is FlightPhase.COAST:
            backup = (
                (time_s - launch_time_s)
                >= self.config.drogue_backup_s + self.config.main_backup_after_apogee_s
                and altitude_m <= self.config.main_backup_max_altitude_m
                and descending
            )
        if not (at_setpoint or backup):
            return None
        reason = "main at altitude setpoint" if at_setpoint else "main backup timer"
        return self._attempt(self.main, "main", reason, time_s, phase, altitude_m)

    def _attempt(
        self,
        channel: PyroChannel,
        label: str,
        reason: str,
        time_s: float,
        phase: FlightPhase,
        altitude_m: float,
    ) -> DeployDecision:
        blocked = self._interlock_reason(channel, label, phase)
        if blocked is not None:
            return DeployDecision(label, False, blocked, time_s, altitude_m)
        setter = getattr(channel, "set_time", None)
        if callable(setter):
            setter(time_s)
        channel.fire(self.config.fire_pulse_s)
        if label == "drogue":
            self.drogue_fired = True
            self.drogue_fire_time_s = time_s
        else:
            self.main_fired = True
            self.main_fire_time_s = time_s
        return DeployDecision(label, True, reason, time_s, altitude_m)

    def _interlock_reason(
        self, channel: PyroChannel, label: str, phase: FlightPhase
    ) -> str | None:
        if not self.armed:
            return "inhibited: not armed"
        if phase is FlightPhase.PAD_ARMED:
            return "inhibited: on pad"
        if phase is FlightPhase.BOOST:
            return "inhibited: boost"
        if phase is FlightPhase.LANDED:
            return "inhibited: landed"
        if label == "drogue" and self.drogue_fired:
            return "inhibited: drogue already fired"
        if label == "main" and self.main_fired:
            return "inhibited: main already fired"
        if channel.fired:
            return "inhibited: channel already fired"
        continuous = self.continuity.get(channel.name)
        if continuous is None:
            continuous = channel.check_continuity()
            self.continuity[channel.name] = continuous
        if not continuous:
            return "inhibited: no continuity"
        return None
