"""Flight-phase detection."""

from flight.phases import FlightPhase
from flight.state_machine import FlightStateMachine, PhaseTransition

__all__ = ["FlightPhase", "FlightStateMachine", "PhaseTransition"]
