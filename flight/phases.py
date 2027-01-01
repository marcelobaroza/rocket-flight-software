"""Flight phases."""

from __future__ import annotations

from enum import Enum


class FlightPhase(Enum):
    """Phases of a dual-deploy flight.

    PAD_ARMED covers both sitting on the pad and being armed; arming is tracked
    separately by the recovery system.
    """

    PAD_ARMED = "PAD/ARMED"
    BOOST = "BOOST"
    COAST = "COAST"
    APOGEE = "APOGEE"
    DROGUE_DESCENT = "DROGUE_DESCENT"
    MAIN_DESCENT = "MAIN_DESCENT"
    LANDED = "LANDED"
