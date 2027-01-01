"""International Standard Atmosphere helpers.

Used to convert between pressure and altitude above the launch site.
"""

from __future__ import annotations

_T0_K = 288.15
_LAPSE_K_PER_M = 0.0065
_EXPONENT = 5.25588  # g * M / (R * L)
SEA_LEVEL_PRESSURE_PA = 101325.0


def pressure_at_altitude(
    altitude_m: float, pad_pressure_pa: float, pad_altitude_m: float = 0.0
) -> float:
    """Return static pressure at altitude_m above sea level.

    pad_pressure_pa is the pressure measured at pad_altitude_m.
    """
    base = _T0_K - _LAPSE_K_PER_M * pad_altitude_m
    ratio = (_T0_K - _LAPSE_K_PER_M * altitude_m) / base
    return pad_pressure_pa * ratio**_EXPONENT


def altitude_from_pressure(
    pressure_pa: float, pad_pressure_pa: float, pad_altitude_m: float = 0.0
) -> float:
    """Return altitude above sea level for a pressure, relative to pad pressure."""
    base = _T0_K - _LAPSE_K_PER_M * pad_altitude_m
    delta = base * (1.0 - (pressure_pa / pad_pressure_pa) ** (1.0 / _EXPONENT))
    return pad_altitude_m + delta / _LAPSE_K_PER_M
