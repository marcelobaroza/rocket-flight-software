"""Barrowman centre-of-pressure estimate and static stability margin.

The Barrowman equations give the subsonic, small-angle-of-attack normal-force
coefficient slope (CN_alpha) and centre of pressure (CP) of a nose cone and a
fin set. A cylindrical body tube contributes no normal force in this model.

Stability margin in calibers = (CP - CG) / body diameter.
A margin of about 1 to 2 calibers is the usual target for a passively stable
rocket: CP behind CG.

Usage:
    python -m tools.stability
    python -m tools.stability --config config/flight_config.yaml
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

from flight.config import load_config

# Nose centre-of-pressure location as a fraction of nose length, measured
# from the nose tip. Values are the standard Barrowman results.
NOSE_CP_FRACTION = {
    "conical": 0.666,
    "ogive": 0.466,
    "parabolic": 0.500,
}


@dataclass(frozen=True)
class RocketGeometry:
    """Geometry needed for the Barrowman estimate. Lengths in metres."""

    nose_shape: str
    nose_length_m: float
    body_diameter_m: float
    fin_count: int
    fin_root_chord_m: float
    fin_tip_chord_m: float
    fin_span_m: float
    fin_sweep_m: float
    fin_root_le_from_nose_m: float
    cg_from_nose_m: float


@dataclass(frozen=True)
class StabilityResult:
    """CP location and stability margin."""

    nose_cn_alpha: float
    nose_cp_m: float
    fin_cn_alpha: float
    fin_cp_m: float
    cp_from_nose_m: float
    cg_from_nose_m: float
    margin_calibers: float

    @property
    def assessment(self) -> str:
        """Plain-language reading of the margin."""
        if self.margin_calibers < 1.0:
            return "under-stable: CP is less than 1 caliber behind CG"
        if self.margin_calibers <= 2.0:
            return "stable: margin is within the usual 1-2 caliber range"
        return "over-stable: margin above 2 calibers, may weathercock"


def nose_contribution(geometry: RocketGeometry) -> tuple[float, float]:
    """Return (CN_alpha, CP from nose tip) for the nose cone."""
    shape = geometry.nose_shape.lower()
    if shape not in NOSE_CP_FRACTION:
        raise ValueError(f"unknown nose shape {geometry.nose_shape!r}")
    cn_alpha = 2.0
    cp = NOSE_CP_FRACTION[shape] * geometry.nose_length_m
    return cn_alpha, cp


def fin_contribution(geometry: RocketGeometry) -> tuple[float, float]:
    """Return (CN_alpha, CP from nose tip) for the fin set.

    Uses the Barrowman fin equations for trapezoidal fins, including the
    fin-body interference factor.
    """
    n = geometry.fin_count
    root = geometry.fin_root_chord_m
    tip = geometry.fin_tip_chord_m
    span = geometry.fin_span_m
    sweep = geometry.fin_sweep_m
    radius = geometry.body_diameter_m / 2.0
    diameter = geometry.body_diameter_m

    # Mid-chord sweep: distance from root mid-chord to tip mid-chord.
    mid_chord_sweep = sweep + 0.5 * tip - 0.5 * root
    mid_chord_length = math.sqrt(span * span + mid_chord_sweep * mid_chord_sweep)

    interference = 1.0 + radius / (span + radius)
    cn_alpha = (
        interference
        * (4.0 * n * (span / diameter) ** 2)
        / (1.0 + math.sqrt(1.0 + (2.0 * mid_chord_length / (root + tip)) ** 2))
    )
    cp_from_root_le = (sweep * (root + 2.0 * tip)) / (3.0 * (root + tip)) + (
        1.0 / 6.0
    ) * (root + tip - (root * tip) / (root + tip))
    cp = geometry.fin_root_le_from_nose_m + cp_from_root_le
    return cn_alpha, cp


def compute_stability(geometry: RocketGeometry) -> StabilityResult:
    """Compute CP and the stability margin in calibers."""
    nose_cn, nose_cp = nose_contribution(geometry)
    fin_cn, fin_cp = fin_contribution(geometry)
    total_cn = nose_cn + fin_cn
    cp = (nose_cn * nose_cp + fin_cn * fin_cp) / total_cn
    margin = (cp - geometry.cg_from_nose_m) / geometry.body_diameter_m
    return StabilityResult(
        nose_cn_alpha=nose_cn,
        nose_cp_m=nose_cp,
        fin_cn_alpha=fin_cn,
        fin_cp_m=fin_cp,
        cp_from_nose_m=cp,
        cg_from_nose_m=geometry.cg_from_nose_m,
        margin_calibers=margin,
    )


def geometry_from_config(config: dict) -> RocketGeometry:
    """Build geometry from the stability section of the config file."""
    section = config["stability"]
    return RocketGeometry(
        nose_shape=str(section["nose_shape"]),
        nose_length_m=float(section["nose_length_m"]),
        body_diameter_m=float(section["body_diameter_m"]),
        fin_count=int(section["fin_count"]),
        fin_root_chord_m=float(section["fin_root_chord_m"]),
        fin_tip_chord_m=float(section["fin_tip_chord_m"]),
        fin_span_m=float(section["fin_span_m"]),
        fin_sweep_m=float(section["fin_sweep_m"]),
        fin_root_le_from_nose_m=float(section["fin_root_le_from_nose_m"]),
        cg_from_nose_m=float(section["cg_from_nose_m"]),
    )


def main(argv: list[str] | None = None) -> None:
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description="Estimate CP and stability margin.")
    parser.add_argument("--config", default="config/flight_config.yaml")
    args = parser.parse_args(argv)
    geometry = geometry_from_config(load_config(args.config))
    result = compute_stability(geometry)
    print(f"Nose CN_alpha:     {result.nose_cn_alpha:.3f}")
    print(f"Nose CP:           {result.nose_cp_m:.3f} m from nose tip")
    print(f"Fin CN_alpha:      {result.fin_cn_alpha:.3f}")
    print(f"Fin CP:            {result.fin_cp_m:.3f} m from nose tip")
    print(f"Rocket CP:         {result.cp_from_nose_m:.3f} m from nose tip")
    print(f"CG:                {result.cg_from_nose_m:.3f} m from nose tip")
    print(f"Stability margin:  {result.margin_calibers:.2f} calibers")
    print(f"Assessment:        {result.assessment}")


if __name__ == "__main__":
    main()
