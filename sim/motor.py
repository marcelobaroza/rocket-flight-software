"""RASP .eng motor thrust-curve reader."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class ThrustCurve:
    """A motor thrust curve.

    Attributes:
        name: Motor designation from the file header.
        diameter_mm: Motor diameter.
        length_mm: Motor length.
        propellant_mass_kg: Propellant mass.
        total_mass_kg: Loaded motor mass.
        manufacturer: Manufacturer code.
        times_s: Sample times.
        thrusts_n: Thrust at each sample time, newtons.
    """

    name: str
    diameter_mm: float
    length_mm: float
    propellant_mass_kg: float
    total_mass_kg: float
    manufacturer: str
    times_s: tuple[float, ...]
    thrusts_n: tuple[float, ...]

    @property
    def burn_time_s(self) -> float:
        """Time of the last thrust sample."""
        return self.times_s[-1]

    @property
    def total_impulse_ns(self) -> float:
        """Total impulse by trapezoidal integration."""
        impulse = 0.0
        for i in range(1, len(self.times_s)):
            dt = self.times_s[i] - self.times_s[i - 1]
            impulse += 0.5 * (self.thrusts_n[i] + self.thrusts_n[i - 1]) * dt
        return impulse

    def thrust_at(self, time_s: float) -> float:
        """Linearly interpolated thrust. Zero before ignition and after burnout."""
        if time_s <= self.times_s[0]:
            return self.thrusts_n[0] if time_s == self.times_s[0] else 0.0
        if time_s >= self.times_s[-1]:
            return 0.0
        for i in range(1, len(self.times_s)):
            if time_s <= self.times_s[i]:
                t0, t1 = self.times_s[i - 1], self.times_s[i]
                f0, f1 = self.thrusts_n[i - 1], self.thrusts_n[i]
                frac = (time_s - t0) / (t1 - t0)
                return f0 + frac * (f1 - f0)
        return 0.0

    def impulse_until(self, time_s: float) -> float:
        """Impulse delivered from ignition until time_s."""
        if time_s <= 0.0:
            return 0.0
        end = min(time_s, self.times_s[-1])
        impulse = 0.0
        previous_t = self.times_s[0]
        previous_f = self.thrust_at(previous_t)
        for t in self.times_s[1:]:
            if t >= end:
                break
            f = self.thrusts_n[self.times_s.index(t)]
            impulse += 0.5 * (previous_f + f) * (t - previous_t)
            previous_t, previous_f = t, f
        f_end = self.thrust_at(end)
        impulse += 0.5 * (previous_f + f_end) * (end - previous_t)
        return impulse


def load_rasp_eng(path: str | Path) -> ThrustCurve:
    """Load a RASP .eng file.

    Format: comment lines start with ';'. The first data line is the header:
    name diameter_mm length_mm delays propellant_mass_kg total_mass_kg manufacturer.
    Following lines are time_s thrust_N pairs.
    """
    header: list[str] | None = None
    times: list[float] = []
    thrusts: list[float] = []
    for raw in Path(path).read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith(";"):
            continue
        parts = line.split()
        if header is None:
            if len(parts) < 7:
                raise ValueError(f"invalid .eng header: {line}")
            header = parts
            continue
        if len(parts) < 2:
            raise ValueError(f"invalid .eng data line: {line}")
        times.append(float(parts[0]))
        thrusts.append(float(parts[1]))
    if header is None or len(times) < 2:
        raise ValueError(f"no thrust curve found in {path}")
    if times[0] > 0.0:
        times.insert(0, 0.0)
        thrusts.insert(0, 0.0)
    return ThrustCurve(
        name=header[0],
        diameter_mm=float(header[1]),
        length_mm=float(header[2]),
        propellant_mass_kg=float(header[4]),
        total_mass_kg=float(header[5]),
        manufacturer=header[6],
        times_s=tuple(times),
        thrusts_n=tuple(thrusts),
    )
