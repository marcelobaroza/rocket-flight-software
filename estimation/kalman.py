"""Kalman filter for altitude, vertical velocity and vertical acceleration.

State vector x = [altitude, vertical velocity, vertical acceleration].

The process model is constant acceleration driven by white jerk noise. Two
measurements are fused:

* barometric altitude, which observes altitude directly;
* vertical inertial acceleration from the accelerometer, which observes
  acceleration directly.

The implementation uses plain Python lists so it can be ported to
MicroPython, where NumPy is not available.
"""

from __future__ import annotations

from dataclasses import dataclass

Matrix = list[list[float]]
Vector = list[float]


@dataclass(frozen=True)
class KalmanState:
    """Filter estimate after the latest update."""

    altitude_m: float
    velocity_mps: float
    acceleration_mps2: float


def _zeros(rows: int, cols: int) -> Matrix:
    return [[0.0] * cols for _ in range(rows)]


def _matmul(a: Matrix, b: Matrix) -> Matrix:
    rows, inner, cols = len(a), len(b), len(b[0])
    out = _zeros(rows, cols)
    for i in range(rows):
        for k in range(inner):
            aik = a[i][k]
            if aik == 0.0:
                continue
            for j in range(cols):
                out[i][j] += aik * b[k][j]
    return out


def _transpose(a: Matrix) -> Matrix:
    return [list(col) for col in zip(*a, strict=True)]


def _matvec(a: Matrix, v: Vector) -> Vector:
    return [sum(a[i][j] * v[j] for j in range(len(v))) for i in range(len(a))]


class AltitudeKalmanFilter:
    """Three-state linear Kalman filter.

    Args:
        process_noise_jerk: Spectral density of the white jerk driving the
            constant-acceleration model. Larger values let the acceleration
            estimate change faster.
        baro_variance: Variance of barometric altitude noise, m^2.
        accel_variance: Variance of vertical acceleration noise, (m/s^2)^2.
    """

    def __init__(
        self,
        process_noise_jerk: float = 20.0,
        baro_variance: float = 0.25,
        accel_variance: float = 0.25,
    ) -> None:
        self.process_noise_jerk = process_noise_jerk
        self.baro_variance = baro_variance
        self.accel_variance = accel_variance
        self.x: Vector = [0.0, 0.0, 0.0]
        self.p: Matrix = [
            [10.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 0.0, 10.0],
        ]
        self.initialized = False

    def reset(self, altitude_m: float = 0.0) -> None:
        """Reset the filter to rest at the given altitude."""
        self.x = [altitude_m, 0.0, 0.0]
        self.p = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
        self.initialized = True

    @property
    def state(self) -> KalmanState:
        """Current estimate."""
        return KalmanState(self.x[0], self.x[1], self.x[2])

    def predict(self, dt: float) -> None:
        """Propagate the state and covariance forward by dt seconds."""
        if dt <= 0.0:
            return
        f: Matrix = [
            [1.0, dt, 0.5 * dt * dt],
            [0.0, 1.0, dt],
            [0.0, 0.0, 1.0],
        ]
        self.x = _matvec(f, self.x)
        q = self._process_noise(dt)
        self.p = _matmul(_matmul(f, self.p), _transpose(f))
        for i in range(3):
            for j in range(3):
                self.p[i][j] += q[i][j]

    def update_barometer(self, altitude_m: float) -> None:
        """Fuse a barometric altitude measurement (metres above the pad)."""
        if not self.initialized:
            self.reset(altitude_m)
        self._update(altitude_m, [1.0, 0.0, 0.0], self.baro_variance)

    def update_accelerometer(self, vertical_accel_mps2: float) -> None:
        """Fuse a vertical inertial acceleration measurement (m/s^2)."""
        self._update(vertical_accel_mps2, [0.0, 0.0, 1.0], self.accel_variance)

    def _update(self, measurement: float, h: Vector, variance: float) -> None:
        # Innovation.
        predicted = sum(h[i] * self.x[i] for i in range(3))
        innovation = measurement - predicted
        # S = H P H^T + R
        ph = [sum(self.p[i][j] * h[j] for j in range(3)) for i in range(3)]
        s = sum(h[i] * ph[i] for i in range(3)) + variance
        if s <= 0.0:
            return
        gain = [ph[i] / s for i in range(3)]
        for i in range(3):
            self.x[i] += gain[i] * innovation
        # P = (I - K H) P, Joseph form omitted for simplicity; covariance is
        # kept symmetric explicitly.
        kh = [[gain[i] * h[j] for j in range(3)] for i in range(3)]
        ikh = [
            [(1.0 if i == j else 0.0) - kh[i][j] for j in range(3)] for i in range(3)
        ]
        self.p = _matmul(ikh, self.p)
        for i in range(3):
            for j in range(i + 1, 3):
                avg = 0.5 * (self.p[i][j] + self.p[j][i])
                self.p[i][j] = avg
                self.p[j][i] = avg

    def _process_noise(self, dt: float) -> Matrix:
        q = self.process_noise_jerk
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt3 * dt
        dt5 = dt4 * dt
        return [
            [q * dt5 / 20.0, q * dt4 / 8.0, q * dt3 / 6.0],
            [q * dt4 / 8.0, q * dt3 / 3.0, q * dt2 / 2.0],
            [q * dt3 / 6.0, q * dt2 / 2.0, q * dt],
        ]
