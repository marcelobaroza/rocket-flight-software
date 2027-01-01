"""Tests for the altitude Kalman filter."""

import math
import random

from estimation.kalman import AltitudeKalmanFilter


def test_tracks_constant_climb() -> None:
    kf = AltitudeKalmanFilter(
        process_noise_jerk=5.0, baro_variance=0.25, accel_variance=0.1
    )
    dt = 0.02
    velocity = 10.0
    kf.reset(0.0)
    for i in range(1, 400):
        t = i * dt
        kf.predict(dt)
        kf.update_accelerometer(0.0)
        kf.update_barometer(velocity * t)
    state = kf.state
    assert abs(state.velocity_mps - velocity) < 0.5
    assert abs(state.altitude_m - velocity * 399 * dt) < 1.0
    assert abs(state.acceleration_mps2) < 0.5


def test_reduces_barometer_noise() -> None:
    rng = random.Random(1)
    kf = AltitudeKalmanFilter(
        process_noise_jerk=1.0, baro_variance=1.0, accel_variance=0.05
    )
    dt = 0.02
    kf.reset(100.0)
    raw_errors = []
    filtered_errors = []
    for _ in range(500):
        kf.predict(dt)
        kf.update_accelerometer(rng.gauss(0.0, 0.2))
        measured = 100.0 + rng.gauss(0.0, 1.0)
        kf.update_barometer(measured)
        raw_errors.append(measured - 100.0)
        filtered_errors.append(kf.state.altitude_m - 100.0)
    raw_rms = math.sqrt(sum(e * e for e in raw_errors) / len(raw_errors))
    filt_rms = math.sqrt(sum(e * e for e in filtered_errors) / len(filtered_errors))
    assert filt_rms < raw_rms * 0.7


def test_follows_acceleration_step() -> None:
    kf = AltitudeKalmanFilter(
        process_noise_jerk=50.0, baro_variance=0.5, accel_variance=0.1
    )
    dt = 0.01
    kf.reset(0.0)
    altitude = 0.0
    velocity = 0.0
    accel = 20.0
    for _ in range(200):
        altitude += velocity * dt + 0.5 * accel * dt * dt
        velocity += accel * dt
        kf.predict(dt)
        kf.update_accelerometer(accel)
        kf.update_barometer(altitude)
    assert abs(kf.state.acceleration_mps2 - accel) < 1.0
    assert abs(kf.state.velocity_mps - velocity) < 1.0
    assert abs(kf.state.altitude_m - altitude) < 1.0
