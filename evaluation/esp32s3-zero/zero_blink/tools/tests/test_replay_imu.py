# SPDX-License-Identifier: MIT
"""Tests for the orientation, calibration and position estimate of replay_imu.py.

The inputs are synthetic 200 Hz recordings with a known motion, built the same
way the MPU-6050 reports them: specific force (gravity included) and angular
velocity in the sensor frame.
"""

import math

import numpy as np
import pytest

import replay_imu as r

RATE = 200.0
G = r.GRAVITY
# Offset measured on the MPU-6050 clone of the WL-DEV board (z reads 10.4 m/s² flat).
CLONE_OFFSET = np.array([0.02, 0.04, 0.57])


def timeline(seconds):
    return np.arange(int(seconds * RATE)) / RATE


def rest(seconds, gravity_in_body=(0.0, 0.0, 1.0)):
    t = timeline(seconds)
    acc = np.tile(np.asarray(gravity_in_body) * G, (len(t), 1))
    return acc, np.zeros((len(t), 3))


def noisy(acc, gyr, seed=1, acc_sigma=0.03, gyr_sigma=0.005):
    rng = np.random.default_rng(seed)
    return (acc + rng.normal(0, acc_sigma, acc.shape),
            gyr + rng.normal(0, gyr_sigma, gyr.shape))


def lift(height, seconds):
    """Board lying flat, moved straight up with a minimum-jerk profile."""
    s = timeline(seconds) / seconds
    a_up = height / seconds ** 2 * (60 * s - 180 * s ** 2 + 120 * s ** 3)
    acc = np.zeros((len(s), 3))
    acc[:, 2] = G + a_up
    return acc, np.zeros((len(s), 3))


def concat(*parts):
    acc = np.vstack([p[0] for p in parts])
    gyr = np.vstack([p[1] for p in parts])
    return acc, gyr, np.arange(len(acc)) / RATE


def estimate(acc, gyr, t, forward="-y"):
    """The processing chain of replay_imu.main() without the drawing."""
    offset, gyro_bias = r.calibrate(acc, gyr, t)
    acc, gyr = acc - offset, gyr - gyro_bias
    rotations = r.face_yaw(r.orientations(acc, gyr, t), r.racket_frame(forward)[0])
    return rotations, r.positions(acc, gyr, t, rotations, half_room=0.2)


# -- rotation helpers ------------------------------------------------------------

def test_quat_to_matrix_is_a_rotation():
    q = np.array([0.9, 0.1, -0.3, 0.2])
    m = r.quat_to_matrix(q / np.linalg.norm(q))
    assert np.allclose(m @ m.T, np.eye(3), atol=1e-12)
    assert np.linalg.det(m) == pytest.approx(1.0)


@pytest.mark.parametrize("gravity", [(0, 0, 1), (0, -1, 0), (1, 0, 0), (0, 0, -1),
                                     (0.3, -0.5, 0.8)])
def test_initial_quat_maps_gravity_to_world_up(gravity):
    acc = np.asarray(gravity, float) * G
    m = r.quat_to_matrix(r.initial_quat(acc))
    assert np.allclose(m @ (acc / np.linalg.norm(acc)), [0, 0, 1], atol=1e-9)


def test_orientation_follows_pitch_about_sensor_x():
    # The real recording: lying flat, then turned 90° about x until -y points up.
    seconds = 1.5
    rate = (math.pi / 2) / seconds
    angles = rate * timeline(seconds)
    turn_acc = np.column_stack([np.zeros_like(angles), -np.sin(angles), np.cos(angles)]) * G
    turn_gyr = np.tile([-rate, 0.0, 0.0], (len(angles), 1))
    acc, gyr, t = concat(rest(1.0), (turn_acc, turn_gyr), rest(1.0, (0, -1, 0)))

    rotations = r.orientations(acc, gyr, t)
    head = rotations[-1] @ r.racket_frame("-y")[0]
    assert head[2] == pytest.approx(1.0, abs=0.02), "racket head must point up"


def test_racket_frame_default_axes():
    forward, width, normal = r.racket_frame("-y")
    assert np.array_equal(forward, [0, -1, 0])
    assert np.array_equal(normal, [0, 0, 1])
    assert np.allclose(np.cross(normal, forward), width)


def test_face_yaw_points_racket_away_from_viewer():
    acc, gyr = rest(0.5)
    t = timeline(0.5)
    rotations = r.face_yaw(r.orientations(acc, gyr, t), r.racket_frame("-y")[0])
    assert np.allclose(rotations[0] @ r.racket_frame("-y")[0], [0, 1, 0], atol=1e-9)


# -- calibration -----------------------------------------------------------------

def test_calibrate_recovers_offset_and_gyro_bias():
    poses = [(0, 0, 1), (0, -1, 0), (1, 0, 0), (0, 1, 0), (-1, 0, 0)]
    acc, gyr, t = concat(*(rest(1.0, p) for p in poses))
    gyro_bias = np.array([0.03, 0.07, -0.01])
    acc, gyr = noisy(acc + CLONE_OFFSET, gyr + gyro_bias)

    offset, bias = r.calibrate(acc, gyr, t)
    assert np.allclose(offset, CLONE_OFFSET, atol=0.05)
    assert np.allclose(bias, gyro_bias, atol=0.005)


def test_calibrate_without_rest_returns_zeros():
    t = timeline(3.0)
    acc = np.column_stack([np.sin(7 * t), np.cos(5 * t), G + 3 * np.sin(11 * t)])
    gyr = np.column_stack([2 * np.sin(3 * t), np.zeros_like(t), np.cos(4 * t)])
    offset, bias = r.calibrate(acc, gyr, t)
    assert not offset.any() and not bias.any()


# -- position --------------------------------------------------------------------

def test_board_at_rest_stays_in_the_centre():
    acc, gyr = noisy(*rest(5.0, (0, 0, 1)))
    _, pos = estimate(acc + CLONE_OFFSET, gyr, timeline(5.0))
    assert np.abs(pos).max() < 0.005


def test_lift_goes_up():
    # Regression: lifting the racket by about 10 cm was shown as a downward
    # move (sensor offset and calm spans inside the lift). A perfectly smooth
    # lift much slower than this is indistinguishable from rest (see the
    # module docstring of replay_imu.py).
    acc, gyr, t = concat(rest(1.5), lift(0.10, 1.0), rest(2.0))
    acc, gyr = noisy(acc + CLONE_OFFSET, gyr)
    _, pos = estimate(acc, gyr, t)

    before = pos[: int(1.5 * RATE), 2]
    after = pos[-int(1.0 * RATE):, 2]
    assert np.abs(before).max() < 0.01
    assert pos[:, 2].min() > -0.01, "must never move down"
    assert after.mean() == pytest.approx(0.10, abs=0.03)
    assert np.abs(pos[-1, :2]).max() < 0.02, "no sideways drift"


def test_lift_and_put_back_returns():
    acc, gyr, t = concat(rest(1.0), lift(0.08, 1.0), rest(1.0), lift(-0.08, 1.0), rest(1.0))
    acc, gyr = noisy(acc + CLONE_OFFSET, gyr)
    _, pos = estimate(acc, gyr, t)

    top = pos[int(2.2 * RATE):int(2.8 * RATE), 2]
    assert top.mean() == pytest.approx(0.08, abs=0.025)
    assert abs(pos[-1, 2]) < 0.02


def test_position_is_limited_to_the_room():
    # Continuous strong shaking without any rest must not leave the room.
    t = timeline(10.0)
    acc = np.column_stack([20 * np.sin(9 * t), np.zeros_like(t), G + 20 * np.cos(7 * t)])
    _, pos = estimate(acc, np.zeros_like(acc), t)
    assert np.abs(pos).max() < 0.2


def test_moving_average_keeps_constant_signal():
    x = np.tile([1.0, -2.0, 3.0], (50, 1))
    assert np.allclose(r.moving_average(x, 9), x)
