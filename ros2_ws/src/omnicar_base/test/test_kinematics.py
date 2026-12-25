"""Tests for the omni kinematics, odometry integration and yaw fusion."""

import math
import random

import numpy as np
import pytest

from omnicar_base.kinematics import (
    M3508_GEAR_RATIO, OmniKinematics, YawFusion, default_wheel_poses, integrate_pose,
    rad_s_to_rpm, rpm_to_rad_s, ticks_to_rad, wrap_angle,
)

R = 0.05
KIN = OmniKinematics(R, default_wheel_poses(0.20, 0.18))


# --------------------------------------------------------------- geometry
def test_default_matrix_matches_firmware_sign_table():
    """The mixer of the remote-control firmware: forward (+,-,-,+), strafe left
    (-,-,+,+), clockwise rotation (+,+,+,+)."""
    def signs(v):
        return ["+" if x > 1e-9 else "-" for x in v]

    assert signs(KIN.body_to_wheels(0.3, 0.0, 0.0)) == ["+", "-", "-", "+"]
    assert signs(KIN.body_to_wheels(0.0, 0.3, 0.0)) == ["-", "-", "+", "+"]   # +y = left
    assert signs(KIN.body_to_wheels(0.0, 0.0, -1.0)) == ["+", "+", "+", "+"]  # clockwise
    assert signs(KIN.body_to_wheels(0.0, 0.0, 1.0)) == ["-", "-", "-", "-"]   # counter-clockwise


def test_forward_wheel_speed_value():
    w = KIN.body_to_wheels(0.5, 0.0, 0.0)
    assert w == pytest.approx(np.array([1, -1, -1, 1]) * 0.5 / (math.sqrt(2) * R))


def test_pseudo_inverse_left_inverts_matrix():
    assert np.allclose(KIN.matrix_pinv @ KIN.matrix, np.eye(3), atol=1e-9)


def test_body_wheel_round_trip_random_twists():
    rng = random.Random(1)
    for _ in range(100):
        twist = (rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-2, 2))
        assert KIN.wheels_to_body(KIN.body_to_wheels(*twist)) == pytest.approx(twist)


def test_wheel_signs_invert_a_motor():
    kin = OmniKinematics(R, default_wheel_poses(0.20, 0.18), wheel_signs=[1, -1, 1, 1])
    base = KIN.body_to_wheels(0.4, 0.1, -0.3)
    flipped = kin.body_to_wheels(0.4, 0.1, -0.3)
    assert flipped[1] == pytest.approx(-base[1])
    assert kin.wheels_to_body(flipped) == pytest.approx((0.4, 0.1, -0.3))


def test_invalid_geometry_is_rejected():
    with pytest.raises(ValueError):
        OmniKinematics(0.0, default_wheel_poses(0.2, 0.2))
    with pytest.raises(ValueError):
        OmniKinematics(R, [[0, 0, 0]] * 3)


# ------------------------------------------------------------- unit conversions
def test_rotor_unit_conversions():
    assert rpm_to_rad_s(rad_s_to_rpm(3.0)) == pytest.approx(3.0)
    # 19.2 rotor revolutions per wheel revolution
    assert rpm_to_rad_s(M3508_GEAR_RATIO * 60.0 / (2 * math.pi)) == pytest.approx(1.0)
    assert ticks_to_rad(8192.0 * M3508_GEAR_RATIO) == pytest.approx(2 * math.pi)


# ---------------------------------------------------------------- integration
def test_straight_line_one_metre():
    x, y, yaw = 0.0, 0.0, 0.0
    for _ in range(100):
        x, y, yaw = integrate_pose(x, y, yaw, 0.5, 0.0, 0.0, 0.02)
    assert x == pytest.approx(1.0) and y == pytest.approx(0.0, abs=1e-12) and yaw == pytest.approx(0.0)


def test_strafe_follows_body_frame():
    x, y, yaw = 0.0, 0.0, math.pi / 2      # robot faces +y
    for _ in range(50):
        x, y, yaw = integrate_pose(x, y, yaw, 0.0, 0.4, 0.0, 0.01)   # strafe left = world -x
    assert x == pytest.approx(-0.2) and y == pytest.approx(0.0, abs=1e-12)


def test_rotation_in_place():
    x, y, yaw = integrate_pose(0.0, 0.0, 0.0, 0.0, 0.0, math.pi / 2, 1.0)
    assert yaw == pytest.approx(math.pi / 2) and x == 0.0 and y == 0.0


def test_arc_matches_numerical_integration():
    vx, vy, wz, dt = 0.6, -0.2, 1.3, 0.97
    exact = integrate_pose(0.3, -0.7, 0.4, vx, vy, wz, dt)
    x, y, yaw = 0.3, -0.7, 0.4
    n = 20000
    h = dt / n
    for _ in range(n):                      # second-order midpoint reference
        ym = yaw + wz * h / 2.0
        x += (math.cos(ym) * vx - math.sin(ym) * vy) * h
        y += (math.sin(ym) * vx + math.cos(ym) * vy) * h
        yaw += wz * h
    assert exact[0] == pytest.approx(x, abs=1e-6)
    assert exact[1] == pytest.approx(y, abs=1e-6)
    assert exact[2] == pytest.approx(wrap_angle(yaw), abs=1e-9)


def test_zero_dt_is_identity():
    assert integrate_pose(1.0, 2.0, 0.5, 1.0, 1.0, 1.0, 0.0) == (1.0, 2.0, 0.5)


def test_wrap_angle():
    # The result always lands in [-pi, pi]; at the boundary the sign is a
    # floating-point coin flip, so compare the magnitude there.
    assert abs(abs(wrap_angle(3 * math.pi)) - math.pi) < 1e-9
    assert abs(abs(wrap_angle(-3 * math.pi)) - math.pi) < 1e-9
    assert wrap_angle(0.3) == pytest.approx(0.3)
    assert wrap_angle(2 * math.pi + 0.3) == pytest.approx(0.3)
    assert wrap_angle(-2 * math.pi + 0.3) == pytest.approx(0.3)


# ---------------------------------------------------------------- fusion
def _run(fusion, rates, wheel_yaw_fn, dt=0.01):
    return [fusion.update(r, wheel_yaw_fn(i * dt), dt) for i, r in enumerate(rates)]


def test_fusion_estimates_bias_and_tracks_true_rotation():
    fusion = YawFusion(correction_gain=0.02, bias_samples=100)
    bias = 0.01                                    # rad/s of gyro bias
    true_rate = 0.5
    t_start = 100 * 0.01                           # the robot starts moving after the bias window
    yaw = _run(fusion, [bias] * 100 + [true_rate + bias] * 100,
               lambda t: true_rate * max(0.0, t - t_start))
    assert fusion.bias == pytest.approx(bias, abs=1e-6)
    assert yaw[-1] == pytest.approx(0.5, abs=0.02)


def test_fusion_follows_gyro_when_wheel_yaw_is_wrong():
    """Wheel yaw stuck because of slip: the estimate must keep rotating."""
    fusion = YawFusion(correction_gain=0.02, bias_samples=50)
    yaw = _run(fusion, [0.0] * 50 + [1.0] * 157, lambda t: 0.0)
    assert yaw[-1] == pytest.approx(1.57, abs=0.05)


def test_fusion_slowly_realigns_to_wheel_yaw():
    fusion = YawFusion(correction_gain=2.0, bias_samples=20)
    yaw = _run(fusion, [0.0] * 20 + [0.0] * 500, lambda t: 0.4)      # gyro says: no rotation
    assert yaw[-1] == pytest.approx(0.4, abs=0.02)


def test_fusion_handles_angle_wrap():
    fusion = YawFusion(correction_gain=0.5, bias_samples=10)
    rates = [0.0] * 10 + [1.0] * 700
    yaw = _run(fusion, rates, lambda t: wrap_angle(t))
    # After the bias window the gyro integrates 700 * 0.01 rad on top of the
    # wheel yaw it was initialised with, i.e. exactly the wheel yaw at the end.
    assert abs(wrap_angle(yaw[-1] - wrap_angle((len(rates) - 1) * 0.01))) < 0.02
    assert abs(wrap_angle(yaw[-1] - 0.8168)) < 0.02      # more than one full turn later


def test_gyro_outage_tracks_wheel_increments_without_heading_jump():
    fusion = YawFusion(correction_gain=0.0, bias_samples=0)
    fusion.update(0.0, 0.0, 0.01)
    heading = fusion.update(1.0, 0.3, 0.1)
    assert heading == pytest.approx(0.1)
    heading = fusion.follow_wheels(heading, 0.5, 0.1)
    assert heading == pytest.approx(0.15)
    assert fusion.update(0.5, heading + 0.05, 0.1) == pytest.approx(0.20)


def test_bias_requires_rest_and_stationary_noise_does_not_turn_car():
    fusion = YawFusion(bias_samples=2)
    fusion.update(0.7, 0.0, 0.01, stationary=True)
    fusion.update(0.02, 0.0, 0.01, stationary=False)
    assert fusion.bias_count == 0
    for _ in range(3):
        fusion.update(-0.012, 0.0, 0.01, stationary=True)
    assert fusion.bias == pytest.approx(-0.012)
    assert fusion.update(-0.011, 0.0, 0.1, stationary=True) == pytest.approx(0.0)
    assert fusion.update(0.988, 0.0, 0.1, stationary=True) > 0.09
