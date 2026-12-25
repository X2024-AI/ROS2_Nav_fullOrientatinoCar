"""Kinematics of the 4-omni-wheel base (M3508 + C620, X configuration).

The firmware is a plain wheel-speed servo and knows nothing about geometry.
This module holds the geometry: it converts a body twist (m/s, rad/s) into the
four wheel speeds, and measured wheel speeds back into a body twist for
odometry.

Conventions
-----------
* ROS body frame: x forward, y left, z up, yaw counter-clockwise positive.
* Wheel *i* == motor *i* == CAN id 0x200 + i.  A positive wheel speed is the
  motor-positive direction of the firmware.
* ``wheel_poses[i] = [x, y, angle_deg]``: contact point of wheel i and the
  direction in which a positive *physical* wheel speed rolls, in the body
  frame.  ``wheel_signs[i] = -1`` if the motor-positive direction is opposite
  to that rolling direction (i.e. the motor is mounted mirrored).
* For a wheel with rolling direction u and contact point r = (x, y)::

      w_i = (u . v + u . (wz x r)) / R = (ux*vx + uy*vy + (-ux*y + uy*x)*wz) / R

Default geometry (relative to the firmware's own "forward", which its mixer
sign table forces): wheel1 FL, wheel2 FR, wheel3 RR, wheel4 RL, all rollers at
45 degrees, so the mixing matrix reproduces the remote-control mixer:

    forward  -> (+, -, -, +)     strafe left -> (-, -, +, +)     turn CW -> (+, +, +, +)
"""

import math
from typing import Optional, Sequence, Tuple

import numpy as np

#: RoboMaster M3508 gear ratio (rotor revolutions per output-shaft revolution).
M3508_GEAR_RATIO = 3591.0 / 187.0      # 19.203...
ROTOR_TICKS_PER_REV = 8192.0


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rpm_to_rad_s(rpm):
    """Rotor rpm (C620 unit) -> wheel angular speed [rad/s]."""
    return np.asarray(rpm, dtype=float) * (2.0 * math.pi / 60.0) / M3508_GEAR_RATIO


def rad_s_to_rpm(rad_s):
    """Wheel angular speed [rad/s] -> rotor rpm (C620 unit)."""
    return np.asarray(rad_s, dtype=float) / (2.0 * math.pi / 60.0) * M3508_GEAR_RATIO


def ticks_to_rad(ticks):
    """Accumulated rotor ticks -> wheel angle [rad]."""
    return np.asarray(ticks, dtype=float) * (2.0 * math.pi) / ROTOR_TICKS_PER_REV / M3508_GEAR_RATIO


def default_wheel_poses(a: float, b: float):
    """X configuration: a = half length, b = half width of the wheel rectangle."""
    return [[a, b, -45.0], [a, -b, -135.0], [-a, -b, 135.0], [-a, b, 45.0]]


class OmniKinematics:
    """Linear map between body twist and the four wheel speeds."""

    def __init__(self, wheel_radius: float, wheel_poses: Sequence[Sequence[float]],
                 wheel_signs: Optional[Sequence[float]] = None) -> None:
        radius = float(wheel_radius)
        if radius <= 0.0:
            raise ValueError("wheel_radius must be positive")
        n = len(wheel_poses)
        if n != 4:
            raise ValueError("expected 4 wheels, got %d" % n)
        if wheel_signs is None:
            wheel_signs = [1.0] * n
        if len(wheel_signs) != n:
            raise ValueError("wheel_signs must have one entry per wheel")
        mat = np.zeros((n, 3))
        for i, (x, y, angle) in enumerate(wheel_poses):
            sign = float(wheel_signs[i])
            if sign == 0.0:
                raise ValueError("wheel_signs entries must be +1 or -1")
            theta = math.radians(float(angle))
            ux, uy = math.cos(theta), math.sin(theta)
            mat[i, :] = sign * np.array([ux, uy, -ux * float(y) + uy * float(x)]) / radius
        self.wheel_radius = radius
        self.wheel_poses = [list(map(float, p)) for p in wheel_poses]
        self.wheel_signs = [float(s) for s in wheel_signs]
        self.matrix = mat                       # body twist  -> wheel speeds
        self.matrix_pinv = np.linalg.pinv(mat)  # wheel speeds -> body twist (least squares)

    def body_to_wheels(self, vx: float, vy: float, wz: float) -> np.ndarray:
        """Body twist -> wheel speeds [rad/s] (motor sign convention)."""
        return self.matrix @ np.array([vx, vy, wz], dtype=float)

    def wheels_to_body(self, wheels) -> Tuple[float, float, float]:
        """Wheel speeds [rad/s] -> (vx, vy, wz) in the body frame."""
        v = self.matrix_pinv @ np.asarray(wheels, dtype=float)
        return float(v[0]), float(v[1]), float(v[2])


def integrate_pose(x: float, y: float, yaw: float, vx: float, vy: float, wz: float, dt: float):
    """Exact arc integration of a constant body twist over dt.

    With w = wz*dt and (vx, vy) constant in the body frame, the body-frame
    displacement is the closed-form integral of R(w*t) * v.  Returns
    (x, y, yaw) with yaw wrapped to (-pi, pi].
    """
    if dt <= 0.0:
        return x, y, yaw
    dth = wz * dt
    if abs(wz) < 1e-9:
        dx_b, dy_b = vx * dt, vy * dt
    else:
        s, c = math.sin(dth), math.cos(dth)
        dx_b = (vx * s + vy * (c - 1.0)) / wz
        dy_b = (vx * (1.0 - c) + vy * s) / wz
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (x + cy * dx_b - sy * dy_b,
            y + sy * dx_b + cy * dy_b,
            wrap_angle(yaw + dth))


class YawFusion:
    """Complementary yaw estimate: integrated gyro, corrected by wheel yaw.

    Omni wheels slip, so yaw from the wheels alone drifts quickly, while a
    gyro integrates cleanly but has bias.  The wheel yaw is used only as a
    slow low-frequency reference for the gyro offset:

        yaw = yaw_gyro + offset,   offset += k * (yaw_wheel - yaw) * dt

    ``k`` is ``correction_gain`` (1/s); 0.02 gives a time constant of ~50 s.
    A gyro bias is estimated during the first ``bias_samples`` updates, which
    must be taken while the robot stands still (it is by default: the node
    starts before anything commands motion).
    """

    def __init__(self, correction_gain: float = 0.02, bias_samples: int = 200,
                 gyro_scale: float = 1.0) -> None:
        self.correction_gain = float(correction_gain)
        self.bias_samples = int(bias_samples)
        self.gyro_scale = float(gyro_scale)
        self.reset()

    def reset(self) -> None:
        self.yaw_gyro = 0.0
        self.offset = 0.0
        self.bias = 0.0
        self.bias_sum = 0.0
        self.bias_count = 0
        self.initialized = False

    @property
    def bias_ready(self) -> bool:
        return self.bias_count >= self.bias_samples

    def follow_wheels(self, yaw: float, wz_wheel: float, dt: float) -> float:
        """Bridge an IMU outage from the last fused heading and rebase on return."""
        self.initialized = False
        if not self.bias_ready:
            self.bias_count = 0
            self.bias_sum = 0.0
        return wrap_angle(yaw + wz_wheel * dt)

    def update(self, wz_gyro: float, yaw_wheel: float, dt: float, *,
               stationary: Optional[bool] = None) -> float:
        """Feed one gyro sample (rad/s, sensor frame) and the wheel yaw (rad)."""
        if dt <= 0.0:
            return self.yaw_gyro + self.offset
        rate = wz_gyro * self.gyro_scale
        if not self.bias_ready:
            if stationary is False or abs(rate) > 0.05:
                self.bias_sum = 0.0
                self.bias_count = 0
                return yaw_wheel
            self.bias_sum += rate
            self.bias_count += 1
            if self.bias_count >= self.bias_samples:
                self.bias = self.bias_sum / self.bias_count
            return yaw_wheel
        if not self.initialized:
            self.yaw_gyro = yaw_wheel
            self.offset = 0.0
            self.initialized = True
            return yaw_wheel
        # Suppress bias drift only when both encoders and gyro indicate rest.
        if stationary and abs(rate - self.bias) < 0.005:
            return wrap_angle(self.yaw_gyro + self.offset)
        self.yaw_gyro = wrap_angle(self.yaw_gyro + (rate - self.bias) * dt)
        error = wrap_angle(yaw_wheel - self.yaw_gyro - self.offset)
        self.offset += self.correction_gain * error * dt
        return wrap_angle(self.yaw_gyro + self.offset)
