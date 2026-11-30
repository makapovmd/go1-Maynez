"""An observation-conditioned cyclic foot policy for the Go1 simulator."""

from json import loads
from pathlib import Path

import numpy as np


HOME = np.tile([0., .9, -1.8], 4)
HIP_X = np.array([1., 1., -1., -1.])
HIP_Y = np.array([-1., 1., -1., 1.])
TROT = np.array([0., .5, .5, 0.])
LEG = .213
HIP = .08 * HIP_Y
STAND_HEIGHT = 2 * LEG * np.cos(.9)
# stride, lift, frequency, duty, pitch gain, roll gain, fore-aft shift,
# lateral gyro gain, yaw gain, yaw damping, front/rear shift, stance height.
INITIAL = np.array([1.0, .055, 2.4, .60, .105, .085, 0., .014, .30, .05, 0., STAND_HEIGHT])
PARAMETER_MIN = np.array([.5, .02, 1.4, .51, .03, .03, -.055, 0., 0., 0., -.025, .235])
PARAMETER_MAX = np.array([2.0, .12, 3.5, .76, .23, .23, .055, .045, .70, .15, .025, .295])


def angles(quat):
    w, x, y, z = quat
    return (
        np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        np.arcsin(np.clip(2 * (w * y - z * x), -1., 1.)),
        np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )


def wrap_angle(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class Policy:
    period = .01
    kp = 100.
    kd = 1.4

    def __init__(self, weights_path=None, *, params=None):
        if weights_path is not None:
            params = loads(Path(weights_path).read_text(encoding='utf-8'))['parameters']
        self.params = np.array(INITIAL if params is None else params, dtype=float)
        if self.params.shape != INITIAL.shape or not np.all(np.isfinite(self.params)):
            raise ValueError('Invalid Go1 learned parameters')
        self.reset()

    def reset(self):
        self.phase = 0.
        self.amount = 0.
        self.heading = None

    def step(self, q, dq, quat_wxyz, gyro, accel, foot_force, command, dt):
        del q, dq, accel, foot_force
        speed, side_speed, yaw_speed = command
        stride_scale, lift, frequency, duty, pitch_gain, roll_gain, x_bias, sway, yaw_gain, yaw_damping, end_bias, height = self.params
        roll, pitch, yaw = angles(quat_wxyz)
        if self.heading is None:
            self.heading = yaw
        self.heading = wrap_angle(self.heading + yaw_speed * dt)
        goal = min(1., abs(speed) / .12 + abs(side_speed) / .12 + abs(yaw_speed) / .25)
        self.amount += np.clip(goal - self.amount, -dt * 3, dt * 3)
        if self.amount <= 0:
            self.phase = 0.
            return HOME.copy()
        self.phase = (self.phase + frequency * dt) % 1.
        phase = (self.phase + TROT) % 1.
        swing = np.clip((phase - duty) / (1. - duty), 0., 1.)
        fore = np.where(phase < duty, .5 - phase / duty, -.5 * np.cos(np.pi * swing))
        turn = np.clip(yaw_gain * wrap_angle(self.heading - yaw) - yaw_damping * gyro[2] + yaw_speed, -.5, .5)
        fore_speed = speed - .14 * HIP_Y * turn
        x = x_bias + end_bias * HIP_X + duty * stride_scale * fore_speed / frequency * fore
        y = HIP + duty * (side_speed + .1881 * HIP_X * turn) / frequency * fore
        y = y + np.clip(-sway * gyro[0], -.025, .025)
        z = -height + lift * np.sin(np.pi * swing) - pitch_gain * pitch * HIP_X + roll_gain * roll * HIP_Y
        deeper = np.sqrt(np.maximum(y * y + z * z - HIP * HIP, .08 ** 2))
        abduction = np.arctan2(y, -z) - np.arctan2(HIP, deeper)
        cosine = np.clip((x * x + deeper * deeper) / (2 * LEG * LEG) - 1., -.97, .90)
        knee = -np.arccos(cosine)
        thigh = np.arctan2(-x, deeper) - knee * .5
        targets = np.column_stack((abduction, thigh, knee)).reshape(12)
        return HOME + self.amount * (targets - HOME)
