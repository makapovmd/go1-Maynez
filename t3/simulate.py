"""Fast headless simulation of the official Go1 low-level interface."""

from pathlib import Path

import mujoco
import numpy as np

from policy import angles


JOINT_NAMES = [f'{leg}_{part}_joint' for leg in ('FR', 'FL', 'RR', 'RL') for part in ('hip', 'thigh', 'calf')]
LIMIT = np.tile([23.7, 23.7, 35.55], 4)
STEP_LIMIT = np.deg2rad(5) - 1e-6


class WalkingSimulator:
    def __init__(self, model_dir, *, check_collisions=True):
        self.model_dir = Path(model_dir)
        self.model = model = mujoco.MjModel.from_xml_path(str(self.model_dir / 'scene.xml'))
        self.data = mujoco.MjData(model)
        joints = [model.joint(name).id for name in JOINT_NAMES]
        self.qpos = model.jnt_qposadr[joints]
        self.dof = model.jnt_dofadr[joints]
        self.low, self.high = model.jnt_range[joints].T
        self.initial = model.key('home').id
        self.floor = model.geom('floor').id
        self.floor_friction = model.geom_friction[self.floor, 0]
        self.foot_geoms = tuple(model.geom(leg).id for leg in ('FR', 'FL', 'RR', 'RL'))
        self.body_mass = model.body_mass.copy()
        model.actuator_gainprm[:, 0] = 0.
        model.actuator_biasprm[:, :] = 0.
        self.guard = None
        if check_collisions:
            from collision import CollisionGuard

            self.guard = CollisionGuard(self.model_dir)

    def run(self, policy, speed, seed, *, duration=16., randomized=True, judge_time=False):
        rng = np.random.default_rng(seed)
        model, data = self.model, self.data
        model.geom_friction[self.floor, 0] = self.floor_friction * (rng.uniform(.8, 1.2) if randomized else 1.)
        model.body_mass[:] = self.body_mass * (rng.uniform(.96, 1.04) if randomized else 1.)
        mujoco.mj_setConst(model, data)
        mujoco.mj_resetDataKeyframe(model, data, self.initial)
        start_goal = data.qpos[self.qpos].copy()
        if randomized:
            data.qpos[self.qpos] += rng.uniform(-.018, .018, 12)
            data.qvel[:6] += rng.uniform(-.08, .08, 6)
        mujoco.mj_forward(model, data)
        policy.reset()
        goal = start_goal
        warmup_steps = round(1.5 / policy.period)
        stride = round(policy.period / model.opt.timestep)
        assert abs(stride * model.opt.timestep - policy.period) < 1e-8
        start = data.qpos[:2].copy()
        direction = np.array([1., 0.])
        bad_time = 0.
        fall = False
        rejected = 0
        distance = 0.
        lateral = 0.
        tilt = 0.
        tracking = 0.
        checks = 0
        for index in range(round(duration / policy.period) + warmup_steps):
            q_before = data.qpos[self.qpos]
            gyro = data.qvel[3:6]
            output = policy.step(q_before, data.qvel[self.dof], data.qpos[3:7], gyro, np.zeros(3), np.zeros(4), (speed, 0., 0.), policy.period)
            output = np.clip(output, self.low, self.high)
            delta = output - goal
            largest = np.max(abs(delta))
            if largest > STEP_LIMIT:
                delta = delta * (STEP_LIMIT / largest)
            candidate = (goal + delta).astype(np.float32).astype(float)
            if self.guard is None or self.guard.transition_is_safe(goal, candidate):
                goal = candidate
            else:
                rejected += 1
            for _ in range(stride):
                tau = policy.kp * (goal - data.qpos[self.qpos]) - policy.kd * data.qvel[self.dof]
                data.qfrc_applied[self.dof] = np.clip(tau, -LIMIT, LIMIT)
                mujoco.mj_step(model, data)
            roll, pitch, yaw = angles(data.qpos[3:7])
            if index + 1 == warmup_steps:
                start = data.qpos[:2].copy()
                direction = np.array([np.cos(yaw), np.sin(yaw)])
            if index >= warmup_steps:
                disp = data.qpos[:2] - start
                distance = float(disp @ direction)
                lateral = float(disp @ np.array([-direction[1], direction[0]]))
                tilt += abs(roll) + abs(pitch)
                tracking += (data.qvel[:2] @ direction - speed) ** 2
                checks += 1
            bad = data.qpos[2] < .16 or max(abs(roll), abs(pitch)) > np.deg2rad(50.)
            bad_time = bad_time + policy.period if bad else 0.
            if bad_time > .5 or not np.isfinite(data.qpos).all():
                fall = True
                break
            if judge_time and index >= warmup_steps and distance >= 3.:
                break
        count = max(checks, 1)
        reward = distance - .75 * abs(lateral) - 2 * tilt / count - 2 * tracking / count - 1.5 * fall - .012 * rejected
        return dict(reward=float(reward), distance=distance, lateral=lateral, tilted=tilt / count, tracking=tracking / count,
                    fall=bool(fall), rejected=rejected, seconds=checks * policy.period, success=bool(distance >= 3. and not fall))
