"""Continuous reset distribution and registered entry point for R-M2 PPO."""
import argparse
import json
from pathlib import Path

import numpy as np

from .asset import ROOT
from .flight_isaac import rotation_matrix
from .rm2_training import CAD_SUPPORT, HORIZON_STEPS, RecoveryV2Env, digest, train


class ContinuousRecoveryEnv(RecoveryV2Env):
    def _sample_states(self, count=None):
        n = self.num_envs if count is None else count
        rng = self.rng
        state = np.zeros((n, 13))
        # Uniform tilt and independent, continuous tilt-axis azimuth and yaw.
        tilt = rng.uniform(0., np.pi, n)
        azimuth = rng.uniform(-np.pi, np.pi, n)
        yaw = rng.uniform(-np.pi, np.pi, n) / 2
        half = tilt / 2
        state[:, 3:7] = np.column_stack((
            np.cos(yaw) * np.cos(half), np.sin(half) * np.cos(azimuth + yaw),
            np.sin(half) * np.sin(azimuth + yaw), np.sin(yaw) * np.cos(half)))
        state[:, :2] = rng.uniform(-.15, .15, (n, 2))
        state[:, 7:9] = rng.uniform(-2.5, 2.5, (n, 2))
        state[:, 9] = rng.uniform(-1.5, .3, n)
        state[:, 10:13] = rng.uniform(-10., 10., (n, 3))
        # More height for long pull-outs. Bias towards the lower end continuously.
        lower = .14 + 1.25 * (tilt / np.pi) ** 2 + .10 * np.maximum(-state[:, 9], 0.) ** 2
        clearance = lower + (2.4 - lower) * rng.random(n) ** 2
        state[:, 2] = clearance - self._cad_clearance(state)
        preload = self.profile.hover_motor_thrust_N * rng.uniform(.75, 1.25, (n, 1))
        spread = rng.uniform(-.15, .15, (n, 4))
        spread -= spread.mean(axis=1, keepdims=True)
        spread /= np.maximum(1., np.abs(spread).max(axis=1, keepdims=True) / .15)
        return state, preload + spread, preload - spread, state[:, :3].copy()

    def _cad_clearance(self, state):
        body_z_row = rotation_matrix(state[:, 3:7])[:, 2, :]
        return state[:, 2] + (body_z_row @ self.cad_vertices_body_m.T).min(axis=1)

    def _reward(self, state, clearance, terminated):
        reward = super()._reward(state, clearance, terminated)
        near_floor = np.clip(1. - clearance / .6, 0., 1.)
        sink = np.maximum(-state[:, 9], 0.)
        reward -= 2. * near_floor * sink ** 2
        upright = rotation_matrix(state[:, 3:7])[:, 2, 2] >= np.cos(np.deg2rad(25.))
        stable = (upright & (np.linalg.norm(state[:, 7:10], axis=1) <= 1.)
                  & (np.linalg.norm(state[:, 10:13], axis=1) <= 1.))
        tail = self.episode_steps >= HORIZON_STEPS - round(.5 / self.profile.policy_dt_s)
        reward += tail * (2. * stable - 1.)
        reward[terminated] -= 8.
        return reward


class SettlingRecoveryEnv(ContinuousRecoveryEnv):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        with np.load(CAD_SUPPORT) as arrays:
            self.anchor_support = arrays["vertices_body_m"]
        self.support_radius = np.linalg.norm(self.anchor_support, axis=1).max()

    def anchor_eligible(self, threshold):
        # Exact full-hull query only for COM heights inside the bounding sphere band.
        state = self.flight.state()
        dz = state[:, 2] - threshold
        eligible = dz >= self.support_radius
        uncertain = np.abs(dz) < self.support_radius
        if uncertain.any():
            z_row = rotation_matrix(state[uncertain, 3:7])[:, 2, :]
            eligible[uncertain] = dz[uncertain] + (z_row @ self.anchor_support.T).min(axis=1) >= 0
        return eligible

    def step(self, raw_action):
        self.prior_command = self.previous_ctbr.copy()
        return super().step(raw_action)

    def _reward(self, state, clearance, terminated):
        reward = super()._reward(state, clearance, terminated)
        upright = rotation_matrix(state[:, 3:7])[:, 2, 2] > .80
        active = upright & (clearance > .25)
        speed = np.linalg.norm(state[:, 7:10], axis=1)
        rate = np.linalg.norm(state[:, 10:13], axis=1)
        distance = np.linalg.norm(state[:, :3] - self.goal, axis=1)
        # Dimensionless command difference, normalized by physical action authority.
        scale = np.array([4 * self.profile.max_rotor_thrust_N, 15., 15., 15.])
        slew = np.square((self.previous_ctbr - self.prior_command) / scale).sum(axis=1)
        reward += active * (2 * np.exp(-speed / .4) - np.maximum(speed - .8, 0.) ** 2
                            + np.exp(-rate / .5) + np.exp(-distance / .5) - .1 * slew)
        return reward


class PostArrestRecoveryEnv(SettlingRecoveryEnv):
    """Penalize renewed descent below the recovery goal after a measured arrest."""
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.arrested = np.zeros(self.num_envs, dtype=bool)

    def step(self, raw_action):
        self.arrested[self.episode_start] = False
        self.was_descending = self.flight.state()[:, 9].copy() < 0.
        return super().step(raw_action)

    def _reward(self, state, clearance, terminated):
        reward = super()._reward(state, clearance, terminated)
        vz = state[:, 9]
        self.arrested |= self.was_descending & (vz >= 0.)
        height_deficit = self.goal[:, 2] - state[:, 2]
        active = (self.arrested & (vz < 0.) & (height_deficit > 0.)
                  & (rotation_matrix(state[:, 3:7])[:, 2, 2] > .8)
                  & (self.episode_steps * self.profile.policy_dt_s <= 1.5))
        reward[active] -= 2. * vz[active] ** 2 + height_deficit[active] * -vz[active]
        return reward


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("config", type=Path)
    args = parser.parse_args()
    settings = json.loads(args.config.read_text())
    settings["output"] = args.config.resolve().parent
    settings["init_checkpoint"] = ROOT / settings["init_checkpoint"]
    if digest(settings["init_checkpoint"]) != settings["init_sha256"]:
        raise ValueError("Initialization checkpoint digest mismatch")
    if (settings["output"] / "checkpoint_latest.pt").exists():
        raise FileExistsError("Experiment directory already contains training evidence")
    env_type = SettlingRecoveryEnv if settings.get("dense_settling") else ContinuousRecoveryEnv
    if settings.get("post_arrest_reward"):
        env_type = PostArrestRecoveryEnv
    from isaaclab.app import AppLauncher
    launcher = AppLauncher(headless=True)
    try:
        train(argparse.Namespace(**settings), env_type=env_type,
              seed=settings["seed"], clip=settings["clip"], anchor_weight=settings["anchor_weight"],
              measure_warmup=True)
    finally:
        launcher.app.close(wait_for_replicator=False)


if __name__ == "__main__":
    main()
