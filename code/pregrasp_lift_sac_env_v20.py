from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

from bc_v16_relstate_common import normalize_v16
from pregrasp_bc_env import rotation_difference_angle
from pregrasp_bc_env_v13_absolute import SO101PregraspBCEnvV13Absolute


@dataclass
class V20Normalization:
    mean: np.ndarray
    std: np.ndarray
    qvel_scale: np.ndarray
    nominal_pregrasp_q: np.ndarray
    qrel_scale: np.ndarray
    tracking_scale: np.ndarray

    def apply(self, observation):
        return normalize_v16(
            observation, self.mean, self.std, self.qvel_scale,
            self.nominal_pregrasp_q, self.qrel_scale, self.tracking_scale,
        ).astype(np.float32)


class SO101PregraspLiftSACEnvV20(gym.Env):
    """Lift/HOLD-only SAC task using V13 physics and V16's 42D representation."""

    metadata = {"render_modes": []}
    LEVEL_RANGES = {1: (0.035, 0.045), 2: (0.020, 0.035), 3: (0.005, 0.020), 4: (-np.inf, 0.005)}
    REWARD_CONFIG = {
        "vertical_progress_scale": 20.0,
        "height_scale": 0.2,
        "bilateral": 0.1,
        "relative_scale": -0.5,
        "valid_hold": 0.5,
        "first_valid": 10.0,
        "failure": -10.0,
        "action_delta_scale": -0.001,
    }

    def __init__(self, package_dir: str | Path, snapshot_path: str | Path,
                 normalization: V20Normalization, level: int = 1,
                 max_steps: int = 350, seed: int = 20261013):
        super().__init__()
        self.base = SO101PregraspBCEnvV13Absolute(package_dir, max_steps=max_steps)
        self.model, self.data = self.base.model, self.base.data
        self.normalization = normalization
        self.max_steps = int(max_steps)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(5,), dtype=np.float32)
        self.observation_space = spaces.Box(-5.0, 5.0, shape=(42,), dtype=np.float32)
        self.bank = np.load(snapshot_path, allow_pickle=False)
        self.snapshot_path = str(Path(snapshot_path).resolve())
        self.level = int(level)
        self.rng = np.random.default_rng(seed)
        self.eval_cursor = 0
        self._indices = np.empty(0, dtype=np.int64)
        self.set_level(level)

    def set_level(self, level: int):
        if level not in self.LEVEL_RANGES:
            raise ValueError(f"Invalid curriculum level {level}")
        self.level = int(level)
        self._indices = np.flatnonzero(self.bank["level"] == level)
        if not len(self._indices):
            raise RuntimeError(f"Snapshot bank has no level {level} states")

    def _restore(self, index: int):
        self.data.qpos[:] = self.bank["qpos"][index]
        self.data.qvel[:] = self.bank["qvel"][index]
        self.data.ctrl[:] = self.bank["ctrl"][index]
        if self.model.na:
            self.data.act[:] = self.bank["act"][index]
        self.data.qacc_warmstart[:] = self.bank["qacc_warmstart"][index]
        self.data.time = float(self.bank["time"][index])
        self.base.targets = self.bank["targets"][index].copy()
        self.base.gripper_command = "CLOSE"
        self.base.bilateral_contact_streak = int(self.bank["bilateral_streak"][index])
        self.base.step_count = 0
        self.base.initial_cube_z = float(self.bank["floor_z"][index])
        mujoco.mj_forward(self.model, self.data)
        self.reference_position = self.bank["reference_position"][index].copy()
        self.reference_rotation = self.bank["reference_rotation"][index].reshape(3, 3).copy()
        self.condition = str(self.bank["condition"][index])
        self.snapshot_index = int(index)
        self.step_count = 0
        self.bilateral_lost_steps = 0
        self.valid_hold_steps = 0
        self.longest_valid_hold = 0
        self.entered_valid = False
        self.previous_lift = float(self.base.get_info()["lift_height"])
        self.maximum_lift = self.previous_lift
        self.previous_action = np.zeros(5, dtype=np.float64)
        self.start_targets = self.base.targets[:5].copy()
        self.reward_sums = {k: 0.0 for k in ("progress", "height", "bilateral", "relative", "success_hold", "success_entry", "failure", "action_regularization")}

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        if "level" in options:
            self.set_level(int(options["level"]))
        if "snapshot_index" in options:
            index = int(options["snapshot_index"])
        elif options.get("deterministic", False):
            index = int(self._indices[self.eval_cursor % len(self._indices)])
            self.eval_cursor += 1
        else:
            index = int(self.rng.choice(self._indices))
        self._restore(index)
        return self._observation(), self._info("reset")

    def _observation(self):
        return self.normalization.apply(self.base.get_observation())

    def _metrics(self):
        info = self.base.get_info()
        rel_pos, rel_rot = self.base.hand_relative_cube_pose()
        pos_error = float(np.linalg.norm(rel_pos - self.reference_position))
        rot_error = rotation_difference_angle(self.reference_rotation, rel_rot)
        bilateral = bool(info["fixed_contact"] and info["moving_contact"])
        ranges = self.model.jnt_range[self.base.joint_ids[:5]]
        q = self.base.get_joint_positions()[:5]
        violation = float(np.max(np.maximum(ranges[:, 0] - q, 0) + np.maximum(q - ranges[:, 1], 0)))
        finite = bool(np.isfinite(self.data.qpos).all() and np.isfinite(self.data.qvel).all())
        valid = bool(info["lift_height"] >= 0.05 and not info["floor_contact"] and bilateral and pos_error <= 0.01 and violation <= 1e-6 and finite)
        return info, rel_pos, pos_error, rot_error, bilateral, violation, finite, valid

    def _info(self, reason):
        info, _, pos, rot, bilateral, violation, _, valid = self._metrics()
        displacement = self.base.targets[:5] - self.start_targets
        return {
            **info,
            "condition": self.condition,
            "snapshot_index": self.snapshot_index,
            "curriculum_level": self.level,
            "bilateral": bilateral,
            "relative_position_error": pos,
            "relative_rotation_error": rot,
            "joint_limit_violation": violation,
            "valid_success": valid,
            "valid_hold_steps": self.valid_hold_steps,
            "longest_valid_hold": self.longest_valid_hold,
            "maximum_lift": self.maximum_lift,
            "target_displacement": displacement.copy(),
            "termination_reason": reason,
            "reward_components": dict(self.reward_sums),
        }

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        full_action = np.concatenate([action, [-1.0]]).astype(np.float32)
        self.base._apply_action(full_action)
        self.base.bilateral_contact_streak = self.base.bilateral_contact_streak + 1 if all(self.base.contact_flags()) else 0
        self.step_count += 1
        info, _, rel_err, _, bilateral, violation, finite, valid = self._metrics()
        lift = float(info["lift_height"])
        self.maximum_lift = max(self.maximum_lift, lift)
        delta_h = lift - self.previous_lift
        components = {
            "progress": 20.0 * delta_h / 0.05,
            "height": 0.2 * float(np.clip(lift / 0.05, 0.0, 1.0)),
            "bilateral": 0.1 if bilateral else 0.0,
            "relative": -0.5 * float(np.clip(rel_err / 0.01, 0.0, 2.0)),
            "success_hold": 0.5 if valid else 0.0,
            "success_entry": 10.0 if valid and not self.entered_valid else 0.0,
            "failure": 0.0,
            "action_regularization": -0.001 * float(np.sum((action - self.previous_action) ** 2)),
        }
        self.entered_valid |= valid
        self.valid_hold_steps = self.valid_hold_steps + 1 if valid else 0
        self.longest_valid_hold = max(self.longest_valid_hold, self.valid_hold_steps)
        self.bilateral_lost_steps = self.bilateral_lost_steps + 1 if not bilateral else 0
        severe_drop = bool((self.maximum_lift >= 0.01 and lift < 0.005 and info["floor_contact"]) or lift < -0.003)
        reason = None
        if not finite:
            reason = "nan"
        elif violation > 0.01:
            reason = "joint_limit_severe"
        elif rel_err > 0.03:
            reason = "relative_translation"
        elif self.bilateral_lost_steps >= 10:
            reason = "bilateral_lost_10"
        elif severe_drop:
            reason = "drop"
        failure = reason is not None
        if failure:
            components["failure"] = -10.0
        success = self.valid_hold_steps >= 150
        if success:
            reason = "success_3s"
        terminated = bool(failure or success)
        truncated = bool(self.step_count >= self.max_steps and not terminated)
        if truncated:
            reason = "time_limit"
        for key, value in components.items():
            self.reward_sums[key] += float(value)
        reward = float(sum(components.values()))
        self.previous_lift = lift
        self.previous_action = action.astype(np.float64)
        return self._observation(), reward, terminated, truncated, self._info(reason)

    def close(self):
        self.base.close()
