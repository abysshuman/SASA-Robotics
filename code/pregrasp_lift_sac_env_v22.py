from __future__ import annotations

import mujoco
import numpy as np

from pregrasp_lift_sac_env_v21 import SO101PregraspLiftSACEnvV21


TEACHER_MAX_DELTA = np.asarray([
    1.2112252734342022e-05,
    0.0012817111611367338,
    0.008071861267089697,
    0.0033141753077510216,
    5.256701478995041e-06,
], dtype=np.float64)


class SO101PregraspLiftSACEnvV22(SO101PregraspLiftSACEnvV21):
    """V21 reward/physics with teacher-bounded target-relative arm actions."""

    def __init__(self, *args, teacher_max_delta=TEACHER_MAX_DELTA, **kwargs):
        super().__init__(*args, **kwargs)
        self.teacher_max_delta = np.asarray(teacher_max_delta, dtype=np.float64).copy()
        if self.teacher_max_delta.shape != (5,) or np.any(self.teacher_max_delta < 0):
            raise ValueError("teacher_max_delta must be nonnegative shape (5,)")
        # V20/V21 step delegates physics to base._apply_action. Replace only
        # that arm-action decoding point; gripper and MuJoCo stepping stay exact.
        self.base._apply_action = self._apply_bounded_action

    def decode_arm_action(self, action):
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        return np.clip(
            self.base.targets[:5] + action * self.teacher_max_delta,
            self.base.ctrl_low[:5], self.base.ctrl_high[:5],
        )

    def _apply_bounded_action(self, action):
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        desired = self.decode_arm_action(action[:5])
        target_error = desired - self.base.targets[:5]
        limited = self.base.targets[:5] + np.clip(
            target_error, -self.base.delta_scale[:5], self.base.delta_scale[:5]
        )
        self.base.targets[:5] = np.where(
            np.abs(target_error) <= self.base.delta_scale[:5], desired, limited
        )
        self.base.targets[:5] = np.clip(
            self.base.targets[:5], self.base.ctrl_low[:5], self.base.ctrl_high[:5]
        )
        if action[5] <= -self.base.GRIPPER_COMMAND_THRESHOLD:
            self.base.gripper_command = "CLOSE"
        elif action[5] >= self.base.GRIPPER_COMMAND_THRESHOLD:
            self.base.gripper_command = "OPEN"
        gripper_desired = self.base.GRIPPER_CLOSED if self.base.gripper_command == "CLOSE" else self.base.GRIPPER_OPEN
        self.base.targets[5] += np.clip(
            gripper_desired - self.base.targets[5],
            -self.base.MAX_GRIPPER_DELTA, self.base.MAX_GRIPPER_DELTA,
        )
        self.base.targets[5] = np.clip(
            self.base.targets[5], self.base.ctrl_low[5], self.base.ctrl_high[5]
        )
        self.data.ctrl[self.base.actuator_ids] = self.base.targets
        for _ in range(self.base.frame_skip):
            mujoco.mj_step(self.model, self.data)
