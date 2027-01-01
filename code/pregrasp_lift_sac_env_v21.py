from __future__ import annotations

import numpy as np

from pregrasp_lift_sac_env_v20 import SO101PregraspLiftSACEnvV20


class SO101PregraspLiftSACEnvV21(SO101PregraspLiftSACEnvV20):
    """V20 unchanged except for capped-potential vertical progress reward."""

    REWARD_CONFIG = dict(SO101PregraspLiftSACEnvV20.REWARD_CONFIG)
    REWARD_CONFIG["vertical_progress_scale"] = None
    REWARD_CONFIG["capped_potential_scale"] = 2.0
    REWARD_CONFIG["potential"] = "clip(lift_height / 0.05, 0, 1)"

    def step(self, action):
        height_before = float(self.previous_lift)
        cumulative_before = float(self.reward_sums["progress"])
        observation, reward, terminated, truncated, info = super().step(action)
        old_step_progress = float(self.reward_sums["progress"] - cumulative_before)
        height_after = float(info["lift_height"])
        phi_before = float(np.clip(height_before / 0.05, 0.0, 1.0))
        phi_after = float(np.clip(height_after / 0.05, 0.0, 1.0))
        new_step_progress = 2.0 * (phi_after - phi_before)
        difference = new_step_progress - old_step_progress
        self.reward_sums["progress"] += difference
        reward = float(reward + difference)
        # Refresh cumulative components after replacing only progress.
        info = self._info(info["termination_reason"])
        return observation, reward, terminated, truncated, info
