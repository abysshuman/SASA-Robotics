from __future__ import annotations

from gymnasium import spaces
import numpy as np

from pregrasp_bc_env import DEFAULT_PACKAGE, OBSERVATION_FIELDS, SO101PregraspBCEnv


OBSERVATION_FIELDS_V11 = [*OBSERVATION_FIELDS, "bilateral_contact_streak_5"]


class SO101PregraspBCEnvV11(SO101PregraspBCEnv):
    """V10 physics/action interface plus one causal contact-history feature."""

    def __init__(self, package_dir=DEFAULT_PACKAGE, condition="nominal", max_steps=400):
        super().__init__(package_dir=package_dir, condition=condition, max_steps=max_steps)
        self.bilateral_contact_streak = 0
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(len(OBSERVATION_FIELDS_V11),), dtype=np.float32
        )

    def get_observation(self):
        base = super().get_observation()
        return np.concatenate([
            base, [min(self.bilateral_contact_streak, 5) / 5.0]
        ]).astype(np.float32)

    def reset(self, seed=None, options=None):
        self.bilateral_contact_streak = 0
        observation, info = super().reset(seed=seed, options=options)
        self.bilateral_contact_streak = 0
        return self.get_observation(), info

    def step(self, action):
        # super.step applies action using the observation that was returned before
        # this call.  Only then is the streak updated for the next observation.
        _, reward, terminated, truncated, info = super().step(action)
        bilateral = bool(info["fixed_contact"] and info["moving_contact"])
        self.bilateral_contact_streak = self.bilateral_contact_streak + 1 if bilateral else 0
        info = dict(info)
        info["bilateral_contact_streak"] = self.bilateral_contact_streak
        return self.get_observation(), reward, terminated, truncated, info
