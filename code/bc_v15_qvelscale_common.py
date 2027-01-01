from __future__ import annotations

import numpy as np

QVEL_SLICE = slice(6, 12)


def normalize_v14(observation, mean, std):
    return np.clip((np.asarray(observation) - mean) / std, -5.0, 5.0)


def normalize_v15(observation, mean, std, qvel_scale):
    z = normalize_v14(observation, mean, std)
    raw = np.asarray(observation)
    z[..., QVEL_SLICE] = np.clip(
        raw[..., QVEL_SLICE] / np.asarray(qvel_scale), -5.0, 5.0
    )
    return z


def qvel_statistics(observations):
    values = np.abs(np.asarray(observations)[:, QVEL_SLICE].astype(np.float64))
    return {
        "max_abs": np.max(values, axis=0),
        "p95_abs": np.percentile(values, 95, axis=0),
        "p99_abs": np.percentile(values, 99, axis=0),
        "std": np.std(np.asarray(observations)[:, QVEL_SLICE], axis=0),
    }


def normalization_comparison(observation, mean, std, qvel_scale):
    raw = np.asarray(observation, dtype=np.float64)
    old = normalize_v14(raw, mean, std)
    new = normalize_v15(raw, mean, std, qvel_scale)
    changed = np.flatnonzero(~np.isclose(old, new, rtol=0.0, atol=1e-7))
    return {
        "raw_qvel": raw[QVEL_SLICE].tolist(),
        "old_normalized_qvel": old[QVEL_SLICE].tolist(),
        "new_normalized_qvel": new[QVEL_SLICE].tolist(),
        "new_qvel_clipped": (np.abs(raw[QVEL_SLICE] / qvel_scale) > 5.0).tolist(),
        "changed_indices": changed.tolist(),
        "non_qvel_changed_indices": [int(i) for i in changed if not 6 <= i < 12],
    }
