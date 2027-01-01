from __future__ import annotations

import json
from datetime import datetime
from pathlib import Path

import mujoco
import numpy as np
import torch
from stable_baselines3 import SAC

from pregrasp_bc_env import rotation_difference_angle
from pregrasp_bc_env_v13_absolute import SO101PregraspBCEnvV13Absolute
from pregrasp_lift_sac_env_v20 import SO101PregraspLiftSACEnvV20, V20Normalization


ROOT = Path(__file__).resolve().parent.parent
DATASET_DIR = ROOT / "config"
V18_DIR = ROOT / "models/lift_v18_recurrent/20261013_220319_171888"
SEED = 20261013
TRAIN = ["nominal", "cube_x_minus_1mm", "arm_vector_2_plus", "cube_yaw_-0p5deg", "cube_y_minus_1mm"]
VALIDATION = "cube_x_plus_1mm"
TEST = ["cube_yaw_-1p0deg", "arm_vector_1_plus"]


def jsonable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, np.integer)):
        return value.item()
    if isinstance(value, dict):
        return {k: jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [jsonable(v) for v in value]
    return value


def load_inputs():
    manifest = json.loads((DATASET_DIR / "manifest.json").read_text(encoding="utf-8"))
    data = np.load(DATASET_DIR / "normalization.npz")
    v18 = json.loads((V18_DIR / "metadata.json").read_text(encoding="utf-8"))
    v16 = json.loads((ROOT / v18["normalization_reference"]).read_text(encoding="utf-8"))
    manifest["source_package"] = str((ROOT / manifest["source_package"]).resolve())
    norm = V20Normalization(
        data["normalization_mean"].astype(np.float32), data["normalization_std"].astype(np.float32),
        np.asarray(v16["qvel_scale"], np.float32), np.asarray(v16["nominal_pregrasp_q"], np.float32),
        np.asarray(v16["q_rel_scale"], np.float32), np.asarray(v16["tracking_error_scale"], np.float32),
    )
    if manifest["split"] != {"train": TRAIN, "validation": [VALIDATION], "test": TEST}:
        raise RuntimeError("Unexpected split; refusing to build V20 bank")
    return manifest, data, norm


def live_snapshot(env, condition, phase, action, ref_pos, ref_rot, streak):
    info = env.get_info()
    relative_position, relative_rotation = env.hand_relative_cube_pose()
    return {
        "qpos": env.data.qpos.copy(), "qvel": env.data.qvel.copy(), "ctrl": env.data.ctrl.copy(),
        "act": env.data.act.copy(), "qacc_warmstart": env.data.qacc_warmstart.copy(), "time": float(env.data.time),
        "targets": env.targets.copy(), "bilateral_streak": int(streak), "floor_z": float(env.initial_cube_z),
        "reference_position": ref_pos.copy(), "reference_rotation": ref_rot.copy(), "condition": condition,
        "phase": phase, "lift_height": float(info["lift_height"]), "teacher_action": np.asarray(action[:5], np.float32),
        "bilateral": bool(info["fixed_contact"] and info["moving_contact"]), "floor_contact": bool(info["floor_contact"]),
        "relative_position_error": float(np.linalg.norm(relative_position - ref_pos)),
        "relative_rotation_error": rotation_difference_angle(ref_rot, relative_rotation),
    }


def build_snapshot_bank(package, data, norm, out_dir):
    condition_array = data["conditions"].astype(str)
    phase_array = data["phases"].astype(str)
    snapshots = []
    trajectory_audit = []
    for condition in TRAIN:
        env = SO101PregraspBCEnvV13Absolute(package, condition=condition, max_steps=400)
        env.reset(options={"condition": condition})
        indices = np.flatnonzero(condition_array == condition)
        streak = 0
        ref_pos = ref_rot = None
        episode = []
        valid_flags = []
        max_lift = 0.0
        for source_index in indices:
            phase = phase_array[source_index]
            action = data["actions"][source_index]
            info_before = env.get_info()
            bilateral_before = bool(info_before["fixed_contact"] and info_before["moving_contact"])
            streak = streak + 1 if bilateral_before else 0
            if ref_pos is None and streak >= 5:
                ref_pos, ref_rot = env.hand_relative_cube_pose()
            candidate = None
            if phase in ("LIFT", "HOLD") and ref_pos is not None:
                candidate = live_snapshot(env, condition, phase, action, ref_pos, ref_rot, streak)
            env.step(action)
            info = env.get_info()
            max_lift = max(max_lift, float(info["lift_height"]))
            if ref_pos is None:
                valid = False
            else:
                cur_pos, _ = env.hand_relative_cube_pose()
                ranges = env.model.jnt_range[env.joint_ids[:5]]
                q = env.get_joint_positions()[:5]
                violation = float(np.max(np.maximum(ranges[:, 0] - q, 0) + np.maximum(q - ranges[:, 1], 0)))
                valid = bool(info["lift_height"] >= .05 and not info["floor_contact"] and info["fixed_contact"] and info["moving_contact"] and np.linalg.norm(cur_pos - ref_pos) <= .01 and violation <= .001 and np.isfinite(env.data.qpos).all())
            if candidate is not None:
                episode.append(candidate)
                valid_flags.append(valid)
        # A bank state is admitted only when its teacher suffix contains 150 consecutive valid steps.
        suffix_has_3s = np.zeros(len(valid_flags), dtype=bool)
        run = 0
        for j in range(len(valid_flags) - 1, -1, -1):
            run = run + 1 if valid_flags[j] else 0
            suffix_has_3s[j] = run >= 150 or (j + 1 < len(valid_flags) and suffix_has_3s[j + 1])
        accepted = 0
        for item, future_ok in zip(episode, suffix_has_3s):
            h = item["lift_height"]
            level = 1 if .035 <= h <= .045 else 2 if .020 <= h < .035 else 3 if .005 <= h < .020 else 4 if h < .005 else 0
            ranges = env.model.jnt_range[env.joint_ids[:5]]
            q = item["qpos"][env.qpos_addr[:5]]
            violation = float(np.max(np.maximum(ranges[:, 0] - q, 0) + np.maximum(q - ranges[:, 1], 0)))
            finite = all(np.isfinite(item[k]).all() for k in ("qpos", "qvel", "ctrl", "qacc_warmstart", "targets"))
            reset_eligible = bool(level and future_ok and item["bilateral"] and item["relative_position_error"] <= .01 and violation <= .001 and finite)
            # Every finite successful train LIFT/HOLD transition is retained for
            # replay seeding; only strictly valid states receive reset levels.
            if finite:
                item["level"] = level if reset_eligible else 0
                item["reset_eligible"] = reset_eligible
                snapshots.append(item)
            if reset_eligible:
                accepted += 1
        trajectory_audit.append({"condition": condition, "source_split": "train", "max_lift": max_lift, "candidate_states": len(episode), "accepted_states": accepted, "teacher_suffix_3s": bool(any(suffix_has_3s))})
        env.close()
    if not snapshots:
        raise RuntimeError("No valid teacher snapshots")
    keys = ["qpos", "qvel", "ctrl", "act", "qacc_warmstart", "targets", "reference_position", "reference_rotation", "teacher_action"]
    arrays = {key: np.asarray([x[key] for x in snapshots]) for key in keys}
    for key in ("time", "bilateral_streak", "floor_z", "lift_height", "level", "relative_position_error", "relative_rotation_error", "reset_eligible"):
        arrays[key] = np.asarray([x[key] for x in snapshots])
    arrays["condition"] = np.asarray([x["condition"] for x in snapshots])
    arrays["phase"] = np.asarray([x["phase"] for x in snapshots])
    bank_path = out_dir / "snapshot_bank.npz"
    np.savez_compressed(bank_path, **arrays)
    counts = {str(level): int(np.sum(arrays["level"] == level)) for level in range(1, 5)}
    if any(v == 0 for v in counts.values()):
        raise RuntimeError(f"Incomplete curriculum bank: {counts}")
    bank_manifest = {"train_conditions": TRAIN, "validation_excluded": VALIDATION, "final_test_excluded": TEST, "train_only_proof": sorted(set(arrays["condition"].astype(str))) == sorted(TRAIN), "stored_teacher_transition_count": len(snapshots), "curriculum_snapshot_count": int(np.sum(arrays["reset_eligible"])), "level_counts": counts, "full_state_fields": ["qpos", "qvel", "ctrl", "act", "qacc_warmstart", "time", "targets", "bilateral_streak", "floor_z", "reference_position", "reference_rotation"], "trajectories": trajectory_audit}
    (out_dir / "snapshot_manifest.json").write_text(json.dumps(jsonable(bank_manifest), ensure_ascii=False, indent=2), encoding="utf-8")
    return bank_path, bank_manifest


def verify_bank(package, bank_path, norm):
    bank = np.load(bank_path)
    env = SO101PregraspLiftSACEnvV20(package, bank_path, norm)
    checks = []
    for level in range(1, 5):
        index = int(np.flatnonzero(bank["level"] == level)[0])
        obs, _ = env.reset(options={"snapshot_index": index})
        checks.append({
            "level": level, "index": index,
            "qpos_max_error": float(np.max(np.abs(env.data.qpos - bank["qpos"][index]))),
            "qvel_max_error": float(np.max(np.abs(env.data.qvel - bank["qvel"][index]))),
            "ctrl_max_error": float(np.max(np.abs(env.data.ctrl - bank["ctrl"][index]))),
            "qacc_warmstart_max_error": float(np.max(np.abs(env.data.qacc_warmstart - bank["qacc_warmstart"][index]))),
            "target_max_error": float(np.max(np.abs(env.base.targets - bank["targets"][index]))),
            "time_error": abs(float(env.data.time) - float(bank["time"][index])),
            "observation_finite": bool(np.isfinite(obs).all()),
        })
    env.close()
    passed = all(max(c["qpos_max_error"], c["qvel_max_error"], c["ctrl_max_error"], c["qacc_warmstart_max_error"], c["target_max_error"], c["time_error"]) <= 1e-12 and c["observation_finite"] for c in checks)
    return {"passed": passed, "checks": checks}


def build_demo(env, bank_path):
    bank = np.load(bank_path)
    transitions = []
    for index in range(len(bank["level"])):
        obs, _ = env.reset(options={"snapshot_index": index})
        action = bank["teacher_action"][index].astype(np.float32)
        next_obs, reward, terminated, truncated, info = env.step(action)
        transitions.append((obs, next_obs, action, float(reward), bool(terminated or truncated), info))
    return transitions


def policy_diagnostics(model, obs, action):
    obs_tensor, _ = model.policy.obs_to_tensor(obs)
    action_tensor = torch.as_tensor(action, dtype=torch.float32, device=model.device).reshape(1, -1)
    with torch.no_grad():
        q_values = model.policy.critic(obs_tensor, action_tensor)
        _, log_prob = model.policy.actor.action_log_prob(obs_tensor)
    return float(min(q.item() for q in q_values)), float(-log_prob.item())


def evaluate(model, env, level, episodes=10):
    env.set_level(level)
    results = []
    for episode in range(episodes):
        obs, info = env.reset(options={"level": level, "deterministic": True})
        start_targets = env.base.targets[:5].copy()
        first_5cm = None
        bilateral_steps = 0
        q_values, entropies = [], []
        terminated = truncated = False
        last_info = info
        while not (terminated or truncated):
            action, _ = model.predict(obs, deterministic=True)
            q, entropy = policy_diagnostics(model, obs, action)
            q_values.append(q); entropies.append(entropy)
            obs, _, terminated, truncated, last_info = env.step(action)
            bilateral_steps += int(last_info["bilateral"])
            if first_5cm is None and last_info["lift_height"] >= .05:
                first_5cm = env.step_count
        displacement = env.base.targets[:5] - start_targets
        results.append({
            "episode": episode, "condition": last_info["condition"], "snapshot_index": last_info["snapshot_index"],
            "success_1s": last_info["longest_valid_hold"] >= 50, "success_3s": last_info["longest_valid_hold"] >= 150,
            "longest_valid_hold": last_info["longest_valid_hold"],
            "maximum_lift": last_info["maximum_lift"], "time_to_5cm": first_5cm,
            "bilateral_duration": bilateral_steps, "relative_translation": last_info["relative_position_error"],
            "relative_rotation": last_info["relative_rotation_error"], "shoulder_displacement": displacement[1],
            "elbow_displacement": displacement[2], "wrist_displacement": displacement[3],
            "mean_q_value": float(np.mean(q_values)), "mean_actor_entropy": float(np.mean(entropies)),
            "termination_reason": last_info["termination_reason"], "reward_components": last_info["reward_components"],
        })
    return jsonable(results)


def aggregate(results):
    return {"episodes": len(results), "success_1s": sum(x["success_1s"] for x in results), "success_3s": sum(x["success_3s"] for x in results), "maximum_lift": max(x["maximum_lift"] for x in results), "mean_relative_translation": float(np.mean([x["relative_translation"] for x in results])), "mean_bilateral_duration": float(np.mean([x["bilateral_duration"] for x in results]))}


def main():
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    data_dir = ROOT / "data/lift_sac_v20" / stamp
    model_dir = ROOT / "models/lift_sac_v20" / stamp
    log_dir = ROOT / "logs/lift_sac_v20" / stamp
    for path in (data_dir, model_dir, log_dir): path.mkdir(parents=True)
    manifest, data, norm = load_inputs()
    package = Path(manifest["source_package"])
    bank_path, bank_manifest = build_snapshot_bank(package, data, norm, data_dir)
    replay_check = verify_bank(package, bank_path, norm)
    if not replay_check["passed"]:
        raise RuntimeError(f"Full-state replay verification failed: {replay_check}")
    env = SO101PregraspLiftSACEnvV20(package, bank_path, norm, level=1, seed=SEED)
    demos = build_demo(env, bank_path)
    model = SAC("MlpPolicy", env, policy_kwargs={"net_arch": [256, 256]}, learning_rate=3e-4, buffer_size=200000, batch_size=256, gamma=.99, tau=.005, train_freq=1, gradient_steps=1, ent_coef="auto", learning_starts=0, seed=SEED, verbose=0)
    for obs, next_obs, action, reward, done, info in demos:
        model.replay_buffer.add(obs[None], next_obs[None], action[None], np.asarray([reward], np.float32), np.asarray([done]), [info])
    records = []
    total_online = 0
    final_level = 1
    stop = False
    for level in range(1, 5):
        final_level = level
        env.set_level(level)
        level_steps = 0
        level_budget = min(40000, 150000 - total_online)
        while level_steps < level_budget:
            chunk = min(5000, level_budget - level_steps)
            model.learn(total_timesteps=chunk, reset_num_timesteps=False, progress_bar=False)
            level_steps += chunk; total_online += chunk
            results = evaluate(model, env, level, 10)
            summary = aggregate(results)
            checkpoint = model_dir / f"level_{level}_step_{level_steps}"
            model.save(checkpoint)
            record = {"level": level, "level_online_steps": level_steps, "total_online_steps": total_online, "demo_replay_count": len(demos), "online_transition_count": total_online, "checkpoint": str(checkpoint.with_suffix(".zip")), "summary": summary, "episodes": results}
            records.append(record)
            (log_dir / "training_progress.json").write_text(json.dumps(records, ensure_ascii=False, indent=2), encoding="utf-8")
            print(json.dumps({"level": level, "level_steps": level_steps, **summary}), flush=True)
            if summary["success_1s"] >= 8 and summary["success_3s"] >= 8:
                break
        if not (records[-1]["summary"]["success_1s"] >= 8 and records[-1]["summary"]["success_3s"] >= 8):
            stop = True
            break
        if total_online >= 150000:
            break
    level4_pass = final_level == 4 and not stop and records[-1]["summary"]["success_1s"] >= 8 and records[-1]["summary"]["success_3s"] >= 8
    model.save(model_dir / "policy")
    validation = []
    # Validation snapshots are generated separately only after Level 4 passes; never enter replay/training.
    metadata = {
        "training_kind": "TEACHER_REVERSE_CURRICULUM_SAC_LIFT", "seed": SEED,
        "dataset": str(DATASET_DIR), "v18_reference": str(V18_DIR / "policy.pt"),
        "train_conditions": TRAIN, "validation_condition": VALIDATION, "final_test_conditions": TEST,
        "snapshot_bank": str(bank_path), "snapshot_manifest": bank_manifest, "full_state_replay_verification": replay_check,
        "reward_config": SO101PregraspLiftSACEnvV20.REWARD_CONFIG,
        "sac_config": {"policy": "MlpPolicy", "net_arch": [256, 256], "learning_rate": 3e-4, "buffer_size": 200000, "batch_size": 256, "gamma": .99, "tau": .005, "train_freq": 1, "gradient_steps": 1, "ent_coef": "auto", "learning_starts": 0},
        "demo_transition_count": len(demos), "online_transition_count": total_online,
        "level_progression": records, "final_level": final_level, "level4_passed": level4_pass,
        "lift_only_validation": validation, "composed_evaluation": [], "final_test_executed": False,
        "policy_path": str(model_dir / "policy.zip"),
    }
    (model_dir / "metadata.json").write_text(json.dumps(jsonable(metadata), ensure_ascii=False, indent=2), encoding="utf-8")
    (log_dir / "summary.json").write_text(json.dumps(jsonable(metadata), ensure_ascii=False, indent=2), encoding="utf-8")
    env.close()
    print(json.dumps({"data": str(data_dir), "model": str(model_dir), "logs": str(log_dir), "final_level": final_level, "level4_passed": level4_pass, "online_steps": total_online}, indent=2))


if __name__ == "__main__":
    main()
