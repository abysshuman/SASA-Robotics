"""Frozen V18 GRASP -> V24 selected SAC+original guard; TRAIN evaluation only.

No teacher actions, reset/state copy at handoff, policy mixing, or learning.
The two teacher-created TRAIN snapshots per condition are separate lift-only
comparators, not substitutes for the autonomous switch state.
"""
from __future__ import annotations

import gc
import hashlib
import json
from collections import Counter
from datetime import datetime, timedelta, timezone
from pathlib import Path

import mujoco
import numpy as np
import torch
from stable_baselines3 import SAC

from eval_pregrasp_lift_sac_v23 import rollout
from eval_pregrasp_lift_sac_v24 import HoldVelocityGuard, guard_inputs
from eval_v23_hold_velocity_guard_ab import csv_write
from pregrasp_bc_env_v11 import OBSERVATION_FIELDS_V11
from pregrasp_bc_env_v13_absolute import SO101PregraspBCEnvV13Absolute
from pregrasp_lift_sac_env_v22 import TEACHER_MAX_DELTA
from pregrasp_recurrent_policy_v18 import RecurrentImitationActor
from train_pregrasp_lift_sac_v20 import ROOT, TRAIN, SEED, V18_DIR, load_inputs, jsonable


V24_RUN = ROOT / "models/lift_sac_v24/20261022_191013_685407"


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def dump(path, value):
    path.write_text(json.dumps(jsonable(value), ensure_ascii=False, indent=2,
                               allow_nan=False), encoding="utf-8")


def integration(base):
    spec = mujoco.mjtState.mjSTATE_INTEGRATION
    result = np.empty(mujoco.mj_stateSize(base.model, spec))
    mujoco.mj_getState(base.model, base.data, result, spec)
    return result


def cached_hash(data):
    h = hashlib.sha256()
    for name in data._all_fields:
        value = getattr(data, name)
        if isinstance(value, np.ndarray):
            h.update(name.encode()); h.update(value.tobytes())
    return h.hexdigest()


def switch_state(base, reference):
    contacts = []
    for i in range(base.data.ncon):
        c = base.data.contact[i]
        contacts.append({"geoms": [int(c.geom1), int(c.geom2)], "dist": float(c.dist),
                         "pos": c.pos.copy(), "frame": c.frame.copy(),
                         "friction": c.friction.copy(), "solref": c.solref.copy(),
                         "solimp": c.solimp.copy(), "dim": int(c.dim),
                         "exclude": int(c.exclude), "efc_address": int(c.efc_address)})
    return {"integration": integration(base), "qpos": base.data.qpos.copy(),
            "qvel": base.data.qvel.copy(), "ctrl": base.data.ctrl.copy(),
            "act": base.data.act.copy(), "qacc_warmstart": base.data.qacc_warmstart.copy(),
            "targets": base.targets.copy(), "time": float(base.data.time),
            "cube_pose": base.data.qpos[base.cube_qpos_addr:base.cube_qpos_addr + 7].copy(),
            "cube_velocity": base.data.qvel[base.cube_dof_addr:base.cube_dof_addr + 6].copy(),
            "gripper_command": base.gripper_command,
            "bilateral_contact_streak": int(base.bilateral_contact_streak),
            "base_step_count": int(base.step_count), "initial_cube_z": base.initial_cube_z,
            "reference_position": reference[0].copy(), "reference_rotation": reference[1].copy(),
            "ncon": int(base.data.ncon), "contacts": contacts,
            "cached_numeric_arrays_sha256": cached_hash(base.data)}


def attach_live(env, base, condition, reference, normalized_before):
    """Only replace the wrapper's base and future action decoder; never step."""
    before = switch_state(base, reference)
    model_id, data_id, target_id = id(base.model), id(base.data), id(base.targets)
    if base.model_path != env.base.model_path:
        raise RuntimeError("Different robot model at handoff")
    for name in ("body_mass", "body_ipos", "body_inertia", "jnt_range", "jnt_axis",
                 "actuator_ctrlrange", "actuator_gainprm", "actuator_forcerange",
                 "geom_friction", "geom_solref", "geom_solimp"):
        if not np.array_equal(getattr(base.model, name), getattr(env.model, name)):
            raise RuntimeError("Physics mismatch at handoff: " + name)
    if base.model.opt.noslip_iterations != 3 or base.frame_skip != env.base.frame_skip:
        raise RuntimeError("Physics/time-step configuration mismatch")
    if float(base.model.jnt_range[base.joint_ids[3], 1]) != env.upper:
        raise RuntimeError("Wrist upper bound mismatch")

    env.base = base; env.model = base.model; env.data = base.data
    base._apply_action = env._apply_bounded_action
    env.condition = condition; env.snapshot_index = -1
    env.reference_position = reference[0].copy(); env.reference_rotation = reference[1].copy()
    # Only the new SAC stage's episode/reward bookkeeping starts at zero.
    # The base's contact history and step count, and simulation time, are kept.
    env.step_count = 0; env.bilateral_lost_steps = 0
    env.valid_hold_steps = 0; env.longest_valid_hold = 0; env.entered_valid = False
    env.previous_action = np.zeros(5, np.float64)
    env.previous_lift = float(base.get_info()["lift_height"]); env.maximum_lift = env.previous_lift
    env.start_targets = base.targets[:5].copy()
    # Original R1 bookkeeping keys; obtain these from the inherited task itself.
    env.reward_sums = {k: 0. for k in ("progress", "height", "bilateral", "relative",
                                      "success_hold", "success_entry", "failure", "action_regularization")}
    env.hold_mode = False; env.hold_entry = None; env.last_correction = 0.
    after = switch_state(base, (env.reference_position, env.reference_rotation))
    checks = {key + "_exact": jsonable(value) == jsonable(after[key])
              for key, value in before.items()}
    checks.update(same_model_object=id(env.model) == model_id,
                  same_data_object=id(env.data) == data_id,
                  same_target_accumulator_object=id(base.targets) == target_id,
                  normalized_observation_exact=np.array_equal(normalized_before, env._observation()))
    if not all(checks.values()):
        raise RuntimeError("Discontinuous handoff: " + str(checks))
    return {"checks": checks, "before": before, "after": after,
            "all_checks_passed": True, "physics_step_at_switch": False,
            "reset_at_switch": False, "state_copy_at_switch": False,
            "target_jump_max_rad": float(np.max(np.abs(after["targets"] - before["targets"]))),
            "reference_definition": "Actual hand-relative cube pose at first causal grasp_ready, same as V18 evaluator"}


def traced_lift(model, env, condition, eid, out, global_offset=0):
    original = env.step; rows = []
    ranges = env.model.jnt_range[env.base.joint_ids[:5]]

    def step(action):
        target_before = env.base.targets[:5].copy()
        result = original(action); info = result[4]
        target = env.base.targets[:5].copy(); q = env.base.get_joint_positions()[:5]
        delta = target - target_before
        excess = float(np.maximum(np.abs(delta) - TEACHER_MAX_DELTA, 0.).max())
        if excess > 1e-12:
            raise RuntimeError("Teacher-bounded target delta exceeded")
        flags = {"height": bool(info["lift_height"] >= .05), "floor": not bool(info["floor_contact"]),
                 "bilateral": bool(info["bilateral"]), "relative": bool(info["relative_position_error"] <= .01),
                 "joint": bool(info["joint_limit_violation"] <= 1e-6),
                 "finite": bool(np.isfinite(env.data.qpos).all() and np.isfinite(env.data.qvel).all())}
        if all(flags.values()) != bool(info["valid_success"]):
            raise RuntimeError("Strict success predicate mismatch")
        rows.append({"episode_id": eid, "condition": condition, "seed": SEED,
                     "stage": "V24", "step": env.step_count, "global_step": global_offset + env.step_count,
                     "simulation_time": float(env.data.time), "action": action.tolist(),
                     "target_before": target_before.tolist(), "target": target.tolist(),
                     "target_delta": delta.tolist(), "target_bound_violation": excess,
                     "qpos": env.data.qpos.tolist(), "qvel": env.data.qvel.tolist(),
                     "cube_lift_height": float(info["lift_height"]),
                     "cube_vertical_velocity": float(env.data.qvel[env.base.cube_dof_addr + 2]),
                     "floor_contact": bool(info["floor_contact"]), "bilateral": bool(info["bilateral"]),
                     "relative_translation": float(info["relative_position_error"]),
                     "joint_violation": float(info["joint_limit_violation"]),
                     "wrist_violation": max(float(q[3] - ranges[3, 1]), float(ranges[3, 0] - q[3]), 0.),
                     "valid_flags": flags, "valid": bool(info["valid_success"]),
                     "hold_count": int(info["valid_hold_steps"]), "guard_active": bool(env.hold_mode),
                     "guard_wrist_correction": float(env.last_correction),
                     "termination_reason": info["termination_reason"]})
        return result

    env.step = step
    try:
        result = rollout(model, env, condition=condition, reset=False)
    finally:
        del env.step
    result.update(episode_id=eid, teacher_actions_used=0, scripted_fallback_actions=0,
                  target_bound_violation=max(r["target_bound_violation"] for r in rows),
                  wrist_violation_steps=sum(r["wrist_violation"] > 1e-6 for r in rows),
                  post_guard_wrist_violation_steps=sum(r["wrist_violation"] > 1e-6 and r["guard_active"] for r in rows),
                  first_5cm_global_step=(global_offset + result["first_5cm_step"]
                                         if result["first_5cm_step"] is not None else None))
    csv_write(out / (eid + "_steps.csv"), rows)
    csv_write(out / (eid + "_hold_resets.csv"), result["hold_reset_events"])
    return result


def composed(actor, sac, make_env, package, norm, condition, out):
    if condition not in TRAIN:
        raise RuntimeError("Non-TRAIN evaluation prohibited")
    eid = "composed_" + condition
    base = SO101PregraspBCEnvV13Absolute(package, condition=condition, max_steps=400)
    env = make_env(); hidden = None; rows = []; ready = None; streak = 0
    try:
        obs, _ = base.reset(seed=SEED, options={"condition": condition})
        initial_hash = hashlib.sha256(integration(base).tobytes() + base.targets.tobytes()).hexdigest()
        for step in range(1, 401):
            with torch.no_grad():
                action, hidden = actor.step(torch.as_tensor(norm.apply(obs))[None, :], hidden)
            action = action[0].cpu().numpy()
            obs, _, term, trunc, info = base.step(action)
            good = bool(info["gripper_command"] == "CLOSE"
                        and abs(info["gripper_target"] - base.GRIPPER_CLOSED) <= 1e-9
                        and info["fixed_contact"] and info["moving_contact"]
                        and abs(info["gripper_qvel"]) <= .05)
            streak = streak + 1 if good else 0
            rows.append({"episode_id": eid, "condition": condition, "step": step,
                         "simulation_time": float(base.data.time), "action": action.tolist(),
                         "targets": base.targets.tolist(), "qpos": base.data.qpos.tolist(),
                         "qvel": base.data.qvel.tolist(), "lift_height": float(info["lift_height"]),
                         "bilateral": bool(info["fixed_contact"] and info["moving_contact"]),
                         "gripper_qvel": float(info["gripper_qvel"]),
                         "causal_ready_predicate": good, "causal_ready_streak": streak})
            if streak >= 5:
                ready = step; break
            if term or trunc:
                break
        csv_write(out / (eid + "_grasp_steps.csv"), rows)
        if ready is None:
            return {"condition": condition, "episode_id": eid, "grasp_ready": False,
                    "grasp_ready_step": None, "switch_step": None, "success_1s": False,
                    "success_3s": False, "first_5cm_step": None, "never_reached_5cm": True,
                    "maximum_raw_lift": max(r["lift_height"] for r in rows),
                    "failure_stage": "V18_GRASP", "case": "C",
                    "termination_reason": "grasp_ready_not_acquired", "teacher_actions_used": 0}
        reference = tuple(a.copy() for a in base.hand_relative_cube_pose())
        switch_observation = norm.apply(obs).copy()
        continuity = attach_live(env, base, condition, reference, switch_observation)
        dump(out / (eid + "_switch.json"), continuity)
        # Recurrent hidden state is never an input to the SAC stage.
        hidden = None
        result = traced_lift(sac, env, condition, eid, out, global_offset=ready)
        result.update(condition=condition, grasp_ready=True, grasp_ready_step=ready,
                      switch_step=ready, first_V24_action_global_step=ready + 1,
                      V18_initial_state_sha256=initial_hash, switch=continuity,
                      switch_observation=switch_observation, reference_preserved=True,
                      failure_stage=None if result["success_3s"] else "V24_LIFT_HOLD",
                      case="A" if result["success_3s"] else "B")
        return result
    finally:
        if "_apply_action" in base.__dict__:
            del base._apply_action
        env.close(); base.close(); gc.collect()


def main():
    torch.set_num_threads(1)
    stamp = datetime.now(timezone(timedelta(hours=9))).strftime("%Y%m%d_%H%M%S_%f")
    out = ROOT / "logs/v18_v24_composed_train" / stamp
    out.mkdir(parents=True, exist_ok=False)
    v18_meta_path = V18_DIR / "metadata.json"; v24_meta_path = V24_RUN / "metadata.json"
    v18_meta = json.loads(v18_meta_path.read_text(encoding="utf-8"))
    v24_meta = json.loads(v24_meta_path.read_text(encoding="utf-8"))
    v18_path = Path(v18_meta["policy_path"])
    selected_v18 = next(c for c in v18_meta["checkpoints"] if c["update"] == v18_meta["selected_update"])
    v24_selected = v24_meta["selected_checkpoint"]
    if v24_selected["additional_online_steps"] != 15000:
        raise RuntimeError("Expected frozen selected V24 15k")
    v24_path = Path(v24_selected["checkpoint"])
    manifest, dataset, norm = load_inputs()
    package = Path(manifest["source_package"])
    calibration, _ = guard_inputs()
    protected = [v18_path, Path(selected_v18["path"]), v24_path, v18_meta_path, v24_meta_path,
                 Path(v24_meta["snapshot_bank"]), Path(v18_meta["normalization_reference"]),
                 package / "setup.json", ROOT / "pregrasp_bc_env.py", ROOT / "pregrasp_bc_env_v11.py",
                 ROOT / "pregrasp_bc_env_v13_absolute.py", ROOT / "pregrasp_recurrent_policy_v18.py",
                 ROOT / "pregrasp_lift_sac_env_v20.py", ROOT / "pregrasp_lift_sac_env_v21.py",
                 ROOT / "pregrasp_lift_sac_env_v22.py", ROOT / "eval_v23_hold_velocity_guard_ab.py",
                 ROOT / "bc_v16_relstate_common.py", ROOT / "bc_v15_qvelscale_common.py"]
    setup = json.loads((package / "setup.json").read_text(encoding="utf-8"))
    protected.append(Path(setup["model_xml"]))
    hashes = {str(p.resolve()): sha(p) for p in protected}
    actor = RecurrentImitationActor()
    payload = torch.load(v18_path, map_location="cpu", weights_only=True)
    selected_payload = torch.load(selected_v18["path"], map_location="cpu", weights_only=True)
    if not all(torch.equal(v, selected_payload["state_dict"][k]) for k, v in payload["state_dict"].items()):
        raise RuntimeError("V18 exported policy differs from selected checkpoint")
    actor.load_state_dict(payload["state_dict"]); actor.eval()
    sac = SAC.load(v24_path, device="cpu"); sac.policy.set_training_mode(False)
    for model in (actor, sac.policy):
        for parameter in model.parameters():
            parameter.requires_grad_(False)
    if sac.observation_space.shape != (42,) or sac.action_space.shape != (5,):
        raise RuntimeError("Unexpected V24 schema")

    def make_env():
        return HoldVelocityGuard(package, v24_meta["snapshot_bank"], norm, level=4,
                                 max_steps=350, calibration=calibration)

    report = {"status": "running", "created_at_kst": stamp, "conditions": TRAIN,
              "models": {"V18": str(v18_path), "V18_selected_update": v18_meta["selected_update"],
                         "V24": str(v24_path), "V24_additional_online_steps": 15000},
              "guard_calibration": calibration, "protected_sha256": hashes,
              "causal_grasp_ready": "CLOSE, target closed within1e-9, bilateral, abs(gripper qvel)<=.05, streak>=5",
              "switch_boundary_convention": "switch_step is last V18 step; first V24 action is switch_step+1",
              "teacher_actions_used": 0, "training_updates": 0, "policy_mixing": False,
              "heldout_or_final_test_executed": False, "composed": [], "lift_only": [],
              "interpretation": "Five fixed TRAIN conditions, one independent initialization per condition; no repeated deterministic trials or statistical generalization claim."}
    dump(out / "summary.json", report)
    try:
        for condition in TRAIN:  # nominal first, then the remaining four once each
            e = composed(actor, sac, make_env, package, norm, condition, out)
            report["composed"].append(e); dump(out / "summary.json", report)
            print("COMPOSED", condition, "ready", e["grasp_ready_step"], "first5", e["first_5cm_step"],
                  "1s", e["success_1s"], "3s", e["success_3s"], "case", e["case"], flush=True)
        env = make_env()
        try:
            for index in v24_meta["evaluation_plan"]["balanced10"]:
                obs, info = env.reset(seed=SEED, options={"snapshot_index": int(index)})
                condition = str(info["condition"])
                if condition not in TRAIN:
                    raise RuntimeError("Comparator contains a held-out condition")
                e = traced_lift(sac, env, condition, "lift_only_" + str(index), out)
                e.update(snapshot_id=int(index), condition=condition, initial_observation=obs,
                         initialization="Existing TRAIN teacher-created snapshot; no teacher action replay")
                report["lift_only"].append(e); dump(out / "summary.json", report)
                print("LIFT_ONLY", condition, index, "3s", e["success_3s"], flush=True)

            # Post-hoc state comparison only. Never consulted by the controller.
            train_indices = np.flatnonzero((env.bank["level"] == 4)
                                           & np.isin(env.bank["condition"].astype(str), TRAIN))
            if len(train_indices) != 64:
                raise RuntimeError("Expected original64 TRAIN Level4 snapshots")
            states = []
            for index in train_indices:
                obs, info = env.reset(seed=SEED, options={"snapshot_index": int(index)})
                states.append({"index": int(index), "condition": str(info["condition"]),
                               "obs": obs.copy(), "targets": env.base.targets[:5].copy(),
                               "qpos": env.base.get_joint_positions()[:5].copy(),
                               "relative_position": env.base.hand_relative_cube_pose()[0].copy()})
            comparisons = []
            for e in report["composed"]:
                if not e["grasp_ready"]:
                    continue
                pool = [s for s in states if s["condition"] == e["condition"]]
                closest = min(pool, key=lambda s: np.linalg.norm(s["obs"] - e["switch_observation"]))
                delta = e["switch_observation"] - closest["obs"]
                names = list(OBSERVATION_FIELDS_V11)
                for j in range(5):
                    names[j] = "arm_q_relative_" + str(j); names[j + 12] = "arm_tracking_error_" + str(j)
                comparisons.append({"condition": e["condition"], "nearest_train_snapshot": closest["index"],
                    "normalized_observation_L2": float(np.linalg.norm(delta)),
                    "largest_feature_differences": [{"index": int(j), "feature": names[j],
                        "normalized_difference": float(delta[j])} for j in np.argsort(np.abs(delta))[::-1][:6]],
                    "arm_target_difference_rad": e["switch"]["before"]["targets"][:5] - closest["targets"],
                    "relative_grasp_position_difference_m": e["switch"]["before"]["reference_position"] - closest["relative_position"],
                    "interpretation": "Measured difference to same-condition TRAIN states, not a calibrated OOD threshold or causal proof."})
            report["switch_state_comparison"] = comparisons
        finally:
            env.close()

        comparison_rows = []
        for e in report["composed"]:
            baseline = [b for b in report["lift_only"] if b["condition"] == e["condition"]]
            comparison_rows.append({"condition": e["condition"], "grasp_ready": e["grasp_ready"],
                "grasp_ready_step": e["grasp_ready_step"], "switch_step": e["switch_step"],
                "first_5cm_step": e["first_5cm_step"], "success_1s": e["success_1s"],
                "success_3s": e["success_3s"], "max_lift_m": e["maximum_raw_lift"],
                "bilateral_duration": e.get("bilateral_duration", 0),
                "maximum_relative_translation": e.get("maximum_relative_translation"),
                "maximum_wrist_exceed": e.get("maximum_wrist_exceed"),
                "hold_reset_count": e.get("hold_reset_count", 0), "reset_reasons": e.get("reset_reasons", {}),
                "termination_reason": e["termination_reason"], "case": e["case"],
                "lift_only_snapshot_ids": [b["snapshot_id"] for b in baseline],
                "lift_only_1s": sum(b["success_1s"] for b in baseline),
                "lift_only_3s": sum(b["success_3s"] for b in baseline), "lift_only_count": len(baseline)})
        report["condition_comparison"] = comparison_rows
        report["case"] = ("C" if any(not e["grasp_ready"] for e in report["composed"]) else
                          "A" if all(e["success_3s"] for e in report["composed"]) else "B")
        report["case_counts"] = dict(Counter(e["case"] for e in report["composed"]))
        report["protected_files_unchanged"] = {p: sha(p) == h for p, h in hashes.items()}
        if not all(report["protected_files_unchanged"].values()):
            raise RuntimeError("Protected input changed")
        report["status"] = "completed"; report["source_code_sha256"] = sha(__file__)
        csv_write(out / "per_condition.csv", comparison_rows)
        dump(out / "switch_state_comparison.json", report["switch_state_comparison"])
        dump(out / "summary.json", report)
        print("FINISHED", out, "CASE", report["case"], flush=True)
    except BaseException as error:
        report["status"] = "error"; report["error"] = repr(error)
        dump(out / "summary.json", report)
        raise
    finally:
        dataset.close()


if __name__ == "__main__":
    main()
