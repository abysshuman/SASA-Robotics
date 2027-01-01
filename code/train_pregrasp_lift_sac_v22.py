from __future__ import annotations

import json
from collections import Counter
from datetime import datetime
from pathlib import Path

import numpy as np
from stable_baselines3 import SAC

from pregrasp_lift_sac_env_v21 import SO101PregraspLiftSACEnvV21
from pregrasp_lift_sac_env_v22 import SO101PregraspLiftSACEnvV22, TEACHER_MAX_DELTA
from train_pregrasp_lift_sac_v20 import ROOT, TRAIN, TEST, VALIDATION, jsonable, load_inputs, policy_diagnostics, verify_bank


SEED = 20261013
BANK_PATH = ROOT / "data/lift_sac_v20/20261014_105413_283381/snapshot_bank.npz"
V21_MODEL = ROOT / "models/lift_sac_v21/20261014_112958_713017/policy.zip"
V21_METADATA = ROOT / "models/lift_sac_v21/20261014_112958_713017/metadata.json"
SAC_CONFIG = {"policy": "MlpPolicy", "net_arch": [256, 256], "learning_rate": 3e-4, "buffer_size": 200000, "batch_size": 256, "gamma": .99, "tau": .005, "train_freq": 1, "gradient_steps": 1, "ent_coef": "auto", "learning_starts": 0, "seed": SEED}


def converted_demo_actions(bank):
    conditions = bank["condition"].astype(str); actions = np.zeros((len(conditions), 5), np.float32); expected_next = np.zeros((len(conditions), 5), np.float64)
    for condition in TRAIN:
        indices = np.flatnonzero(conditions == condition)
        for position, index in enumerate(indices):
            current = bank["targets"][index, :5]
            if position + 1 < len(indices):
                next_target = bank["targets"][indices[position + 1], :5]
            else:
                # Final HOLD command is stationary in the verified teacher.
                desired = np.clip(
                    bank["targets"][index, :5] + 0.0,
                    -np.inf, np.inf,
                )
                next_target = desired
            delta = next_target - current
            if np.any(np.abs(delta) > TEACHER_MAX_DELTA + 1e-12):
                raise RuntimeError(f"Teacher delta exceeds derived bound at {condition}:{position}: {delta}")
            actions[index] = np.divide(delta, TEACHER_MAX_DELTA, out=np.zeros(5), where=TEACHER_MAX_DELTA > 0).astype(np.float32)
            expected_next[index] = next_target
    return actions, expected_next


def validate_action_and_teacher(package, norm):
    bank = np.load(BANK_PATH); demo_actions, expected_next = converted_demo_actions(bank); conditions = bank["condition"].astype(str)
    env = SO101PregraspLiftSACEnvV22(package, BANK_PATH, norm, level=1, seed=SEED)
    target_errors = []; bound_violations = []; one_step_reward = []; physical = []
    # Validate every one of the 1,500 converted transitions from its original state.
    for index in range(len(conditions)):
        env.reset(options={"snapshot_index": index}); before = env.base.targets[:5].copy(); _, reward, terminated, truncated, info = env.step(demo_actions[index]); delta = env.base.targets[:5] - before
        target_errors.append(float(np.max(np.abs(env.base.targets[:5] - expected_next[index])))); bound_violations.append(float(np.max(np.maximum(np.abs(delta) - TEACHER_MAX_DELTA, 0)))); one_step_reward.append(float(reward))
    # Sequential physical replay from the first LIFT state for all train conditions.
    for condition in TRAIN:
        ci = np.flatnonzero(conditions == condition); start = int(ci[0]); env.reset(options={"snapshot_index": start}); longest = 0; max_lift = 0.0; max_rel = 0.0; bilateral_steps = 0; max_error = 0.0; max_bound = 0.0; terminated = truncated = False; last = None
        for index in ci:
            before = env.base.targets[:5].copy(); _, _, terminated, truncated, last = env.step(demo_actions[index]); delta = env.base.targets[:5] - before; max_error = max(max_error, float(np.max(np.abs(env.base.targets[:5] - expected_next[index])))); max_bound = max(max_bound, float(np.max(np.maximum(np.abs(delta) - TEACHER_MAX_DELTA, 0)))); longest = max(longest, last["longest_valid_hold"]); max_lift = max(max_lift, last["lift_height"]); max_rel = max(max_rel, last["relative_position_error"]); bilateral_steps += int(last["bilateral"])
            if terminated or truncated: break
        # The bank starts at LIFT and contains exactly 300 LIFT/HOLD actions.
        # Keep the verified final HOLD target for the remaining episode budget
        # so the same 150-step success criterion can be observed from this reset.
        hold_action = np.zeros(5, dtype=np.float32)
        while not (terminated or truncated) and longest < 150:
            before = env.base.targets[:5].copy(); _, _, terminated, truncated, last = env.step(hold_action); delta = env.base.targets[:5] - before; max_bound = max(max_bound, float(np.max(np.maximum(np.abs(delta) - TEACHER_MAX_DELTA, 0)))); longest = max(longest, last["longest_valid_hold"]); max_lift = max(max_lift, last["lift_height"]); max_rel = max(max_rel, last["relative_position_error"]); bilateral_steps += int(last["bilateral"])
        physical.append({"condition": condition, "maximum_lift": max_lift, "bilateral_duration": bilateral_steps, "maximum_relative_translation": max_rel, "longest_valid_hold": longest, "success_1s": longest >= 50, "success_3s": longest >= 150, "target_replay_max_error": max_error, "target_bound_max_violation": max_bound, "termination_reason": None if last is None else last["termination_reason"]})
    physical_success = all(x["success_1s"] and x["success_3s"] and x["maximum_lift"] >= .05 and x["maximum_relative_translation"] <= .01 for x in physical)
    result = {"teacher_max_delta": TEACHER_MAX_DELTA.tolist(), "scale_source": "float64 physical replay of all LIFT/HOLD actions in five train teacher trajectories", "converted_transition_count": len(demo_actions), "all_transition_target_max_error": max(target_errors), "all_transition_bound_max_violation": max(bound_violations), "physical_replay": physical, "physical_success_5_of_5": physical_success, "passed": bool(max(target_errors) <= 1e-6 and max(bound_violations) <= 1e-12 and physical_success)}
    env.close(); return result, demo_actions, expected_next, np.asarray(one_step_reward)


def compare_v21_v22(package, norm):
    bank = np.load(BANK_PATH); conditions = bank["condition"].astype(str); env21 = SO101PregraspLiftSACEnvV21(package, BANK_PATH, norm, level=1); env22 = SO101PregraspLiftSACEnvV22(package, BANK_PATH, norm, level=1); model = SAC.load(V21_MODEL, env=env21); rows = []
    for condition in TRAIN:
        ci = np.flatnonzero(conditions == condition); level1 = ci[bank["level"][ci] == 1]; start = int(level1[len(level1)//2]); obs, _ = env21.reset(options={"snapshot_index": start}); actions = []
        for _ in range(20):
            action, _ = model.predict(obs, deterministic=True); actions.append(action.copy()); obs, _, term, trunc, _ = env21.step(action)
            if term or trunc: break
        disp21 = env21.base.targets[:5] - bank["targets"][start, :5]; env22.reset(options={"snapshot_index": start})
        for action in actions: env22.step(action)
        disp22 = env22.base.targets[:5] - bank["targets"][start, :5]
        rows.append({"condition": condition, "steps": len(actions), "v21_displacement": disp21.tolist(), "v22_same_numeric_actions_displacement": disp22.tolist(), "absolute_reduction_fraction": np.divide(np.abs(disp21)-np.abs(disp22), np.abs(disp21), out=np.zeros(5), where=np.abs(disp21)>1e-12).tolist()})
    env21.close(); env22.close(); return rows


def build_demos(env, bank, actions):
    transitions = []
    for index in range(len(actions)):
        obs, _ = env.reset(options={"snapshot_index": index}); next_obs, reward, terminated, truncated, info = env.step(actions[index]); transitions.append((obs, next_obs, actions[index], float(reward), bool(terminated or truncated), info))
    return transitions


def evaluate(model, env, level, episodes=10):
    env.set_level(level); results=[]
    for episode in range(episodes):
        obs, info=env.reset(options={"level":level,"deterministic":True}); start=env.base.targets[:5].copy(); first5=None; bilateral=0; maxraw=info["lift_height"]; maxvalid=0.; maxvz=abs(float(env.data.qvel[env.base.cube_dof_addr+2])); maxrel=info["relative_position_error"]; maxjoint=info["joint_limit_violation"]; boundviolation=0.; saturation=np.zeros(5); rewards=[]; terminated=truncated=False; last=info
        while not (terminated or truncated):
            before=env.base.targets[:5].copy(); action,_=model.predict(obs,deterministic=True); saturation+=np.abs(action)>=.99; obs,reward,terminated,truncated,last=env.step(action); delta=env.base.targets[:5]-before; boundviolation=max(boundviolation,float(np.max(np.maximum(np.abs(delta)-TEACHER_MAX_DELTA,0)))); rewards.append(float(reward)); bilateral+=int(last["bilateral"]); maxraw=max(maxraw,last["lift_height"]); maxrel=max(maxrel,last["relative_position_error"]); maxjoint=max(maxjoint,last["joint_limit_violation"]); maxvz=max(maxvz,abs(float(env.data.qvel[env.base.cube_dof_addr+2]))); maxvalid=max(maxvalid,last["lift_height"] if last["valid_success"] else 0.)
            if first5 is None and last["lift_height"]>=.05:first5=env.step_count
        disp=env.base.targets[:5]-start; results.append({"episode":episode,"condition":last["condition"],"snapshot_index":last["snapshot_index"],"steps":env.step_count,"maximum_raw_height":maxraw,"maximum_valid_grasp_preserving_lift":maxvalid,"maximum_abs_cube_vertical_velocity":maxvz,"first_5cm_step":first5,"bilateral_duration":bilateral,"maximum_relative_translation":maxrel,"action_saturation_ratio":(saturation/max(env.step_count,1)).tolist(),"target_delta_bound_max_violation":boundviolation,"shoulder_displacement":disp[1],"elbow_displacement":disp[2],"wrist_displacement":disp[3],"maximum_joint_limit_violation":maxjoint,"longest_continuous_valid_hold":last["longest_valid_hold"],"success_1s":last["longest_valid_hold"]>=50,"success_3s":last["longest_valid_hold"]>=150,"reward_components":last["reward_components"],"undiscounted_return":float(sum(rewards)),"discounted_return":float(sum((.99**i)*r for i,r in enumerate(rewards))),"termination_reason":last["termination_reason"]})
    return jsonable(results)


def aggregate(results):
    return {"episodes":len(results),"success_1s":sum(x["success_1s"] for x in results),"success_3s":sum(x["success_3s"] for x in results),"maximum_raw_height":max(x["maximum_raw_height"] for x in results),"maximum_valid_grasp_preserving_lift":max(x["maximum_valid_grasp_preserving_lift"] for x in results),"mean_max_cube_vertical_velocity":float(np.mean([x["maximum_abs_cube_vertical_velocity"] for x in results])),"mean_bilateral_duration":float(np.mean([x["bilateral_duration"] for x in results])),"mean_max_relative_translation":float(np.mean([x["maximum_relative_translation"] for x in results])),"maximum_target_delta_bound_violation":max(x["target_delta_bound_max_violation"] for x in results),"mean_action_saturation":np.mean([x["action_saturation_ratio"] for x in results],axis=0).tolist(),"termination_reasons":dict(Counter(x["termination_reason"] for x in results))}


def selection_key(record):
    s=record["summary"]
    return (s["success_3s"],s["success_1s"],-s["mean_max_relative_translation"],s["maximum_valid_grasp_preserving_lift"],-s["mean_max_cube_vertical_velocity"],-float(np.mean(s["mean_action_saturation"])))


def main():
    stamp=datetime.now().strftime("%Y%m%d_%H%M%S_%f"); model_dir=ROOT/"models/lift_sac_v22"/stamp; log_dir=ROOT/"logs/lift_sac_v22"/stamp; model_dir.mkdir(parents=True); log_dir.mkdir(parents=True)
    manifest,_,norm=load_inputs(); package=Path(manifest["source_package"]); replay=verify_bank(package,BANK_PATH,norm); validation,actions,expected,demo_rewards=validate_action_and_teacher(package,norm); comparison=compare_v21_v22(package,norm); v21=json.loads(V21_METADATA.read_text(encoding="utf-8")); comparable={k:SAC_CONFIG[k] for k in v21["sac_config"]}; config_diff={k:{"v21":v21["sac_config"][k],"v22":comparable[k]} for k in comparable if v21["sac_config"][k]!=comparable[k]}; ab={"only_change":"absolute-target action -> teacher-bounded target-relative delta action","reward_unchanged":True,"observation_unchanged":True,"physics_unchanged":True,"termination_unchanged":True,"snapshot_bank_same":str(BANK_PATH.resolve())==str(Path(v21["snapshot_bank"]).resolve()),"unexpected_sac_config_diff":config_diff}
    if not replay["passed"] or not validation["passed"] or config_diff or not ab["snapshot_bank_same"]:
        blocked={"training_kind":"TEACHER_BOUNDED_DELTA_SAC","training_started":False,"action_validation":validation,"comparison":comparison,"ab_diff":ab}; (log_dir/"blocked.json").write_text(json.dumps(jsonable(blocked),ensure_ascii=False,indent=2),encoding="utf-8"); raise RuntimeError("V22 preflight failed")
    bank=np.load(BANK_PATH); env=SO101PregraspLiftSACEnvV22(package,BANK_PATH,norm,level=1,seed=SEED); demos=build_demos(env,bank,actions); model=SAC("MlpPolicy",env,policy_kwargs={"net_arch":[256,256]},learning_rate=3e-4,buffer_size=200000,batch_size=256,gamma=.99,tau=.005,train_freq=1,gradient_steps=1,ent_coef="auto",learning_starts=0,seed=SEED,verbose=0)
    for obs,nxt,action,reward,done,info in demos:model.replay_buffer.add(obs[None],nxt[None],action[None],np.asarray([reward],np.float32),np.asarray([done]),[info])
    records=[];total=0;final_level=1;stopped=False;best=None
    for level in range(1,5):
        final_level=level;env.set_level(level);used=0;budget=min(40000,150000-total)
        while used<budget:
            chunk=min(5000,budget-used);model.learn(total_timesteps=chunk,reset_num_timesteps=False,progress_bar=False);used+=chunk;total+=chunk;episodes=evaluate(model,env,level,10);summary=aggregate(episodes);checkpoint=model_dir/f"level_{level}_step_{used}";model.save(checkpoint);record={"level":level,"level_online_steps":used,"total_online_steps":total,"checkpoint":str(checkpoint.with_suffix('.zip')),"summary":summary,"episodes":episodes};records.append(record)
            if best is None or selection_key(record)>selection_key(best):best=record
            (log_dir/"training_progress.json").write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding="utf-8");print(json.dumps({"level":level,"steps":used,**summary}),flush=True)
            if summary["success_1s"]>=8 and summary["success_3s"]>=8:break
        if records[-1]["summary"]["success_1s"]<8 or records[-1]["summary"]["success_3s"]<8:stopped=True;break
        if total>=150000:break
    level4=final_level==4 and not stopped and records[-1]["summary"]["success_1s"]>=8 and records[-1]["summary"]["success_3s"]>=8; selected=SAC.load(best["checkpoint"],env=env);selected.save(model_dir/"policy")
    metadata={"training_kind":"TEACHER_BOUNDED_DELTA_SAC","parent_experiment":str(V21_METADATA),"teacher_max_delta":TEACHER_MAX_DELTA.tolist(),"action_validation":validation,"v21_v22_initial_displacement_comparison":comparison,"ab_diff":ab,"full_state_replay_verification":replay,"sac_config":SAC_CONFIG,"new_actor_critic":True,"parent_weights_reused":False,"new_replay_buffer":True,"snapshot_bank":str(BANK_PATH),"snapshot_count":549,"demo_transition_count":len(demos),"demo_conversion_validated":True,"online_transition_count":total,"level_progression":records,"selected_checkpoint":best,"final_level":final_level,"level4_passed":level4,"lift_only_validation":[],"composed_evaluation":[],"final_test":[],"policy_path":str(model_dir/"policy.zip")};(model_dir/"metadata.json").write_text(json.dumps(jsonable(metadata),ensure_ascii=False,indent=2),encoding="utf-8");(log_dir/"summary.json").write_text(json.dumps(jsonable(metadata),ensure_ascii=False,indent=2),encoding="utf-8");env.close();print(json.dumps({"model":str(model_dir),"logs":str(log_dir),"selected":best["checkpoint"],"final_level":final_level,"level4_passed":level4,"online_steps":total},indent=2))


if __name__=="__main__":main()
