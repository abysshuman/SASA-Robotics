"""Fixed train-snapshot V23 evaluation and strictly gated held-out evaluation."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
from collections import Counter
import mujoco
import numpy as np
import torch
from stable_baselines3 import SAC
from pregrasp_bc_env_v13_absolute import SO101PregraspBCEnvV13Absolute
from pregrasp_lift_sac_env_v22 import SO101PregraspLiftSACEnvV22
from pregrasp_recurrent_policy_v18 import RecurrentImitationActor
from train_pregrasp_lift_sac_v20 import ROOT, TRAIN, VALIDATION, TEST, load_inputs, jsonable

SEED=20261013
AUDIT=ROOT/'logs/lift_sac_v22_level4_audit/20261022_141244_690341/audit.json'

def evaluation_plan():
    old=json.loads(AUDIT.read_text(encoding='utf-8'))
    return {'seed':SEED,'balanced10':old['evaluation_groups']['B_balanced'],
            'paired19':[e['snapshot_id'] for e in old['episodes'] if e['controller']=='TEACHER'],
            'source_audit':str(AUDIT),'teacher_actions_during_policy_evaluation':False}

def rollout(model,env,index=None,condition=None,reset=True):
    if reset:
        obs,initial=env.reset(seed=SEED,options={'snapshot_index':int(index)})
    else:obs=env._observation();initial=env._info('start')
    condition=condition or initial['condition'];count=longest=0;first5=firstvalid=None
    maxheight=float(initial['lift_height']);maxvalid=0.;maxrel=0.;maxwrist=0.;maxjoint=0.;maxvz=0.;bilateral=0
    rewards=[];reset_events=[];start=env.base.targets[:5].copy()
    wrist_upper=float(env.model.jnt_range[env.base.joint_ids[3],1]);wrist_lower=float(env.model.jnt_range[env.base.joint_ids[3],0])
    for step in range(1,351):
        action=model.predict(obs,deterministic=True)[0]
        obs,reward,term,trunc,info=env.step(action);rewards.append(float(reward))
        flags={'height':info['lift_height']>=.05,'floor':not info['floor_contact'],'bilateral':info['bilateral'],'relative':info['relative_position_error']<=.01,'joint':info['joint_limit_violation']<=1e-6,'finite':bool(np.isfinite(env.data.qpos).all() and np.isfinite(env.data.qvel).all())}
        valid=all(flags.values());prev=count;count=count+1 if valid else 0;longest=max(longest,count)
        if count!=info['valid_hold_steps']:raise RuntimeError('Success counter mismatch')
        if first5 is None and flags['height']:first5=step
        if firstvalid is None and valid:firstvalid=step
        if prev and not count:reset_events.append({'step':step,'previous_hold_count':prev,'false_conditions':[k for k,v in flags.items() if not v],'lift_height':float(info['lift_height']),'relative_translation':float(info['relative_position_error']),'joint_exceed':float(info['joint_limit_violation'])})
        q=env.base.get_joint_positions();maxheight=max(maxheight,float(info['lift_height']));maxvalid=max(maxvalid,float(info['lift_height']) if valid else 0.);maxrel=max(maxrel,float(info['relative_position_error']));maxjoint=max(maxjoint,float(info['joint_limit_violation']));maxwrist=max(maxwrist,float(max(q[3]-wrist_upper,wrist_lower-q[3],0.)));maxvz=max(maxvz,abs(float(env.data.qvel[env.base.cube_dof_addr+2])));bilateral+=int(info['bilateral'])
        if term or trunc:break
    return jsonable({'snapshot_id':index,'condition':condition,'seed':SEED,'initial_lift_height':float(initial['lift_height']),'steps':step,'first_5cm_step':first5,'first_valid_step':firstvalid,'never_reached_5cm':first5 is None,'reached_5cm_by_200':first5 is not None and first5<=200,'maximum_raw_lift':maxheight,'maximum_valid_lift':maxvalid,'maximum_relative_translation':maxrel,'maximum_joint_exceed':maxjoint,'maximum_wrist_exceed':maxwrist,'maximum_abs_cube_vertical_velocity':maxvz,'bilateral_duration':bilateral,'longest_valid_hold':longest,'hold_reset_count':len(reset_events),'hold_reset_events':reset_events,'reset_reasons':dict(Counter(k for e in reset_events for k in e['false_conditions'])),'success_1s':longest>=50,'success_3s':longest>=150,'termination_reason':info['termination_reason'],'reward_components':info['reward_components'],'undiscounted_return':sum(rewards),'discounted_return':sum(.99**i*r for i,r in enumerate(rewards)),'target_displacement':(env.base.targets[:5]-start).tolist(), 'failure_classification':{'A_initial_lift_insufficient':first5 is None,'B_height_loss_after_lift':any('height' in e['false_conditions'] for e in reset_events),'C_wrist_joint_interruptions':any('joint' in e['false_conditions'] for e in reset_events)}})

def aggregate(episodes):
    reached=[e['first_valid_step'] for e in episodes if e['first_valid_step'] is not None]
    return {'episodes':len(episodes),'reached_5cm':sum(not e['never_reached_5cm'] for e in episodes),'reached_5cm_by_200':sum(e['reached_5cm_by_200'] for e in episodes),'success_1s':sum(e['success_1s'] for e in episodes),'success_3s':sum(e['success_3s'] for e in episodes),'mean_first_valid_among_reached':float(np.mean(reached)) if reached else None,'mean_longest_valid_hold':float(np.mean([e['longest_valid_hold'] for e in episodes])),'max_wrist_exceed':max(e['maximum_wrist_exceed'] for e in episodes),'max_valid_lift':max(e['maximum_valid_lift'] for e in episodes),'mean_bilateral_duration':float(np.mean([e['bilateral_duration'] for e in episodes])),'mean_max_relative_translation':float(np.mean([e['maximum_relative_translation'] for e in episodes])),'reset_reasons':dict(Counter(k for e in episodes for k,n in e['reset_reasons'].items() for _ in range(n))),'termination_reasons':dict(Counter(e['termination_reason'] for e in episodes))}

def evaluate_fixed(model,env,plan):
    # Balanced10 is a subset of paired19. Reuse identical deterministic runs.
    all_results={i:rollout(model,env,index=i) for i in plan['paired19']}
    balanced=[all_results[i] for i in plan['balanced10']];paired=[all_results[i] for i in plan['paired19']]
    return {'balanced10':{'summary':aggregate(balanced),'episodes':balanced},'paired19':{'summary':aggregate(paired),'episodes':paired}}

def selection_key(record):
    s=record['evaluation']['balanced10']['summary']
    return (s['success_3s'],s['success_1s'],s['reached_5cm'],s['mean_longest_valid_hold'],-s['max_wrist_exceed'])

def finalize_analysis(run):
    """Summarize the completed experiment without running more learning/evaluation."""
    run=Path(run);path=run/'metadata.json';meta=json.loads(path.read_text(encoding='utf-8'))
    sampling=[]
    for phase in (1,2,3):
        rr=[r for r in meta['snapshot_sampling'] if r['phase']==phase]
        heights=[r['initial_lift_height'] for r in rr];counts=Counter(r['condition'] for r in rr)
        sampling.append({'phase':phase,'nominal_online_steps':10000 if phase<3 else 20000,'resets':len(rr),'condition_counts':dict(counts),'condition_fractions':{c:counts[c]/len(rr) if rr else 0 for c in TRAIN},'snapshot_counts':dict(Counter(str(r['snapshot_id']) for r in rr)),'height_min':min(heights) if heights else None,'height_max':max(heights) if heights else None,'height_mean':float(np.mean(heights)) if heights else None})
    meta['phase_sampling_summary']=sampling
    baseline=meta['checkpoint_evaluations'][0]['evaluation'];chosen=meta['selected_checkpoint']['evaluation']
    meta['selected_vs_parent']={g:{'parent':baseline[g]['summary'],'selected':chosen[g]['summary'],'success_to_failure_snapshot_ids':[x['snapshot_id'] for x in baseline[g]['episodes'] if x['success_3s'] and not next(e['success_3s'] for e in chosen[g]['episodes'] if e['snapshot_id']==x['snapshot_id'])], 'failure_to_success_snapshot_ids':[x['snapshot_id'] for x in baseline[g]['episodes'] if not x['success_3s'] and next(e['success_3s'] for e in chosen[g]['episodes'] if e['snapshot_id']==x['snapshot_id'])]} for g in ('balanced10','paired19')}
    gates=meta['gates']
    if gates.get('composed_validation') and sum(e['success_3s'] for e in gates['composed_validation'])>=4:case='A'
    elif gates.get('validation_passed'):case='B'
    elif max(r['evaluation']['balanced10']['summary']['reached_5cm'] for r in meta['checkpoint_evaluations'])>baseline['balanced10']['summary']['reached_5cm']:case='C'
    else:case='D'
    meta['case']=case;meta['fixed_pregrasp_complete']=case=='A'
    meta['case_scope_note']='Case C denotes improved early-lift reach in this experiment but failure of the full 3-second gate; report selected-model reach separately because model selection prioritizes hold success.'
    for destination in (path,ROOT/'logs/lift_sac_v23'/run.name/'summary.json'):
        destination.write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf-8')
    return {'case':case,'selected_step':meta['selected_checkpoint']['additional_online_steps'],'sampling':sampling,'selected_summary':chosen['balanced10']['summary']}

def install_live_state(env,base,reference,condition):
    """Full physical handoff only; no teacher state substitution in composed mode."""
    env.reset(options={'snapshot_index':int(np.flatnonzero(env.bank['level']==4)[0])})
    mujoco.mj_copyData(env.data,env.model,base.data)
    env.base.targets=base.targets.copy();env.base.gripper_command=base.gripper_command
    env.base.bilateral_contact_streak=base.bilateral_contact_streak
    env.base.initial_cube_z=base.initial_cube_z;env.base.step_count=0
    env.condition=condition;env.snapshot_index=-1
    env.reference_position=reference[0].copy();env.reference_rotation=reference[1].copy()
    env.previous_lift=float(env.base.get_info()['lift_height']);env.maximum_lift=env.previous_lift
    env.start_targets=base.targets[:5].copy()

def validation_reset(package,condition,data,manifest):
    # Held-out condition is touched only after the training gate. Replay CLOSE
    # solely to create the evaluation's initial state, never a SAC action.
    base=SO101PregraspBCEnvV13Absolute(package,condition=condition)
    base.reset(options={'condition':condition});reference=None;bilateral_streak=0
    ix=np.flatnonzero(data['conditions'].astype(str)==condition)
    for index in ix:
        before=base.get_info();bilateral=before['fixed_contact'] and before['moving_contact']
        bilateral_streak=bilateral_streak+1 if bilateral else 0
        if reference is None and bilateral_streak>=5:reference=base.hand_relative_cube_pose()
        if str(data['phases'][index])=='LIFT':break
        base.step(data['actions'][index])
    if reference is None or not all(base.contact_flags()):raise RuntimeError('Invalid held-out grasp reset')
    return base,reference

def composed_once(model,env,package,norm,condition,actor):
    base=SO101PregraspBCEnvV13Absolute(package,condition=condition)
    obs,_=base.reset(options={'condition':condition});hidden=None;streak=0;ready=None
    for step in range(1,401):
        with torch.no_grad():action,hidden=actor.step(torch.as_tensor(norm.apply(obs))[None,:],hidden)
        obs,_,_,_,info=base.step(action[0].numpy())
        good=info['gripper_command']=='CLOSE' and abs(info['gripper_target']-base.GRIPPER_CLOSED)<=1e-9 and info['fixed_contact'] and info['moving_contact'] and abs(info['gripper_qvel'])<=.05
        streak=streak+1 if good else 0
        if streak>=5:ready=step;break
    if ready is None:
        base.close();return {'condition':condition,'success_1s':False,'success_3s':False,'grasp_ready_step':None,'switch_step':None,'termination_reason':'grasp_ready_not_acquired'}
    install_live_state(env,base,base.hand_relative_cube_pose(),condition)
    result=rollout(model,env,condition=condition,reset=False);result.update({'grasp_ready_step':ready,'switch_step':ready,'physical_handoff_max_error':float(np.max(np.abs(env.start_targets-base.targets[:5]))),'teacher_actions_used':False})
    base.close();return result

def run_gates(model,env,package,norm,selected):
    gates={'train_passed':False,'validation':[],'validation_passed':False,'composed_nominal':[],'composed_validation':[],'final_test':[]}
    s=selected['evaluation']['balanced10']['summary'];gates['train_passed']=s['success_1s']>=8 and s['success_3s']>=8
    if not gates['train_passed']:return gates
    manifest,data,_=load_inputs()
    base,ref=validation_reset(package,VALIDATION,data,manifest)
    for _ in range(10):
        install_live_state(env,base,ref,VALIDATION);gates['validation'].append(rollout(model,env,condition=VALIDATION,reset=False))
    base.close();gates['validation_passed']=sum(e['success_1s'] for e in gates['validation'])>=8 and sum(e['success_3s'] for e in gates['validation'])>=8
    if not gates['validation_passed']:return gates
    actor=RecurrentImitationActor();actor.load_state_dict(torch.load(ROOT/'models/lift_v18_recurrent/20261013_220319_171888/policy.pt',map_location='cpu',weights_only=True)['state_dict']);actor.eval()
    gates['composed_nominal']=[composed_once(model,env,package,norm,'nominal',actor) for _ in range(5)]
    if sum(e['success_3s'] for e in gates['composed_nominal'])<4:return gates
    gates['composed_validation']=[composed_once(model,env,package,norm,VALIDATION,actor) for _ in range(5)]
    if sum(e['success_3s'] for e in gates['composed_validation'])<4:return gates
    gates['final_test']=[composed_once(model,env,package,norm,c,actor) for c in TEST]
    return gates

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);parser.add_argument('--checkpoint',type=Path);args=parser.parse_args()
    meta=json.loads((args.run/'metadata.json').read_text(encoding='utf-8'));manifest,_,norm=load_inputs()
    env=SO101PregraspLiftSACEnvV22(manifest['source_package'],meta['snapshot_bank'],norm,level=4)
    model=SAC.load(args.checkpoint or meta['policy_path'],env=env)
    result=evaluate_fixed(model,env,meta['evaluation_plan']);out=ROOT/'logs/lift_sac_v23'/args.run.name/'reevaluation.json'
    out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');env.close();print(json.dumps(result['balanced10']['summary'],indent=2))

if __name__=='__main__':main()
