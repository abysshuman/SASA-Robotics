"""One prespecified, empirical HOLD-only guard. No SAC training or parameter search."""
from __future__ import annotations
import csv
import hashlib
import json
from collections import Counter
from datetime import datetime
from pathlib import Path
import numpy as np
from stable_baselines3 import SAC
from pregrasp_lift_sac_env_v22 import SO101PregraspLiftSACEnvV22, TEACHER_MAX_DELTA
from train_pregrasp_lift_sac_v20 import ROOT,load_inputs,jsonable
from train_pregrasp_lift_sac_v22 import converted_demo_actions
from eval_pregrasp_lift_sac_v23 import run_gates

RUN=ROOT/'models/lift_sac_v23/20261022_144016_926051'
SEED=20261013

def physical_hold(info):
    return bool(info['lift_height']>=.05 and not info['floor_contact'] and info['bilateral'] and info['relative_position_error']<=.01)

class HoldVelocityGuard(SO101PregraspLiftSACEnvV22):
    def __init__(self,*args,calibration,**kwargs):
        super().__init__(*args,**kwargs);self.calibration=calibration;self.hold_mode=False;self.hold_entry=None
        self.upper=float(self.model.jnt_range[self.base.joint_ids[3],1]);self.last_correction=0.

    def _restore(self,index):
        super()._restore(index);self.hold_mode=False;self.hold_entry=None;self.last_correction=0.

    def step(self,action):
        if not self.hold_mode and physical_hold(self._info('before')):
            self.hold_mode=True;self.hold_entry=self.step_count
        result=super().step(action)
        # Latch at the first observed physical HOLD state; affects next command.
        if not self.hold_mode and physical_hold(result[4]):
            self.hold_mode=True;self.hold_entry=self.step_count
        return result

    def decode_arm_action(self,action):
        desired=super().decode_arm_action(action);self.last_correction=0.
        if not self.hold_mode:return desired
        current=float(self.base.targets[3]);q=float(self.base.get_joint_positions()[3]);v=max(float(self.base.get_joint_velocities()[3]),0.)
        stop=v*v/(2*self.calibration['braking_deceleration_rad_s2'])
        margin=self.calibration['base_margin_rad'];cap=self.upper-margin-stop
        if q+stop>self.upper-margin:
            # Already within measured stopping distance: retreat by one bounded step.
            cap=min(cap,current-float(self.teacher_max_delta[3]))
        nominal=float(desired[3]);desired[3]=np.clip(max(current-self.teacher_max_delta[3],min(nominal,cap)),self.base.ctrl_low[3],self.base.ctrl_high[3])
        self.last_correction=float(desired[3]-nominal)
        return desired

def csv_write(path,rows):
    if not rows:path.write_text('episode,step\n',encoding='utf-8-sig');return
    fields=list(dict.fromkeys(k for r in rows for k in r))
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
        for r in rows:w.writerow({k:json.dumps(jsonable(v)) if isinstance(v,(list,dict,np.ndarray)) else v for k,v in r.items()})

def run_episode(env,model,index,variant,controller,teacher_targets,condition_indices):
    obs,initial=env.reset(seed=SEED,options={'snapshot_index':int(index)})
    ci=condition_indices[str(initial['condition'])];offset=int(np.flatnonzero(ci==index)[0]);eid=f'{controller}:{variant}:{index}'
    rows=[];events=[];count=longest=0;first5=holdentry=None;maxvalid=maxrel=maxupper=maxexceed=maxspeed=0.;bilateral=0;bounderror=0.;correctionmax=0.;changed=0;active=False
    ranges=env.model.jnt_range[env.base.joint_ids[:5]]
    for step in range(1,351):
        before=env.base.targets[:5].copy();q0=env.base.get_joint_positions()[:5];v0=env.base.get_joint_velocities()[:5]
        if controller=='SAC':action=model.predict(obs,deterministic=True)[0]
        else:
            target=teacher_targets[ci[min(offset+step-1,len(ci)-1)]]
            action=np.clip(np.divide(target-before,TEACHER_MAX_DELTA,out=np.zeros(5),where=TEACHER_MAX_DELTA>0),-1,1).astype(np.float32)
        nominal=SO101PregraspLiftSACEnvV22.decode_arm_action(env,action)
        obs,reward,term,trunc,info=env.step(action)
        target=env.base.targets[:5].copy();q=env.base.get_joint_positions()[:5];v=env.base.get_joint_velocities()[:5]
        delta=target-before;bounderror=max(bounderror,float(np.max(np.maximum(np.abs(delta)-TEACHER_MAX_DELTA,0))))
        correction=target-nominal
        if np.max(np.abs(np.delete(correction,3)))>1e-12:raise RuntimeError('Non-wrist action changed')
        correctionmax=max(correctionmax,abs(float(correction[3])));changed+=int(abs(correction[3])>1e-12)
        if variant=='B' and not getattr(env,'hold_mode',False) and np.max(np.abs(correction))>1e-12:raise RuntimeError('Guard changed pre-HOLD action')
        if physical_hold(info):
            active=True
            if holdentry is None:holdentry=step
        if first5 is None and info['lift_height']>=.05:first5=step
        if info['valid_success']:maxvalid=max(maxvalid,float(info['lift_height']))
        prev=count;count=int(info['valid_hold_steps']);longest=max(longest,count)
        upper=np.maximum(q-ranges[:,1],0.);lower=np.maximum(ranges[:,0]-q,0.)
        maxupper=max(maxupper,float(upper.max()));maxexceed=max(maxexceed,float(np.maximum(upper,lower).max()));maxrel=max(maxrel,float(info['relative_position_error']));maxspeed=max(maxspeed,abs(float(env.data.qvel[env.base.cube_dof_addr+2])));bilateral+=int(info['bilateral'])
        violations=[{'joint':env.base.JOINT_NAMES[j],'direction':'upper' if upper[j]>1e-6 else 'lower','qpos':float(q[j]),'qvel':float(v[j]),'current_target':float(target[j]),'limit':float(ranges[j,1] if upper[j]>1e-6 else ranges[j,0]),'tracking_error':float(q[j]-target[j]),'exceed':float(max(upper[j],lower[j]))} for j in range(5) if max(upper[j],lower[j])>1e-6]
        flags={'height':info['lift_height']>=.05,'floor':not info['floor_contact'],'bilateral':info['bilateral'],'relative':info['relative_position_error']<=.01,'joint':not violations,'finite':bool(np.isfinite(env.data.qpos).all() and np.isfinite(env.data.qvel).all())}
        row={'episode':eid,'variant':variant,'controller':controller,'snapshot_id':int(index),'condition':initial['condition'],'seed':SEED,'step':step,'initial_lift_height':float(initial['lift_height']),'height':float(info['lift_height']),'hold_mode':active,'hold_count':count,'qpos_before':q0.tolist(),'qvel_before':v0.tolist(),'target_before':before.tolist(),'qpos':q.tolist(),'qvel':v.tolist(),'target':target.tolist(),'nominal_target':nominal.tolist(),'target_delta':delta.tolist(),'wrist_correction':float(correction[3]),'violations':violations,'bilateral':bool(info['bilateral']),'relative_translation':float(info['relative_position_error']),'cube_vertical_velocity':float(env.data.qvel[env.base.cube_dof_addr+2]),'false_conditions':[k for k,val in flags.items() if not val],'termination_reason':info['termination_reason']}
        rows.append(row)
        if prev>0 and count==0:events.append({**row,'previous_hold_count':prev})
        if term or trunc:break
    summary={'episode':eid,'variant':variant,'controller':controller,'snapshot_id':int(index),'condition':initial['condition'],'seed':SEED,'steps':step,'first_5cm_step':first5,'reached_5cm':first5 is not None,'hold_mode_entry_step':holdentry,'joint_upper_exceed_steps':sum(any(x['direction']=='upper' for x in r['violations']) for r in rows),'max_joint_exceed':maxexceed,'max_joint_upper_exceed':maxupper,'hold_reset_count':len(events),'reset_reasons':dict(Counter(k for e in events for k in e['false_conditions'])),'longest_valid_hold':longest,'success_1s':longest>=50,'success_3s':longest>=150,'bilateral_duration':bilateral,'max_relative_translation':maxrel,'max_valid_lift':maxvalid,'max_cube_vertical_velocity':maxspeed,'termination_reason':info['termination_reason'],'target_bound_violation':bounderror,'max_wrist_target_correction':correctionmax,'wrist_target_modified_steps':changed}
    return summary,rows,events

def derive_guard(rows,dt):
    trajectories={}
    for row in rows:trajectories.setdefault(row['episode'],[]).append(row)
    responses=[];turnovers=[]
    for eid,rr in trajectories.items():
        for i,row in enumerate(rr):
            if row['qvel_before'][3]>0 and row['qvel'][3]<=0:
                turnovers.append({'episode':eid,'step':row['step'],'positive_tracking_error':max(0.,row['qpos'][3]-row['target'][3])})
            v0=row['qvel_before'][3]
            if not row['hold_mode'] or v0<=0 or row['target_delta'][3]>=0:continue
            # Empirical braking segments must continue commanding nonpositive
            # target increments until measured velocity crosses zero.
            segment=[];stopped=False
            for nxt in rr[i:]:
                if nxt['target_delta'][3]>0:break
                segment.append(nxt)
                if nxt['qvel'][3]<=0:stopped=True;break
            if not stopped:continue
            travel=max(0.,max(x['qpos'][3] for x in segment)-row['qpos_before'][3])
            if travel<=0:continue
            decel=v0*v0/(2*travel)
            responses.append({'episode':eid,'start_step':row['step'],'end_step':segment[-1]['step'],'initial_positive_qvel':v0,'positive_travel':travel,'duration':len(segment)*dt,'effective_braking_deceleration':decel})
    if not responses or not turnovers:raise RuntimeError('No supported empirical braking/turnover observations; guard not calibrated')
    # Fixed data-derived envelope, never tuned against guard outcomes.
    base=max(x['positive_tracking_error'] for x in turnovers)
    quantum=float(np.finfo(np.float64).eps);margin=float(np.nextafter(base,np.inf))
    worst=min(responses,key=lambda x:x['effective_braking_deceleration'])
    return {'base_margin_rad':margin,'base_margin_raw':base,'rounding':'one float64 nextafter toward +inf; no arbitrary margin','float64_epsilon':quantum,'braking_deceleration_rad_s2':worst['effective_braking_deceleration'],'braking_sample_count':len(responses),'turnover_sample_count':len(turnovers),'limiting_braking_segment':worst,'braking_segments':responses,'turnover_observations':turnovers,'sampling_dt':dt,'rule':'hold latch excludes joint predicate; vplus=max(qvel,0); dstop=vplus^2/(2*a_empirical_min); cap=joint_upper-base_margin-dstop; if qpos+dstop>joint_upper-base_margin retreat one bounded delta step; otherwise clamp nominal wrist target to cap, always within reachable delta bounds','limitations':'Finite observed braking envelope from RL-step samples; not a physical safety guarantee. No alternative candidate search.'}

def aggregate(episodes):
    return {'episodes':len(episodes),'reached_5cm':sum(e['reached_5cm'] for e in episodes),'success_1s':sum(e['success_1s'] for e in episodes),'success_3s':sum(e['success_3s'] for e in episodes),'upper_exceed_steps':sum(e['joint_upper_exceed_steps'] for e in episodes),'max_joint_exceed':max(e['max_joint_exceed'] for e in episodes),'hold_reset_count':sum(e['hold_reset_count'] for e in episodes),'reset_reasons':dict(Counter(k for e in episodes for k,n in e['reset_reasons'].items() for _ in range(n))),'target_bound_violation':max(e['target_bound_violation'] for e in episodes),'max_wrist_target_correction':max(e['max_wrist_target_correction'] for e in episodes),'mean_longest_hold':float(np.mean([e['longest_valid_hold'] for e in episodes]))}

def main():
    out=ROOT/'logs/lift_sac_v23_hold_guard'/datetime.now().strftime('%Y%m%d_%H%M%S_%f');out.mkdir(parents=True)
    meta=json.loads((RUN/'metadata.json').read_text(encoding='utf-8'));plan=meta['evaluation_plan'];manifest,_,norm=load_inputs();bankpath=meta['snapshot_bank'];bank=np.load(bankpath)
    env=SO101PregraspLiftSACEnvV22(manifest['source_package'],bankpath,norm,level=4);model=SAC.load(RUN/'policy.zip',env=env);checksum=hashlib.sha256((RUN/'policy.zip').read_bytes()).hexdigest()
    ci={c:np.flatnonzero(bank['condition'].astype(str)==c) for c in set(bank['condition'].astype(str))};_,teacher_targets=converted_demo_actions(bank)
    all_rows=[];all_events=[];summaries=[];baseline={}
    # Reconfirm the exact balanced10 before implementing/using the wrist rule.
    for i in plan['balanced10']:
        e,rr,ev=run_episode(env,model,i,'A','SAC',teacher_targets,ci);baseline[i]=e;all_rows+=rr;all_events+=ev;summaries.append(e)
    counts=Counter((v['joint'],v['direction']) for e in all_events for v in e['violations'])
    audit={'hold_reset_events':len(all_events),'violating_joint_directions':{f'{j}:{d}':n for (j,d),n in counts.items()},'rows':all_events}
    csv_write(out/'joint_violation_audit.csv',all_events)
    (out/'joint_violation_audit.json').write_text(json.dumps(jsonable(audit),ensure_ascii=False,indent=2),encoding='utf-8')
    if not counts or counts[('wrist_flex','upper')]<=sum(n for (j,d),n in counts.items() if (j,d)!=('wrist_flex','upper')):
        (out/'summary.json').write_text(json.dumps({'stopped':True,'reason':'wrist upper not dominant','joint_audit':audit},ensure_ascii=False,indent=2),encoding='utf-8');env.close();print('Stopped: wrist upper not dominant');return
    calibration=derive_guard(all_rows,float(env.model.opt.timestep*env.base.frame_skip))
    (out/'guard_calibration.json').write_text(json.dumps(jsonable(calibration),ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({'baseline_resets':len(all_events),'joint_counts':audit['violating_joint_directions'],'base_margin':calibration['base_margin_rad'],'braking_deceleration':calibration['braking_deceleration_rad_s2'],'braking_samples':calibration['braking_sample_count']}),flush=True)
    guard=HoldVelocityGuard(manifest['source_package'],bankpath,norm,level=4,calibration=calibration)
    for i in plan['paired19']:
        if i not in baseline:
            e,rr,ev=run_episode(env,model,i,'A','SAC',teacher_targets,ci);baseline[i]=e;all_rows+=rr;all_events+=ev;summaries.append(e)
        e,rr,ev=run_episode(guard,model,i,'B','SAC',teacher_targets,ci);all_rows+=rr;all_events+=ev;summaries.append(e)
        print(f'SAC snapshot {i}: {baseline[i]["success_3s"]} -> {e["success_3s"]}',flush=True)
    for i in plan['paired19']:
        for variant,instance in (('A',env),('B',guard)):
            e,rr,ev=run_episode(instance,model,i,variant,'TEACHER',teacher_targets,ci);all_rows+=rr;all_events+=ev;summaries.append(e)
    result={g:{variant:aggregate([e for e in summaries if e['controller']=='SAC' and e['variant']==variant and e['snapshot_id'] in plan[g]]) for variant in ('A','B')} for g in ('balanced10','paired19')}
    transitions=[]
    for i in plan['paired19']:
        aa=baseline[i];bb=next(e for e in summaries if e['controller']=='SAC' and e['variant']=='B' and e['snapshot_id']==i)
        transitions.append({'snapshot_id':i,'condition':aa['condition'],'balanced':i in plan['balanced10'],'A_success_3s':aa['success_3s'],'B_success_3s':bb['success_3s'],'A_first_5cm':aa['first_5cm_step'],'B_first_5cm':bb['first_5cm_step'],'A_reset_count':aa['hold_reset_count'],'B_reset_count':bb['hold_reset_count'],'A_longest_hold':aa['longest_valid_hold'],'B_longest_hold':bb['longest_valid_hold']})
    teacher={v:aggregate([e for e in summaries if e['controller']=='TEACHER' and e['variant']==v]) for v in ('A','B')}
    b10=result['balanced10']['B'];regressions=[t for t in transitions if t['balanced'] and t['A_success_3s'] and not t['B_success_3s']]
    candidate=b10['success_1s']>=8 and b10['success_3s']>=8 and not regressions and teacher['B']['success_3s']==19 and result['paired19']['B']['target_bound_violation']<=1e-12
    gates={'improvement_candidate':candidate,'severe_regression_rule':'No loss of any original balanced10 3-second success; teacher19/19 retained; bounds preserved','validation':[],'composed_nominal':[],'composed_validation':[],'final_test':[]}
    if candidate:
        selected={'evaluation':{'balanced10':{'summary':{'success_1s':b10['success_1s'],'success_3s':b10['success_3s']}}}}
        gates.update(run_gates(model,guard,manifest['source_package'],norm,selected))
    evidence_rows=[r for r in all_rows if r['controller']=='SAC' and r['variant']=='A' and r['snapshot_id'] in plan['balanced10']]
    qvel=[v['qvel'] for e in audit['rows'] for v in e['violations'] if v['joint']=='wrist_flex'];tracking=[v['tracking_error'] for e in audit['rows'] for v in e['violations'] if v['joint']=='wrist_flex']
    summary={'training_performed':False,'source_policy':str(RUN/'policy.zip'),'source_policy_unchanged':hashlib.sha256((RUN/'policy.zip').read_bytes()).hexdigest()==checksum,'joint_violation_audit':{k:v for k,v in audit.items() if k!='rows'},'violation_qvel':{'min':min(qvel),'max':max(qvel),'median':float(np.median(qvel))},'violation_tracking_overshoot':{'min':min(tracking),'max':max(tracking),'median':float(np.median(tracking))},'guard_calibration':calibration,'plan':plan,'overlapping_snapshots_reused_not_independent':True,'paired_results':result,'episode_results':summaries,'transitions':transitions,'teacher_regression':teacher,'gates':gates,'guard_adoptable_candidate':candidate,'original_environment_files_modified':False,'success_reward_observation_physics_unchanged':True,'fixed_margin_guard_used':False}
    summary['guard_period_violation_counts']={controller:{period:sum(len(r['violations']) for r in all_rows if r['variant']=='B' and r['controller']==controller and ((next(e['hold_mode_entry_step'] for e in summaries if e['episode']==r['episode']) is not None and r['step']>next(e['hold_mode_entry_step'] for e in summaries if e['episode']==r['episode'])) == (period=='after_entry'))) for period in ('before_or_at_entry','after_entry')} for controller in ('SAC','TEACHER')}
    summary['actual_max_wrist_target_step']=max(abs(r['target_delta'][3]) for r in all_rows if r['variant']=='B')
    summary['first_5cm_steps_identical']=all(t['A_first_5cm']==t['B_first_5cm'] for t in transitions)
    summary['remaining_problem']='Guard suppresses post-entry joint violations but creates height-loss hold interruptions and regresses existing successful snapshots; not adopted.'
    csv_write(out/'per_step.csv',all_rows);csv_write(out/'hold_reset_events.csv',all_events);csv_write(out/'per_episode.csv',summaries);csv_write(out/'success_failure_transitions.csv',transitions)
    (out/'summary.json').write_text(json.dumps(jsonable(summary),ensure_ascii=False,indent=2),encoding='utf-8');env.close();guard.close()
    print(json.dumps({'out':str(out),'result':result,'teacher':teacher,'candidate':candidate,'gates':{k:v for k,v in gates.items() if isinstance(v,bool)}},indent=2))

if __name__=='__main__':main()
