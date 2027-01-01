"""Fixed-guard V24 evaluation. No tuning and no policy-evaluation teacher fallback."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import numpy as np
from stable_baselines3 import SAC
from eval_v23_hold_velocity_guard_ab import HoldVelocityGuard, run_episode, aggregate, csv_write
from eval_pregrasp_lift_sac_v23 import evaluation_plan
from train_pregrasp_lift_sac_v20 import ROOT, load_inputs, jsonable
from train_pregrasp_lift_sac_v22 import converted_demo_actions

PARENT = ROOT/'models/lift_sac_v23/20261022_144016_926051/policy.zip'
GUARD_RUN = ROOT/'logs/lift_sac_v23_hold_guard/20261022_165428_858101'
SEED = 20261013


def guard_inputs():
    calibration = json.loads((GUARD_RUN/'guard_calibration.json').read_text(encoding='utf-8'))
    baseline = json.loads((GUARD_RUN/'summary.json').read_text(encoding='utf-8'))
    # Never derive/re-fit these parameters in V24.
    assert calibration['base_margin_rad'] == 0.0011680496717296764
    assert calibration['braking_deceleration_rad_s2'] == 0.015593978030406368
    return calibration, baseline


def episode(env, model, index, controller='SAC', transitions=None):
    """Reuse the prior evaluator verbatim, optionally capturing real replay transitions."""
    ci = {c: np.flatnonzero(env.bank['condition'].astype(str) == c)
          for c in set(env.bank['condition'].astype(str))}
    _, targets = converted_demo_actions(env.bank)
    original = env.step
    previous = [None]
    if transitions is not None:
        original_reset = env.reset

        def capture_reset(*args, **kwargs):
            obs, info = original_reset(*args, **kwargs)
            previous[0] = obs.copy()
            return obs, info

        def capture_step(action):
            nxt, reward, term, trunc, info = original(action)
            replay_info = dict(info)
            replay_info['TimeLimit.truncated'] = bool(trunc and not term)
            transitions.append((previous[0].copy(), nxt.copy(), action.copy(),
                                float(reward), bool(term or trunc), replay_info))
            previous[0] = nxt.copy()
            return nxt, reward, term, trunc, info

        env.reset = capture_reset
        env.step = capture_step
    try:
        result, rows, events = run_episode(env, model, index, 'B', controller, targets, ci)
    finally:
        if transitions is not None:
            del env.step
            del env.reset
    valid_steps = [r['step'] for r in rows if r['hold_count'] > 0]
    result['first_valid_step'] = valid_steps[0] if valid_steps else None
    result['height_exit_count'] = sum('height' in e['false_conditions'] for e in events)
    heights = [rows[0]['initial_lift_height']] + [r['height'] for r in rows]
    result['height_threshold_exit_count'] = sum(a >= .05 and b < .05 for a, b in zip(heights, heights[1:]))
    result['wrist_exceed_steps'] = sum(any(v['joint'] == 'wrist_flex' for v in r['violations']) for r in rows)
    result['post_hold_joint_exceed_steps'] = sum(bool(r['violations']) for r in rows
        if result['hold_mode_entry_step'] is not None and r['step'] > result['hold_mode_entry_step'])
    result['joint_exceed_steps'] = sum(bool(r['violations']) for r in rows)
    result['maximum_raw_lift'] = max(r['height'] for r in rows)
    result['guard_correction_sum_rad'] = sum(abs(r['wrist_correction']) for r in rows)
    # Independently check strict success/counter logic; no tolerance relaxation.
    count = 0
    for row in rows:
        count = count + 1 if not row['false_conditions'] else 0
        if count != row['hold_count']:
            raise RuntimeError('Strict valid-hold counter mismatch')
    if result['success_3s'] != (result['termination_reason'] == 'success_3s'):
        raise RuntimeError('Success termination mismatch')
    return result, rows, events


def evaluate_fixed(model, env, plan=None, out=None):
    plan = plan or evaluation_plan()
    _, baseline = guard_inputs()
    originals = {t['snapshot_id']: t for t in baseline['transitions']}
    results = {}; rows = []; events = []
    for index in plan['paired19']:
        e, rr, ev = episode(env, model, index)
        results[index] = e; rows.extend(rr); events.extend(ev)
    result = {}
    for group in ('balanced10', 'paired19'):
        episodes = [results[i] for i in plan[group]]
        summary = aggregate(episodes)
        summary.update({
            'height_exit_count': sum(e['height_exit_count'] for e in episodes),
            'height_threshold_exit_count': sum(e['height_threshold_exit_count'] for e in episodes),
            'wrist_exceed_steps': sum(e['wrist_exceed_steps'] for e in episodes),
            'post_hold_joint_exceed_steps': sum(e['post_hold_joint_exceed_steps'] for e in episodes),
            'original_success_regressions': [i for i in plan[group]
                if originals[i]['A_success_3s'] and not results[i]['success_3s']],
            'guard_only_regression_recoveries': [i for i in plan[group]
                if originals[i]['A_success_3s'] and not originals[i]['B_success_3s'] and results[i]['success_3s']],
        })
        result[group] = {'summary': summary, 'episodes': episodes}
    if out is not None:
        out = Path(out); out.mkdir(parents=True, exist_ok=True)
        csv_write(out/'per_step.csv', rows)
        csv_write(out/'hold_reset_events.csv', events)
        csv_write(out/'per_episode.csv', list(results.values()))
        csv_write(out/'success_failure_transitions.csv', [dict(originals[i], V24_success_3s=results[i]['success_3s']) for i in plan['paired19']])
        (out/'evaluation.json').write_text(json.dumps(jsonable(result), indent=2), encoding='utf-8')
    return result


def selection_key(record):
    evaluation = record['evaluation']; b = evaluation['balanced10']['summary']; p = evaluation['paired19']['summary']
    return (b['success_3s'], p['success_3s'], -len(p['original_success_regressions']),
            b['success_1s'], b['reached_5cm'])


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--checkpoint', type=Path); args = parser.parse_args()
    meta = json.loads((args.run/'metadata.json').read_text(encoding='utf-8'))
    manifest, _, norm = load_inputs(); calibration, _ = guard_inputs()
    env = HoldVelocityGuard(manifest['source_package'], meta['snapshot_bank'], norm, level=4, calibration=calibration)
    try:
        model = SAC.load(args.checkpoint or meta['policy_path'], env=env)
        result = evaluate_fixed(model, env, out=ROOT/'logs/lift_sac_v24'/args.run.name/'reevaluation')
        print(json.dumps({g: result[g]['summary'] for g in result}, indent=2))
    finally:
        env.close()


if __name__ == '__main__':
    main()
