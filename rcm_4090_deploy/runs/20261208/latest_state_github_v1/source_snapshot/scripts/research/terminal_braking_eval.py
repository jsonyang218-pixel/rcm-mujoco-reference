"""Learned-only historical runtime adapters and independent trace scoring."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import sys
import time
import traceback

from scripts.research.terminal_braking_common import (
    ROOT, HOST, V5, OLD, RUNTIME, read, save, sha, record, resources, load_module)

def prepare(out, tier, arm):
    folder = out/tier/arm
    folder.mkdir(parents=True, exist_ok=False)
    source = HOST/('nearfield' if tier=='nearfield' else 'standard')/'high_speed_candidate'
    checkpoint = out/'training'/arm/'checkpoint.pth'
    # Historical standard smoke had only G00. Resolve all three authorized jobs
    # from the original frozen development plan rather than a one-job subset.
    plan = read((source/'frozen_plan.json') if tier=='nearfield' else
                ROOT/'runs/20261127/dit_v3_generalization_v1/frozen_plan.json')
    jobs = read(out/'experiment_card.json')['evaluation_jobs']
    plan['jobs'] = [j for j in plan['jobs'] if j['id'] in jobs]
    assert len(plan['jobs'])==len(jobs)
    if tier=='nearfield':
        plan['checkpoints']['near_dit_sha256'] = sha(checkpoint)
        for name in ('common.py','evaluate.py','surface.py','paper_adapter.py'):
            shutil.copy2(source/name,folder/name)
        (folder/'forks').mkdir()
        for job in jobs:
            shutil.copytree(source/'forks'/job,folder/'forks'/job)
    save(folder/'frozen_plan.json',plan)
    initial = read(ROOT/'runs/20261126/neural_paired_terminal_minifit_v1/experiment_card.json')
    save(folder/'experiment_card.json',dict(plan_sha256=sha(folder/'frozen_plan.json'),
        worker_timeout_s=1800, fingerprints=dict(near=dict(path=str(checkpoint),sha256=sha(checkpoint)),
        far=dict(path=initial['init_checkpoint'],sha256=initial['init_sha256']))))
    return folder,checkpoint

def run(out, tier, arm, job):
    import numpy as np
    os.environ.update(RUNTIME)
    out = Path(out).resolve()
    snapshot = resources()
    save(out/f'resources_{tier}_{arm}_{job}.json',snapshot)
    record(out,'evaluation_resource_preflight',dict(tier=tier,arm=arm,job=job,admitted=snapshot['admitted']))
    assert snapshot['admitted'], 'GPU/reproduction admission denied; no evaluation launched'
    folder=out/tier/arm
    if not folder.exists():
        folder,checkpoint=prepare(out,tier,arm)
    else:
        checkpoint=out/'training'/arm/'checkpoint.pth'
    assert sha(checkpoint)==read(folder/'experiment_card.json')['fingerprints']['near']['sha256']
    if tier=='nearfield':
        sys.path[:0]=[str(ROOT/'runs/20261128/nearfield_matched_surface_v2'),str(ROOT)]
        common=load_module('common',V5/'common.py')
        common.OUT=folder
        common.NEAR_CHECKPOINT=checkpoint
        common.acquire_resource_slot=lambda kind:None  # Parent admits a single sequential worker.
        common.record=lambda stage,result,folder=None:record(out,'runtime_'+stage,dict(tier=tier,arm=arm,job=job,evidence=result))
        ev=load_module('_terminal_matched_evaluate',HOST/'matched_evaluate_instrumented.py')
        ev.OUT=folder
        ev.NEAR_CHECKPOINT=checkpoint
        original_make=ev.make_policy
        def checked_make(method,seed):
            evaluator,agent=original_make(method,seed)
            assert evaluator.fine_evaluator is None and not evaluator.guided_oct
            assert evaluator.n_action_execute_steps==1 and evaluator.n_obs_steps==2
            return evaluator,agent
        ev.make_policy=checked_make
        ev.run_episode('dit',job)
        task=folder/'dit/tasks'/job
    else:
        sys.path[:0]=[str(OLD),str(ROOT)]
        ev=load_module('_terminal_standard_evaluate',HOST/'standard_evaluate_instrumented.py')
        ev.OUT=folder
        ev.NEAR=checkpoint
        ev.c.OUT=folder
        ev.c.record=lambda stage,result:record(out,'runtime_'+stage,dict(tier=tier,arm=arm,job=job,evidence=result))
        ev.worker(job,resume=False)
        task=folder/'tasks'/job
    result=score(task,tier)
    save(task/'independent_score.json',result)
    record(out,'independent_policy_score',dict(tier=tier,arm=arm,job=job,result=result))
    return result

def score(task,tier):
    import numpy as np
    rows=[json.loads(s) for s in (task/'cycles.jsonl').read_text().splitlines()]
    expected=240 if tier=='nearfield' else 1600
    assert len(rows)==expected and read(task/'summary.json')['status']=='completed'
    pre=np.asarray([r['pre']['needle_site_world_mm'] for r in rows])
    post=np.asarray([r['post']['needle_site_world_mm'] for r in rows])
    if tier=='nearfield':
        assert read(task/'summary.json')['geometry_or_teacher_control_calls']==0
        eye=read(task/'fork_receipt.json')['eye_reference']
        with np.load(task/'g10_inner_25_steps.npz') as payload:
            inner=payload['tip_world_mm'].copy()
    else:
        eye=read(task/'initial_backend_and_eye.json')['eye_reference']
        assert np.array_equal(rows[0]['pre']['state_deg_deg_mm'],np.zeros(3))
        assert all(r['model_source'] in ('original_v5_DiT_RF','fixed_noise_near_DiT_RF','original_RGB2_startup_zero') for r in rows)
        samples=[]
        for r in rows:
            with np.load(task/'inner_2ms'/f'{r["cycle"]:04d}.npz') as data:
                samples.append(data['tip_world_mm'].copy())
        inner=np.stack(samples)
    assert inner.shape==(expected,25,3)
    np.testing.assert_allclose(inner[:,-1],post,atol=1e-8,rtol=0)
    summary=read(task/'summary.json')
    target=np.asarray(summary['job']['target_world_mm'] if tier=='nearfield'
                      else rows[0]['pre']['target_world_mm'])
    error=np.linalg.norm(post-target,axis=1)*1000
    np.testing.assert_allclose(error,[r['post']['true_error_um'] for r in rows],atol=1e-9,rtol=0)
    for i,r in enumerate(rows):
        motor=r['motor_record'] if tier=='nearfield' else r['event']['motor_record']
        assert motor['driver']['variant']=='g10'
        assert motor['actual_after_robot_ABCE']==r['post']['encoder_ABCE']
        if i:
            assert r['pre']['encoder_ABCE']==rows[i-1]['post']['encoder_ABCE']
    states=np.asarray([r['post']['state_deg_deg_mm'] for r in rows])
    c_steps=np.asarray([r['post']['state_deg_deg_mm'][2]-r['pre']['state_deg_deg_mm'][2] for r in rows[-200:]])
    signs=np.sign(c_steps)
    u=((inner-np.asarray(eye['center_mm']))@np.asarray(eye['rotation']))/np.asarray(eye['radii_mm'])
    u0=((pre[0]-np.asarray(eye['center_mm']))@np.asarray(eye['rotation']))/np.asarray(eye['radii_mm'])
    outside=(np.linalg.norm(u,axis=2)>1.)&(u[:,:,2]>=.9)
    initial_inside=not bool(np.linalg.norm(u0)>1. and u0[2]>=.9)
    step=np.linalg.norm(post-pre,axis=1)*1000
    actions=[r['action'] if tier=='nearfield' else
             dict(raw_deg_deg_mm=r['event']['raw_action_deg_deg_mm'],
                  accepted_deg_deg_mm=r['event']['accepted_action_deg_deg_mm'],
                  safety_scale=r['event']['safety_scale']) for r in rows]
    scaled=sum(a['safety_scale']!=1. for a in actions)
    result=dict(cycles=expected,standard_zero_start=tier=='standard',
        endpoint_um=float(error[-1]),last200_max_true_error_um=float(error[-200:].max()),
        position_hold200_pass=bool(error[-200:].max()<=20),initial_inside=initial_inside,
        outside_proxy_samples=int(outside.sum()),inner2ms_samples=int(outside.size),
        X_Z_peak_to_peak_um=(np.ptp(post[-200:],axis=0)[[0,2]]*1000).tolist(),
        C_actual_reversals=int(np.count_nonzero(signs[:-1]*signs[1:]<0)),
        C_peak_to_peak_um=float(np.ptp(states[-200:,2])*1000),
        last200_mean_step_um=float(step[-200:].mean()),last200_max_step_um=float(step[-200:].max()),
        checkpoint_sha256=read(task/'summary.json')['model_checkpoint_sha256'],
        geometric_or_teacher_commands=0,runtime_C_override=False,runtime_hold_override=False,
        safety_scaled_cycles=scaled,
        raw_to_accepted_max_native_delta=np.abs(np.asarray([a['raw_deg_deg_mm'] for a in actions])-
            np.asarray([a['accepted_deg_deg_mm'] for a in actions])).max(axis=0).tolist(),
        physical_contact_established=False,physical_no_membrane_penetration_established=False,
        qualification='Development smoke only. Learned far/near policies retain original runtime. Point-tip ellipsoid samples do not establish actual contact or physical membrane safety.')
    return result

def compare(out,tier):
    import numpy as np
    out=Path(out)
    jobs=read(out/'experiment_card.json')['evaluation_jobs']
    pairs=[]
    for job in jobs:
        def folder(arm):
            return out/tier/arm/('dit/tasks' if tier=='nearfield' else 'tasks')/job
        a,b=[read(folder(arm)/'independent_score.json') for arm in ('original','targeted')]
        if tier=='nearfield':
            f,g=[read(folder(arm)/'fork_receipt.json') for arm in ('original','targeted')]
            for key in ('frozen_backend','input_signature_sha256','frozen_state_sha256'):
                assert f[key]==g[key],key
        else:
            f,g=[read(folder(arm)/'initial_backend_and_eye.json') for arm in ('original','targeted')]
            assert f==g
        gates=dict(position=b['position_hold200_pass'],proxy=b['initial_inside'] and b['outside_proxy_samples']==0,
            no_runtime_safety_scaling=b['safety_scaled_cycles']==0,
            motion=b['last200_mean_step_um']<=a['last200_mean_step_um']+.35,
            XZ=bool(np.all(np.asarray(b['X_Z_peak_to_peak_um'])<=np.asarray(a['X_Z_peak_to_peak_um'])+.35)),
            C_reversals=b['C_actual_reversals']<=int(.75*a['C_actual_reversals']),
            endpoint=b['endpoint_um']<=a['endpoint_um']+1.)
        pairs.append(dict(job=job,original=a,targeted=b,gates=gates,passed=all(gates.values())))
    old=float(np.mean([p['original']['last200_mean_step_um'] for p in pairs]))
    new=float(np.mean([p['targeted']['last200_mean_step_um'] for p in pairs]))
    aggregate=new<=.75*old if old>.35 else all(p['targeted']['last200_max_step_um']<=.35 for p in pairs)
    result=dict(tier=tier,pairs=pairs,aggregate_motion_gate=aggregate,
        passed=all(p['passed'] for p in pairs) and aggregate,physical_goal_achieved=False,
        qualification='Three preselected development smoke starts; passing proxy gates cannot prove physical contact/no membrane penetration.')
    save(out/f'{tier}_comparison.json',result)
    record(out,tier+'_comparison',result)
    return result

def main():
    p=argparse.ArgumentParser()
    p.add_argument('tier',choices=['nearfield','standard'])
    p.add_argument('--arm',choices=['original','targeted'])
    p.add_argument('--job')
    p.add_argument('--compare',action='store_true')
    p.add_argument('--output-dir',required=True,type=Path)
    args=p.parse_args()
    try:
        if args.compare:
            compare(args.output_dir,args.tier)
        else:
            assert args.arm and args.job
            run(args.output_dir,args.tier,args.arm,args.job)
    except BaseException as e:
        failure=dict(tier=args.tier,arm=args.arm,job=args.job,error=repr(e),traceback=traceback.format_exc())
        save(args.output_dir/f'eval_failure_{time.time_ns()}.json',failure)
        record(args.output_dir,'evaluation_failed',failure)
        raise

if __name__=='__main__':
    main()
