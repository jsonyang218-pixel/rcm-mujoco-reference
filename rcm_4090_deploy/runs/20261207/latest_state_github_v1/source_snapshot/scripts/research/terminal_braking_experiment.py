"""One noninteractive host command: preflight -> collect/replay -> train -> score."""
from __future__ import annotations

import argparse
import ast
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time
import traceback

from scripts.research.terminal_braking_common import (
    ROOT, V5, OLD, HOST, RUNTIME, read, save, sha, record, resources, verify_logs)

DEFAULT_OUT=ROOT/'runs/20261201/policy_terminal_braking_v3'

def identities():
    paths=[V5/'surface_train_surface_data/checkpoint.pth', OLD/'relative_windows.pt',
        OLD/'relative_window_manifest.json',OLD/'model.py',OLD/'campaign.py',OLD/'data_pipeline.py',
        V5/'surface_teacher_offline.py',V5/'teacher.py',V5/'experiment_card.json',
        HOST/'matched_evaluate_instrumented.py',HOST/'standard_evaluate_instrumented.py',
        ROOT/'rcm/scene_v9.py',ROOT/'rcm/motor_execution.py',
        ROOT/'mujoco_model/motor_backend.py',ROOT/'mujoco_model/driver_loader.py',
        ROOT/'lerobot_training/eval_policy.py']
    paths.extend(sorted((ROOT/'scripts/research').glob('terminal_braking_*.py')))
    paths.append(ROOT/'scripts/verification/verify_terminal_braking.py')
    historical=read(HOST/'preflight.json')
    paths.extend(ROOT/p for p in historical['sources'])
    # Preserve scene/driver identity, including files outside importable packages.
    paths.extend(sorted((ROOT/'mujoco_model/vendor/simulation_driver/ros_msg/src/robot_control').glob('*.py')))
    for parent in (ROOT/'mujoco_model',ROOT/'configs'):
        paths.extend(sorted(parent.glob('v9*')))
    paths.extend(sorted((ROOT/'rcm').glob('*.py')))
    paths.extend(sorted((ROOT/'mujoco_model').glob('*.json')))
    paths.extend(sorted((ROOT/'mujoco_model').glob('*.xml')))
    paths.extend(sorted((ROOT/'mujoco_model/assets').glob('*.xml')))
    paths.extend(sorted((ROOT/'mujoco_model/assets').glob('*.obj')))
    for name in ('config.json','v9_alignment.json','v9_tool_mount.json','v9_side_profile.json'):
        paths.append(ROOT/name)
    paths.append(HOST/'effective_inputs/G00_s1926112701_surface_candidate_outputs.pt')
    paths.append(ROOT/'runs/20261127/dit_v3_generalization_v1/frozen_plan.json')
    for cycle in (1,81,82,83,84):
        paths.append(HOST/f'effective_inputs/G00_s1926112701_cycle{cycle:03d}_full.pt')
    for tier in ('nearfield','standard'):
        source=HOST/tier/'high_speed_candidate'
        paths.append(source/'frozen_plan.json')
        if tier=='nearfield':
            for name in ('common.py','evaluate.py','surface.py','paper_adapter.py'):
                paths.append(source/name)
            for job in ('G00_s1926112701','G04_s1926112701','G06_s1926112701'):
                paths.append(source/'forks'/job/'prefix.json')
    far_card=read(ROOT/'runs/20261126/neural_paired_terminal_minifit_v1/experiment_card.json')
    paths.append(Path(far_card['init_checkpoint']))
    return {str(p.resolve()):dict(sha256=sha(p),bytes=p.stat().st_size) for p in paths if p.is_file()}

def prepare(out):
    out=Path(out).resolve()
    out.mkdir(parents=True,exist_ok=True)
    assert not (out/'experiment_card.json').exists(), 'frozen card exists; never overwrite'
    files=identities()
    init=V5/'surface_train_surface_data/checkpoint.pth'
    assert sha(init)=='a4a4cab9396b48efef6760109703538583c40a1dff8e373ba3a3243b805b2852'
    card=dict(name='terminal_braking_v3',seed=2026120103,
        hypothesis='Real approach/recede/settle histories with proxy-safe braking labels may reduce learned terminal limit cycles; test data-only effect.',
        initial_checkpoint=dict(path=str(init),sha256=sha(init)),
        original_dataset_sha256=sha(OLD/'relative_windows.pt'),
        train_targets=['E40'],validation_targets=['E42'],
        whole_target_and_trajectory_grouping=True,G_targets_never_fit=True,
        warning='Warm initialization has previously seen E40/E42. New update split is target-disjoint; validation is not blind.',
        network=dict(blocks=6,dim=384,history=2,horizon=16,RF_steps=4,execute_steps=1,
            inputs=['two real OCT frames','encoder state history retained','signed finite-difference velocity','previous accepted ABC'],
            RGB_and_absolute_ABC='existing relative network masks these identically in both arms'),
        budget=dict(updates=600,batch=12,targeted_slots=3,lr=1e-5,weight_decay=1e-4,
            loss='first_action_normalized_mse + 0.02*sequence_normalized_mse + 0.002*RF',
            max_workers=1,CPU_threads=1,teacher_trajectories=6,teacher_cycles=240,
            nearfield_cycles=240,standard_cycles=1600),
        baseline='Same warm checkpoint and filtered original E40 sampler, same optimizer/draws/noise/budget.',
        targeted='Same baseline; replace three slots with one real approach, recede and settle window. No extra loss or network change.',
        teacher='Offline privileged G10 candidate preview, 8um interior goal; receding histories first execute -0.006/-0.003mm two-step braking after -0.012mm entry; every prefix and label independently replayed at 2ms before training.',
        runtime=dict(teacher=False,geometry=False,C_override=False,hold_override=False,
            far_policy='unchanged original v5 neural checkpoint',
            routing='unchanged measured OCT<=100um one-way neural far-to-near, no motor/history reset'),
        evaluation_jobs=['G00_s1926112701','G04_s1926112701','G06_s1926112701'],
        gates=dict(teacher='initial inside, zero outside 2ms proxy samples, last200<=20um; <=0.35um motion and XZ; zero tail reversals',
            data='approaching/receding/settled each >=2 windows in both E40 and E42; whole-target split, exact 16-step unpadded history',
            offline='overall and both moving classes MSE <= paired original; settle/old-E42 retention <=1.1x original',
            nearfield='paired exact starts, all candidate tail200<=20um, zero proxy outside, no runtime safety scaling, motion/XZ noninferior +0.35um, endpoint +1um, C reversals reduced >=25% when baseline>0 and remain zero otherwise; mean motion improves 25% if baseline>0.35um',
            standard='only after preceding gates; same three targets, true-error200 and full 2ms proxy scored independently',
            failure='record and stop dependent stages; no automatic retry or parameter changes'),
        scope='Smallest data-only exploratory comparison and 3-target development smoke. No screen10/dev20 or physical-contact claim.',
        physical_goal_achieved=False,source_identities=files)
    save(out/'experiment_card.json',card)
    # The actual host launch checks source identities again, so development cannot silently drift.
    command=[str(ROOT/'.venv/bin/python'),'-B','-u','-m',
             'scripts.research.terminal_braking_experiment','run','--output-dir',str(out)]
    lines=['#!/bin/bash','set -euo pipefail','cd '+shlex.quote(str(ROOT))]
    lines += ['export '+k+'='+shlex.quote(v) for k,v in {**RUNTIME,'PYTHONUNBUFFERED':'1',
        'XDG_CACHE_HOME':str(out/'cache'),'MPLCONFIGDIR':str(out/'mpl_cache')}.items()]
    lines += ['nice -n 10 '+shlex.join(command)+' 2>&1 | tee -a '+shlex.quote(str(out/'host_run.log'))]
    with (out/'host_run.sh').open('x') as f:
        f.write('\n'.join(lines)+'\n')
    os.chmod(out/'host_run.sh',0o755)
    result=dict(status='prepared',card_sha256=sha(out/'experiment_card.json'),source_files=len(files),
                launch_command=f'bash {out / "host_run.sh"}',GPU_training_executed=False)
    save(out/'preparation.json',result)
    record(out,'prepared',result)
    return result

def verify_sources(out):
    card=read(out/'experiment_card.json')
    for path,identity in card['source_identities'].items():
        assert sha(path)==identity['sha256'],f'frozen source drift: {path}'
    assert sha(out/'experiment_card.json')==read(out/'preparation.json')['card_sha256']
    return card

def report(out,status,detail):
    payload=dict(status=status,detail=detail,physical_goal_achieved=False,
        qualification='Offline data/CPU replay or development smoke only. Actual membrane contact and no physical penetration remain unestablished.')
    save(out/f'workflow_result_{time.time_ns()}.json',payload)
    record(out,'workflow_'+status,payload)
    with (out/'result.md').open('a') as f:
        f.write('\n## '+status+'\n\n'+json.dumps(payload,ensure_ascii=False,indent=2)+'\n')
    with (ROOT/'result.md').open('a') as f:
        f.write('\n主机工作流记录：`'+str(out)+'`，状态 `'+status+'`；'+str(detail)+'。物理接触/不穿膜未证实。\n')
    return payload

def child(out,module,args):
    cmd=[str(ROOT/'.venv/bin/python'),'-B','-u','-m',module,*args,'--output-dir',str(out)]
    record(out,'stage_started',dict(command=cmd))
    # Inherit foreground terminal and tee; never kill/signal any process or launch a background job.
    process=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME})
    record(out,'stage_finished',dict(command=cmd,returncode=process.returncode))
    if process.returncode:
        raise RuntimeError(f'{module} {args}: exit {process.returncode}; no retry')

def run(out):
    out=Path(out).resolve()
    verify_sources(out)
    assert not (out/'host_started.json').exists(),'single host launch; use a new prepared output directory after diagnosing a failure'
    snapshot=resources()
    save(out/f'resources_host_{time.time_ns()}.json',snapshot)
    record(out,'host_resource_preflight',dict(admitted=snapshot['admitted'],
        reproduction_clear=snapshot['reproduction_clear'],cuda=snapshot['torch_cuda_available']))
    if not snapshot['admitted']:
        return report(out,'resource_deferred','GPU/reproduction admission denied; zero training/evaluation launched')
    save(out/'host_started.json',dict(pid=os.getpid(),time=time.time(),card_sha256=sha(out/'experiment_card.json')))
    try:
        # Make source changes during collection/training fail closed at each boundary.
        verify_sources(out)
        child(out,'scripts.research.terminal_braking_train',['parity'])
        child(out,'scripts.research.terminal_braking_data',['collect'])
        child(out,'scripts.research.terminal_braking_data',['build'])
        for arm in ('original','targeted','compare'):
            verify_sources(out)
            child(out,'scripts.research.terminal_braking_train',[arm])
        if not read(out/'offline_pair_comparison.json')['promote_to_nearfield']:
            return report(out,'offline_gate_failed','Equal-budget training retained; skipped nearfield and standard tests')
        for tier in ('nearfield','standard'):
            for job in read(out/'experiment_card.json')['evaluation_jobs']:
                for arm in ('original','targeted'):
                    verify_sources(out)
                    child(out,'scripts.research.terminal_braking_eval',[tier,'--arm',arm,'--job',job])
            child(out,'scripts.research.terminal_braking_eval',[tier,'--compare'])
            if not read(out/f'{tier}_comparison.json')['passed']:
                return report(out,tier+'_gate_failed','All artifacts retained; no dependent expansion')
        verify_sources(out)
        return report(out,'development_smoke_completed','Three paired standard-start jobs scored; physical contact goal not established')
    except BaseException as error:
        report(out,'failed',dict(error=repr(error),traceback=traceback.format_exc()))
        raise
    finally:
        save(out/f'final_log_verification_{time.time_ns()}.json',verify_logs(out))

def launch(out):
    out=Path(out).resolve()
    verify_sources(out)
    snapshot=resources()
    save(out/f'resources_launch_{time.time_ns()}.json',snapshot)
    assert snapshot['admitted'],'GPU/reproduction admission denied; GNOME not launched'
    assert not (out/'gnome_launch.json').exists(),'single launch only'
    command=['gnome-terminal','--window','--title=terminal_braking_v3','--','bash',str(out/'host_run.sh')]
    env={**os.environ,'DISPLAY':':1','XDG_RUNTIME_DIR':'/run/user/1000',
         'DBUS_SESSION_BUS_ADDRESS':'unix:path=/run/user/1000/bus'}
    try:
        p=subprocess.run(command,env=env,cwd=ROOT,capture_output=True,text=True,timeout=20)
        result=dict(status='launch_accepted' if p.returncode==0 else 'launch_failed',
            returncode=p.returncode,stdout=p.stdout,stderr=p.stderr,command=command)
    except Exception as error:
        result=dict(status='launch_failed',error=repr(error),command=command)
    save(out/'gnome_launch.json',result)
    record(out,'gnome_launch',result)
    assert result['status']=='launch_accepted','GNOME failure; no background fallback'
    return result

def main():
    p=argparse.ArgumentParser()
    p.add_argument('stage',choices=['prepare','run','launch'])
    p.add_argument('--output-dir',type=Path,default=DEFAULT_OUT)
    args=p.parse_args()
    function={'prepare':prepare,'run':run,'launch':launch}[args.stage]
    try:
        result=function(args.output_dir)
    except BaseException as error:
        args.output_dir.mkdir(parents=True,exist_ok=True)
        failure=dict(stage=args.stage,error=repr(error),traceback=traceback.format_exc())
        save(args.output_dir/f'entry_failure_{time.time_ns()}.json',failure)
        record(args.output_dir,'entry_failed',failure)
        raise
    print(json.dumps(result,ensure_ascii=False),flush=True)
    if isinstance(result,dict) and result.get('status')=='resource_deferred':
        raise SystemExit(2)

if __name__=='__main__':
    main()
