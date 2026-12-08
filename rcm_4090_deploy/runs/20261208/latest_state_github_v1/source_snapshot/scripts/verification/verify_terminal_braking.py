"""CPU contract checks using genuine histories and retained physical replay traces."""
from __future__ import annotations

import argparse
import ast
from collections import Counter
import json
import os
from pathlib import Path
import sys
import time
import traceback

from scripts.research.terminal_braking_common import (
    ROOT, HOST, V5, OLD, KEYS, read, save, sha, record, resources, verify_logs)

def verify(out, network=False):
    import numpy as np
    import torch
    from scripts.research.terminal_braking_data import specs
    from scripts.research.terminal_braking_train import original_pools, terminal_pools, terminal_draw
    from scripts.research.terminal_braking_eval import score
    out=Path(out).resolve()
    sources=sorted((ROOT/'scripts/research').glob('terminal_braking_*.py'))+[Path(__file__)]
    for p in sources:
        ast.parse(p.read_text(),filename=str(p))
    snapshot=resources()
    save(out/f'resources_CPU_verification_{time.time_ns()}.json',snapshot)
    assert snapshot['reproduction_clear'],'reproduction priority; CPU network smoke deferred'
    torch.set_num_threads(1)
    coverage={s:Counter() for s in ('train','validation')}
    cases=[]
    for spec in specs():
        folder=out/'cpu_pilot'/spec['id']
        acceptance=read(folder/'replay_acceptance.json')
        assert acceptance['accepted'] and acceptance['exact_native_motor_replay']
        assert acceptance['inner2ms_samples']==6050 and acceptance['outside_samples']==0
        for name,digest in acceptance['input_hashes'].items():
            assert sha(folder/name)==digest
        o=read(folder/'observations.json')
        actions=read(folder/'actions.json')
        target=np.asarray(read(folder/'spec.json')['task']['target_world_mm'])
        for j in range(2,len(actions)-15):
            states=torch.tensor([o[j-1]['state_deg_deg_mm'],o[j]['state_deg_deg_mm']],dtype=torch.float32)
            v=(states[1]-states[0])/.05
            prev=torch.tensor(o[j]['previous_accepted_deg_deg_mm'],dtype=torch.float32)
            assert torch.equal(prev,torch.tensor(actions[j-1]['accepted_deg_deg_mm'],dtype=torch.float32))
            radial=[np.linalg.norm(np.asarray(r['needle_site_world_mm'])-target) for r in o[j-1:j+1]]
            kind='settled' if float(v.abs().max())<1e-5 else ('approaching' if radial[-1]<radial[0] else 'receding')
            coverage[spec['split']][kind]+=1
            assert len(actions[j:j+16])==16
        cases.append(dict(id=spec['id'],tail_error_um=acceptance['last200_max_error_um'],
                          samples=acceptance['inner2ms_samples'],outside=acceptance['outside_samples']))
    assert all(min(c.values())>=2 and len(c)==3 for c in coverage.values()),coverage
    original=torch.load(OLD/'relative_windows.pt',map_location='cpu',weights_only=False)
    meta=read(OLD/'relative_window_manifest.json')['train']
    pools=original_pools(meta,original['pools'])
    assert all(meta[i]['target']=='E40' for ids in pools.values() for i in ids)
    # Actual target/trajectory guard and sampler reject contamination.
    synthetic=[dict(target='E40',trajectory='E40_'+k,family='E40_'+k,split='train',input_class=k)
               for k in ('approaching','receding','settled')]
    synthetic.append(dict(target='E42',trajectory='E42_a',family='E42_a',split='validation',input_class='settled'))
    p=terminal_pools(synthetic,[0,1,2],[3])
    assert set(terminal_draw(p,torch.Generator().manual_seed(2026120103)))=={0,1,2}
    contaminated=[dict(m) for m in synthetic]
    contaminated[-1]['target']='E40'
    try:
        terminal_pools(contaminated,[0,1,2],[3])
    except AssertionError:
        pass
    else:
        raise AssertionError('target contamination was accepted')
    # Exercise new scorer on real saved episodes before asking for host GPU time.
    historical=[]
    for arm in ('high_speed_original','high_speed_candidate'):
        for job in ('G00_s1926112701','G04_s1926112701','G06_s1926112701'):
            result=score(HOST/'nearfield'/arm/'dit/tasks'/job,'nearfield')
            reference=next(r for r in read(HOST/'nearfield_comparison.json')['measures'] if r['model']==arm and r['job']==job)
            assert result['C_actual_reversals']==reference['C_actual_adjacent_reversals']
            assert result['outside_proxy_samples']==reference['inner2ms_strict_outside_posterior_proxy_samples']
            assert abs(result['last200_max_true_error_um']-reference['last200_max_true_error_um'])<1e-9
            historical.append(dict(arm=arm,job=job,C_reversals=result['C_actual_reversals'],outside_samples=result['outside_proxy_samples']))
    report=dict(status='passed',syntax_files=len(sources),CPU_teacher_cases=cases,
        truth_radius_coverage_diagnostic={k:dict(v) for k,v in coverage.items()},
        coverage_limitation='CPU uses recorded true-radius directions to expose missing motion histories. Real measured OCT class coverage remains a hard gate after host sensor collection.',
        original_filtered_pools={k:len(v) for k,v in pools.items()},historical_scorer_parity=historical,
        target_contamination_rejected=True,no_optimizer_steps=True,no_policy_closed_loop=True,
        physical_goal_achieved=False)
    if network:
        sys.path[:0]=[str(OLD),str(ROOT)]
        import campaign as c
        from model import install,integrate
        from lerobot_training.eval_policy import PolicyEvaluator
        evaluator=PolicyEvaluator(str(c.REF),device='cpu',num_action_samples=1,n_action_execute_steps=1,
            flow_integration_steps=4,measure_inference=False,controller_variant='feedback')
        checkpoint=V5/'surface_train_surface_data/checkpoint.pth'
        cp=torch.load(checkpoint,map_location='cpu',weights_only=False)
        model=evaluator.model
        model.load_state_dict(cp['model'],strict=True)
        install(model,cp['action_mean'],cp['action_std'])
        model.eval()
        # Captured FULL native tensors with historical CUDA outputs; CPU tolerance separate.
        captured=torch.load(HOST/'effective_inputs/G00_s1926112701_cycle081_full.pt',map_location='cpu',weights_only=False)
        args=tuple(captured[k] for k in KEYS)
        torch.testing.assert_close(args[3],(args[1][:,1]-args[1][:,0])/.05,atol=0,rtol=0)
        with torch.no_grad():
            prediction=integrate(model,args)
            other=list(args)
            other[0]=torch.zeros(1,2,1)
            masked=integrate(model,tuple(other))
            assert torch.equal(masked,prediction),'visual placeholder path drift'
            relative=type(model).sample(model,*args,steps=4,generator=torch.Generator().manual_seed(434341))
            torch.testing.assert_close(relative,prediction,atol=1e-7,rtol=1e-6)
        expected=torch.load(HOST/'effective_inputs/G00_s1926112701_surface_candidate_outputs.pt',map_location='cpu',weights_only=False)['predicted_actions']
        error=float((prediction[:,0]-expected[80:81,0]).abs().max())
        # CPU and CUDA torch.randn do not produce the same template for a seed.
        # Keep the original sampler; do not pretend cross-device output parity.
        # Backpropagate the unchanged loss on one genuine history; no optimizer.
        sample={k:v[:1] for k,v in original['train'].items()}
        for name,p in model.named_parameters():
            p.requires_grad_(not name.startswith('vision.'))
        condition=model._condition(*(sample[k] for k in KEYS))
        prediction=integrate(model,tuple(sample[k] for k in KEYS),condition=condition)
        normalized=(sample['action']-model.action_mean)/model.action_std
        noise=torch.randn_like(normalized)
        tau=torch.tensor([.5])
        rf=model._predict_velocity_from_condition(.5*noise+.5*normalized,tau,*condition)
        loss=(((prediction[:,0]-sample['action'][:,0])/model.action_std)**2).mean()+.02*(((prediction-sample['action'])/model.action_std)**2).mean()+.002*((rf-(normalized-noise))**2).mean()
        assert torch.isfinite(loss)
        loss.backward()
        grads=[p.grad for p in model.parameters() if p.requires_grad and p.grad is not None]
        assert grads and all(torch.isfinite(g).all() for g in grads)
        report['CPU_network']=dict(checkpoint_sha256=sha(checkpoint),
            CPU_vs_historical_CUDA_max_native_action_error=error,
            cross_device_parity='not established: unchanged RF template uses device-specific torch.randn; host CUDA parity is a separate mandatory gate',
            architecture_blocks=len(model.blocks),
            dim=model.dit_dim,horizon=model.n_action_steps,output_shape=list(prediction.shape),
            finite_gradient_tensors=len(grads),loss=float(loss.detach()),optimizer_steps=0,
            placeholder_visual_bit_exact=True,sampler_parity=True)
    save(out/f'CPU_verification_{time.time_ns()}.json',report)
    record(out,'CPU_contract_verification',report)
    save(out/f'CPU_log_verification_{time.time_ns()}.json',verify_logs(out))
    return report

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--output-dir',required=True,type=Path)
    p.add_argument('--network',action='store_true')
    args=p.parse_args()
    try:
        verify(args.output_dir,args.network)
    except BaseException as e:
        failure=dict(error=repr(e),traceback=traceback.format_exc())
        save(args.output_dir/f'CPU_verification_failure_{time.time_ns()}.json',failure)
        record(args.output_dir,'CPU_verification_failed',failure)
        raise

if __name__=='__main__':
    main()
