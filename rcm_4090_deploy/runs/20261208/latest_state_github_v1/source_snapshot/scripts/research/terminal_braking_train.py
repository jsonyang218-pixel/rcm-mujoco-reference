"""Equal-init/equal-update DiT control; only three of twelve data slots differ."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import traceback

from scripts.research.terminal_braking_common import (
    OLD, HOST, KEYS, ROOT, RUNTIME, read, save, sha, record, resources)

def gpu_parity(out):
    """Original CUDA template on full historical tensors, before any collection."""
    os.environ.update(RUNTIME)
    out=Path(out).resolve()
    snapshot=resources()
    save(out/'resources_GPU_parity.json',snapshot)
    assert snapshot['admitted'],'GPU/reproduction admission denied'
    sys.path[:0]=[str(OLD),str(ROOT)]
    import torch
    import campaign as c
    from model import integrate
    c.torch_setup()
    card=read(out/'experiment_card.json')
    cp=Path(card['initial_checkpoint']['path'])
    assert sha(cp)==card['initial_checkpoint']['sha256']
    e=c.evaluator()
    c.checkpoint_load(e,cp)
    saved=torch.load(HOST/'effective_inputs/G00_s1926112701_surface_candidate_outputs.pt',map_location='cpu',weights_only=False)
    assert saved['checkpoint']['sha256']==sha(cp)
    errors=[]
    with torch.no_grad():
        for cycle in (1,81,82,83,84):
            captured=torch.load(HOST/f'effective_inputs/G00_s1926112701_cycle{cycle:03d}_full.pt',map_location='cpu',weights_only=False)
            args=tuple(captured[k].cuda() for k in KEYS)
            assert torch.equal(args[3],(args[1][:,1]-args[1][:,0])/.05)
            pred=integrate(e.model,args)
            errors.append(float((pred.cpu()-saved['predicted_actions'][cycle-1:cycle]).abs().max()))
            masked=list(args)
            masked[0]=torch.zeros(1,2,1,device='cuda')
            assert torch.equal(pred,integrate(e.model,tuple(masked)))
    result=dict(status='passed' if max(errors)<=1e-6 else 'failed',
        max_native_action_error=max(errors),atol=1e-6,checkpoint_sha256=sha(cp),
        full_captured_histories=5,all_16_actions=True,optimizer_steps=0)
    save(out/'GPU_runtime_parity.json',result)
    record(out,'GPU_runtime_parity',result)
    assert result['status']=='passed','historical same-device output parity failed; stop before fitting'
    return result

def original_pools(metadata, pools):
    """Remove the whole validation target from every original sampler stratum."""
    assert {m['target'] for m in metadata} <= {'E40','E42'}
    selected = {k:[int(i) for i in ids if metadata[int(i)]['target']=='E40'] for k,ids in pools.items()}
    assert all(selected.values()), {k:len(v) for k,v in selected.items()}
    return selected

def terminal_pools(metadata, train_ids, val_ids):
    assert set(train_ids).isdisjoint(val_ids) and train_ids and val_ids
    for field in ('target','trajectory','family'):
        assert {metadata[i][field] for i in train_ids}.isdisjoint({metadata[i][field] for i in val_ids})
    pools = defaultdict(lambda:defaultdict(list))
    for i in train_ids:
        m = metadata[i]
        assert m['target']=='E40' and m['split']=='train'
        pools[m['input_class']][m['trajectory']].append(i)
    assert set(pools)=={'approaching','receding','settled'}
    assert all(metadata[i]['target']=='E42' and metadata[i]['split']=='validation' for i in val_ids)
    return pools

def terminal_draw(pools, generator):
    import torch
    def pick(values):
        return values[int(torch.randint(len(values),(1,),generator=generator))]
    # One physically observed moving-in, moving-out and settled history per batch.
    return [pick(pools[k][pick(sorted(pools[k]))]) for k in ('approaching','receding','settled')]

def train(out, arm):
    os.environ.update(RUNTIME)
    out = Path(out).resolve()
    card = read(out/'experiment_card.json')
    assert card['budget']['updates']==600 and card['budget']['batch']==12
    snapshot = resources()
    save(out/f'resources_train_{arm}.json', snapshot)
    record(out, 'train_resource_preflight', dict(arm=arm, admitted=snapshot['admitted']))
    assert snapshot['admitted'], 'GPU or reproduction admission denied; no CPU training fallback'
    import torch
    torch.set_num_threads(1)
    sys.path[:0] = [str(OLD), str(ROOT)]
    import campaign as c
    import data_pipeline as dp
    from model import integrate
    c.torch_setup()
    init = Path(card['initial_checkpoint']['path'])
    assert sha(init)==card['initial_checkpoint']['sha256']
    assert sha(OLD/'relative_windows.pt')==card['original_dataset_sha256']
    manifest = read(out/'terminal_manifest.json')
    assert sha(out/'terminal_windows.pt')==manifest['dataset_sha256']
    old = torch.load(OLD/'relative_windows.pt',map_location='cpu',weights_only=False)
    original_meta = read(OLD/'relative_window_manifest.json')['train']
    new = torch.load(out/'terminal_windows.pt',map_location='cpu',weights_only=False)
    assert len(original_meta)==len(old['train']['action'])
    pools = original_pools(original_meta, old['pools'])
    pools_new = terminal_pools(manifest['windows'],new['train_ids'],new['validation_ids'])
    folder = out/'training'/arm
    folder.mkdir(parents=True,exist_ok=False)
    # Same RNG reset, architecture, statistics, optimizer and loss in BOTH arms.
    seed = card['seed']
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)
    e = c.evaluator()
    c.checkpoint_load(e,init)
    model = e.model
    assert len(model.blocks)==6 and model.dit_dim==384 and model.n_action_steps==16
    a = {k:v.cuda() for k,v in old['train'].items()}
    b = {k:v.cuda() for k,v in new['windows'].items()}
    for k in (*KEYS,'action'):
        assert a[k].shape[1:]==b[k].shape[1:]
    mean, std = model.action_mean.clone(), model.action_std.clone()
    def evaluate():
        model.eval()
        scores = {}
        with torch.no_grad():
            sets = {'all':new['validation_ids']}
            sets.update({kind:[i for i in new['validation_ids'] if manifest['windows'][i]['input_class']==kind]
                         for kind in ('approaching','receding','settled')})
            for name, ids in sets.items():
                assert ids
                total = 0.
                for start in range(0,len(ids),32):
                    js = ids[start:start+32]
                    batch = {k:v[js] for k,v in b.items()}
                    prediction = integrate(model,tuple(batch[k] for k in KEYS))[:,0]
                    total += float((((prediction-batch['action'][:,0])/std)**2).sum())
                scores[name] = dict(samples=len(ids),normalized_mse=total/(3*len(ids)))
            # Old E42 retention is eval-only, never sampled in either arm.
            ids = [i for i,m in enumerate(original_meta) if m['target']=='E42']
            total = 0.
            for start in range(0,len(ids),32):
                js = ids[start:start+32]
                batch = {k:v[js] for k,v in a.items()}
                total += float((((integrate(model,tuple(batch[k] for k in KEYS))[:,0]-batch['action'][:,0])/std)**2).sum())
            scores['original_E42_retention'] = dict(samples=len(ids), normalized_mse=total/(3*len(ids)))
        return scores
    before = evaluate()
    for name, p in model.named_parameters():
        p.requires_grad_(not name.startswith('vision.'))
    optimizer = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad],lr=1e-5,weight_decay=1e-4)
    rng = torch.Generator().manual_seed(seed)
    new_rng = torch.Generator().manual_seed(seed+1)
    original_draw_hash, terminal_draw_hash = hashlib.sha256(), hashlib.sha256()
    sampled_kinds = Counter()
    model.train()
    model.vision.eval()
    began = time.monotonic()
    for step in range(1,601):
        idx = dp.draw(pools,rng,size=12,repair=True)
        selected = terminal_draw(pools_new,new_rng)
        original_draw_hash.update(json.dumps(idx).encode())
        terminal_draw_hash.update(json.dumps(selected).encode())
        assert all(original_meta[i]['target']=='E40' for i in idx)
        batch = {k:v[idx].clone() for k,v in a.items()}
        if arm=='targeted':
            for k in batch:
                batch[k][:3] = b[k][selected]
            sampled_kinds.update(manifest['windows'][i]['input_class'] for i in selected)
        inp = tuple(batch[k] for k in KEYS)
        optimizer.zero_grad(set_to_none=True)
        condition = model._condition(*inp)
        prediction = integrate(model,inp,condition=condition)
        first = (((prediction[:,0]-batch['action'][:,0])/std)**2).mean()
        sequence = (((prediction-batch['action'])/std)**2).mean()
        normalized = (batch['action']-mean)/std
        noise = torch.randn_like(normalized)
        tau = torch.rand(12,device='cuda')
        t = tau[:,None,None]
        velocity = model._predict_velocity_from_condition((1-t)*noise+t*normalized,tau,*condition)
        rf = ((velocity-(normalized-noise))**2).mean()
        loss = first + .02*sequence + .002*rf
        assert torch.isfinite(loss)
        loss.backward()
        assert torch.isfinite(torch.nn.utils.clip_grad_norm_([p for p in model.parameters() if p.requires_grad],1.))
        optimizer.step()
        if step%50==0:
            row = dict(step=step,loss=float(loss.detach()),elapsed_s=time.monotonic()-began)
            with (folder/'curve.jsonl').open('a') as f:
                f.write(json.dumps(row)+'\n')
                f.flush()
            print(json.dumps(dict(arm=arm,**row)),flush=True)
    after = evaluate()
    assert torch.equal(mean,model.action_mean) and torch.equal(std,model.action_std)
    checkpoint = folder/'checkpoint.pth'
    torch.save(dict(model={k:v.detach().cpu() for k,v in model.state_dict().items()},
                    action_mean=mean.cpu(),action_std=std.cpu(),actual_updates=600,
                    arm=arm,init_sha256=sha(init)),checkpoint)
    result = dict(arm=arm,steps=600,batch=12,seed=seed,initial_checkpoint_sha256=sha(init),
        checkpoint_sha256=sha(checkpoint), checkpoint=str(checkpoint),
        validation_before=before,validation_after=after,original_draw_sha256=original_draw_hash.hexdigest(),
        terminal_draw_sha256=terminal_draw_hash.hexdigest(),replacement_slots=3 if arm=='targeted' else 0,
        targeted_sample_counts=dict(sampled_kinds),train_targets=['E40'],validation_targets=['E42'],
        terminal_dataset_sha256=sha(out/'terminal_windows.pt'),original_dataset_sha256=sha(OLD/'relative_windows.pt'),
        training_source_sha256=sha(Path(__file__)), precision='FP32: matches historical matched training; both arms identical',
        truth_inputs=False,runtime_intervention=False,elapsed_s=time.monotonic()-began,
        limitation='E42 excluded from every new optimizer update; warm initialization historically saw E40/E42; not blind target validation.')
    save(folder/'result.json', result)
    record(out,'training_completed',result)
    return result

def compare(out):
    out = Path(out)
    a,b = [read(out/'training'/arm/'result.json') for arm in ('original','targeted')]
    for key in ('steps','batch','seed','initial_checkpoint_sha256','original_draw_sha256',
                'terminal_draw_sha256','terminal_dataset_sha256','original_dataset_sha256','training_source_sha256','validation_before'):
        assert a[key]==b[key],key
    va,vb = a['validation_after'],b['validation_after']
    gates = dict(overall=vb['all']['normalized_mse']<=va['all']['normalized_mse'],
        approaching=vb['approaching']['normalized_mse']<=va['approaching']['normalized_mse'],
        receding=vb['receding']['normalized_mse']<=va['receding']['normalized_mse'],
        settled=vb['settled']['normalized_mse']<=1.1*va['settled']['normalized_mse'],
        retention=vb['original_E42_retention']['normalized_mse']<=1.1*va['original_E42_retention']['normalized_mse'])
    result = dict(equal_init_budget=True,gates=gates,promote_to_nearfield=all(gates.values()),
                  original=a,targeted=b,physical_goal_achieved=False)
    save(out/'offline_pair_comparison.json',result)
    record(out,'offline_pair_comparison',result)
    return result

def main():
    p = argparse.ArgumentParser()
    p.add_argument('arm',choices=['original','targeted','compare','parity'])
    p.add_argument('--output-dir',required=True,type=Path)
    args = p.parse_args()
    try:
        if args.arm=='parity':
            gpu_parity(args.output_dir)
        elif args.arm=='compare':
            compare(args.output_dir)
        else:
            train(args.output_dir,args.arm)
    except BaseException as error:
        failure=dict(arm=args.arm,error=repr(error),traceback=traceback.format_exc())
        save(args.output_dir/f'train_failure_{time.time_ns()}.json',failure)
        record(args.output_dir,'training_failed',failure)
        raise

if __name__=='__main__':
    main()
