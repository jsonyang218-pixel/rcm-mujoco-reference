"""Single fixed-final training run, exclusively new surface teacher targets."""
from pathlib import Path
import json, os, sys, time
from evidence import OUT, log, save, sha
from surface_admission import digest, RECIPE


def train(bundle,plan,destination):
    if bundle['plan_digest']!=digest(plan):raise ValueError('Plan changed after admission')
    claim=OUT/'training_claim.json'
    with claim.open('x') as f:json.dump(dict(plan_digest=digest(plan),pid=os.getpid(),updates=1200),f)
    import subprocess
    free=int(subprocess.check_output(['nvidia-smi','--query-gpu=memory.free','--format=csv,noheader,nounits'],text=True).splitlines()[0])
    if free<6144:raise RuntimeError('Insufficient GPU memory')
    os.environ.update(CUDA_VISIBLE_DEVICES='0',MUJOCO_GL='egl',MUJOCO_EGL_DEVICE_ID='0',RCM_DRIVER_VARIANT='g10')
    import torch, numpy as np
    torch.set_num_threads(1);torch.manual_seed(2026120401);torch.cuda.manual_seed_all(2026120401)
    from surface_runtime import load
    from scripts.research.terminal_oct_contract import assert_model20
    e=load(plan);model=e.model
    # Historical model construction installs its own seed. Restore this run's
    # seed after loading so RF noise and dropout follow the pinned recipe.
    torch.manual_seed(2026120401);torch.cuda.manual_seed_all(2026120401)
    from model import integrate
    data={k:torch.as_tensor(np.array(v,copy=True),device='cuda') for k,v in bundle['data'].items() if k not in ('train_ids','validation_ids')}
    train_ids=bundle['data']['train_ids'];validation=bundle['data']['validation_ids']
    moving=train_ids[np.any(bundle['data']['action'][train_ids,0]!=0,axis=1)]
    zero=train_ids[np.all(bundle['data']['action'][train_ids,0]==0,axis=1)]
    assert len(moving) and len(zero)
    mean=model.action_mean;std=model.action_std
    locked={n:p.detach().cpu().clone() for n,p in model.state_dict().items() if n.startswith('vision.')}
    for n,p in model.named_parameters():p.requires_grad_(not n.startswith('vision.'))
    params=[p for p in model.parameters() if p.requires_grad]
    optimizer=torch.optim.AdamW(params,lr=1e-5,weight_decay=1e-4)
    rng=np.random.default_rng(2026120401)
    def inputs(ids):
        n=len(ids)
        return (torch.zeros(n,1,device='cuda'),torch.zeros(n,2,3,device='cuda'),
            data['oct'][ids],data['velocity'][ids],data['previous'][ids])
    def evaluate():
        model.eval();sq=torch.zeros(3,device='cuda');n=0
        with torch.no_grad():
            for j in range(0,len(validation),32):
                ids=validation[j:j+32];pred=integrate(model,inputs(ids))[:,0]
                sq+=(((pred-data['action'][ids,0])/std)**2).sum(0);n+=len(ids)
        return dict(n=n,first_axis_normalized_mse=(sq/n).tolist())
    save('validation_before.json',evaluate())
    started=time.monotonic()
    for step in range(1,1201):
        ids=np.r_[rng.choice(moving,8),rng.choice(zero,8)]
        assert not set(ids)&set(validation)
        args=inputs(ids);target=data['action'][ids]
        model.train();model.vision.eval();assert_model20(model)
        optimizer.zero_grad(set_to_none=True)
        condition=model._condition(*args);prediction=integrate(model,args,condition=condition)
        first=(((prediction[:,0]-target[:,0])/std)**2).mean()
        sequence=(((prediction-target)/std)**2).mean()
        normalized=(target-mean)/std;noise=torch.randn_like(normalized);tau=torch.rand(len(ids),device='cuda');t=tau[:,None,None]
        v=model._predict_velocity_from_condition((1-t)*noise+t*normalized,tau,*condition)
        rf=(v-(normalized-noise)).square().mean()
        loss=first+.02*sequence+.002*rf
        assert torch.isfinite(loss);loss.backward()
        norm=torch.nn.utils.clip_grad_norm_(params,1.);assert torch.isfinite(norm);optimizer.step()
        if step%50==0:
            result=dict(step=step,loss=float(loss.detach()),first=float(first.detach()),sequence=float(sequence.detach()),rf=float(rf.detach()),elapsed_s=time.monotonic()-started)
            save('training_progress.json',result)
            with (OUT/'training_curve.jsonl').open('a') as f:f.write(json.dumps(result)+'\n')
            print('TRAIN',json.dumps(result),flush=True)
    save('validation_after.json',evaluate());assert_model20(model)
    for name,tensor in locked.items():assert torch.equal(model.state_dict()[name].cpu(),tensor)
    checkpoint=Path(destination)/'checkpoint_1200.pth'
    torch.save(dict(model={k:v.detach().cpu() for k,v in model.state_dict().items()},action_mean=mean.detach().cpu(),
        action_std=std.detach().cpu(),actual_updates=1200,surface_training_plan_sha256=digest(plan),
        surface_contract=plan['surface_contract'],normalization_contract=dict(schema='surface-OCT20-checkpoint/v1',configuration=plan['normalization'],recipe=RECIPE)),checkpoint)
    result=dict(status='completed',actual_updates=1200,checkpoint=str(checkpoint),sha256=sha(checkpoint),elapsed_s=time.monotonic()-started,
                old_supervision_sources=0,normalization_um=20,selection='fixed-final1200')
    save('training_result.json',result);log('surface_training_completed',result)
