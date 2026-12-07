"""Fixed recipe successor; only the guarded entry supplies admitted CPU bundles.

Losses, sampling, a4 initialization and old validation gates are unchanged.
Archived source: precision_joint_learning_replay/train_policy.py.
"""
from pathlib import Path
import os, sys, json, hashlib, time
from lerobot_training.label_integrity import ROOT, BINS, OLD_BINS, sha, AdmittedSources

from scripts.research.terminal_checkpoint_contract import FIXED_RECIPE, admitted_checkpoint
from scripts.research.terminal_steady_coverage import STEADY_RECIPE, isolated_zero_loss
from scripts.research.terminal_oct_contract import OCT20_RECIPE, install20, assert_model20, checkpoint_identity
from scripts.research.terminal_oct10_contract import OCT10_RECIPE, install10, assert_model10, checkpoint_identity as checkpoint_identity10

SLOTS=[2,2,1,2,2,1,1,1]

def train(bundles, plan, out):
 # This function is internal. The supported public entry is the guarded module.
 if not isinstance(bundles, AdmittedSources):raise RuntimeError('Label admission receipt required')
 bundles.require_plan(plan)
 steady_schedule=bundles.steady_schedule
 if plan['recipe'] in {STEADY_RECIPE,OCT20_RECIPE,OCT10_RECIPE} and steady_schedule is None:raise RuntimeError('Steady admission receipt required')
 if plan.get('purpose')!='physical_training' or any(b['manifest'].get('purpose')!='physical_training' for b in bundles.values()):raise RuntimeError('Physical source certification required')
 from scripts.research.train_terminal_policy_guarded import record, write
 import subprocess
 available=int(next(s.split()[1] for s in Path('/proc/meminfo').read_text().splitlines() if s.startswith('MemAvailable:')))
 if available < 8*1024**2:raise RuntimeError('Training requires MemAvailable>=8GiB')
 free=int(subprocess.check_output(['nvidia-smi','--query-gpu=memory.free','--format=csv,noheader,nounits'],text=True).splitlines()[0])
 if free<6144:raise RuntimeError('Training requires GPUfree>=6GiB')
 initial=plan['initial_checkpoint']
 if sha(initial)!=plan['initial_sha256'] or plan['initial_sha256']!='a4a4cab9396b48efef6760109703538583c40a1dff8e373ba3a3243b805b2852':raise RuntimeError('Fixed a4 initialization required')
 os.environ.update(CUDA_VISIBLE_DEVICES='0',CUDA_DEVICE_ORDER='PCI_BUS_ID',MUJOCO_GL='egl',MUJOCO_EGL_DEVICE_ID='0',RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',MPLBACKEND='Agg')
 import torch,numpy as np
 OUT=Path(out);V7=ROOT/'runs/20261201/policy_terminal_braking_v7'
 sys.path[:0]=[str(ROOT/'runs/20261201/policy_terminal_braking_v5/implementation'),str(ROOT)]
 import common_v5 as original
 original.OUT=OUT;original.RUNTIME.update(TORCH_HOME=str(V7/'cache/torch'),XDG_CACHE_HOME=str(OUT/'cache'),MPLCONFIGDIR=str(OUT/'cache/matplotlib'))
 def save(name,value):
  if name=='status.json':
   temporary=OUT/'status.json.tmp';temporary.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n');temporary.replace(OUT/name)
  else:write(OUT/name,value)
 def log(stage,value):record(OUT,stage,value)
 loaded=bundles['main']['data'];meta=bundles['main']['metadata'];pools=loaded['pools'];val=loaded['validation_ids']
 old=bundles['replay']['data'];oldmeta=bundles['replay']['metadata'];oldval=old['validation_ids'];assert len(oldval)==67
 os.environ.update(original.RUNTIME);e=original.policy(Path(initial));model=e.model
 from model import integrate
 if plan['recipe']==OCT20_RECIPE:install20(model,plan)
 elif plan['recipe']==OCT10_RECIPE:install10(model,plan)
 locked={k:v.detach().cpu().clone() for k,v in model.state_dict().items() if k.startswith('vision.') or k.endswith(('_mean','_std'))}
 mean,std=model.action_mean.clone(),model.action_std.clone();data={k:v.cuda() for k,v in loaded['windows'].items()};legacy={k:v.cuda() for k,v in old['windows'].items()}
 legacy_groups=dict(all=oldval,**{b:[i for i in oldval if oldmeta[i]['bin']==b] for b in OLD_BINS})
 legacy_train_pools={b:[i for i in old['train_ids'] if oldmeta[i]['bin']==b] for b in OLD_BINS};assert all(legacy_train_pools.values());assert all(oldmeta[i]['target']!='E41' for i in old['train_ids'])
 new_groups={b:[i for i in val if meta[i]['bin']==b] for b in ['upper_A','balanced_plateau','balanced_negative_retract']};assert all(new_groups.values())
 def evaluate(step):
  model.eval();scores={}
  with torch.no_grad():
   for prefix,source,groups in [('legacy',legacy,legacy_groups),('new',data,new_groups)]:
    for name,ids in groups.items():
     sq=torch.zeros(3,device='cuda')
     for j in range(0,len(ids),32):
      ix=ids[j:j+32];pred=integrate(model,tuple(source[k][ix] for k in original.KEYS))[:,0];diff=(pred-source['action'][ix,0])/std;sq+=diff.square().sum(0)
     assert torch.isfinite(sq).all();scores[prefix+'/'+name]=dict(n=len(ids),mse=float(sq.mean()/len(ids)),axis_mse=(sq/len(ids)).cpu().tolist())
  save('training/validation_'+str(step)+'.json',scores);return scores
 before=evaluate(0)
 for name,p in model.named_parameters():p.requires_grad_(not name.startswith('vision.'))
 params=[p for p in model.parameters() if p.requires_grad];opt=torch.optim.AdamW(params,lr=1e-5,weight_decay=1e-4)
 torch.manual_seed(2026120103);torch.cuda.manual_seed_all(2026120103);rng=torch.Generator().manual_seed(2026120103)
 replay_rng=torch.Generator().manual_seed(2026120104)
 def draw(b,n):
  pool=pools[b];out=[]
  assert pool
  if b in ['upper_A','balanced_negative_retract','balanced_plateau']:
   strata={ri:[i for i in pool if min(6,int(meta[i]['actual_radius_um']))==ri] for ri in range(7)};strata={ri:ids for ri,ids in strata.items() if ids};bands=list(strata)
   for _ in range(n):
    band=bands[int(torch.randint(len(bands),(1,),generator=rng))];ids=strata[band];out.append(ids[int(torch.randint(len(ids),(1,),generator=rng))])
  else:out=[pool[int(torch.randint(len(pool),(1,),generator=rng))] for _ in range(n)]
  return out
 save('training/started.json',dict(pid=os.getpid(),seed=2026120103,updates=1200,slots=dict(zip(BINS,SLOTS)),initial_checkpoint=initial,initial_sha256=hashlib.sha256(Path(initial).read_bytes()).hexdigest(),dataset_sha256=bundles['main']['manifest']['dataset']['sha256'],precision='FP32',no_G=True,legacy_AB_replay_weight=4.,legacy_dataset_sha256=bundles['replay']['manifest']['dataset']['sha256']))
 log('precision_training_started',dict(pid=os.getpid(),updates=1200,batch=12));save('status.json',dict(stage='training_feedback',status='running',pid=os.getpid()))
 start=time.monotonic();candidates=[]
 for step in range(1,1201):
  ids=sum([draw(b,n) for b,n in zip(BINS,SLOTS)],[]);assert len(ids)==12 and not set(ids)&set(val)
  original.append(OUT/'training/samples.jsonl',dict(step=step,ids=ids))
  batch={k:data[k][ids] for k in (*original.KEYS,'action')};inputs=tuple(batch[k] for k in original.KEYS)
  model.train();model.vision.eval();opt.zero_grad(set_to_none=True);cond=model._condition(*inputs);pred=integrate(model,inputs,condition=cond)
  first=(((pred[:,0]-batch['action'][:,0])/std)**2).mean();sequence=(((pred-batch['action'])/std)**2).mean()
  norm=(batch['action']-mean)/std;noise=torch.randn_like(norm);tau=torch.rand(12,device='cuda');t=tau[:,None,None]
  v=model._predict_velocity_from_condition((1-t)*noise+t*norm,tau,*cond);rf=(v-(norm-noise)).square().mean()
  if steady_schedule is None:
   mask=batch['action'][:10].eq(0).all(dim=(1,2));zero=(pred[:10,0][mask]/std).square().mean() if mask.any() else first.new_zeros(())
  else:
   steady_ids=steady_schedule['ids'][step-1]
   original.append(OUT/'training/steady_replay_samples.jsonl',dict(step=step,ids=steady_ids,source='main',seed=2026120105))
   zero=isolated_zero_loss(model,integrate,data,original.KEYS,steady_ids,std,step)
  replay_ids=[pool[int(torch.randint(len(pool),(1,),generator=replay_rng))] for pool in legacy_train_pools.values()]
  original.append(OUT/'training/legacy_replay_samples.jsonl',dict(step=step,ids=replay_ids))
  replay_pred=integrate(model,tuple(legacy[k][replay_ids] for k in original.KEYS))[:,0,:2]
  legacy_ab=((replay_pred-legacy['action'][replay_ids,0,:2])/std.reshape(-1)[:2]).square().mean()
  loss=first+.02*sequence+.002*rf+4.*zero+4.*legacy_ab;assert torch.isfinite(loss);loss.backward();assert torch.isfinite(torch.nn.utils.clip_grad_norm_(params,1.));opt.step()
  if step%50==0:original.append(OUT/'training/curve.jsonl',dict(step=step,loss=float(loss.detach()),first=float(first.detach()),sequence=float(sequence.detach()),zero=float(zero.detach()),legacy_ab=float(legacy_ab.detach()),elapsed_seconds=time.monotonic()-start));print('TRAIN',step,float(loss.detach()),flush=True)
  if step in [600,900,1200]:
   scores=evaluate(step)
   legacy_ok=all(scores[k]['mse']<before[k]['mse'] and all(scores[k]['axis_mse'][j]<=2*before[k]['axis_mse'][j] for j in [0,1]) for k in legacy_groups.keys() for k in ['legacy/'+k])
   floor=(np.array([.0075,.00375])/std.detach().cpu().numpy().reshape(-1)[:2])**2
   new_ok=all(scores['new/'+k]['mse']<before['new/'+k]['mse'] and all(scores['new/'+k]['axis_mse'][j]<=max(2*before['new/'+k]['axis_mse'][j],float(floor[j])) for j in [0,1]) for k in new_groups)
   for k,val0 in locked.items():assert torch.equal(model.state_dict()[k].cpu(),val0),k
   p=OUT/f'training/checkpoint_{step}.pth'
   payload=dict(model={k:v.detach().cpu() for k,v in model.state_dict().items()},action_mean=mean.cpu(),action_std=std.cpu(),actual_updates=step,arm='terminal_stability_repair')
   if plan['recipe']==OCT20_RECIPE:
    assert_model20(model);payload['normalization_contract']=checkpoint_identity(plan)
   elif plan['recipe']==OCT10_RECIPE:
    assert_model10(model);payload['normalization_contract']=checkpoint_identity10(plan)
   torch.save(payload,p)
   candidate=dict(step=step,checkpoint=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),legacy_passed=legacy_ok,new_passed=new_ok,selection_mse=float(np.mean([scores['new/'+k]['mse'] for k in new_groups])));candidates.append(candidate);log('precision_training_checkpoint',candidate)
 selected=admitted_checkpoint(candidates,plan['recipe'])
 result=dict(status='passed' if selected else 'failed_stop_offline_guards',candidates=candidates,selected=selected,elapsed_seconds=time.monotonic()-start,source_model_unchanged=True,no_G_selection=True)
 if plan['recipe'] in {FIXED_RECIPE,STEADY_RECIPE,OCT20_RECIPE,OCT10_RECIPE}:
  result.update(checkpoint_contract=plan['selection'],fixed_checkpoint=next(c for c in candidates if c['step']==1200),diagnostic_checkpoints_only=[600,900],no_E41_selection=True,old_label_compatibility_separate=True)
 if steady_schedule is not None:
  result['steady_coverage']=dict(draws=sum(steady_schedule['counts']),active_updates=sum(n>0 for n in steady_schedule['counts']),pool_size=len(steady_schedule['pool']),weight=4.0,main_and_replay_sampling_unchanged=True)
 save('training/result.json',result);log('precision_training_complete',result);save('status.json',dict(stage='training_feedback',status=result['status'],pid=None))
