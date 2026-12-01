"""One bounded fine-tune; original labels/scales and RF loss are retained."""
import os,sys,time,json
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3'
sys.path[:0]=[str(OUT),str(OLD),str(ROOT)]
os.environ.update(CUDA_VISIBLE_DEVICES='0',MUJOCO_GL='egl',RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
from common import save,read,sha,record,now
import campaign as c
c.OUT=OUT
import torch,numpy as np
from model import integrate
from candidate_policy import install
import data_pipeline as dp
card=read(OUT/'experiment_card.json');split=read(OUT/'training_split.json');torch=c.torch_setup();torch.manual_seed(20261128);torch.cuda.manual_seed_all(20261128)
e=c.evaluator();cp=c.checkpoint_load(e,Path(card['init_checkpoint']));m=e.model
assert sha(card['init_checkpoint'])==card['init_sha256'];assert sha(card['training_data'])==card['training_data_sha256']
data=torch.load(card['training_data'],map_location='cpu',weights_only=False);td={k:v.cuda() for k,v in data['train'].items()};trainset=set(split['train_ids']);valset=set(split['val_ids']);pools={k:[i for i in ids if i in trainset] for k,ids in data['pools'].items()};assert all(pools.values())
valpools={k:[i for i in ids if i in valset] for k,ids in data['pools'].items()}
def validate():
 m.eval();out={}
 with torch.no_grad():
  for pool,ids in valpools.items():
   if not ids:continue
   errors=[]
   for start in range(0,len(ids),16):
    b={k:v[ids[start:start+16]] for k,v in td.items()};pred=integrate(m,tuple(b[k] for k in c.KEYS))[:,0];errors.append(((pred-b['action'][:,0])/m.action_std).square().cpu())
   err=torch.cat(errors);out[pool]=dict(n=len(ids),mse=float(err.mean()),per_axis_mse=err.mean(0).tolist())
 return out
before=validate();install(m)
for n,p in m.named_parameters():p.requires_grad_(not n.startswith('vision.'))
opt=torch.optim.AdamW([p for p in m.parameters() if p.requires_grad],lr=1e-5,weight_decay=1e-4)
rng=torch.Generator().manual_seed(20261128);mean=m.action_mean.detach().clone();std=m.action_std.detach().clone();started=time.monotonic();updates=0
folder=OUT/'trained';folder.mkdir(exist_ok=False)
save(OUT/'task_status.json',dict(status='training',planned_updates=600,candidate='velocity_input_ablation'))
try:
 m.train();m.vision.eval()
 for step in range(1,601):
  if time.monotonic()-started>240:raise TimeoutError('240 second training budget exceeded')
  idx=dp.draw(pools,rng,size=12,repair=True);b={k:v[idx] for k,v in td.items()};args=tuple(b[k] for k in c.KEYS)
  opt.zero_grad(set_to_none=True);condition=m._condition(*args);pred=integrate(m,args,condition=condition)
  first=(((pred[:,0]-b['action'][:,0])/m.action_std)**2).mean();sequence=(((pred-b['action'])/m.action_std)**2).mean()
  norm=(b['action']-m.action_mean)/m.action_std;noise=torch.randn_like(norm);tau=torch.rand(len(idx),device='cuda');t=tau[:,None,None]
  velocity=m._predict_velocity_from_condition((1-t)*noise+t*norm,tau,*condition);rf=((velocity-(norm-noise))**2).mean()
  loss=first+.02*sequence+.002*rf;assert torch.isfinite(loss)
  loss.backward();gn=torch.nn.utils.clip_grad_norm_([p for p in m.parameters() if p.requires_grad],1.);assert torch.isfinite(gn);opt.step();updates=step
  row=dict(step=step,loss=float(loss.detach()),first=float(first.detach()),elapsed_s=time.monotonic()-started)
  with (folder/'training_curve.jsonl').open('a') as f:f.write(json.dumps(row)+'\n')
  if step%50==0:print(row,flush=True)
finally:
 torch.save(dict(model={k:v.detach().cpu() for k,v in m.state_dict().items()},action_mean=mean.cpu(),action_std=std.cpu(),optimizer=opt.state_dict(),sampler_rng=rng.get_state(),torch_rng=torch.get_rng_state(),cuda_rng=torch.cuda.get_rng_state_all(),actual_updates=updates,init_sha256=card['init_sha256'],candidate_policy='candidate_policy.install: zero velocity conditioning',training_card=card),folder/'checkpoint.pth')
 if updates!=600:record('training_failed_or_partial',dict(updates=updates,checkpoint=str(folder/'checkpoint.pth')))
after=validate();gate=all(v['mse']<=1.5*before[k]['mse']+.01 for k,v in after.items());assert torch.equal(m.action_mean,mean) and torch.equal(m.action_std,std)
result=dict(updates=updates,seconds=time.monotonic()-started,validation_before=before,validation_after=after,gate_passed=gate,checkpoint_sha256=sha(folder/'checkpoint.pth'),velocity_mask_training_and_inference=True,truth_inputs=False)
save(folder/'training_result.json',result);record('bounded_candidate_training_validation',result)
save(OUT/'task_status.json',dict(status='offline_gate_passed' if gate else 'stopped_offline_gate_failed',training_result=result))
if not gate:sys.exit(3)
# Finalize only the candidate checkpoint identity in the paired manifest.
plan=read(OUT/'candidate/frozen_plan.json');plan['checkpoints']['near_dit_sha256']=result['checkpoint_sha256'];save(OUT/'candidate/frozen_plan.json',plan)
armcard=read(OUT/'candidate/experiment_card.json');armcard['plan_sha256']=sha(OUT/'candidate/frozen_plan.json');save(OUT/'candidate/experiment_card.json',armcard)
