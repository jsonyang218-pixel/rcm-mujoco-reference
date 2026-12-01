"""Matched-budget continuation: replace 25% of original sample slots with new teacher windows."""
import os,sys,time,json,argparse
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3'
sys.path[:0]=[str(OUT),str(OLD),str(ROOT)]
os.environ.update(CUDA_VISIBLE_DEVICES='0',MUJOCO_GL='egl',RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
from common import save,read,sha,record
import campaign as c
c.OUT=OUT
import torch,numpy as np
import data_pipeline as dp
from model import integrate
p=argparse.ArgumentParser();p.add_argument('arm',choices=['original_data','mixed_data']);args=p.parse_args();arm=args.arm
assert read(OUT/'teacher_summary.json')['teacher_label_proposal_valid']
assert read(OUT/'data_pipeline_status.json')['phase']=='windows_ready'
torch=c.torch_setup();torch.manual_seed(20261129);torch.cuda.manual_seed_all(20261129)
e=c.evaluator();orig=OLD/'candidate2/checkpoint.pth';c.checkpoint_load(e,orig);m=e.model
old=torch.load(OLD/'relative_windows.pt',map_location='cpu',weights_only=False);new=torch.load(OUT/'teacher_windows.pt',map_location='cpu',weights_only=False)
a={k:v.cuda() for k,v in old['train'].items()};b={k:v.cuda() for k,v in new['windows'].items()};train=new['train_ids'];val=new['validation_ids'];assert train and val
for k in (*c.KEYS,'action'):assert a[k].shape[1:]==b[k].shape[1:],(k,a[k].shape,b[k].shape)
def validate():
 m.eval();total=0.;n=0
 with torch.no_grad():
  for i in range(0,len(val),32):
   sample={k:v[val[i:i+32]] for k,v in b.items()}; pred=integrate(m,tuple(sample[k] for k in c.KEYS))[:,0];err=((pred-sample['action'][:,0])/m.action_std).square();total+=float(err.sum());n+=err.numel()
 return dict(mse=total/n,n=n//3)
initial=validate()
for n,v in m.named_parameters():v.requires_grad_(not n.startswith('vision.'))
opt=torch.optim.AdamW([v for v in m.parameters() if v.requires_grad],lr=1e-5,weight_decay=1e-4);rng=torch.Generator().manual_seed(20261129);rngnew=torch.Generator().manual_seed(101129);mean=m.action_mean.detach().clone();std=m.action_std.detach().clone();folder=OUT/('trained_'+arm);folder.mkdir(exist_ok=False);start=time.monotonic();m.train();m.vision.eval()
for step in range(1,601):
 idx=dp.draw(old['pools'],rng,size=12,repair=True);batch={k:v[idx].clone() for k,v in a.items()}
 if arm=='mixed_data':
  sel=[train[int(torch.randint(len(train),(1,),generator=rngnew))] for _ in range(3)]
  for k in batch:batch[k][:3]=b[k][sel]
 else:torch.randint(len(train),(3,),generator=rngnew)
 inp=tuple(batch[k] for k in c.KEYS);opt.zero_grad(set_to_none=True);cond=m._condition(*inp);pred=integrate(m,inp,condition=cond);first=(((pred[:,0]-batch['action'][:,0])/m.action_std)**2).mean();seq=(((pred-batch['action'])/m.action_std)**2).mean();norm=(batch['action']-m.action_mean)/m.action_std;noise=torch.randn_like(norm);tau=torch.rand(len(idx),device='cuda');t=tau[:,None,None];velocity=m._predict_velocity_from_condition((1-t)*noise+t*norm,tau,*cond);rf=((velocity-(norm-noise))**2).mean();loss=first+.02*seq+.002*rf;assert torch.isfinite(loss);loss.backward();assert torch.isfinite(torch.nn.utils.clip_grad_norm_([v for v in m.parameters() if v.requires_grad],1.));opt.step()
 if step%50==0:
  with (folder/'training_curve.jsonl').open('a') as f:f.write(json.dumps(dict(step=step,loss=float(loss.detach()),seconds=time.monotonic()-start))+'\n')
after=validate();assert torch.equal(m.action_mean,mean) and torch.equal(m.action_std,std)
ckpt=folder/'checkpoint.pth';torch.save(dict(model={k:v.detach().cpu() for k,v in m.state_dict().items()},action_mean=mean.cpu(),action_std=std.cpu(),actual_updates=600,arm=arm,init_sha256=sha(orig)),ckpt)
result=dict(arm=arm,steps=600,batch=12,mixed_slots=3 if arm=='mixed_data' else 0,seed=20261129,initial_checkpoint_sha256=sha(orig),checkpoint_sha256=sha(ckpt),teacher_data_sha256=sha(OUT/'teacher_windows.pt'),validation_before=initial,validation_after=after,elapsed_s=time.monotonic()-start,truth_inputs=False,notes='holdout families unseen in new data training but warm start has used E40/E42; not an independent test')
save(folder/'result.json',result);record('matched_budget_training',result);print(json.dumps(result,indent=2))
