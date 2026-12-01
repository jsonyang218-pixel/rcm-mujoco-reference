"""Offline policy sensitivity probes; ablations are never used to control."""
import os,sys,json
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3'
sys.path[:0]=[str(OLD),str(ROOT)]
os.environ.update(CUDA_VISIBLE_DEVICES='0',MUJOCO_GL='egl',RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
import campaign as c
c.OUT=OUT
import torch,numpy as np
from model import integrate
c.torch_setup();e=c.evaluator();c.checkpoint_load(e,OLD/'candidate2/checkpoint.pth');m=e.model
results=[]
for target in ['G00','G06','G07']:
 for seed in [1926112701,1926112702]:
  job=f'{target}_s{seed}';rr=[json.loads(x) for x in (ROOT/'runs/20261128/nearfield_matched_surface_v2/dit/tasks'/job/'cycles.jsonl').read_text().splitlines()]
  ids=list(range(40,240,10));state=torch.tensor([[rr[i-1]['pre']['state_deg_deg_mm'],rr[i]['pre']['state_deg_deg_mm']] for i in ids],device='cuda',dtype=torch.float32)
  octs=torch.tensor([[rr[i-1]['pre']['signed_OCT_mm'],rr[i]['pre']['signed_OCT_mm']] for i in ids],device='cuda',dtype=torch.float32)
  vel=(state[:,-1]-state[:,-2])/.05;prev=torch.tensor([rr[i]['pre']['previous_accepted_deg_deg_mm'] for i in ids],device='cuda',dtype=torch.float32)
  args=(torch.zeros(len(ids),2,1,device='cuda'),state,octs,vel,prev)
  with torch.no_grad():
   pred=integrate(m,args)[:,0];outputs={'original':pred.cpu().tolist()}
   for name in ['zero_velocity','zero_previous_action','repeat_current_OCT','zero_motion_repeat_current_OCT']:
    ar=list(args)
    if name in ['zero_velocity','zero_motion_repeat_current_OCT']:ar[3]=torch.zeros_like(vel)
    if name in ['zero_previous_action','zero_motion_repeat_current_OCT']:ar[4]=torch.zeros_like(prev)
    if name in ['repeat_current_OCT','zero_motion_repeat_current_OCT']:ar[2]=octs[:,-1:].expand(-1,2,-1)
    outputs[name]=integrate(m,tuple(ar))[:,0].cpu().tolist()
  results.append(dict(job=job,cycles=[i+1 for i in ids],outputs=outputs,max_original_vs_saved=float(np.max(abs(pred.cpu().numpy()-np.array([rr[i]['action']['raw_deg_deg_mm'] for i in ids]))))))
  print(job,results[-1]['max_original_vs_saved'],flush=True)
# Training hold/recovery predictions use only original training data, no fitting.
data=torch.load(OLD/'relative_windows.pt',map_location='cpu',weights_only=False)
training={}
with torch.no_grad():
 for name,ids in data['pools'].items():
  ids=ids[::max(1,len(ids)//128)][:128];pred=[]
  for k in range(0,len(ids),16):pred.append(integrate(m,tuple(data['train'][key][ids[k:k+16]].cuda() for key in c.KEYS))[:,0].cpu())
  pred=torch.cat(pred).numpy();label=data['train']['action'][ids,0].numpy()
  training[name]=dict(n=len(ids),indices=ids,mean_abs_prediction=np.mean(abs(pred),0).tolist(),mean_abs_label=np.mean(abs(label),0).tolist(),mae=np.mean(abs(pred-label),0).tolist(),C_prediction_label_correlation=float(np.corrcoef(pred[:,2],label[:,2])[0,1]),prediction=pred.tolist(),label=label.tolist())
c.save(OUT/'policy_probe.json',dict(checkpoint_sha256=c.sha(OLD/'candidate2/checkpoint.pth'),probes=results,training=training,offline_only=True,eval_updates=0))
c.record('offline_policy_sensitivity',dict(jobs=6,states_per_job=20,training_pools={k:v['n'] for k,v in training.items()},max_action_readback_difference=max(r['max_original_vs_saved'] for r in results),artifact=str(OUT/'policy_probe.json'),control_episodes=0,training_updates=0))
