"""Matched-budget learned-policy fine tuning after all offline data gates pass."""
import os,sys,time,json,argparse
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3';sys.path[:0]=[str(P),str(OLD),str(ROOT)]
from common import read,save,record,sha,RUNTIME
os.environ.update(RUNTIME)
import campaign as c
import data_pipeline as dp
import surface_sampler
from model import integrate
import torch

def train(arm):
 manifest=read(P/'surface_teacher_windows_manifest.json');status=manifest['summary'];assert status['phase']=='ready' and len(status['source_receipts'])==12 and all(x['accepted'] for x in status['source_receipts']);new_path=P/'surface_teacher_windows.pt';assert sha(new_path)==status['dataset_sha256']
 for entry in status['source_receipts']:
  base=P/'surface_teacher_collection/data'/entry['id']
  for name,digest in entry['fingerprints'].items():assert sha(base/name)==digest,(entry['id'],name)
 assert set(status['train_targets'])=={'E40','E42'}
 if arm=='surface_data':
  control=read(P/'surface_train_original_data/result.json');assert control['training_code_sha256']==sha(Path(__file__)) and control['sampler_sha256']==sha(P/'surface_sampler.py') and control['surface_windows_sha256']==sha(new_path) and control['initial_checkpoint_sha256']==sha(P/'trained_original_data/checkpoint.pth') and control['original_data_sha256']==sha(OLD/'relative_windows.pt'),'control inputs drifted'
 c.torch_setup();torch.manual_seed(20261129);torch.cuda.manual_seed_all(20261129);e=c.evaluator();init=P/'trained_original_data/checkpoint.pth';c.checkpoint_load(e,init);model=e.model
 old_path=OLD/'relative_windows.pt';old=torch.load(old_path,map_location='cpu',weights_only=False);new=torch.load(new_path,map_location='cpu',weights_only=False);a={k:v.cuda() for k,v in old['train'].items()};b={k:v.cuda() for k,v in new['windows'].items()};train_ids=new['train_ids'];val_ids=new['validation_ids'];assert train_ids and val_ids;surface_pools=surface_sampler.build_pools(manifest['windows'],train_ids,val_ids)
 for k in (*c.KEYS,'action'):assert a[k].shape[1:]==b[k].shape[1:],(k,a[k].shape,b[k].shape)
 def validate():
  model.eval();total=0.;n=0
  with torch.no_grad():
   for i in range(0,len(val_ids),32):
    sample={k:v[val_ids[i:i+32]] for k,v in b.items()};pred=integrate(model,tuple(sample[k] for k in c.KEYS))[:,0];err=((pred-sample['action'][:,0])/model.action_std).square();total+=float(err.sum());n+=err.numel()
  return {'normalized_mse':total/n,'samples':n//3}
 initial=validate()
 for n,v in model.named_parameters():v.requires_grad_(not n.startswith('vision.'))
 optimizer=torch.optim.AdamW([v for v in model.parameters() if v.requires_grad],lr=1e-5,weight_decay=1e-4);rng=torch.Generator().manual_seed(20261129);new_rng=torch.Generator().manual_seed(101129);mean=model.action_mean.detach().clone();std=model.action_std.detach().clone();folder=P/('surface_train_'+arm);folder.mkdir(exist_ok=False);began=time.monotonic();model.train();model.vision.eval()
 for step in range(1,601):
  idx=dp.draw(old['pools'],rng,size=12,repair=True);batch={k:v[idx].clone() for k,v in a.items()};selected=surface_sampler.draw(surface_pools,new_rng,size=3)
  if arm=='surface_data':
   for k in batch:batch[k][:3]=b[k][selected]
  inp=tuple(batch[k] for k in c.KEYS);optimizer.zero_grad(set_to_none=True);cond=model._condition(*inp);pred=integrate(model,inp,condition=cond);first=(((pred[:,0]-batch['action'][:,0])/model.action_std)**2).mean();seq=(((pred-batch['action'])/model.action_std)**2).mean();norm=(batch['action']-model.action_mean)/model.action_std;noise=torch.randn_like(norm);tau=torch.rand(len(idx),device='cuda');t=tau[:,None,None];velocity=model._predict_velocity_from_condition((1-t)*noise+t*norm,tau,*cond);rf=((velocity-(norm-noise))**2).mean();loss=first+.02*seq+.002*rf;assert torch.isfinite(loss);loss.backward();assert torch.isfinite(torch.nn.utils.clip_grad_norm_([v for v in model.parameters() if v.requires_grad],1.));optimizer.step()
  if step%50==0:
   with (folder/'training_curve.jsonl').open('a') as f:f.write(json.dumps({'step':step,'loss':float(loss.detach()),'seconds':time.monotonic()-began})+'\n')
 after=validate();assert torch.equal(model.action_mean,mean) and torch.equal(model.action_std,std);checkpoint=folder/'checkpoint.pth';torch.save({'model':{k:v.detach().cpu() for k,v in model.state_dict().items()},'action_mean':mean.cpu(),'action_std':std.cpu(),'actual_updates':600,'arm':arm,'init_sha256':sha(init)},checkpoint)
 result={'arm':arm,'steps':600,'batch':12,'safe_replaced_slots':3 if arm=='surface_data' else 0,'seed':20261129,'checkpoint_sha256':sha(checkpoint),'initial_checkpoint_sha256':sha(init),'surface_windows_sha256':sha(new_path),'original_data_sha256':sha(old_path),'training_code_sha256':sha(Path(__file__)),'sampler_sha256':sha(P/'surface_sampler.py'),'surface_sampler_counts':surface_sampler.counts(surface_pools),'validation_before':initial,'validation_after':after,'elapsed_s':time.monotonic()-began,'truth_inputs':False,'limitation':'family-held-out E40/E42, which occur in earlier training; closed-loop development and independent tests remain necessary'};save(folder/'result.json',result);record('surface_matched_training',result);print(json.dumps(result),flush=True)
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('arm',choices=['original_data','surface_data']);train(parser.parse_args().arm)
