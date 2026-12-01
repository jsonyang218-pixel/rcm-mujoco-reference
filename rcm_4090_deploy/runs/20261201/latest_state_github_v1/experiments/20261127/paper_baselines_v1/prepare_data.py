"""Trace exactly v3's 5941 real continuous E40/E42 windows, recover real images."""
import sys,os,time
from common import *
sys.path.insert(0,str(ROOT))
import torch,numpy as np
from PIL import Image
SOURCE=ROOT/'runs/20261127/dit_quantization_recovery_v3'
def main():
 begin=time.monotonic();manifest=read(SOURCE/'relative_window_manifest.json');meta=manifest['train'];data=torch.load(SOURCE/'relative_windows.pt',map_location='cpu',weights_only=False)['train']
 assert {m['target'] for m in meta}=={'E40','E42'};assert len(meta)==len(data['action'])
 folder=OUT/'data';folder.mkdir(exist_ok=True)
 images=np.lib.format.open_memmap(folder/'real_rgb84_uint8.npy',mode='w+',dtype=np.uint8,shape=(len(meta),2,3,84,84))
 sources={};frames={};image_cache={};traces=[]
 for i,m in enumerate(meta):
  src=Path(m['source']);key=str(src)
  if key not in sources:
   obs=[json.loads(s) for s in (src/'observations.jsonl').read_text().splitlines()];actions=[json.loads(s) for s in (src/'actions.jsonl').read_text().splitlines()]
   summ=read(src/'summary.json');assert summ['status']=='completed'
   sources[key]=dict(obs=obs,actions=actions,hashes={name:sha(src/name) for name in ('observations.jsonl','actions.jsonl','summary.json')})
  s=sources[key];obs=s['obs'];actions=s['actions'];j=m['pre_observation']
  assert m['padding']==0;assert all(actions[k]['pre_observation']==k and actions[k]['post_observation']==k+1 for k in range(j,j+16))
  assert all(abs(obs[k]['time_s']-obs[k-1]['time_s']-.05)<1e-9 for k in range(j,j+16))
  torch.testing.assert_close(data['action'][i],torch.tensor([a['accepted_deg_deg_mm'] for a in actions[j:j+16]],dtype=torch.float32),atol=0,rtol=0)
  torch.testing.assert_close(data['observation.oct'][i],torch.tensor([obs[j-1]['signed_OCT_mm'],obs[j]['signed_OCT_mm']],dtype=torch.float32),atol=0,rtol=0)
  torch.testing.assert_close(data['observation.previous_action'][i],torch.tensor(actions[j-1]['accepted_deg_deg_mm'],dtype=torch.float32),atol=0,rtol=0)
  state=torch.tensor([obs[j-1]['state_deg_deg_mm'],obs[j]['state_deg_deg_mm']],dtype=torch.float32)
  torch.testing.assert_close(data['observation.velocity'][i],(state[-1]-state[-2])/.05,atol=0,rtol=0)
  for t,path in enumerate(m['image_paths']):
   path=Path(path);ps=str(path)
   if ps not in frames:
    digest=sha(path);assert digest==obs[j-1+t]['rgb_sha256'];frames[ps]=dict(sha256=digest,source_episode=key,observation_index=j-1+t)
    with Image.open(path) as im:image_cache[ps]=np.asarray(im.convert('RGB').resize((84,84),Image.Resampling.BILINEAR)).transpose(2,0,1).copy()
   images[i,t]=image_cache[ps]
  traces.append(dict(index=i,target=m['target'],source=key,pre_observation=j,input_observations=[j-1,j],label_action_indices=list(range(j,j+16)),frame_paths=m['image_paths'],source_kind=m.get('source_kind'),label='same-tick genuine accepted G10 ABC',padding=0))
 images.flush()
 torch.save(data,folder/'training_tensors.pt')
 dependency=dict(time=now(),source_tensor=str(SOURCE/'relative_windows.pt'),source_tensor_sha256=sha(SOURCE/'relative_windows.pt'),source_manifest=str(SOURCE/'relative_window_manifest.json'),source_manifest_sha256=sha(SOURCE/'relative_window_manifest.json'),sources={k:v['hashes'] for k,v in sources.items()},real_rgb_frames=frames,windows=traces,training_targets=['E40','E42'],development_used=False,G_evaluation_used=False,normalization_from='training tensors only',image_resize='real RGB bilinear84x84; downstream native crop76; no synthetic frames',masked_image_placeholder_replaced=True,absolute_ABC_used=False,unique_rgb_frames=len(frames),num_windows=len(meta),full_original_action_horizon=16,flow_used_prefix_horizon=4,all_same_tick_labels_verified=True,all_frame_hashes_verified=True)
 save(folder/'data_dependency_manifest.json',dependency)
 result=dict(status='passed',time=now(),training_windows=len(meta),unique_rgb_frames=len(frames),episodes=len(sources),training_targets=['E40','E42'],source_sha256=dependency['source_tensor_sha256'],data_sha256=sha(folder/'training_tensors.pt'),images_sha256=sha(folder/'real_rgb84_uint8.npy'),manifest_sha256=sha(folder/'data_dependency_manifest.json'),elapsed_s=time.monotonic()-begin,scope='same exact v3 window selection; subset is near-target continuous recovery/hold, not full standard-start coverage')
 save(folder/'data_ready.json',result);record('real_training_data_preflight_passed',result,folder)
if __name__=='__main__':
 try:main()
 except BaseException as e:
  import traceback
  record('real_training_data_preflight_failed',dict(error=repr(e),traceback=traceback.format_exc()),OUT/'data');raise
