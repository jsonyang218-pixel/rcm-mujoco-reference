"""Read matched rollouts and verify true XYZ and inner-sample surface metrics."""
import json,numpy as np,statistics
from common import OUT,ROOT,read,save,record
BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2'
jobs=[f'{t}_s{s}' for t in ['G00','G06','G07'] for s in [1926112701,1926112702]]
results=[]
for job in jobs:
 signatures=[]
 for arm in ('baseline','original_data','mixed_data'):
  folder=(BASE/'dit/tasks'/job) if arm=='baseline' else (OUT/('eval_retry_'+arm)/'dit/tasks'/job)
  d=read(folder/'summary.json');r=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];assert len(r)==240
  fork=read(folder/'fork_receipt.json');signatures.append((fork['input_signature_sha256'],fork['frozen_state_sha256']))
  pts=np.array([x['post']['needle_site_world_mm'] for x in r]);target=np.array(d['job']['target_world_mm']);err=(pts-target)*1000;dist=np.linalg.norm(err,axis=1);step=np.linalg.norm(np.diff(pts,axis=0)*1000,axis=1);e=fork['eye_reference'];c=np.array(e['center_mm']);R=np.array(e['rotation']);rad=np.array(e['radii_mm']);inner=np.load(folder/'g10_inner_25_steps.npz')['tip_world_mm'];assert inner.shape==(240,25,3);u=((inner.reshape(-1,3)-c)@R)/rad;cross=int(np.sum((np.linalg.norm(u,axis=1)>1)&(u[:,2]>=.9)));m=d['metrics'];assert cross==m['inner_2ms_outside_posterior_proxy_samples'];assert abs(max(dist[-200:])-m['last200_max_post_error_um'])<1e-6
  last=err[-200:];dx=np.diff(pts[-201:],axis=0)*1000
  reversals=[int(np.sum(np.sign(dx[1:,i])*np.sign(dx[:-1,i])<0)) for i in (0,2)]
  results.append(dict(job=job,arm=arm,endpoint_um=float(dist[-1]),last200_max_um=float(max(dist[-200:])),pass20=bool(max(dist[-200:])<=20),x_range_um=float(np.ptp(last[:,0])),z_range_um=float(np.ptp(last[:,2])),x_reversals=reversals[0],z_reversals=reversals[1],last200_mean_step_um=float(np.mean(step[-200:])),inner_outside_samples=cross,initial_outside=m['initial_was_outside_posterior_proxy']))
 assert len(set(signatures))==1,(job,signatures)
agg={}
for arm in ('baseline','original_data','mixed_data'):
 a=[x for x in results if x['arm']==arm];agg[arm]=dict(episodes=len(a),pass20=sum(x['pass20'] for x in a),median_endpoint_um=statistics.median(x['endpoint_um'] for x in a),median_last200_max_um=statistics.median(x['last200_max_um'] for x in a),mean_step_um=statistics.mean(x['last200_mean_step_um'] for x in a),mean_x_range_um=statistics.mean(x['x_range_um'] for x in a),mean_z_range_um=statistics.mean(x['z_range_um'] for x in a),outside_episodes=sum(x['inner_outside_samples']>0 for x in a))
result={'jobs':jobs,'aggregate':agg,'per_episode':results,'initial_signatures_matched':True,'scope':'Development 50um starts; motor substeps sampled at 2ms; surface is proxy, not physical retina.'};save(OUT/'paired_analysis.json',result);record('paired_independent_analysis',result);print(json.dumps(agg,indent=2))
