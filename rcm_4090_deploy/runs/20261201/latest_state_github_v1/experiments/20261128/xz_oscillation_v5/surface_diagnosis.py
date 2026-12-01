"""Offline 2 ms surface audit; no effect on learned controller."""
import json,sys,statistics
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P));from common import read,save,record
exp=read(P/'expand_status.json');jobs=[x['job'] for x in exp['results']]+[f'{t}_s{s}' for t in ['G00','G06','G07'] for s in [1926112701,1926112702]];assert len(jobs)==len(set(jobs))==20
rows=[]
for j in jobs:
 folder=(P/'eval_retry_original_data/dit/tasks'/j) if j.startswith(('G00_','G06_','G07_')) else (P/'eval_expand_original_data/dit/tasks'/j)
 summ=read(folder/'summary.json');fork=read(folder/'fork_receipt.json');rr=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];tip=np.load(folder/'g10_inner_25_steps.npz')['tip_world_mm'];assert tip.shape==(240,25,3)
 eye=fork['eye_reference'];center=np.array(eye['center_mm']);R=np.array(eye['rotation']);rad=np.array(eye['radii_mm']);target=np.array(summ['job']['target_world_mm']);u=((tip.reshape(-1,3)-center)@R)/rad;radius=np.linalg.norm(u,axis=1);cap=u[:,2]>=.9;outside=(radius>1)&cap;ut=((target-center)@R)/rad;target_offset=(np.linalg.norm(ut)-1)*12000
 q=tip.reshape(-1,3); grad=(ut/rad)@R.T; normal=grad/np.linalg.norm(grad);normal_error=(q-target)@normal*1000;post_error=np.array([r['post']['true_error_um'] for r in rr]);assert abs(max(post_error[-200:])-summ['metrics']['last200_max_post_error_um'])<1e-6
 first=np.flatnonzero(outside); initial=bool(fork['initial_surface']['outside_posterior_proxy']);final_offset=(radius[-1]-1)*12000
 rows.append(dict(job=j,initial_outside=initial,target_radial_offset_um=float(target_offset),final_radial_offset_um=float(final_offset),outside_samples=int(outside.sum()),outside_last200_samples=int(outside.reshape(240,25)[-200:].sum()),first_outside_cycle=int(first[0]//25+1) if len(first) else None,first_outside_2ms_step=int(first[0]+1) if len(first) else None,max_outside_radial_um=float(max(0,np.max((radius[outside]-1)*12000))) if outside.any() else 0.,mean_normal_error_last200_um=float(np.mean(normal_error.reshape(240,25)[-200:])),terminal_error_um=float(post_error[-1]),last200_max_um=float(max(post_error[-200:]))))
result=dict(episodes=len(rows),outside_episodes=sum(r['outside_samples']>0 for r in rows),initial_outside=sum(r['initial_outside'] for r in rows),initial_inside_later_outside=sum(not r['initial_outside'] and r['outside_samples']>0 for r in rows),outside_last200_episodes=sum(r['outside_last200_samples']>0 for r in rows),target_offset_um_minmax=[min(r['target_radial_offset_um'] for r in rows),max(r['target_radial_offset_um'] for r in rows)],max_radial_offset_um=max(r['max_outside_radial_um'] for r in rows),per_episode=rows,caveats='2ms discrete samples of posterior ellipsoid proxy, not physical retinal contact; radial distance uses fixed 12mm approximation; target poses near surface and outside test uses strict > 1.')
save(P/'surface_diagnosis.json',result);record('surface_diagnosis',result);print(json.dumps({k:v for k,v in result.items() if k!='per_episode'},ensure_ascii=False));print('PER_EPISODE',json.dumps(rows,ensure_ascii=False))
