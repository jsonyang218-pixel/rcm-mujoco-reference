"""Offline diagnostic for near-policy input similarity vs surface-side label.
The metric is descriptive; it does not establish a fundamental impossibility.
"""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P));from common import read,save,record
jobs=[x['job'] for x in read(P/'expand_status.json')['results']]+[f'{t}_s{s}' for t in ['G00','G06','G07'] for s in [1926112701,1926112702]];features=[];surface=[];metadata=[]
for job in jobs:
 folder=(P/'eval_retry_original_data/dit/tasks'/job) if job.startswith(('G00_','G06_','G07_')) else (P/'eval_expand_original_data/dit/tasks'/job);fork=read(folder/'fork_receipt.json');eye=fork['eye_reference'];center=np.array(eye['center_mm']);R=np.array(eye['rotation']);rad=np.array(eye['radii_mm']);rows=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()]
 for i in range(1,len(rows)):
  pre=rows[i]['pre'];prev=rows[i-1]['pre'];o=np.array(pre['signed_OCT_mm']);old=np.array(prev['signed_OCT_mm']);
  if o[3]<.5 or old[3]<.5:continue
  vel=np.array(pre['actual_velocity_deg_deg_mm_s']);last=np.array(pre['previous_accepted_deg_deg_mm']);x=np.concatenate([old[:3]/.05,o[:3]/.05,vel/.1,last/.005]);tip=np.array(pre['needle_site_world_mm']);u=((tip-center)@R)/rad;offset=(np.linalg.norm(u)-1)*12000
  if u[2]<.9:continue
  features.append(x);surface.append(offset);metadata.append({'job':job,'target':job.split('_')[0],'cycle':i+1,'offset_um_approx':float(offset)})
X=np.array(features);y=np.array(surface);bytarget={t:np.array([i for i,m in enumerate(metadata) if m['target']==t]) for t in sorted({m['target'] for m in metadata})};nearest=[]
for t,inds in bytarget.items():
 others=np.array([i for i,m in enumerate(metadata) if m['target']!=t]);tree=cKDTree(X[others]);d,j=tree.query(X[inds],k=1)
 for i,dist,which in zip(inds,d,j):
  k=int(others[int(which)]);nearest.append({'a':metadata[int(i)],'b':metadata[k],'normalized_input_distance':float(dist),'opposite_surface_sides':bool(y[i]*y[k]<0),'offset_difference_um_approx':float(abs(y[i]-y[k]))})
strong=[v for v in nearest if v['normalized_input_distance']<.1 and v['opposite_surface_sides'] and v['offset_difference_um_approx']>=2.];strong.sort(key=lambda x:x['normalized_input_distance']);r={'samples':len(metadata),'target_count':len(bytarget),'normalization':'two valid OCT xyz in 0.05 mm units; actual ABC velocity in 0.1 units/s; previous accepted action in 0.005 units; RGB and absolute state masked by near-policy implementation','cross_target_nearest_opposite_surface_gap2um_distance_below_0_1':len(strong),'examples':strong[:12],'limitations':'Descriptive nearest-neighbor diagnostic, not exact equality or a proof of unobservability. Radial offset approximates the ellipsoid proxy; no inference on physical retina.'};save(P/'observation_alias_diagnosis.json',r);record('observation_alias_diagnosis',r);print(json.dumps(r))
