"""Wait for the existing batch process to exit, then audit its saved 50ms trajectories."""
import os,sys,json,select,statistics,traceback
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent;P=OUT.parent;sys.path.insert(0,str(P))
from common import record,save
pid=json.loads((OUT/'full_start_launch.json').read_text())['pid']
fd=os.pidfd_open(pid);select.select([fd],[],[]);os.close(fd)
try:
 plan=json.loads((OUT/'frozen_plan.json').read_text()); rows=[]
 for job in plan['jobs']:
  folder=OUT/'tasks'/job['id'];f=folder/'summary.json'
  if not f.exists():rows.append({'job':job['id'],'status':'missing_or_failed'});continue
  s=json.loads(f.read_text());cycles=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];assert len(cycles)==1600 and s['status']=='completed'
  pts=np.array([x['post']['needle_site_world_mm'] for x in cycles]);target=np.array(cycles[0]['post']['target_world_mm']);errors=np.linalg.norm((pts-target)*1000,axis=1);assert abs(float(max(errors[-200:]))-s['metrics']['last200_max_post_error_um'])<1e-6
  fork=(P/'eval_expand_original_data/dit/tasks'/job['id']/'fork_receipt.json')
  if not fork.exists():fork=P/'eval_retry_original_data/dit/tasks'/job['id']/'fork_receipt.json'
  eye=json.loads(fork.read_text())['eye_reference'];u=((pts-np.array(eye['center_mm']))@np.array(eye['rotation']))/np.array(eye['radii_mm']);radius=np.linalg.norm(u,axis=1);cross=(radius>1)&(u[:,2]>=.9)
  rows.append({'job':job['id'],'status':'completed','last200_max_um':float(max(errors[-200:])),'endpoint_um':float(errors[-1]),'pass20':bool(max(errors[-200:])<=20),'outside_50ms_samples':int(cross.sum()),'max_radial_outside_um_approx':float(max(0,np.max((radius[cross]-1)*12000))) if cross.any() else 0.,'route_counts':s['route_counts']})
 done=[r for r in rows if r['status']=='completed'];report={'planned':len(rows),'completed':len(done),'pass20':sum(r['pass20'] for r in done),'outside_50ms_episodes':sum(r['outside_50ms_samples']>0 for r in done),'per_episode':rows,'qualification':'Development targets; 50ms positions only, not substep or continuous safety. Ellipsoid proxy is not the physical retina.'};save(OUT/'independent_50ms_audit.json',report);record('full_start_independent_50ms_audit',report)
except BaseException as e:
 result={'error':repr(e),'traceback':traceback.format_exc()};save(OUT/'independent_50ms_audit_failure.json',result);record('full_start_independent_audit_failed',result);raise
