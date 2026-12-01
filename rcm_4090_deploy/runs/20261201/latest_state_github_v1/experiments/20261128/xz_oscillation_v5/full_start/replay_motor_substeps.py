"""Offline 2 ms motor replay; this module never controls the evaluation policy."""
import os,sys,json,select,traceback,argparse
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent;P=OUT.parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,record,save
from rcm.scene_v9 import RCMSceneV9

def replay(job,folder,limit=None):
 rows=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()]
 if limit is not None: rows=rows[:limit]
 else: assert len(rows)==1600
 scene=RCMSceneV9();scene.enable_motor_execution();scene.reset_motor_time(0.);backend=scene.motor_execution.backend;cls=backend.__class__;original=cls.step;collected=[]
 def capture(self,dt,now_s=None):
  v=original(self,dt,now_s);collected.append(scene.robot_to_world(np.asarray(self.tip_mm(),dtype=float)).copy());return v
 cls.step=capture;all_points=[]
 try:
  for i,r in enumerate(rows):
   saved=r['event']['motor_record'];assert list(backend.robot)==saved['actual_before_robot_ABCE'],(job,i,'before')
   collected.clear();prepared=scene.motor_execution.preview_robot(saved['requested_robot_ABCE'],saved['duration_s']);assert len(collected)==25,(job,i,len(collected));assert list(prepared.backend.robot)==saved['actual_after_robot_ABCE'],(job,i,'after');scene.apply_prepared_motor(prepared)
   np.testing.assert_allclose(scene.site_mm('needle_tip'),r['post']['needle_site_world_mm'],atol=1e-8,rtol=0,err_msg=f'{job} cycle {i+1}')
   np.testing.assert_allclose(collected[-1],r['post']['needle_site_world_mm'],atol=1e-8,rtol=0,err_msg=f'{job} inner cycle {i+1}')
   all_points.append(np.stack(collected))
 finally:cls.step=original;scene.close()
 return np.stack(all_points)

def audit():
 jobs=read(OUT/'frozen_plan.json')['jobs'];results=[]
 for job in jobs:
  folder=OUT/'tasks'/job['id']
  if not (folder/'summary.json').exists():results.append({'job':job['id'],'status':'missing_or_failed'});continue
  try:
   points=replay(job['id'],folder);fork=P/'eval_expand_original_data/dit/tasks'/job['id']/'fork_receipt.json'
   if not fork.exists():fork=P/'eval_retry_original_data/dit/tasks'/job['id']/'fork_receipt.json'
   eye=read(fork)['eye_reference'];u=((points.reshape(-1,3)-np.array(eye['center_mm']))@np.array(eye['rotation']))/np.array(eye['radii_mm']);radius=np.linalg.norm(u,axis=1);outside=(radius>1)&(u[:,2]>=.9);np.savez_compressed(folder/'offline_motor_replay_2ms.npz',tip_world_mm=points)
   r={'job':job['id'],'status':'completed','replayed_cycles':len(points),'replayed_samples':len(u),'outside_samples':int(outside.sum()),'outside_last200_samples':int(outside.reshape(-1,25)[-200:].sum()),'max_radial_outside_um_approx':float(max(0,np.max((radius[outside]-1)*12000))) if outside.any() else 0.};save(folder/'offline_motor_replay_2ms_summary.json',r)
  except Exception as e:r={'job':job['id'],'status':'replay_failed','error':repr(e),'traceback':traceback.format_exc()};save(folder/'offline_motor_replay_2ms_failure.json',r)
  results.append(r)
  save(OUT/'offline_motor_replay_2ms_progress.json',{'finished':len(results),'planned':len(jobs),'results':results})
 done=[r for r in results if r['status']=='completed'];report={'planned':len(jobs),'completed':len(done),'outside_episodes':sum(r['outside_samples']>0 for r in done),'results':results,'qualification':'Exact recorded motor commands replayed with encoder and position checks, 2 ms discrete samples. Ellipsoid proxy is not physical retina; intersample safety not guaranteed.'};save(OUT/'offline_motor_replay_2ms_audit.json',report);record('full_start_offline_motor_replay_2ms',report)

if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--test-source');a.add_argument('--wait-for-batch',action='store_true');args=a.parse_args()
 if args.test_source:
  pts=replay('preflight',Path(args.test_source),limit=20);assert pts.shape==(20,25,3);record('motor_replay_preflight',{'passed':True,'cycles':len(pts),'source':args.test_source});print('PREFLIGHT PASSED',pts.shape,flush=True)
 else:
  if args.wait_for_batch:
   pid=read(OUT/'full_start_launch.json')['pid'];fd=os.pidfd_open(pid);select.select([fd],[],[]);os.close(fd)
  audit()
