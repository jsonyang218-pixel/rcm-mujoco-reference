"""Offline motor replay counterfactual at 120um from historical development runs."""
import os,sys,json,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME)
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import choose,coordinates,UNIT

def replay(job):
 source=ROOT/'runs/20261127/dit_v3_generalization_v1/tasks'/job;rows=[json.loads(x) for x in (source/'cycles.jsonl').read_text().splitlines()];index=next(i for i,r in enumerate(rows) if r['pre']['signed_OCT_mm'][3]>.5 and np.linalg.norm(r['pre']['signed_OCT_mm'][:3])<=.120);eye=read(P/'eval_expand_original_data/dit/tasks'/job/'fork_receipt.json')['eye_reference'];target=np.array(rows[0]['post']['target_world_mm']);scene=RCMSceneV9();cls=None;original=None
 try:
  scene.set_target_world(target);scene.enable_motor_execution();scene.reset_motor_time(0.)
  for i,row in enumerate(rows[:index]):
   m=row['event']['motor_record'];assert list(scene.motor_execution.backend.robot)==m['actual_before_robot_ABCE'];pr=scene.motor_execution.preview_robot(m['requested_robot_ABCE'],m['duration_s']);assert list(pr.backend.robot)==m['actual_after_robot_ABCE'];scene.apply_prepared_motor(pr);np.testing.assert_allclose(scene.site_mm('needle_tip'),row['post']['needle_site_world_mm'],rtol=0,atol=1e-8)
  tip=scene.site_mm('needle_tip');np.testing.assert_allclose(tip,rows[index]['pre']['needle_site_world_mm'],rtol=0,atol=1e-8);u=coordinates(tip,eye);start_out=bool(np.linalg.norm(u)>1 and u[2]>=.9);first_error=float(np.linalg.norm(tip-target)*1000);alternatives=[]
  for i in range(3):
   a=choose(scene,target,eye);path=np.array(a.pop('preview_tip_world_mm'));pr=scene.motor_execution.preview(scene.current_task()+np.array(a['action_deg_deg_mm'])*UNIT,.05);assert pr.record['actual_after_robot_ABCE']==a['predicted_motor_record']['actual_after_robot_ABCE'];scene.apply_prepared_motor(pr);np.testing.assert_allclose(scene.site_mm('needle_tip'),path[-1],rtol=0,atol=1e-8);alternatives.append({'cycle':i+1,'outside_samples':a['preview_outside_samples'],'feasible':a['preview_feasible'],'error_um':float(np.linalg.norm(scene.site_mm('needle_tip')-target)*1000),'action_deg_deg_mm':a['action_deg_deg_mm']})
  return {'job':job,'status':'completed','historical_switch_cycle':index+1,'initial_error_um':first_error,'initial_outside':start_out,'alternative':alternatives,'qualification':'Privileged geometry-based actions are offline counterfactual only; future neural behavior not tested.'}
 finally:scene.close()
if __name__=='__main__':
 cases=[]
 for j in ['G02_s1926112701','G02_s1926112702']:
  try:r=replay(j)
  except BaseException as e:r={'job':j,'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
  cases.append(r);record('switch120_counterfactual_case',r)
 out={'cases':cases,'scope':'Saved historical far-network development trajectories. 2ms proxy samples; not a policy or physical-safety test.'};save(P/'switch120_counterfactual.json',out);record('switch120_counterfactual_done',out)
