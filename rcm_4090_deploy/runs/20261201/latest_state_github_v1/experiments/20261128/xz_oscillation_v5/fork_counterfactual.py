"""Offline privileged action counterfactual on saved development forks; no training."""
import sys,os,json,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME)
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import choose,coordinates,UNIT

def run(job):
 base=P/'eval_expand_original_data';folder=base/'dit/tasks'/job;fork=read(folder/'fork_receipt.json');prefix=read(base/fork['job']['fork']['prefix_path']);rows=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];eye=fork['eye_reference'];world=np.asarray(fork['target_world_mm']);scene=RCMSceneV9()
 try:
  scene.set_target_world(world);scene.enable_motor_execution();scene.reset_motor_time(0.)
  for r in prefix['cycles']:
   assert list(scene.motor_execution.backend.robot)==r['before']['encoder_ABCE'];q=scene.current_task()+np.asarray(r['accepted_action_deg_deg_mm'])*UNIT;prepared=scene.motor_execution.preview_robot(r['requested_robot_ABCE'],.05,requested_task=q);scene.apply_prepared_motor(prepared);assert list(scene.motor_execution.backend.robot)==r['after']['encoder_ABCE'];np.testing.assert_allclose(scene.site_mm('needle_tip'),r['after']['needle_site_world_mm'],atol=1e-8,rtol=0)
  np.testing.assert_allclose(scene.site_mm('needle_tip'),rows[0]['pre']['needle_site_world_mm'],atol=1e-8,rtol=0);np.testing.assert_allclose(scene.motor_execution.actual_velocity*([180/np.pi,180/np.pi,1000]),rows[0]['pre']['actual_velocity_deg_deg_mm_s'],atol=1e-10,rtol=0)
  actual=np.load(folder/'g10_inner_25_steps.npz')['tip_world_mm'][:3];u=coordinates(actual,eye);actual_outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);counter=[]
  for i in range(3):
   d=choose(scene,world,eye);points=np.array(d.pop('preview_tip_world_mm'));command=np.asarray(d['action_deg_deg_mm']);motion=scene.motor_execution.preview(scene.current_task()+command*UNIT,.05);assert motion.record['actual_after_robot_ABCE']==d['predicted_motor_record']['actual_after_robot_ABCE'];scene.apply_prepared_motor(motion);np.testing.assert_allclose(scene.site_mm('needle_tip'),points[-1],atol=1e-8,rtol=0);d.pop('predicted_motor_record');counter.append({'cycle':i+1,'outside_samples':d['preview_outside_samples'],'action_deg_deg_mm':d['action_deg_deg_mm'],'error_um':float(np.linalg.norm(scene.site_mm('needle_tip')-world)*1000),'candidate_count':d['candidate_count']})
  return {'job':job,'status':'completed','prefix_cycles':len(prefix['cycles']),'original_three_cycles_outside_samples':int(actual_outside.sum()),'original_first_cycle_outside_samples':int(actual_outside[0].sum()),'privileged_alternative_three_cycles_outside_samples':sum(x['outside_samples'] for x in counter),'privileged_alternative':counter,'limitation':'Finite set of privileged offline candidate actions; existence is shown only in this simulation, not learnability, closed-loop success or physical safety.'}
 finally:scene.close()
if __name__=='__main__':
 out=[]
 for job in ['G01_s1926112701','G04_s1926112701','G02_s1926112701']:
  try:r=run(job)
  except BaseException as e:r={'job':job,'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
  out.append(r);record('fork_counterfactual_case',r)
 result={'cases':out,'purpose':'diagnose whether a sampled alternative avoids early crossing; no policy training or runtime geometric control'};save(P/'fork_counterfactual.json',result);record('fork_counterfactual_done',result);print(json.dumps(result),flush=True)
