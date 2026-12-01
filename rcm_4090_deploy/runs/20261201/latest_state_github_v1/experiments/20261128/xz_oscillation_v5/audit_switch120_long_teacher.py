"""Independently reconstruct prefix and teacher commands at motor substep resolution."""
import os,sys,json,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME)
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import coordinates,UNIT
try:
 job='G02_s1926112702';folder=ROOT/'runs/20261127/dit_v3_generalization_v1/tasks'/job;rows=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];index=next(i for i,r in enumerate(rows) if r['pre']['signed_OCT_mm'][3]>.5 and np.linalg.norm(r['pre']['signed_OCT_mm'][:3])<=.120);eye=read(P/'eval_expand_original_data/dit/tasks'/job/'fork_receipt.json')['eye_reference'];target=np.array(rows[0]['post']['target_world_mm']);steps=read(P/'switch120_long_teacher_steps.json')['steps'];prev=read(P/'switch120_long_teacher_result.json');assert len(steps)==240;scene=RCMSceneV9();cls=None;original=None
 try:
  scene.set_target_world(target);scene.enable_motor_execution();scene.reset_motor_time(0.)
  for row in rows[:index]:
   m=row['event']['motor_record'];assert list(scene.motor_execution.backend.robot)==m['actual_before_robot_ABCE'];motion=scene.motor_execution.preview_robot(m['requested_robot_ABCE'],.05);assert list(motion.backend.robot)==m['actual_after_robot_ABCE'];scene.apply_prepared_motor(motion)
  np.testing.assert_allclose(scene.site_mm('needle_tip'),rows[index]['pre']['needle_site_world_mm'],rtol=0,atol=1e-8);initial=scene.site_mm('needle_tip').copy();cls=scene.motor_execution.backend.__class__;original=cls.step;points=[]
  def track(self,dt,now_s=None):
   out=original(self,dt,now_s);points.append(np.array(scene.robot_to_world(self.tip_mm())));return out
  cls.step=track;traces=[];errors=[]
  for x in steps:
   points.clear();motion=scene.motor_execution.preview(scene.current_task()+np.array(x['action_deg_deg_mm'])*UNIT,.05);assert len(points)==25;scene.apply_prepared_motor(motion);error=float(np.linalg.norm(scene.site_mm('needle_tip')-target)*1000);assert abs(error-x['error_um'])<1e-6;traces.append(np.stack(points));errors.append(error)
  traces=np.stack(traces);u=coordinates(traces,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);u0=coordinates(initial,eye);initial_out=bool(np.linalg.norm(u0)>1 and u0[2]>=.9);assert initial_out==prev['start_outside'] and int(outside.sum())==prev['outside_samples'];assert abs(max(errors[-200:])-prev['last200_max_error_um'])<1e-6;stepsize=np.linalg.norm(np.diff(traces[-201:,-1,:],axis=0),axis=1)*1000
  result={'status':'completed','job':job,'prefix_cycles_replayed':index,'teacher_cycles':len(steps),'initial_outside':initial_out,'outside_2ms_samples':int(outside.sum()),'last200_max_error_um':float(max(errors[-200:])),'mean_step_last200_um':float(stepsize.mean()),'max_step_last200_um':float(stepsize.max()),'final_encoder_settled':bool(scene.motor_execution.settled()),'qualification':'Independent deterministic replay of one privileged offline teacher trajectory. Does not demonstrate learned-policy behavior or physical retinal safety.'};np.savez_compressed(P/'switch120_long_teacher_replayed_2ms.npz',tip_world_mm=traces);save(P/'switch120_long_teacher_replay_audit.json',result);record('switch120_long_teacher_replay_audit',result);print(json.dumps(result))
 finally:
  if cls is not None:cls.step=original
  scene.close()
except BaseException as e:record('switch120_long_teacher_replay_failed',{'error':repr(e),'traceback':traceback.format_exc()});raise
