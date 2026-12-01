"""Replay pilot motor actions and verify 2ms prefix and teacher samples independently."""
import os,sys,json,select,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME)
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import coordinates,UNIT

def run(spec,eye):
 folder=P/'surface_teacher_pilot'/spec['id'];summary=read(folder/'summary.json');rows=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];ref=np.load(folder/'teacher_substeps_2ms.npz')['tip_world_mm'];assert len(rows)==240 and ref.shape==(240,25,3)
 target=next(x['task'] for x in read(P/'experiment_card.json')['targets'] if x['task']['id']==spec['target']);world=np.array(target['target_world_mm']);scene=RCMSceneV9();cls=None;original=None
 try:
  scene.set_target_world(world);q=scene.target_task(validate=True).copy();q[2]+=spec['initial_C_offset_m'];q[:2]+=np.array(spec['initial_AB_offset_rad']);scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.);initial=scene.site_mm('needle_tip').copy();cls=scene.motor_execution.backend.__class__;original=cls.step;capture=[]
  def track(self,dt,now_s=None):
   out=original(self,dt,now_s);capture.append(np.array(scene.robot_to_world(self.tip_mm())));return out
  cls.step=track;allpts=[]
  for action in spec['prefix_actions_deg_deg_mm']:
   capture.clear();prepared=scene.motor_execution.preview(scene.current_task()+np.array(action)*UNIT,.05);assert len(capture)==25;scene.apply_prepared_motor(prepared);allpts.append(np.stack(capture))
  prefix_count=len(allpts)
  for i,row in enumerate(rows):
   capture.clear();prepared=scene.motor_execution.preview(scene.current_task()+np.array(row['action_deg_deg_mm'])*UNIT,.05);assert len(capture)==25;scene.apply_prepared_motor(prepared);points=np.stack(capture);np.testing.assert_allclose(points,ref[i],rtol=0,atol=1e-8);np.testing.assert_allclose(scene.site_mm('needle_tip'),row['tip_world_mm'],rtol=0,atol=1e-8);allpts.append(points)
  points=np.stack(allpts);u=coordinates(points,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);initial_u=coordinates(initial,eye);initial_outside=bool(np.linalg.norm(initial_u)>1 and initial_u[2]>=.9);errors=np.array([x['true_error_um'] for x in rows]);assert abs(max(errors[-200:])-summary['last200_max_error_um'])<1e-6
  return {'id':spec['id'],'status':'completed','prefix_2ms_samples':prefix_count*25,'initial_outside':initial_outside,'prefix_outside_samples':int(outside[:prefix_count].sum()),'teacher_outside_samples':int(outside[prefix_count:].sum()),'last200_max_error_um':float(max(errors[-200:])),'encoder_settled_at_end':bool(scene.motor_execution.settled()),'last200_mean_step_um':float(np.linalg.norm(np.diff(ref[-201:,-1,:],axis=0),axis=1).mean()*1000),'sampled_position_and_proxy_gate':bool(not initial_outside and not outside.any() and max(errors[-200:])<=20)}
 finally:
  if cls is not None:cls.step=original
  scene.close()
if __name__=='__main__':
 pid=read(P/'surface_teacher_pilot_launch.json')['pid'];fd=os.pidfd_open(pid);select.select([fd],[],[]);os.close(fd)
 eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];card=read(P/'experiment_card.json');results=[]
 for name in ['E40_C-50_approaching','E42_C-15_stationary']:
  try:r=run(next(x for x in card['teacher_specs'] if x['id']==name),eye)
  except BaseException as e:r={'id':name,'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
  results.append(r);record('surface_teacher_pilot_replay_case',r)
 report={'cases':results,'complete':all(x['status']=='completed' for x in results),'sampled_gate_pass':sum(x.get('sampled_position_and_proxy_gate',False) for x in results),'qualification':'Privileged offline teacher on training targets only; sampled ellipsoid proxy is not a physical retina or continuous safety guarantee. Neural policy not evaluated.'};save(P/'surface_teacher_pilot_replay_audit.json',report);record('surface_teacher_pilot_replay_done',report)
