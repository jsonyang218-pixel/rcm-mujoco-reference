"""Replay saved privileged recovery actions without rendering."""
import os,sys,json,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME);os.environ['MUJOCO_GL']='disable'
import mujoco
class NoRenderer:
 def __init__(self,*a,**k):pass
 def enable_depth_rendering(self):pass
 def enable_segmentation_rendering(self):pass
 def close(self):pass
 def render(self,*a,**k):raise RuntimeError('no-render only')
mujoco.Renderer=NoRenderer
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import coordinates,UNIT
from contact_geometry import signed_tip_gap
try:
 card=read(P/'experiment_card.json');eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];results=[]
 for name in ['E40_C+15_stationary','E42_C+15_stationary']:
  spec=next(x for x in card['teacher_specs'] if x['id']==name);world=np.array(next(x['task']['target_world_mm'] for x in card['targets'] if x['task']['id']==spec['target']));trace=np.load(P/('outside_recovery_'+name+'.npz'));actions=trace['actions_deg_deg_mm'];expected=trace['tip_world_mm'];assert actions.shape==(240,3) and expected.shape==(240,25,3);scene=RCMSceneV9();cls=None;original=None
  try:
   scene.set_target_world(world);q=scene.target_task(validate=True).copy();q[2]+=spec['initial_C_offset_m'];scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.)
   for raw in spec['prefix_actions_deg_deg_mm']:scene.apply_prepared_motor(scene.motor_execution.preview(scene.current_task()+np.array(raw)*UNIT,.05))
   cls=scene.motor_execution.backend.__class__;original=cls.step;points=[]
   def capture(self,dt,now_s=None):
    feedback=original(self,dt,now_s);points.append(np.array(scene.robot_to_world(self.tip_mm())));return feedback
   cls.step=capture;out=[]
   for a in actions:
    points.clear();motion=scene.motor_execution.preview(scene.current_task()+a*UNIT,.05);assert len(points)==25;scene.apply_prepared_motor(motion);out.append(np.stack(points))
   pts=np.stack(out);np.testing.assert_allclose(pts,expected,rtol=0,atol=1e-8);u=coordinates(pts,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);errors=np.linalg.norm((pts[:,-1,:]-world)*1000,axis=1);gap=signed_tip_gap(pts[-1,-1],eye['center_mm'],eye['rotation'],eye['radii_mm'])*1000;results.append({'id':name,'outside_last200':int(outside[-200:].sum()),'final_gap_um':gap,'last200_max_error_um':float(max(errors[-200:])),'settled':bool(scene.motor_execution.settled())})
  finally:
   if cls is not None:cls.step=original
   scene.close()
 out={'status':'completed','cases':results,'scope':'offline teacher recovery from deliberately outside states; no policy inference or physical safety claim'};save(P/'outside_recovery_replay.json',out);record('outside_recovery_replay',out);print(json.dumps(out))
except BaseException as e:record('outside_recovery_replay_failed',{'error':repr(e),'traceback':traceback.format_exc()});raise
