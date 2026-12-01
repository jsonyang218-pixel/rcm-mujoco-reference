"""Offline privileged recovery diagnostics from deliberately outside training starts."""
import os,sys,json,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME);os.environ['MUJOCO_GL']='disable';os.nice(10)
import mujoco
class NoRenderer:
 def __init__(self,*args,**kwargs):pass
 def enable_depth_rendering(self):pass
 def enable_segmentation_rendering(self):pass
 def close(self):pass
 def render(self,*args,**kwargs):raise RuntimeError('offline no-render diagnostic only')
mujoco.Renderer=NoRenderer
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import choose,coordinates,UNIT
from contact_geometry import signed_tip_gap

def run(name):
 card=read(P/'experiment_card.json');spec=next(x for x in card['teacher_specs'] if x['id']==name);assert spec['target'] in ('E40','E42') and spec['side']=='above';world=np.array(next(t['task']['target_world_mm'] for t in card['targets'] if t['task']['id']==spec['target']));eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];scene=RCMSceneV9();points=[];errors=[];actions=[]
 try:
  scene.set_target_world(world);q=scene.target_task(validate=True).copy();q[2]+=spec['initial_C_offset_m'];scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.);initial=scene.site_mm('needle_tip').copy();gap0=signed_tip_gap(initial,eye['center_mm'],eye['rotation'],eye['radii_mm'])*1000;assert gap0<0
  for raw in spec['prefix_actions_deg_deg_mm']:scene.apply_prepared_motor(scene.motor_execution.preview(scene.current_task()+np.array(raw)*UNIT,.05))
  for i in range(240):
   d=choose(scene,world,eye);path=np.array(d['preview_tip_world_mm']);motion=scene.motor_execution.preview(scene.current_task()+np.array(d['action_deg_deg_mm'])*UNIT,.05);assert motion.record['actual_after_robot_ABCE']==d['predicted_motor_record']['actual_after_robot_ABCE'];scene.apply_prepared_motor(motion);np.testing.assert_allclose(scene.site_mm('needle_tip'),path[-1],rtol=0,atol=1e-8);points.append(path);actions.append(d['action_deg_deg_mm']);errors.append(float(np.linalg.norm(path[-1]-world)*1000))
  pts=np.stack(points);u=coordinates(pts,eye);out=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);last=np.flatnonzero(out.reshape(-1));gap=signed_tip_gap(pts[-1,-1],eye['center_mm'],eye['rotation'],eye['radii_mm'])*1000;np.savez_compressed(P/('outside_recovery_'+name+'.npz'),tip_world_mm=pts,actions_deg_deg_mm=np.array(actions));return {'id':name,'initial_gap_um':gap0,'final_gap_um':gap,'outside_samples':int(out.sum()),'outside_last200':int(out[-200:].sum()),'last_outside_sample':int(last[-1]+1) if last.size else None,'last200_max_error_um':max(errors[-200:]),'settled':bool(scene.motor_execution.settled()),'recovered_to_inside':bool(gap>0 and not out[-200:].any()),'qualification':'Deliberately outside starts are offline diagnostics only and are unsafe under task criteria; not real retinal safety or neural inference.'}
 finally:scene.close()
try:
 results=[run(x) for x in ['E40_C+15_stationary','E42_C+15_stationary']];out={'status':'completed','cases':results};save(P/'outside_recovery_cpu_result.json',out);record('outside_recovery_cpu_finished',out)
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()};save(P/'outside_recovery_cpu_failure.json',out);record('outside_recovery_cpu_failed',out);raise
