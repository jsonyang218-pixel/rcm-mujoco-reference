"""Privileged offline probe of small proxy surface margins; no neural controller."""
import os,sys,json,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME);os.nice(10)
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import choose,coordinates,UNIT
from contact_geometry import signed_tip_gap

def run(target_id,margin):
 card=read(P/'experiment_card.json');spec=next(s for s in card['teacher_specs'] if s['id']==target_id+'_C-50_stationary');target=next(t['task'] for t in card['targets'] if t['task']['id']==target_id);eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];world=np.array(target['target_world_mm']);scene=RCMSceneV9();points=[];errors=[];actions=[]
 try:
  scene.set_target_world(world);q=scene.target_task(validate=True).copy();q[2]+=spec['initial_C_offset_m'];scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.);initial=scene.site_mm('needle_tip').copy()
  for raw in spec['prefix_actions_deg_deg_mm']:scene.apply_prepared_motor(scene.motor_execution.preview(scene.current_task()+np.array(raw)*UNIT,.05))
  for i in range(240):
   d=choose(scene,world,eye,margin_um=margin);path=np.array(d['preview_tip_world_mm']);motion=scene.motor_execution.preview(scene.current_task()+np.array(d['action_deg_deg_mm'])*UNIT,.05);assert motion.record['actual_after_robot_ABCE']==d['predicted_motor_record']['actual_after_robot_ABCE'];scene.apply_prepared_motor(motion);np.testing.assert_allclose(scene.site_mm('needle_tip'),path[-1],rtol=0,atol=1e-8);points.append(path);actions.append(d['action_deg_deg_mm']);errors.append(float(np.linalg.norm(path[-1]-world)*1000))
  pts=np.stack(points);u=coordinates(pts,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);gap=signed_tip_gap(pts[-1,-1],eye['center_mm'],eye['rotation'],eye['radii_mm'])*1000
  np.savez_compressed(P/('contact_margin_trace_'+target_id+'.npz'),tip_world_mm=pts,actions_deg_deg_mm=np.array(actions),errors_um=np.array(errors));return {'target':target_id,'margin_request_um':margin,'initial_xyz_um':float(np.linalg.norm(initial-world)*1000),'outside_teacher_samples':int(outside.sum()),'last200_max_error_um':max(errors[-200:]),'final_proxy_gap_um':gap,'settled':bool(scene.motor_execution.settled()),'scope':'Privileged offline teacher and ellipsoid gap; prefix has zero commands but no saved 2ms prefix audit; no neural or physical contact inference.'}
 finally:scene.close()
try:
 results=[run(t,m) for t,m in [('E40',.5),('E42',.5)]];out={'status':'completed','results':results};save(P/'contact_margin_recorded_result.json',out);record('contact_margin_recorded',out)
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()};save(P/'contact_margin_recorded_failure.json',out);record('contact_margin_recorded_failed',out);raise
