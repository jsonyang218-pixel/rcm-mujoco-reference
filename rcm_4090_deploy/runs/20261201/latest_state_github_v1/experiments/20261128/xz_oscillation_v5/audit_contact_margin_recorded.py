"""Wait for recorded teacher trials, then independently replay motor substeps."""
import os,sys,json,select,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,RUNTIME
os.environ.update(RUNTIME)
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import coordinates,UNIT
from contact_geometry import signed_tip_gap
pid=read(P/'contact_margin_recorded_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 report=read(P/'contact_margin_recorded_result.json');assert report['status']=='completed';card=read(P/'experiment_card.json');eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];results=[]
 for t in ['E40','E42']:
  spec=next(x for x in card['teacher_specs'] if x['id']==t+'_C-50_stationary');world=np.array(next(x['task']['target_world_mm'] for x in card['targets'] if x['task']['id']==t));trace=np.load(P/('contact_margin_trace_'+t+'.npz'));actions=trace['actions_deg_deg_mm'];expected=trace['tip_world_mm'];assert actions.shape==(240,3) and expected.shape==(240,25,3);scene=RCMSceneV9();cls=None;original=None
  try:
   scene.set_target_world(world);q=scene.target_task(validate=True).copy();q[2]+=spec['initial_C_offset_m'];scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.);cls=scene.motor_execution.backend.__class__;original=cls.step;points=[]
   def capture(self,dt,now_s=None):
    feedback=original(self,dt,now_s);points.append(np.array(scene.robot_to_world(self.tip_mm())));return feedback
   cls.step=capture;allpts=[]
   for a in list(spec['prefix_actions_deg_deg_mm'])+list(actions):
    points.clear();motion=scene.motor_execution.preview(scene.current_task()+np.array(a)*UNIT,.05);assert len(points)==25;scene.apply_prepared_motor(motion);allpts.append(np.stack(points))
   points=np.stack(allpts);np.testing.assert_allclose(points[2:],expected,rtol=0,atol=1e-8);u=coordinates(points,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);err=np.linalg.norm((points[2:,-1,:]-world)*1000,axis=1);gap=signed_tip_gap(points[-1,-1],eye['center_mm'],eye['rotation'],eye['radii_mm'])*1000;results.append({'target':t,'outside_2ms_samples_including_prefix':int(outside.sum()),'last200_max_error_um':float(max(err[-200:])),'final_proxy_gap_um':gap,'settled':bool(scene.motor_execution.settled())})
  finally:
   if cls is not None:cls.step=original
   scene.close()
 out={'status':'completed','results':results,'qualification':'Independent motor replay, 2ms discrete ellipsoid proxy; offline teacher only, no physical contact/force or neural-policy claim.'};save(P/'contact_margin_replay_audit.json',out);record('contact_margin_replay_audit',out)
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()};save(P/'contact_margin_replay_failure.json',out);record('contact_margin_replay_failed',out);raise
