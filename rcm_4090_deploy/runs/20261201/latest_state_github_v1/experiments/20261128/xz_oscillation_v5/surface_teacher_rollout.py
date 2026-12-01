"""Offline privileged teacher diagnostic; never loaded by deployed policy."""
import os,sys,json,select,traceback
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path[:0]=[str(P),str(ROOT)]
from common import read,save,record,append,RUNTIME
os.environ.update(RUNTIME)
from rcm.scene_v9 import RCMSceneV9
from surface_teacher_offline import choose,coordinates,UNIT

def run(spec,eye):
 folder=P/'surface_teacher_pilot'/spec['id'];folder.mkdir(parents=True,exist_ok=False);scene=RCMSceneV9();actions=[];paths=[]
 try:
  targets=read(P/'experiment_card.json')['targets'];target=next(x['task'] for x in targets if x['task']['id']==spec['target']);world=np.asarray(target['target_world_mm']);scene.set_target_world(world);q=scene.target_task(validate=True).copy();q[2]+=spec['initial_C_offset_m'];q[:2]+=np.asarray(spec['initial_AB_offset_rad']);scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.)
  before=scene.site_mm('needle_tip').copy();initial=coordinates(before,eye);assert np.linalg.norm(initial)<=1 or initial[2]<.9,'pilot must begin on inside'
  for raw in spec['prefix_actions_deg_deg_mm']:
   scene.apply_prepared_motor(scene.motor_execution.preview(scene.current_task()+np.asarray(raw)*UNIT,.05))
  prefix_tip=scene.site_mm('needle_tip').copy();u=coordinates(prefix_tip,eye);prefix_outside=bool(np.linalg.norm(u)>1 and u[2]>=.9)
  for i in range(240):
   d=choose(scene,world,eye);path=np.asarray(d.pop('preview_tip_world_mm'));motion=scene.motor_execution.preview(scene.current_task()+np.asarray(d['action_deg_deg_mm'])*UNIT,.05);assert motion.record['actual_after_robot_ABCE']==d['predicted_motor_record']['actual_after_robot_ABCE'];scene.apply_prepared_motor(motion);np.testing.assert_allclose(scene.site_mm('needle_tip'),path[-1],rtol=0,atol=1e-8)
   d.pop('predicted_motor_record');tip=scene.site_mm('needle_tip').copy();row={'cycle':i+1,'true_error_um':float(np.linalg.norm(tip-world)*1000),'tip_world_mm':tip.tolist(),**d};append(folder/'cycles.jsonl',row);actions.append(row);paths.append(path)
  points=np.stack(paths);u=coordinates(points,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);errors=np.array([r['true_error_um'] for r in actions]);result={'id':spec['id'],'status':'completed','cycles':len(actions),'initial_inside':True,'prefix_end_outside':prefix_outside,'teacher_2ms_outside_samples':int(outside.sum()),'teacher_2ms_infeasible_cycles':sum(not a['preview_feasible'] for a in actions),'last200_max_error_um':float(max(errors[-200:])),'end_error_um':float(errors[-1]),'position_pass20':bool(max(errors[-200:])<=20),'last200_mean_step_um':float(np.linalg.norm(np.diff(points[-201:,-1,:],axis=0),axis=1).mean()*1000),'truth_used_for_offline_teacher_only':True,'qualification':'Simulated geometry proxy; no real retina, policy or true safety guarantee; prefix checked only at endpoint.'};np.savez_compressed(folder/'teacher_substeps_2ms.npz',tip_world_mm=points);save(folder/'summary.json',result);record('surface_teacher_pilot_completed',result);return result
 except BaseException as e:
  result={'id':spec['id'],'status':'failed','saved_cycles':len(actions),'error':repr(e),'traceback':traceback.format_exc()};save(folder/'failure.json',result);record('surface_teacher_pilot_failed',result);return result
 finally:scene.close()

if __name__=='__main__':
 pid=read(P/'full_start/full_start_launch.json')['pid'];fd=os.pidfd_open(pid);select.select([fd],[],[]);os.close(fd)
 names=['E40_C-50_approaching','E42_C-15_stationary'];card=read(P/'experiment_card.json');eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];res=[run(next(s for s in card['teacher_specs'] if s['id']==n),eye) for n in names];save(P/'surface_teacher_pilot_results.json',{'results':res,'scope':'two training-target privileged diagnostic rollouts'});record('surface_teacher_pilot_batch_done',{'results':res})
