"""Collect one privileged-label training episode only after pilot safety gate.

Development targets never enter this collector. Network inference never imports
this file. Real RGB/OCT and executed actions are collected by the existing code.
"""
import os,sys,time,json,traceback,importlib.util,types,argparse,hashlib
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3';sys.path[:0]=[str(P),str(OLD),str(ROOT)]
import common
os.environ.update(common.RUNTIME)
from surface_teacher_offline import choose,model_tip,coordinates,UNIT
from rcm.scene_v9 import RCMSceneV9
OUT=P/'outside_recovery_collection'

def audit_episode(spec,eye):
 folder=OUT/'data'/spec['id'];observations=[json.loads(x) for x in (folder/'observations.jsonl').read_text().splitlines()];actions=[json.loads(x) for x in (folder/'actions.jsonl').read_text().splitlines()];assert len(observations)==len(actions)+1 and len(actions)==242
 target=next(x['task'] for x in common.read(OUT/'experiment_card.json')['targets'] if x['task']['id']==spec['target']);world=np.array(target['target_world_mm']);scene=RCMSceneV9();cls=None;original=None
 try:
  scene.set_target_world(world);q=scene.target_task(validate=True).copy();q[2]+=spec['initial_C_offset_m'];q[:2]+=np.array(spec['initial_AB_offset_rad']);scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.);initial=scene.site_mm('needle_tip').copy();np.testing.assert_allclose(initial,observations[0]['needle_site_world_mm'],atol=1e-8,rtol=0)
  cls=scene.motor_execution.backend.__class__;original=cls.step;points=[]
  def capture(self,dt,now_s=None):
   out=original(self,dt,now_s);points.append(np.array(scene.robot_to_world(self.tip_mm())));return out
  cls.step=capture;allpts=[]
  for i,a in enumerate(actions):
   assert list(scene.motor_execution.backend.robot)==a['motor_record']['actual_before_robot_ABCE'];points.clear();request=a['motor_record']['requested_robot_ABCE'];prepared=scene.motor_execution.preview_robot(request,.05);assert len(points)==25;assert list(prepared.backend.robot)==a['motor_record']['actual_after_robot_ABCE'];scene.apply_prepared_motor(prepared);np.testing.assert_allclose(scene.site_mm('needle_tip'),observations[i+1]['needle_site_world_mm'],rtol=0,atol=1e-8);allpts.append(np.stack(points))
   if a['phase']=='teacher':
    diag=a['teacher_diagnostic'];assert diag['truth_used'] and diag['teacher_only'];np.testing.assert_allclose(a['raw_deg_deg_mm'],a['accepted_deg_deg_mm'],rtol=0,atol=1e-12);np.testing.assert_allclose(points,diag['preview_tip_world_mm'],rtol=0,atol=1e-8)
  pts=np.stack(allpts);u=coordinates(pts,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);u0=coordinates(initial,eye);start_outside=bool(np.linalg.norm(u0)>1 and u0[2]>=.9);errors=np.array([x['true_error_um'] for x in observations[1:]]);gate=bool(start_outside and not outside[-200:].any() and max(errors[-200:])<=20.)
  np.savez_compressed(folder/'audited_2ms.npz',tip_world_mm=pts);result={'id':spec['id'],'observations':len(observations),'actions':len(actions),'initial_outside':start_outside,'outside_samples':int(outside.sum()),'last200_max_error_um':float(max(errors[-200:])),'eligible_for_training':gate,'truth_used_only_to_generate_labels':True,'recovery_only':True,'scope':'deliberate outside start: unsafe under deployment rules; last200 returned inside, 2ms sampled proxy only; no physical safety claim'};common.save(folder/'surface_acceptance.json',result);common.record('surface_collection_episode_audited',result);return result
 finally:
  if cls is not None:cls.step=original
  scene.close()

def main():
 parser=argparse.ArgumentParser();parser.add_argument('job');args=parser.parse_args();pilot=common.read(P/'outside_recovery_replay.json');assert pilot['status']=='completed' and len(pilot['cases'])==2 and all(x['outside_last200']==0 and x['settled'] and x['last200_max_error_um']<=20 for x in pilot['cases']),'recovery pilot gate not passed'
 card=common.read(P/'experiment_card.json');spec=next(x for x in card['teacher_specs'] if x['id']==args.job);assert spec['id'] in ('E40_C+15_stationary','E42_C+15_stationary') and spec['side']=='above';eye=common.read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];world=np.array(next(x['task']['target_world_mm'] for x in card['targets'] if x['task']['id']==spec['target']))
 OUT.mkdir(exist_ok=True);card_path=OUT/'experiment_card.json'
 if card_path.exists():assert common.read(card_path)==card
 else:common.save(card_path,card)
 class Teacher:
  def __init__(self,original,scene):self.original=original;self.scene=scene;self.sensor=original.sensor;self.last_diagnostic=None
  def geometry_action_from_observation(self,q,observation,previous_velocity=None,command_q=None):
   check=self.original.geometry_action_from_observation(q,observation,previous_velocity,q)
   if not check['valid']:return check
   d=choose(self.scene,world,eye);d.update(teacher_only=True,truth_used=True,requested_surface_margin_um=8.);self.last_diagnostic=d;return dict(check,action_deg_deg_mm=d['action_deg_deg_mm'])
 module=types.ModuleType('teacher');module.QuantizedTeacher=Teacher;module.model_tip=model_tip;sys.modules['teacher']=module
 module_spec=importlib.util.spec_from_file_location('surface_collection_helper',OLD/'collection_helper.py');helper=importlib.util.module_from_spec(module_spec);module_spec.loader.exec_module(helper);common.OUT=OUT
 def compatible_save(path,value,update=False):return common.save(path,value)
 helper.__dict__.update(OUT=OUT,os=os,time=time,json=json,traceback=traceback,save=compatible_save,read=common.read,sha=common.sha,append=common.append,record=common.record,now=common.now,default=common.default)
 helper.campaign_collect(spec);result=audit_episode(spec,eye);print(json.dumps(result),flush=True)
if __name__=='__main__':main()
