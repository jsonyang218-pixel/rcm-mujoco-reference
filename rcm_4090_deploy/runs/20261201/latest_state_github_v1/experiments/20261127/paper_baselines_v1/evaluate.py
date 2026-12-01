"""Matched frozen-plan closed loops; only independent logger reads truth."""
import os,sys,time,traceback,argparse,resource
from pathlib import Path
from common import *
sys.path.insert(0,str(ROOT))
import numpy as np
import torch
FROZEN=ROOT/'runs/20261127/dit_v3_generalization_v1'
OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3'
REF=Path(read(FROZEN/'experiment_card.json')['checkpoints']['far'])
class Shell:
 use_oct=True;controller_variant='feedback';measure_inference=False
 def reset_buffer(self,seed=0):self.previous_action=np.zeros(3);self.action_queue=[];self.obs_buffer=[];self.control_mode_counts={};self.last_terminal_solution=None;self.terminal_locked_target_world_mm=None
 def invalidate_action_chunk(self):self.action_queue=[]
 def record_applied_action(self,value):self.previous_action=np.asarray(value).copy()
def score(rows,expected):
 errors=np.asarray([r['post']['true_error_um'] for r in rows]);n=len(errors);ok=errors<=20
 streak=longest=0
 for v in ok:streak=streak+1 if v else 0;longest=max(longest,streak)
 metrics=dict(completed_cycles=n,expected_cycles=expected,endpoint_um=float(errors[-1]) if n else None,last200_max_post_error_um=float(errors[-200:].max()) if n else None,
 strict20um_pass=bool(n==expected and n>=200 and ok[-200:].all()),endpoint_le20um=bool(n and ok[-1]),first_enter20_post_cycle=int(np.flatnonzero(ok)[0]+1) if ok.any() else None,
 first_enter20_s=float((np.flatnonzero(ok)[0]+1)*.05) if ok.any() else None,terminal_hold_s=streak*.05,longest_hold_s=longest*.05,ten_second_hold=longest>=200,
 last200_includes_final_post=True,terminal_le20_cycles=streak,longest_le20_cycles=longest)
 if n:
  xyz=np.asarray([rows[0]['pre']['needle_site_world_mm']]+[r['post']['needle_site_world_mm'] for r in rows]);delta=np.diff(xyz,axis=0);speed=np.linalg.norm(delta,axis=1)/.05
  metrics.update(path_length_mm=float(np.linalg.norm(delta,axis=1).sum()),net_displacement_mm=float(np.linalg.norm(xyz[-1]-xyz[0])),actual_tip_speed_mm_s_mean=float(speed.mean()),actual_tip_speed_mm_s_max=float(speed.max()),last200_actual_tip_speed_mm_s_max=float(speed[-200:].max()),actual_ABC_velocity_abs_max=np.abs([r['post']['actual_velocity_deg_deg_mm_s'] for r in rows]).max(0).tolist())
  latency=[r['action_inference_ms'] for r in rows if 'action_inference_ms' in r]
  if latency:metrics.update(inference_ms_median=float(np.median(latency)),inference_ms_p95=float(np.percentile(latency,95)),inference_exceeds50ms_fraction=float(np.mean(np.asarray(latency)>50)))
 return metrics

def worker(method,job_id,probe=False,resume=False):
 acquire_resource_slot("evaluation_"+method)
 torch.set_num_threads(1);torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False;torch.backends.cudnn.benchmark=False;torch.backends.cudnn.deterministic=True
 plan=read(OUT/'frozen_plan.json');job=next(j for j in plan['jobs'] if j['id']==job_id)
 folder=OUT/method/('probes' if probe else 'tasks')/job_id;folder.mkdir(parents=True,exist_ok=True)
 if (folder/'summary.json').exists() and read(folder/'summary.json')['status']=='completed':
  finished=read(folder/'summary.json');assert finished['job']==job and finished['metrics']['completed_cycles']==(80 if probe else 1600)
  expected_model=REF if method=='raw_v5' else (OUT/method/'checkpoint.pth' if method!='geometry' else None)
  assert finished['model_checkpoint_sha256']==(sha(expected_model) if expected_model else None),'Completed episode model mismatch; do not overwrite or silently reuse'
  return
 code_receipt=dict(time=now(),pid=os.getpid(),source_sha256={str(p):sha(p) for p in (OUT/'evaluate.py',OUT/'common.py',ROOT/'lerobot_training/eval_policy.py',ROOT/'rcm/strict_rgbd.py',ROOT/'rcm/visual_servo.py')})
 save(folder/f'runtime_code_attempt_{time.time_ns()}.json',code_receipt)
 if not (folder/'runtime_code.json').exists():save(folder/'runtime_code.json',code_receipt)
 if (folder/'cycles.jsonl').exists() and not resume:raise RuntimeError('Existing incomplete prefix requires --resume')
 oldrows=[__import__('json').loads(s) for s in (folder/'cycles.jsonl').read_text().splitlines()] if (folder/'cycles.jsonl').exists() else []
 from lerobot_training.eval_policy import PolicyEvaluator,StrictRGBDSensor,visual_servo_settings,TASK_TO_DEG_DEG_MM,DEFAULT_ACTION_LIMIT_DEG_DEG_MM
 from scripts.research.homog_replay_common import QUALITY
 from rcm.scene_v9 import RCMSceneV9
 begin=time.monotonic();rows=[];scene=sensor=None;expected=80 if probe else 1600;cache={};pending={};previous=np.zeros(3);last_state=None
 checkpoint=REF if method=='raw_v5' else (OUT/method/'checkpoint.pth' if method!='geometry' else None)
 model_hash=sha(checkpoint) if checkpoint else None
 try:
  if method=='raw_v5':
   e=PolicyEvaluator(str(REF),device='cuda',num_action_samples=1,n_action_execute_steps=1,flow_integration_steps=4,measure_inference=True,controller_variant='feedback');original=e.get_action
  else:
   e=Shell()
   if method!='geometry':
    from policy_adapter import Inference
    agent=Inference(method,checkpoint);original=agent.action
  np.random.seed(job['seed']);torch.manual_seed(job['seed']);torch.cuda.manual_seed_all(job['seed'])
  scene=RCMSceneV9();world=np.asarray(scene.robot_to_world(np.asarray(job['target_robot_mm'])));scene.set_target_world(world)
  assert np.array_equal(scene.current_task(),np.zeros(3))
  if scene.motor_execution is None:scene.enable_motor_execution();scene.reset_motor_time(0.)
  settings=visual_servo_settings(scene);settings.update(perception_backend='strict_rgbd',rgbd_render_quality=QUALITY.copy())
  sensor=StrictRGBDSensor(scene,settings);real_observe=sensor.observe
  if method=='geometry':
   from rcm.visual_servo import VisualServoController
   geometry=VisualServoController.__new__(VisualServoController);geometry.reference=scene;geometry.settings=settings;geometry.control_axes=np.ones(3,dtype=bool);geometry.completion_axes=np.ones(3,dtype=bool);geometry.measurement_goal=None;geometry.target_transform=None
   save(folder/'calibration.json',dict(settings=settings,geometry={k:v for k,v in vars(sensor.geometry).items() if isinstance(v,(str,int,float,list,tuple,np.ndarray,type(None)))},mechanism=dict(nominal_model=type(scene.nominal).__name__,jacobian='existing finite-difference calibrated nominal.forward; encoder q only',reference_config=scene.config),extra_calibration='same fixed camera/RCM/physical dimensions, target fiducial radius/color already used by StrictRGBDSensor for learned OCT; no extra calibration or target/tip truth'))
  def capture():
   t=float(scene.motor_execution.time_s)
   if cache.get('time')==t:return cache['obs'],cache['row']
   sensor.observation_time_s=t;obs=real_observe();oct4=np.zeros(4,np.float32);nav=obs.get('oct_navigation_depth');d=None if nav is None else nav.get('delta_xyz_m')
   if d is not None and len(d)==3 and np.isfinite(d).all():oct4[:3]=np.asarray(d)*1000;oct4[3]=1
   path=folder/'sensors'/f'{int(round(t/.05)):04d}.npz';path.parent.mkdir(exist_ok=True)
   if not path.exists():np.savez_compressed(path,rgb=obs['rgb'],signed_OCT_mm=oct4,depth_m=obs['depth'])
   else:
    with np.load(path) as saved:np.testing.assert_array_equal(saved['rgb'],obs['rgb']);np.testing.assert_array_equal(saved['signed_OCT_mm'],oct4)
   tip=scene.site_mm('needle_tip').copy()
   row=dict(time_s=t,state_deg_deg_mm=scene.current_task()*TASK_TO_DEG_DEG_MM,signed_OCT_mm=oct4,actual_velocity_deg_deg_mm_s=scene.motor_execution.actual_velocity*TASK_TO_DEG_DEG_MM,previous_accepted_deg_deg_mm=previous.copy(),encoder_ABCE=list(scene.motor_execution.backend.robot),needle_site_world_mm=tip,target_world_mm=world,true_error_xyz_um=(tip-world)*1000,true_error_um=float(np.linalg.norm(tip-world)*1000),sensor_path=str(path.relative_to(OUT)),sensor_sha256=sha(path),sensor_keys=sorted(obs.keys()),geometry=obs.get('geometry'),oct_metadata=obs.get('oct_metadata'))
   cache.update(time=t,obs=obs,row=row);return obs,row
  sensor.observe=lambda:capture()[0]
  initial=capture()[1];oldinitial=read(FROZEN/'tasks'/job_id/'initial_state.json')
  fields=['time_s','state_deg_deg_mm','actual_velocity_deg_deg_mm_s','previous_accepted_deg_deg_mm','encoder_ABCE','needle_site_world_mm','target_world_mm','signed_OCT_mm']
  for k in fields:np.testing.assert_array_equal(initial[k],oldinitial[k],err_msg='initial mismatch '+k)
  save(folder/'initial_state_comparison.json',dict(source=str(FROZEN/'tasks'/job_id/'initial_state.json'),source_sha256=sha(FROZEN/'tasks'/job_id/'initial_state.json'),exact_numeric_match_fields=fields,plan_exact_match=sha(OUT/'frozen_plan.json')==sha(FROZEN/'frozen_plan.json')))
  save(folder/'initial_state.json',initial)
  accepted_original=e.record_applied_action
  def action(rgb,state,oct4):
   nonlocal last_state
   obs,pre=capture();diag=None;velocity=np.zeros(3) if last_state is None else (state-last_state)/.05
   inference_start=time.perf_counter()
   if method=='geometry':
    # Exactly existing sensor-based calibrated controller; no independent scoring row is passed.
    diag=geometry.geometry_action_from_observation(np.asarray(state)/TASK_TO_DEG_DEG_MM,obs,previous_velocity=scene.motor_execution.actual_velocity.copy())
    raw=np.asarray(diag['action_deg_deg_mm']) if diag['valid'] else np.zeros(3)
   elif method=='raw_v5':raw=original(rgb,state,oct4)
   else:raw=original(rgb,state,oct4,velocity,previous)
   source=('original_RGB2_startup_zero' if last_state is None else 'original_v5_DiT_RF') if method=='raw_v5' else method
   pending.update(pre=pre,source=source,diagnostic=diag,velocity=velocity.copy(),previous=previous.copy(),inference_ms=(time.perf_counter()-inference_start)*1000);last_state=state.copy();return raw
  def accepted(value):
   nonlocal previous
   accepted_original(value);previous=np.asarray(value).copy()
  def observer(event):
   _,post=capture();assert event['motor_record']['driver']['variant']=='g10';assert np.isclose(post['time_s']-pending['pre']['time_s'],.05,atol=1e-12,rtol=0)
   row=dict(cycle=len(rows)+1,target_id=job['target_id'],seed=job['seed'],model_source=pending['source'],model_hash=model_hash,pre=pending['pre'],post=post,event=event,geometry_diagnostic=pending['diagnostic'],production_velocity_deg_deg_mm_s=pending['velocity'],previous_action_input=pending['previous'],action_inference_ms=pending['inference_ms'])
   if len(rows)<len(oldrows):
    old=oldrows[len(rows)];np.testing.assert_array_equal(old['post']['needle_site_world_mm'],post['needle_site_world_mm']);np.testing.assert_array_equal(old['event']['raw_action_deg_deg_mm'],event['raw_action_deg_deg_mm'])
   else:append(folder/'cycles.jsonl',row)
   rows.append(row)
   if len(rows)%20==0:save(folder/'progress.json',dict(time=now(),pid=os.getpid(),cycles=len(rows),expected=expected,rss_max_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,cuda_peak_allocated_bytes=torch.cuda.max_memory_allocated(),cuda_peak_reserved_bytes=torch.cuda.max_memory_reserved()))
  e.get_action=action;e.record_applied_action=accepted;e.step_observer=observer
  ep=PolicyEvaluator.evaluate_episode(e,scene,world,max_steps=expected,error_threshold_mm=.020,control_period_s=.05,action_limit_deg_deg_mm=DEFAULT_ACTION_LIMIT_DEG_DEG_MM,max_consecutive_safety_limited=None,early_stop_error_mm=30.,seed=job['seed'],sensor=sensor,stop_on_success=False,progress_every=80)
  status='completed' if len(rows)==expected and ep['early_stop_reason'] is None else 'failed_or_incomplete'
  result=dict(time=now(),status=status,method=method,job=job,metrics=score(rows,expected),model_checkpoint_sha256=model_hash,model_path=checkpoint,geometry_invalid_cycles=sum(r['geometry_diagnostic'] is not None and not r['geometry_diagnostic']['valid'] for r in rows),expected_cycles=expected,probe=probe,elapsed_s=time.monotonic()-begin,eval_updates=0,simulation_only=True,truth_setup_scoring_only=True,seed_qualification='paired target/environment seeds do not imply equal internal policy random draws',rss_max_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,cuda_peak_reserved_bytes=torch.cuda.max_memory_reserved())
  if checkpoint:assert sha(checkpoint)==model_hash
  save(folder/'summary.json',result);record('episode_'+status,result,folder)
  if status!='completed':raise RuntimeError(ep['early_stop_reason'])
 except BaseException as err:
  result=dict(status='failed_or_incomplete',method=method,job=job,error=repr(err),traceback=traceback.format_exc(),metrics=score(rows,expected),expected_cycles=expected,included_in_denominator=True,time=now())
  save(folder/f'failure_{time.time_ns()}.json',result);record('episode_exception',result,folder);raise
 finally:
  if sensor:sensor.close()
  if scene:scene.close()
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--method',required=True,choices=['raw_v5','geometry','diffusion_policy','flow_policy']);p.add_argument('--job',required=True);p.add_argument('--probe',action='store_true');p.add_argument('--resume',action='store_true');a=p.parse_args();worker(a.method,a.job,a.probe,a.resume)
