import os
os.environ.update(CUDA_VISIBLE_DEVICES='0',CUDA_DEVICE_ORDER='PCI_BUS_ID',MUJOCO_GL='egl',MUJOCO_EGL_DEVICE_ID='0',RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',MPLBACKEND='Agg')
from common import *
import numpy as np,concurrent.futures as futures,multiprocessing as mp,gc,traceback
sys.path[:0]=[str(ROOT/'runs/20261201/policy_terminal_braking_v5/implementation'),str(ROOT)]
import common_v5 as original
original.OUT=OUT;original.RUNTIME.update(TORCH_HOME=str(V7/'cache/torch'),XDG_CACHE_HOME=str(OUT/'cache'),MPLCONFIGDIR=str(OUT/'cache/matplotlib'))
import data_v5 as data

def count_reversals(x):
 s=np.sign(x);s=s[s!=0];return int(np.count_nonzero(s[1:]*s[:-1]<0))

def probe(spec):
 from rcm.scene_v9 import RCMSceneV9
 from lerobot_training.eval_policy import StrictRGBDSensor,visual_servo_settings
 from scripts.research.homog_replay_common import QUALITY
 assert spec['target'].startswith('G')
 scene=sensor=policy=None;folder=OUT/'G_probes'/spec['id'];folder.mkdir(parents=True,exist_ok=False)
 try:
  selected=json.loads(training_result_path().read_text())['selected'];policy=original.policy(Path(selected['checkpoint']));policy.reset_buffer(seed=434341)
  source=Path(spec['folder']);obsrows=[json.loads(x) for x in (source/'observations.jsonl').read_text().splitlines()];past,cur=obsrows[spec['index']-1:spec['index']+1];source_spec=json.loads((source/'spec.json').read_text());world=np.asarray(source_spec['world_mm'])
  scene=RCMSceneV9();scene.set_target_world(world);scene.enable_motor_execution();data.restore_state(scene,data.load_snapshot(cur))
  target_task=scene.target_task(validate=True);np.testing.assert_allclose(scene.robot_to_world(scene.nominal.forward(scene.state_from_task(target_task),enforce_limits=False)),world,atol=1e-7,rtol=0);
  settings=visual_servo_settings(scene);settings.update(perception_backend='strict_rgbd',rgbd_render_quality=QUALITY.copy());sensor=StrictRGBDSensor(scene,settings)
  with np.load(past['sensor_path']) as f:rgbpast=f['rgb'].copy()
  with np.load(cur['sensor_path']) as f:rgb=f['rgb'].copy()
  policy.record_applied_action(np.asarray(past['previous_accepted_deg_deg_mm']));warm=policy.get_action(rgbpast,np.asarray(past['state_deg_deg_mm']),np.asarray(past['signed_OCT_mm']));assert np.all(warm==0)
  policy.record_applied_action(np.asarray(cur['previous_accepted_deg_deg_mm']));state=np.asarray(cur['state_deg_deg_mm']);octv=np.asarray(cur['signed_OCT_mm']);eye=original.eye_frame(scene)
  points=[];rows=[]
  for tick in range(240):
   raw=policy.get_action(rgb,state,octv);before=np.array(scene.motor_execution.backend.robot)
   m,tr=original.execute_trace(scene,raw);after=np.array(scene.motor_execution.backend.robot);pts=np.asarray([x['tip_world_mm'] for x in tr]);points.append(pts);policy.record_applied_action(raw)
   position=scene.site_mm('needle_tip').copy();post_state=scene.current_task()/np.array([np.pi/180,np.pi/180,.001]);rows.append(dict(tick=tick+1,raw=raw,motor=m.record,post_tip=position,post_state=post_state,previous=np.asarray(policy.previous_action,np.float32),input_OCT=octv,input_state=state,error_um=float(np.linalg.norm(position-world)*1000)))
   if tick<239:
    sensor.observation_time_s=float(scene.motor_execution.time_s);obs=sensor.observe();delta=obs.get('oct_navigation_depth',{}).get('delta_xyz_m');assert delta is not None and np.isfinite(delta).all();rgb=obs['rgb'];octv=np.array([*(np.asarray(delta)*1000),1.],np.float32);state=post_state
  allpoints=np.stack(points);outside=original.proxy_outside(allpoints,eye);deltas=np.array([np.array(r['motor']['actual_after_robot_ABCE'])-np.array(r['motor']['actual_before_robot_ABCE']) for r in rows]);post=np.array([r['post_tip'] for r in rows]);states=np.array([r['post_state'] for r in rows]);errors=np.array([r['error_um'] for r in rows]);rawC=np.array([r['raw'][2]*1000 for r in rows])
  result=dict(id=spec['id'],target=spec['target'],bin=spec['bin'],cycles=240,substeps=6000,last200_max_true_error_um=float(errors[-200:].max()),outside_samples=int(outside.sum()),C_reversals_full=count_reversals(deltas[:,2]),C_reversals_tail200=count_reversals(deltas[-200:,2]),AB_range_deg=np.ptp(states[-200:,:2],axis=0),XZ_range_um=np.ptp(post[-200:,[0,2]],axis=0)*1000,last50_max_abs_rawC_um=float(abs(rawC[-50:]).max()),checkpoint_sha256=selected['sha256'],teacher_calls=0,runtime_overrides=0,target_task_si=target_task,target_world_mm=world,terminal_ABC_abs_Adeg_Bdeg_Cum=np.abs((target_task-scene.current_task())/np.array([np.pi/180,np.pi/180,.001]))*np.array([1,1,1000]))
  result.update(last200_max_inner_true_error_um=float(np.linalg.norm(allpoints[-200:]-world,axis=2).max()*1000),stopped_final_three=bool(np.all(deltas[-3:]==0)))
  gates=dict(inner_position=result['last200_max_inner_true_error_um']<=12.5,stopped_final_three=result['stopped_final_three'],position=result['last200_max_true_error_um']<=12.5,zero_outside=result['outside_samples']==0,AB_zero=bool(np.all(result['AB_range_deg']==0)),XZ_zero=bool(np.all(result['XZ_range_um']==0)),C_tail_zero=result['C_reversals_tail200']==0,C_full_le4=result['C_reversals_full']<=4,raw_margin=result['last50_max_abs_rawC_um']<=.45)
  result.update(status='passed' if all(gates.values()) else 'gate_failed',gates=gates)
  save('G_probes/'+spec['id']+'/cycles.json',rows);np.savez_compressed(folder/'inner_steps.npz',tip_world_mm=allpoints);save('G_probes/'+spec['id']+'/result.json',result);log('E41_probe_complete',result);return result
 except BaseException as e:
  r=dict(id=spec['id'],status='engineering_failed',error=repr(e),traceback=traceback.format_exc());save('G_probes/'+spec['id']+'/failure.json',r);log('E41_probe_failure',r);return r
 finally:
  if sensor:sensor.close()
  if scene:scene.close()
  scene=sensor=policy=None;gc.collect()

def main():
 verify_parents();assert json.loads(training_result_path().read_text())['status']=='passed'
 assert json.loads((OUT/'independent_fixed_training_audit.json').read_text())['status']=='passed'
 assert hashlib.sha256((OUT.parent/'data/sensor_input_audit.json').read_bytes()).hexdigest()=='c724078b5f98a9b86ca841bc8b795152c839a40f181de3d18bf18eec9a2e4bec'
 inputs=json.loads((OUT.parent/'data/sensor_input_audit.json').read_text())['all_inputs'];probeinputs=[x for x in inputs if x['target']=='E41' and x['input_eligible'] and x['bin'] in ['upper_A','balanced_plateau']]
 # Initial14 fixed representatives: one stationary upper state and one moving plateau state per radius.
 first=[x for x in probeinputs if x['id'].endswith('_s1') and x['bin']=='upper_A' or x['id'].endswith('_s3') and x['bin']=='balanced_plateau']
 assert len(first)==14
 save('G_probes/frozen_probe_plan.json',dict(representatives=[x['id'] for x in first],full=[x['id'] for x in probeinputs],selected=json.loads(training_result_path().read_text())['selected'],selection_before_G=True))
 results=[]
 save('status.json',dict(stage='G_probes',status='running',pid=os.getpid(),planned=len(probeinputs)))
 for phase,specs in [('representatives',first),('remaining',[x for x in probeinputs if x not in first])]:
  log('E41_probe_phase_started',dict(phase=phase,cases=len(specs),pid=os.getpid()))
  with futures.ProcessPoolExecutor(max_workers=2,mp_context=mp.get_context('spawn')) as pool:
   for r in pool.map(probe,specs):results.append(r);save('G_probes/progress.json',dict(completed=len(results),results=results))
  if phase=='representatives':
   from audit_axis_comparison import compare
   comparison=compare(results)
   if not comparison['passed']:
    log('E41_axis_comparison_failed',comparison);break
  if any(r['status']!='passed' for r in results):break
 result=dict(status='passed' if len(results)==len(probeinputs) and all(r['status']=='passed' for r in results) and comparison['passed'] else 'failed_stop',completed=len(results),planned=len(probeinputs),passed=sum(r['status']=='passed' for r in results),results=results,G_evaluated=False)
 save('G_probes/result.json',result);log('G_probes_complete',result);save('status.json',dict(stage='G_probes',status=result['status'],pid=None))
if __name__=='__main__':
 try:main()
 except BaseException as e:log('E41_campaign_failure',dict(error=repr(e),traceback=traceback.format_exc()));raise
