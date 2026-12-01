"""Counterfactual interface checks only; never training data or policy inference."""
import os,sys
import numpy as np
from common import *
os.environ.update(RUNTIME)
OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3';sys.path[:0]=[str(OLD),str(ROOT)]
from rcm.scene_v9 import RCMSceneV9
from scripts.research.homog_replay_common import make_teacher
from teacher import QuantizedTeacher
scene=RCMSceneV9();sensor=None
try:
 task=read(OUT/'experiment_card.json')['targets'][0]['task'];scene.set_target_world(task['target_world_mm']);q=scene.target_task(validate=True).copy();q[2]+=15e-6;scene.set_task(q);scene.enable_motor_execution();scene.reset_motor_time(0.)
 teacher=QuantizedTeacher(make_teacher(scene),scene);sensor=teacher.sensor;sensor.observation_time_s=0.;obs=sensor.observe();q=scene.current_task().copy()
 actions=[];previews=[]
 for c_velocity in (-.0003,0.,.0003):
  v=np.array([0.,0.,c_velocity]);action=teacher.geometry_action_from_observation(q,obs,previous_velocity=v,command_q=q)
  assert action['valid'];actions.append(dict(previous_velocity_si=v.tolist(),action=action['action_deg_deg_mm']))
 # Different bookkeeping velocities with exactly the same backend and pose.
 # No commit: tests the preview API, not physical inertial braking.
 orig=scene.motor_execution.actual_velocity.copy();epochs=(scene.motor_execution.epoch,scene.motor_execution.revision,scene.motor_execution.time_s)
 for c_velocity in (-.0003,0.,.0003):
  scene.motor_execution.actual_velocity=np.array([0.,0.,c_velocity])
  trial=scene.motor_execution.preview(q+np.array(actions[0]['action'])*np.array([np.pi/180,np.pi/180,.001]),.05)
  previews.append(trial.record['actual_after_robot_ABCE'])
 scene.motor_execution.actual_velocity=orig
 assert epochs==(scene.motor_execution.epoch,scene.motor_execution.revision,scene.motor_execution.time_s)
 assert all(np.array_equal(actions[0]['action'],x['action']) for x in actions)
 assert all(x==previews[0] for x in previews)
 result=dict(status='passed',same_observation_teacher_actions=actions,same_backend_preview_actual_encoders=previews,teacher_action_velocity_invariant_at_this_probe=True,motor_bookkeeping_velocity_does_not_affect_preview=True,committed_motor_ticks=0,classification='counterfactual interface test, not executed teacher behavior, not training data, not a physical braking claim',source_reason='MotorBackend.step uses native position and target only; recorded velocity is computed after a tick. Sub-encoder native position and session anchor are still relevant hidden state.')
 save(OUT/'contract_probe.json',result);record('teacher_motor_interface_probe',result)
finally:
 if sensor is not None:sensor.close()
 scene.close()
