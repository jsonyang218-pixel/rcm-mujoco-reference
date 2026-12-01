"""Experimental privileged teacher for offline labels only; never imported by policy evaluation.

Candidate controls are previewed through the actual G10 motor model, sampling
all 2 ms steps. This uses the simulation ellipsoid and true target position.
A feasible preview is not a guarantee of real retinal or intersample safety.
"""
import itertools
import numpy as np
from teacher import model_tip
UNIT=np.array([np.pi/180,np.pi/180,.001]);CAPS=np.array([.2,.1,.03])

def coordinates(points,eye):
 return ((np.asarray(points,dtype=float)-np.asarray(eye['center_mm']))@np.asarray(eye['rotation']))/np.asarray(eye['radii_mm'])

def choose(scene,target_world_mm,eye,margin_um=8.):
 if not (0.<margin_um<20.):raise ValueError('margin must lie strictly inside the 20 um target radius')
 q=np.asarray(scene.current_task(),dtype=float);motor=scene.motor_execution;backend=motor.backend
 target=np.asarray(target_world_mm,dtype=float);local=coordinates(target,eye);R=np.asarray(eye['rotation']);radii=np.asarray(eye['radii_mm']);normal=(local/radii)@R.T;normal/=np.linalg.norm(normal)
 goal=target-normal*(margin_um/1000.);tip=np.asarray(scene.site_mm('needle_tip'));error=goal-tip
 jac=np.column_stack([(model_tip(scene,q+np.eye(3)[i]*h)-model_tip(scene,q-np.eye(3)[i]*h))/(2*h) for i,h in enumerate([1e-5,1e-5,1e-6])]);ideal=np.clip(np.linalg.lstsq(jac,error,rcond=None)[0]/UNIT,-CAPS,CAPS)
 kin=backend.kin;quanta=np.array([2*kin.CONTROL_GEAR*3/4000,kin.CONTROL_GEAR*3/4000,3*kin.CONTROL_GEAR*10000/4000/kin.ENCODER_COUNTS_PER_MM]);hold=(scene.task_from_encoders(backend.target[:3],reference_task=q)-q)/UNIT
 candidates=[np.zeros(3),hold,ideal]+[ideal+np.array(off)*quanta for off in itertools.product((-2,-1,0,1,2),repeat=3)]
 initial=coordinates(tip,eye);initial_outside=bool(np.linalg.norm(initial)>1 and initial[2]>=.9);cls=backend.__class__;original=cls.step;trace=[];seen=set();best=None
 def capture(self,dt,now_s=None):
  feedback=original(self,dt,now_s);trace.append(np.asarray(scene.robot_to_world(np.asarray(self.tip_mm(),dtype=float))).copy());return feedback
 cls.step=capture
 try:
  for request in candidates:
   if not np.isfinite(request).all() or np.any(np.abs(request)>CAPS+1e-12):continue
   try:
    desired=scene.validate_task(q+request*UNIT);key=tuple(int(round(float(v))) for v in scene.encoders(desired))
    if key in seen:continue
    seen.add(key);trace.clear();motion=motor.preview(desired,.05)
    if len(trace)!=25:raise RuntimeError('motor preview did not yield 25 substeps')
    xyz=np.stack(trace);u=coordinates(xyz,eye);r=np.linalg.norm(u,axis=1);outside=(r>1)&(u[:,2]>=.9);peak=max(0.,float(np.max(np.where(u[:,2]>=.9,r-1,0.))));end=max(0.,float(r[-1]-1)) if u[-1,2]>=.9 else 0.;residual=np.linalg.norm(xyz[-1]-goal);movement=np.linalg.norm(xyz[-1]-tip)
    # A feasible inside-start preview is always ranked ahead of an unsafe one.
    # Outside starts are recovery diagnostics: current violation is unavoidable.
    keyrank=(int(outside.any()),peak,residual+0.5*movement) if not initial_outside else (end,peak,residual+0.5*movement)
    if best is None or keyrank<best[0]:best=(keyrank,request.copy(),xyz.copy(),int(outside.sum()),peak,end,motion.record)
   except ValueError:continue
 finally:cls.step=original
 if best is None:raise RuntimeError('no executable candidate')
 return {'action_deg_deg_mm':best[1].tolist(),'initial_outside':initial_outside,'preview_outside_samples':best[3],'preview_feasible':bool(best[3]==0),'peak_normalized_outside':best[4],'end_normalized_outside':best[5],'candidate_count':len(seen),'margin_um':margin_um,'target_is_original':True,'uses_privileged_truth_offline_only':True,'preview_tip_world_mm':best[2].tolist(),'predicted_motor_record':best[6]}
