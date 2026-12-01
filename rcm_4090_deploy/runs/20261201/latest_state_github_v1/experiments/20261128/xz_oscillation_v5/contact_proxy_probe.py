"""Isolated MuJoCo contact probe; does not alter the robot scene or controller."""
import os,sys,json,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P));from common import record,save
import mujoco,numpy as np
XML="""<mujoco><option timestep='0.0001' gravity='0 0 -9.81'/><worldbody><geom name='membrane_proxy' type='plane' size='.01 .01 .001' contype='1' conaffinity='1'/><body name='tip' pos='0 0 .001'><freejoint/><geom name='tip_proxy' type='sphere' size='.0001' mass='.001' contype='1' conaffinity='1'/></body></worldbody></mujoco>"""
try:
 model=mujoco.MjModel.from_xml_string(XML);data=mujoco.MjData(model);mujoco.mj_forward(model,data);initial=int(data.ncon);assert initial==0;ever=False;peak=0.;mindist=1.;maxpen=0.
 for _ in range(10000):
  mujoco.mj_step(model,data)
  for i in range(data.ncon):
   con=data.contact[i];names={mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,con.geom1),mujoco.mj_id2name(model,mujoco.mjtObj.mjOBJ_GEOM,con.geom2)}
   if names=={'tip_proxy','membrane_proxy'}:
    force=np.zeros(6);mujoco.mj_contactForce(model,data,i,force);ever=True;peak=max(peak,float(force[0]));mindist=min(mindist,float(con.dist));maxpen=max(maxpen,float(-con.dist))
 assert ever and peak>0
 result={'status':'passed','initial_contact_count':initial,'contact_detected':ever,'peak_normal_force_N':peak,'max_overlap_um':maxpen*1e6,'timestep_s':.0001,'scope':'synthetic sphere-plane drop; MuJoCo compliant contact permits overlap; not actual retinal mechanics or current kinematic robot contact.'};save(P/'contact_proxy_probe_result.json',result);record('contact_proxy_probe',result);print(json.dumps(result))
except BaseException as e:record('contact_proxy_probe_failed',{'error':repr(e),'traceback':traceback.format_exc()});raise
