"""Offline coordinate, surface, motor and persistence verification."""
import os,sys,json
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];sys.path.insert(0,str(ROOT));os.environ.update(MUJOCO_GL='egl',RCM_DRIVER_VARIANT='g10')
from common import save,record,sha
from rcm.scene_v9 import RCMSceneV9
scene=RCMSceneV9();_,rotation=scene.camera_pose('eye_internal');world_to_optical=np.diag([1.,-1.,-1.])@rotation.T
sys.path.insert(0,str(ROOT/'runs/20261128/nearfield_matched_surface_v2'));import surface
frame=surface.ellipsoid_frame(scene)
rows=[]
for group,folder in [('near',ROOT/'runs/20261128/nearfield_matched_surface_v2/dit/tasks'),('full',ROOT/'runs/20261127/dit_v3_generalization_v1/tasks')]:
 for path in sorted(folder.glob('*/cycles.jsonl')):
  rr=[json.loads(x) for x in path.read_text().splitlines()];s=json.loads((path.parent/'summary.json').read_text());target=np.array(s['job'].get('target_world_mm',rr[0]['post'].get('target_world_mm')))
  assert np.max(abs(scene.robot_to_world(np.array(s['job']['target_robot_mm']))-target))<1e-10
  pre=np.array([r['pre']['needle_site_world_mm'] for r in rr]);post=np.array([r['post']['needle_site_world_mm'] for r in rr]);octs=np.array([r['pre']['signed_OCT_mm'] for r in rr]);trueopt=(target-pre)@world_to_optical.T*1000;residual=octs[:,:3]*1000-trueopt
  last=residual[-200:];direction=(post-pre)[-200:];dx=direction[:,0];dz=direction[:,2]
  phase=[]
  for part in [slice(0,40),slice(-200,None)]:
   selected=residual[part];phase.append(dict(rmse_xyz_um=np.sqrt(np.mean(selected**2,0)).tolist(),mean_xyz_um=np.mean(selected,0).tolist(),max_abs_xyz_um=np.max(abs(selected),0).tolist()))
  sf=surface.score_episode(post,*frame,target)
  rows.append(dict(group=group,job=path.parent.name,sensor_residual_optical=phase,target_world_reconstruction_max_error_mm=float(np.max(abs(scene.robot_to_world(np.array(s['job']['target_robot_mm']))-target))),initial_outside=surface.point_metrics(pre[0],*frame)['outside_posterior_proxy'],outside_fraction=sf['outside_posterior_proxy_samples']/len(rr),target_radial_offset_um=sf['target']['signed_radial_surface_offset_um'],sensor_norm_vs_true_distance_mae_um=float(np.mean(abs(np.linalg.norm(octs[:,:3],axis=1)*1000-np.linalg.norm(pre-target,axis=1)*1000))),last200_sensor_residual_std_xyz_um=np.std(last,0).tolist()))
scene.close()
save(OUT/'coordinate_audit.json',dict(world_to_camera_optical=world_to_optical,records=rows,meaning='OCT is target-minus-tip in camera optical frame; signed plotted errors are tip-minus-target in world frame; compare only after rotation and sign change'))
record('offline_coordinates_surface_audit',dict(episodes=len(rows),target_transform_max_error_mm=max(r['target_world_reconstruction_max_error_mm'] for r in rows),artifact=str(OUT/'coordinate_audit.json'),no_policy_changes=True))
