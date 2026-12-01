"""Read all real matched teacher executions; apply criteria frozen before collection."""
import os,sys,json,itertools,csv
import numpy as np
from common import *
os.environ.update(RUNTIME)
sys.path[:0]=[str(ROOT),str(ROOT/'runs/20261128/nearfield_matched_surface_v2')]
from rcm.scene_v9 import RCMSceneV9
import surface
card=read(OUT/'experiment_card.json')
scene=RCMSceneV9();frame=surface.ellipsoid_frame(scene);scene.close()
def rows(p):return [json.loads(s) for s in p.read_text().splitlines()]
def cross(x):
 s=np.sign(np.asarray(x));s=s[s!=0];return int(np.sum(s[1:]!=s[:-1]))
def consecutive(x):
 return next((i for i,v in enumerate(x[::-1]) if not v),len(x))
results=[];anchors={};fingerprints={}
for spec in card['teacher_specs']:
 folder=OUT/'data'/spec['id'];summary=read(folder/'summary.json');o=rows(folder/'observations.jsonl');a=rows(folder/'actions.jsonl')
 assert summary['status']=='completed' and len(a)==242 and len(o)==243
 assert all(r['phase']=='teacher' for r in a[2:])
 assert all(abs(o[i]['time_s']-i*.05)<1e-9 for i in range(len(o)))
 p=np.array([r['needle_site_world_mm'] for r in o]);goal=np.array(o[0]['target_world_mm']);e=(p[3:]-goal)*1000;d=np.linalg.norm(e,axis=1);step=np.diff(p,axis=0)[2:]*1000;speed=np.linalg.norm(step,axis=1);initial=(p[2]-goal)*1000
 q=np.array([r['state_deg_deg_mm'] for r in o]);actual=np.array([r['actual_velocity_si'] for r in o]);unit=np.array([np.pi/180,np.pi/180,.001])
 np.testing.assert_allclose(actual[1:],np.diff(q,axis=0)*unit/.05,rtol=0,atol=1e-12)
 enc=np.array([r['encoder_ABCE'] for r in o]);stationary=np.all(np.diff(enc,axis=0)[2:]==0,axis=1)
 for j,x in enumerate(a):
  assert x['pre_observation']==j and x['post_observation']==j+1
  motor=x['motor_record'];assert motor['integration_steps']==25 and motor['tau_s']==.04 and motor['driver']['variant']=='g10'
  assert motor['actual_after_robot_ABCE']==o[j+1]['encoder_ABCE']
  if j>=2:assert x['teacher_diagnostic']['quantized_target_ABCE']==motor['quantized_target_robot_ABCE'] and not x['teacher_diagnostic']['truth_used']
 sf=surface.score_episode(p[3:],*frame,goal)
 incoming=(p[2]-p[1])*1000;radial=float(incoming@initial/np.linalg.norm(initial)/.05)
 motion='stationary' if np.linalg.norm(incoming)<=1e-6 else 'approaching' if radial< -1 else 'retreating' if radial>1 else 'tangential_or_slow'
 tail=e[-200:];steps=step[-200:];lastspeed=speed[-200:]
 first=np.flatnonzero(d<=20);sustained=np.flatnonzero(np.maximum.accumulate(d[::-1])[::-1]<=20)
 r=dict(id=spec['id'],family=spec['family'],target=spec['target'],requested_motion=spec['requested_incoming'],actual_motion=motion,cycles=240,initial_error_um=float(np.linalg.norm(initial)),first_le20_cycle=int(first[0]+1) if len(first) else None,sustained_le20_cycle=int(sustained[0]+1) if len(sustained) else None,endpoint_um=float(d[-1]),last200_max_error_um=float(d[-200:].max()),last200_mean_error_um=float(d[-200:].mean()),last200_xyz_range_um=np.ptp(tail,axis=0).tolist(),last200_xyz_crossings=[cross(tail[:,k]) for k in range(3)],last200_xyz_reversals=[cross(steps[:,k]) for k in range(3)],last200_mean_step_um=float(lastspeed.mean()),last200_max_step_um=float(lastspeed.max()),last200_total_displacement_um=float(lastspeed.sum()),last200_net_displacement_um=float(np.linalg.norm(p[-1]-p[-201])*1000),terminal_stationary_ticks=consecutive(stationary),last200_stationary_ticks=int(stationary[-200:].sum()),strict035um_and3stationary=bool(d[-1]<=.35 and consecutive(stationary)>=3),incoming_radial_um_s=radial,incoming_speed_um_s=float(np.linalg.norm(incoming)/.05),first_teacher_action=a[2]['accepted_deg_deg_mm'],first_executed_step_um=float(speed[0]),first_post_error_um=float(d[0]),first_teacher_decelerates=bool(speed[0]<np.linalg.norm(incoming)-1e-6),initial_outside=surface.point_metrics(p[2],*frame)['outside_posterior_proxy'],outside_fraction=sf['outside_posterior_proxy_samples']/240,target_radial_offset_um=sf['target']['signed_radial_surface_offset_um'],max_proxy_outside_depth_um=sf['outside_posterior_proxy_max_depth_um'],passes_reach=bool(d[-200:].max()<=5),passes_settle=bool(lastspeed.max()<=.35 and consecutive(stationary)>=3))
 results.append(r);anchors[spec['id']]=dict(signed_OCT_um=(np.array(o[2]['signed_OCT_mm'][:3])*1000).tolist(),signed_true_xyz_um=initial.tolist(),actual_velocity_si=o[2]['actual_velocity_si'],previous_action=o[2]['previous_accepted_deg_deg_mm'],encoder=o[2]['encoder_ABCE'],state_deg_deg_mm=o[2]['state_deg_deg_mm'],motion=motion)
 np.savez_compressed(folder/'timeseries.npz',time_s=np.arange(1,241)*.05,error_xyz_um=e,distance_um=d,step_xyz_um=step,raw_action=np.array([x['raw_deg_deg_mm'] for x in a[2:]]),accepted_action=np.array([x['accepted_deg_deg_mm'] for x in a[2:]]),actual_velocity_si=actual[2:-1],state_deg_deg_mm=q[2:-1],encoder=enc[3:],signed_OCT_mm=np.array([x['signed_OCT_mm'] for x in o[2:-1]]))
 save(folder/'metrics.json',r);save(folder/'surface_score.json',sf)
 for name in ('observations.jsonl','actions.jsonl'):fingerprints[str(folder/name)]=sha(folder/name)
matching=[]
for family in sorted({s['family'] for s in card['teacher_specs']}):
 ids=[s['id'] for s in card['teacher_specs'] if s['family']==family];x=[anchors[i] for i in ids];pairs=[]
 for i,j in itertools.combinations(range(3),2):
  u=np.array(x[i]['signed_OCT_um']);v=np.array(x[j]['signed_OCT_um']);gap=float(np.linalg.norm(u-v));ok=bool(np.all((np.sign(u)==np.sign(v))|(np.abs(u)<=.25)|(np.abs(v)<=.25)))
  pairs.append(dict(ids=[ids[i],ids[j]],signed_optical_error_gap_um=gap,signed_world_error_gap_um=float(np.linalg.norm(np.array(x[i]['signed_true_xyz_um'])-x[j]['signed_true_xyz_um'])),same_sign_outside_deadband=ok))
 matching.append(dict(family=family,ids=ids,anchors=x,pairs=pairs,matched=all(p['signed_optical_error_gap_um']<=1 and p['same_sign_outside_deadband'] for p in pairs) and {v['motion'] for v in x}=={'approaching','retreating','stationary'}))
gates=dict(matched_all8=all(m['matched'] for m in matching),reach_all24=all(r['passes_reach'] for r in results),settle_all24=all(r['passes_settle'] for r in results))
summary=dict(episodes=24,teacher_cycles=5760,prefix_ticks=48,training_updates=0,gates=gates,teacher_label_proposal_valid=all(gates.values()),strict035_success=sum(r['strict035um_and3stationary'] for r in results),stationary_last200=sum(r['last200_stationary_ticks']==200 for r in results),settle_pass=sum(r['passes_settle'] for r in results),max_endpoint_um=max(r['endpoint_um'] for r in results),max_last200_error_um=max(r['last200_max_error_um'] for r in results),max_last200_step_um=max(r['last200_max_step_um'] for r in results),failed_settle_ids=[r['id'] for r in results if not r['passes_settle']],surface_separate=True,matching_max_optical_gap_um=max(p['signed_optical_error_gap_um'] for m in matching for p in m['pairs']))
save(OUT/'teacher_metrics.json',results);save(OUT/'teacher_matching.json',matching);save(OUT/'teacher_summary.json',summary);save(OUT/'new_teacher_fingerprints.json',fingerprints)
with (OUT/'teacher_metrics.csv').open('w') as f:
 w=csv.DictWriter(f,fieldnames=list(results[0]));w.writeheader();w.writerows(results)
record('matched_teacher_execution_analysis',summary)
print(json.dumps(summary,indent=2))
