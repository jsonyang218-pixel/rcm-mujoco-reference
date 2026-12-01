"""Summarize labels together with actual execution, keeping matched confounds visible."""
import json
from collections import Counter
import numpy as np
from common import *
rows=read(OUT/'existing_window_audit.json');by={r['index']:r for r in rows};triples=read(OUT/'existing_matched_triples.json');examples=[];support=[]
for kind in ('v3_quantized_teacher','v2_axial_retention','mixed'):
 for target in ('E40','E42'):
  ts=[t for t in triples if t['kind']==kind and t['target']==target]
  ids={i for t in ts for i in t['indices']}
  support.append(dict(kind=kind,target=target,repeated_anchor_triples=len(ts),unique_windows=len(ids),unique_sources=len({by[i]['source'] for i in ids}),max_true_error_um=max((by[i]['true_error_um'] for i in ids),default=None)))
  if ts:
   # Deterministic display choice: largest error, then narrowest match, then IDs.
   choice=sorted(ts,key=lambda t:(-max(by[i]['true_error_um'] for i in t['indices']),t['max_error_vector_gap_um'],t['indices']))[0]
   examples.append(dict(**choice,members=[by[i] for i in choice['indices']],interpretation='Spatially matched observational segments; different anchors/backend residuals may remain. Same action need not imply same movement. Not a causal velocity intervention.'))
save(OUT/'matched_existing_examples.json',examples);save(OUT/'matched_existing_support.json',support)
# New trajectories are full executed teacher paths. Persist transition statistics and first16 segments.
new=[]
for spec in read(OUT/'experiment_card.json')['teacher_specs']:
 folder=OUT/'data'/spec['id']
 if not (folder/'summary.json').exists():raise RuntimeError('Run only after all teacher workers complete')
 o=[json.loads(x) for x in (folder/'observations.jsonl').read_text().splitlines()];a=[json.loads(x) for x in (folder/'actions.jsonl').read_text().splitlines()]
 p=np.array([x['needle_site_world_mm'] for x in o]);goal=np.array(o[0]['target_world_mm']);delta=np.diff(p,axis=0)*1000;vel=delta/.05
 segment=[]
 for j in range(2,242):
  err=(p[j]-goal)*1000;speed=float(np.linalg.norm(vel[j-1]));out_speed=float(np.linalg.norm(vel[j]));radial=float(vel[j-1]@err/max(np.linalg.norm(err),1e-12))
  segment.append(dict(teacher_step=j-2,signed_OCT_um=(np.array(o[j]['signed_OCT_mm'][:3])*1000).tolist(),pre_error_um=float(np.linalg.norm(err)),incoming_velocity_si=o[j]['actual_velocity_si'],incoming_radial_um_s=radial,incoming_speed_um_s=speed,raw_action=a[j]['raw_deg_deg_mm'],accepted_action=a[j]['accepted_deg_deg_mm'],quantized_target=a[j]['motor_record']['quantized_target_robot_ABCE'],encoder_before=o[j]['encoder_ABCE'],encoder_after=o[j+1]['encoder_ABCE'],actual_step_xyz_um=delta[j].tolist(),post_speed_um_s=out_speed,post_error_um=o[j+1]['true_error_um'],predicted_endpoint_residual_um=a[j]['teacher_diagnostic']['predicted_residual_um'],decelerated=out_speed<speed-1e-6))
 moving=[x for x in segment if x['incoming_speed_um_s']>1];near_moving=[x for x in moving if x['pre_error_um']<=5]
 new.append(dict(id=spec['id'],first16=segment[:16],near5_moving_ticks=len(near_moving),near5_decelerating_ticks=sum(x['decelerated'] for x in near_moving),approaching_near5_ticks=sum(x['incoming_radial_um_s']< -1 for x in near_moving),retreating_near5_ticks=sum(x['incoming_radial_um_s']>1 for x in near_moving),first_teacher_decelerates=segment[0]['decelerated'],max_predicted_endpoint_vs_real_50ms_error_gap_um=max(abs(x['predicted_endpoint_residual_um']-x['post_error_um']) for x in segment)))
 save(folder/'executed_segments.json',segment)
save(OUT/'teacher_segment_evidence.json',new)
record('matched_segments_actions_and_execution',dict(existing_matched_support=support,new_episodes=len(new),new_moving_near5_ticks=sum(x['near5_moving_ticks'] for x in new),new_decelerating_near5_ticks=sum(x['near5_decelerating_ticks'] for x in new),warning='Tick counts are correlated. Counterfactual probe is separate. Endpoint-cost prediction is not the next50ms outcome.'))
