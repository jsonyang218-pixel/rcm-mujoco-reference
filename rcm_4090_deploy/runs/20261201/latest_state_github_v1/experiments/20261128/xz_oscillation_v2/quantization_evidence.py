"""Read matched execution phase and periodicity; no plant interventions."""
import json
import numpy as np
from common import *
card=read(OUT/'experiment_card.json');metrics={x['id']:x for x in read(OUT/'teacher_metrics.json')};families=[];periodic=[]
for family in sorted({s['family'] for s in card['teacher_specs']}):
 rows=[]
 for spec in [s for s in card['teacher_specs'] if s['family']==family]:
  folder=OUT/'data'/spec['id'];o=[json.loads(x) for x in (folder/'observations.jsonl').read_text().splitlines()];a=[json.loads(x) for x in (folder/'actions.jsonl').read_text().splitlines()]
  rows.append(dict(id=spec['id'],entry_state=o[2]['state_deg_deg_mm'],entry_OCT=o[2]['signed_OCT_mm'],entry_velocity_si=o[2]['actual_velocity_si'],session_anchor_encoder=o[0]['encoder_ABCE'],entry_encoder=o[2]['encoder_ABCE'],first_teacher_action=a[2]['accepted_deg_deg_mm'],first_quantized_target_encoder=a[2]['motor_record']['quantized_target_robot_ABCE'],first_actual_after_encoder=a[2]['motor_record']['actual_after_robot_ABCE'],endpoint_um=metrics[spec['id']]['endpoint_um']))
 family_result=dict(family=family,rows=rows,entry_state_bit_exact=all(r['entry_state']==rows[0]['entry_state'] for r in rows),entry_OCT_bit_exact=all(r['entry_OCT']==rows[0]['entry_OCT'] for r in rows),first_teacher_action_max_abs_difference=np.max(np.ptp(np.array([r['first_teacher_action'] for r in rows]),axis=0)).item(),C_anchor_mod75=[r['session_anchor_encoder'][2]%75 for r in rows],note='Same pose/error and different measured history, but motor anchors differ. The anchor phase is a remaining confound, not proof that velocity caused an action/outcome difference.')
 families.append(family_result)
for id,m in metrics.items():
 if m['passes_settle']:continue
 x=np.load(OUT/'data'/id/'timeseries.npz');err=x['error_xyz_um'][-200:];step=x['step_xyz_um'][-200:];action=x['accepted_action'][-200:]
 periodic.append(dict(id=id,tested_period_cycles=5,period_s=.25,frequency_hz=4.,max_error_xyz_repeat_difference_um=float(np.max(abs(err[5:]-err[:-5]))),max_step_xyz_repeat_difference_um=float(np.max(abs(step[5:]-step[:-5]))),max_action_repeat_difference=float(np.max(abs(action[5:]-action[:-5]))),one_period_last5_step_um=np.linalg.norm(step[-5:],axis=1).tolist(),one_period_last5_C_action_um=(action[-5:,2]*1000).tolist(),last200_total_displacement_um=m['last200_total_displacement_um'],last200_net_displacement_um=m['last200_net_displacement_um']))
save(OUT/'quantization_phase_evidence.json',dict(families=families,periodic_failures=periodic,causal_scope='observational executed trajectories plus exact code contract; no plant-state intervention or policy modification'))
record('matched_pose_action_quantization_and_cycle_readback',dict(exact_pose_and_OCT_matches=all(x['entry_state_bit_exact'] and x['entry_OCT_bit_exact'] for x in families),max_first_teacher_action_difference=max(x['first_teacher_action_max_abs_difference'] for x in families),periodic_failures=periodic))
