"""Training-target high-speed teacher pilot with independent substep replay."""
import os,sys,copy,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P));from common import read,save,record
os.nice(10)
import surface_teacher_rollout as rollout
import audit_surface_teacher_pilot as verifier
try:
 card=read(P/'experiment_card.json');eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];cases=[]
 for target in ['E40','E42']:
  old=next(x for x in card['teacher_specs'] if x['id']==target+'_C-50_stationary');spec=copy.deepcopy(old);spec.update(id=target+'_C-100_fast_approach',family=target+'_C-100_fast',level_um=100,initial_C_offset_m=-.0001,prefix_actions_deg_deg_mm=[[0,0,.03],[0,0,.03]],requested_incoming='fast_approaching',role='training_diagnostic_only');r=rollout.run(spec,eye);a=verifier.run(spec,eye) if r['status']=='completed' else {'status':'not_run'};record('high_speed_teacher_case',{'spec':spec,'rollout':r,'audit':a});cases.append({'spec':spec,'rollout':r,'audit':a})
 out={'status':'completed' if all(x['rollout']['status']=='completed' and x['audit']['status']=='completed' for x in cases) else 'failed','cases':cases,'passed':sum(x['audit'].get('sampled_position_and_proxy_gate',False) for x in cases),'qualification':'Two training-target offline privileged teacher trajectories, 2ms ellipsoid sampling only. Not neural inference, physical retina or proof of contact.'};save(P/'high_speed_teacher_pilot_result.json',out);record('high_speed_teacher_pilot_finished',out)
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()};save(P/'high_speed_teacher_pilot_failure.json',out);record('high_speed_teacher_pilot_failed',out);raise
