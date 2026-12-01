"""Test privileged 120um bridge labels on training targets only."""
import os,sys,copy,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P));from common import read,save,record
os.nice(10)
import surface_teacher_rollout as collector
import audit_surface_teacher_pilot as verifier
try:
 card=read(P/'experiment_card.json');eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];cases=[]
 for target,motion in [('E40','approaching'),('E42','receding')]:
  old=next(x for x in card['teacher_specs'] if x['id']==f'{target}_C-50_{motion}');spec=copy.deepcopy(old);spec.update(id=f'{target}_C-120_{motion}',family=f'{target}_C-120',level_um=120,initial_C_offset_m=old['initial_C_offset_m']-70e-6,role='training_diagnostic_only');assert spec['target'] in ('E40','E42')
  result=collector.run(spec,eye)
  if result['status']=='completed':audit=verifier.run(spec,eye);record('bridge_teacher_pilot_audited',audit)
  else:audit={'status':'not_run'}
  cases.append({'spec':spec,'rollout':result,'audit':audit})
 out={'status':'completed' if all(x['rollout']['status']=='completed' and x['audit']['status']=='completed' for x in cases) else 'failed','cases':cases,'sampled_gate_pass':sum(x['audit'].get('sampled_position_and_proxy_gate',False) for x in cases),'scope':'Two training-target privileged teacher trials near 120um; no neural inference or physical safety claims'};save(P/'bridge_teacher_pilot_result.json',out);record('bridge_teacher_pilot_finished',out)
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()};save(P/'bridge_teacher_pilot_failure.json',out);record('bridge_teacher_pilot_failed',out);raise
