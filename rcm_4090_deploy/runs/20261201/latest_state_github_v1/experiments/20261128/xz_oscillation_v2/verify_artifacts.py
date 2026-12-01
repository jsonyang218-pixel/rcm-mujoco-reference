"""Independent readback checks on raw records, metrics, split, frozen inputs and logs."""
import json,ast
from common import *
import numpy as np
card=read(OUT/'experiment_card.json');metrics=read(OUT/'teacher_metrics.json');matching=read(OUT/'teacher_matching.json');summary=read(OUT/'teacher_summary.json')
assert len(metrics)==24 and len(matching)==8
for r in metrics:
 p=OUT/'data'/r['id'];o=[json.loads(s) for s in (p/'observations.jsonl').read_text().splitlines()];a=[json.loads(s) for s in (p/'actions.jsonl').read_text().splitlines()]
 assert len(o)==243 and len(a)==242 and len(a[2:])==240
 final=o[43:243];assert len(final)==200
 d=np.array([x['true_error_um'] for x in final]);np.testing.assert_allclose(r['last200_max_error_um'],d.max(),atol=1e-8,rtol=0)
 actual=np.array([x['needle_site_world_mm'] for x in o]);dist=np.linalg.norm(actual[3:]-np.array(o[0]['target_world_mm']),axis=1)*1000
 np.testing.assert_allclose(dist[-1],r['endpoint_um'],atol=1e-8,rtol=0)
 disp=np.linalg.norm(actual[43:]-actual[42:-1],axis=1)*1000;assert len(disp)==200
 np.testing.assert_allclose(disp.max(),r['last200_max_step_um'],atol=1e-8,rtol=0)
 assert all(x['target_id'] in ('E40','E42') for x in o)
 for x in o:
  assert sha(OUT/x['rgb_path'])==x['rgb_sha256']
  assert x['OCT_metadata']['fresh_simulation_timestamp']
  assert not x['OCT_metadata']['timestamp_repeated']
 assert sum(x['phase']=='teacher' for x in a)==240
 assert all(x['motor_record']['fault'] is None for x in a)
 assert all(x['motor_record']['driver']['variant']=='g10' for x in a)
 assert all(x['teacher_diagnostic']['teacher_only'] and not x['teacher_diagnostic']['truth_used'] for x in a[2:])
 # No midbranch direct reset: step index, timestamps and accepted state continuity.
 assert [x['motor_record']['step_index'] for x in a]==list(range(242))
 for j,x in enumerate(a):
  assert x['motor_record']['actual_before_robot_ABCE']==o[j]['encoder_ABCE']
  assert x['motor_record']['actual_after_robot_ABCE']==o[j+1]['encoder_ABCE']
  assert x['accepted_deg_deg_mm']==o[j+1]['previous_accepted_deg_deg_mm']
# Check all input hashes and immutable source data, not just model names.
checked={}
for name in ('input_fingerprints.json','existing_data_fingerprints.json','new_teacher_fingerprints.json'):
 for p,h in read(OUT/name).items():
  actual=sha(p);assert actual==h,(p,actual,h);checked[p]=h
# Verify recorded TEST_LOG byte ranges in root and local log.
receipts=[]
for line in (OUT/'test_log_receipts.jsonl').read_text().splitlines():
 event=json.loads(line)
 for r in event['receipts']:
  with Path(r['path']).open('rb') as f:f.seek(r['offset']);data=f.read(r['bytes'])
  assert event['event_id'].encode() in data and data.endswith(b'\n')
  receipts.append(dict(event_id=event['event_id'],path=r['path'],exact_event_readback=True))
# Target disjointness checks read only the frozen target manifest, never G observations.
gplan=read(card['protocol']['matched_forks']);train=np.array([t['task']['target_world_mm'] for t in card['targets']]);g=np.array([t['target_world_mm'] for t in gplan['jobs']]);gap=np.linalg.norm(train[:,None]-g[None,:],axis=2)*1000
assert gap.min()>1
assert sorted(card['protocol']['jobs'])==sorted(f'{t}_s{s}' for t in ('G00','G06','G07') for s in (1926112701,1926112702))
# Parse all task-local Python files without creating source-tree bytecode.
for p in OUT.glob('*.py'):ast.parse(p.read_text(),filename=str(p))
result=dict(status='passed',raw_episodes=24,teacher_ticks=5760,prefix_ticks=48,exact_200_sample_post_window=True,continuous_motor_records=True,new_RGB_hashes_verified=24*243,unchanged_input_files=len(checked),baseline_sha256=sha(card['init_checkpoint']),rejected_mask_sha256=sha(card['rejected_mask']),rejected_mask_used=False,min_training_to_G_target_distance_um=float(gap.min()),training_targets=['E40','E42'],G_observations_used_for_training=False,E41_used_for_training=False,training_updates=0,policy_inference_changes=0,log_event_readbacks=len(receipts),source_syntax='all task-local Python AST parse passed')
save(OUT/'verification.json',result);save(OUT/'log_readback_verification.json',receipts);record('final_raw_metrics_provenance_readback_verification',result)
