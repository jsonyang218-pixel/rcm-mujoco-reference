from pathlib import Path
import json,hashlib
from common import OUT,ROOT,save,sha,record,now
old=ROOT/'runs/20261127/dit_quantization_recovery_v3';base=ROOT/'runs/20261128/nearfield_matched_surface_v2'
manifest=json.loads((old/'relative_window_manifest.json').read_text())
episodes=sorted({m['episode'] for m in manifest['train']})
heldout=sorted(episodes,key=lambda s:hashlib.sha256(('xz20261128:'+s).encode()).hexdigest())[:max(1,len(episodes)//10)]
train_ids=[i for i,m in enumerate(manifest['train']) if m['episode'] not in heldout];val_ids=[i for i,m in enumerate(manifest['train']) if m['episode'] in heldout]
assert train_ids and val_ids
jobs=[f'{t}_s{s}' for t in ['G00','G06','G07'] for s in [1926112701,1926112702]]
card=dict(time=now(),hypothesis='Redundant finite-difference velocity conditioning drives excessive alternating C requests in a first-order position servo. Train a velocity-input ablation; temporal OCT and previous accepted action remain.',diagnostic_basis=['policy_probe.json','coordinate_audit.json','all_metrics.json'],candidate_change='zero velocity branch input inside learned conditioner in training and inference; no external action filter',init_checkpoint=str(old/'candidate2/checkpoint.pth'),init_sha256=sha(old/'candidate2/checkpoint.pth'),training_data=str(old/'relative_windows.pt'),training_data_sha256=sha(old/'relative_windows.pt'),training_targets=['E40','E42'],excluded_training_targets='all G targets and E41',split_note='Branch-disjoint diagnostic fine-tune holdout; warm-start already saw these branches, so not blind validation',budget=dict(updates=600,batch=12,lr=1e-5,seed=20261128,seconds=240,training_runs=1,retries=0,maximum_closed_loop_episodes=12,max_parallel=12),protocol=dict(jobs=jobs,cycles=240,control_period_s=.05,baseline='exact original candidate2 checkpoint with original velocity input',matched_forks=str(base/'frozen_plan.json'),baseline_rerun=True),offline_gate='all finite; completed 600 updates; per-pool holdout normalized first-action MSE <= 1.5 * original + 0.01',closed_loop_acceptance='all 6 last200 <=20um; each endpoint no worse than original by >1um; aggregate last200 mean step and X/Z ranges each improve >=25%; no increase in proxy out fraction per episode; report failures and no second candidate',inputs='two signed measured optical OCT observations, previous accepted action; finite-difference velocity masked; state and RGB already masked by original near policy; no truth input',status='frozen_before_training')
save(OUT/'experiment_card.json',card);save(OUT/'training_split.json',dict(heldout_episodes=heldout,train_ids=train_ids,val_ids=val_ids))
files=[old/'candidate2/checkpoint.pth',old/'relative_windows.pt',base/'frozen_plan.json',base/'evaluate.py',ROOT/'lerobot_training/eval_policy.py',ROOT/'rcm/motor_execution.py',ROOT/'mujoco_model/motor_backend.py',old/'model.py',old/'v3.py']
save(OUT/'input_fingerprints.json',{str(p):sha(p) for p in files})
for arm in ['baseline','candidate']:
 folder=OUT/arm;folder.mkdir(exist_ok=True)
 plan=json.loads((base/'frozen_plan.json').read_text());plan['jobs']=[j for j in plan['jobs'] if j['id'] in jobs]
 save(folder/'frozen_plan.json',plan)
 (folder/'forks').symlink_to(base/'forks',target_is_directory=True)
 for name in ['evaluate.py','common.py','paper_adapter.py','surface.py']:
  (folder/name).symlink_to(base/name)
 save(folder/'experiment_card.json',dict(plan_sha256=sha(folder/'frozen_plan.json'),parent_card=str(OUT/'experiment_card.json')))
record('candidate_preflight_frozen',dict(card=str(OUT/'experiment_card.json'),train_windows=len(train_ids),heldout_windows=len(val_ids),jobs=jobs,baseline_checkpoint=card['init_sha256']))
