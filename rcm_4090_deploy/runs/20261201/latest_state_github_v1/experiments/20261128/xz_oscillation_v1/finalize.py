"""Paired metric readback and diagnostic artifacts; no simulator control."""
import json,sys,csv
from pathlib import Path
import numpy as np
from common import OUT,ROOT,save,sha,read,record
from analyze import analyze
BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2'
card=read(OUT/'experiment_card.json');jobs=card['protocol']['jobs']
results=[];parity=[]
for job in jobs:
 for arm in ['baseline','candidate']:
  p=OUT/arm/'dit/tasks'/job/'cycles.jsonl'
  results.append(dict(arm=arm,**analyze(p,arm)))
 a=[json.loads(x) for x in (BASE/'dit/tasks'/job/'cycles.jsonl').read_text().splitlines()];b=[json.loads(x) for x in (OUT/'baseline/dit/tasks'/job/'cycles.jsonl').read_text().splitlines()]
 diff={}
 for key in ['needle_site_world_mm','encoder_ABCE','state_deg_deg_mm']:
  diff[key]=float(np.max(abs(np.array([r['post'][key] for r in a])-np.array([r['post'][key] for r in b]))))
 diff['action']=float(np.max(abs(np.array([r['action']['raw_deg_deg_mm'] for r in a])-np.array([r['action']['raw_deg_deg_mm'] for r in b]))))
 starts=[read(OUT/arm/'dit/tasks'/job/'fork_receipt.json') for arm in ['baseline','candidate']]
 assert starts[0]['input_signature_sha256']==starts[1]['input_signature_sha256']
 assert starts[0]['frozen_state_sha256']==starts[1]['frozen_state_sha256']
 parity.append(dict(job=job,baseline_readback_max_abs=diff,paired_input_exact=True,paired_state_exact=True))
 assert all(v==0 for v in diff.values()),diff
save(OUT/'paired_parity.json',parity)
pairs=[]
for job in jobs:
 b=next(r for r in results if r['arm']=='baseline' and r['job']==job);c=next(r for r in results if r['arm']=='candidate' and r['job']==job)
 row=dict(job=job,initial_um=b['initial_distance_um'])
 for arm,r in [('baseline',b),('candidate',c)]:
  m=r['phases']['last200'];rr=[json.loads(x) for x in Path(r['source']).read_text().splitlines()];enc=np.array([v['post']['encoder_ABCE'] for v in rr]);stationary=np.all(np.diff(enc,axis=0)==0,axis=1);terminal=int(next((i for i,v in enumerate(stationary[::-1]) if not v),len(stationary)))
  row[arm]=dict(endpoint_um=r['endpoint_um'],last200_max_um=r['last200_max_um'],x_range_um=m['xyz_range_um'][0],z_range_um=m['xyz_range_um'][2],x_crossings=m['xyz_crossings'][0],z_crossings=m['xyz_crossings'][2],mean_step_um=m['step_um']['mean'],max_step_um=m['step_um']['max'],outside_fraction=r['outside_fraction'],initial_outside=read(OUT/arm/'dit/tasks'/job/'summary.json')['metrics']['initial_was_outside_posterior_proxy'],first_le20_cycle=r['first_le20_cycle'],all_remaining_le20_cycle=r['all_remaining_le20_cycle'],terminal_stationary_ticks=terminal,endpoint_le035um_and_3ticks_stationary=r['endpoint_um']<=.35 and terminal>=3)
 pairs.append(row)
agg={}
for arm in ['baseline','candidate']:
 agg[arm]={k:float(np.mean([r[arm][k] for r in pairs])) for k in ['endpoint_um','last200_max_um','x_range_um','z_range_um','mean_step_um','outside_fraction']}
gates=dict(all_reach_last200=all(r['candidate']['last200_max_um']<=20 for r in pairs),endpoint_noninferior_each=all(r['candidate']['endpoint_um']<=r['baseline']['endpoint_um']+1 for r in pairs),motion_improvement=all(agg['candidate'][k]<=.75*agg['baseline'][k] for k in ['x_range_um','z_range_um','mean_step_um']),surface_noninferior_each=all(r['candidate']['outside_fraction']<=r['baseline']['outside_fraction'] for r in pairs))
save(OUT/'paired_results.json',dict(pairs=pairs,aggregate=agg,gates=gates,passes_preregistered_gates=all(gates.values()),final_acceptance='reserved for parent; no deployment'))
flat=[dict(job=r['job'],arm=a,**r[a]) for r in pairs for a in ['baseline','candidate']]
with (OUT/'paired_results.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=list(flat[0]));w.writeheader();w.writerows(flat)
record('paired_closed_loop_metrics',dict(jobs=6,episodes=12,baseline_bit_exact_all=True,matching_initial_states=True,aggregate=agg,gates=gates,artifact=str(OUT/'paired_results.json')))
print(json.dumps(dict(pairs=pairs,aggregate=agg,gates=gates),indent=2))
