"""Correct unequal tail-duration interpretation; preserve original audit artifacts."""
import json
from collections import Counter
import numpy as np
from common import *
branches=read(OUT/'existing_branch_audit.json');rows=read(OUT/'existing_window_audit.json');corrected=[]
for b in branches:
 p=Path(b['source']);o=[json.loads(x) for x in (p/'observations.jsonl').read_text().splitlines()];a=[json.loads(x) for x in (p/'actions.jsonl').read_text().splitlines()]
 delta=np.diff(np.array([x['needle_site_world_mm'] for x in o]),axis=0)[2:]*1000
 d=np.linalg.norm(delta,axis=1);enc=np.array([x['encoder_ABCE'] for x in o]);still=np.all(np.diff(enc,axis=0)[2:]==0,axis=1)
 tail=next((i for i,v in enumerate(still[::-1]) if not v),len(still))
 r=dict(b,tail40_actual_teacher_ticks=min(40,len(d)),last40_max_step_um=float(d[-40:].max()),last40_mean_step_um=float(d[-40:].mean()),terminal_stationary_ticks=tail,last10_max_step_um=float(d[-10:].max()),last10_mean_step_um=float(d[-10:].mean()),last10_xyz_reversals=[])
 for k in range(3):
  x=delta[-10:,k];s=np.sign(x[np.abs(x)>1e-6]);r['last10_xyz_reversals'].append(int(np.sum(s[1:]!=s[:-1])))
 r['terminal_action_C_um']=a[-1]['accepted_deg_deg_mm'][2]*1000
 corrected.append(r)
summary={}
for kind in ('v3_quantized_teacher','v2_axial_retention'):
 bs=[b for b in corrected if b['kind']==kind];rs=[r for r in rows if r['kind']==kind and r['near20']]
 summary[kind]=dict(branches=len(bs),teacher_horizons=dict(Counter(b['teacher_ticks'] for b in bs)),stationary_terminal3=sum(b['terminal_stationary_ticks']>=3 for b in bs),stationary_terminal10=sum(b['terminal_stationary_ticks']>=10 for b in bs),terminal_stationary_endpoint_range_um=[min(b['endpoint_um'] for b in bs if b['terminal_stationary_ticks']>=3),max(b['endpoint_um'] for b in bs if b['terminal_stationary_ticks']>=3)],near20_by_actual_motion={c:dict(windows=sum(r['motion']==c for r in rs),unique_branches=len({r['source'] for r in rs if r['motion']==c}),true_error_range_um=[min(r['true_error_um'] for r in rs if r['motion']==c),max(r['true_error_um'] for r in rs if r['motion']==c)] if any(r['motion']==c for r in rs) else None) for c in ('stationary','approaching','retreating','tangential_or_slow')})
save(OUT/'existing_branch_refined.json',corrected);save(OUT/'existing_refined_summary.json',summary)
record('unequal_tail_duration_interpretation_correction',dict(correction='Earlier 6.565um legacy max step is approach, not demonstrated terminal oscillation. Earlier tail40 included prefix for32-tick branches. Corrected teacher-only tails and final10/terminal stationary runs saved separately; originals retained.',result=summary,artifact=str(OUT/'existing_branch_refined.json'),hypothesis_status='Mixed-teacher supervision incompatibility is not established by tail40 correlations; coverage gap and residual stall remain. No policy training initiated.'))
