"""Audit training windows against executed teacher segments; no evaluation samples loaded."""
import os,sys,json,re,csv
from collections import Counter,defaultdict
import numpy as np
from scipy.spatial import cKDTree
from common import *
os.environ.update(RUNTIME)
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'runs/20261128/nearfield_matched_surface_v2'))
from rcm.scene_v9 import RCMSceneV9
import surface
OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3'
manifest=read(OLD/'relative_window_manifest.json')['train']
assert {m['target'] for m in manifest}=={'E40','E42'}
scene=RCMSceneV9();frame=surface.ellipsoid_frame(scene);scene.close()

def readrows(p):return [json.loads(x) for x in p.read_text().splitlines()]
def classify(obs,j):
    step=(np.array(obs[j]['needle_site_world_mm'])-obs[j-1]['needle_site_world_mm'])*1000
    error=np.array(obs[j]['true_error_xyz_um']);radial=float(step@error/max(np.linalg.norm(error),1e-12)/.05)
    motion='stationary' if np.linalg.norm(step)<=1e-6 else 'approaching' if radial< -1 else 'retreating' if radial>1 else 'tangential_or_slow'
    return motion,radial,float(np.linalg.norm(step)/.05)
def reversals(x):
    s=np.sign(x[np.abs(x)>1e-6]);return int(np.sum(s[1:]!=s[:-1]))
cache={};branches=[];fingerprints={};rows=[]
for source in sorted({m['source'] for m in manifest}):
    p=Path(source);o=readrows(p/'observations.jsonl');a=readrows(p/'actions.jsonl');cache[source]=(o,a)
    assert len(o)==len(a)+1
    target=next(m['target'] for m in manifest if m['source']==source)
    expected=next(t['task']['target_world_mm'] for t in read(OUT/'experiment_card.json')['targets'] if t['task']['id']==target)
    for x in o:
        np.testing.assert_allclose(x['target_world_mm'],expected,rtol=0,atol=1e-9)
        x.setdefault('target_id',target)
        x.setdefault('true_error_xyz_um',((np.array(x['needle_site_world_mm'])-x['target_world_mm'])*1000).tolist())
        assert x['target_id']==target
    for j,x in enumerate(a):
        assert x['pre_observation']==j and x['post_observation']==j+1
        np.testing.assert_allclose(np.array(o[j+1]['actual_velocity_si']), (np.array(o[j+1]['state_deg_deg_mm'])-o[j]['state_deg_deg_mm'])/np.array([180/np.pi,180/np.pi,1000])/.05,atol=1e-12,rtol=0)
        assert x['motor_record']['driver']['variant']=='g10'
    xyz=np.array([x['needle_site_world_mm'] for x in o]);d=np.linalg.norm(np.diff(xyz,axis=0),axis=1)*1000
    post=xyz[3:];dist=np.array([x['true_error_um'] for x in o[3:]])
    sf=surface.score_episode(post,*frame,o[0]['target_world_mm'])
    kind=next(m['source_kind'] for m in manifest if m['source']==source)
    branch=dict(source=source,episode=p.name,target=o[0]['target_id'],kind=kind,teacher_ticks=len(a)-2,initial_error_um=o[2]['true_error_um'],endpoint_um=dist[-1],last40_max_error_um=float(dist[-40:].max()),last40_max_step_um=float(d[-40:].max()),last40_mean_step_um=float(d[-40:].mean()),last40_stationary=bool(np.max(d[-40:])<=1e-6),last40_xyz_range_um=(np.ptp(post[-40:],axis=0)*1000).tolist(),last40_xyz_reversals=[reversals(np.diff(xyz,axis=0)[-40:,k]*1000) for k in range(3)],outside_fraction=sf['outside_posterior_proxy_samples']/len(post),initial_outside=surface.point_metrics(xyz[2],*frame)['outside_posterior_proxy'],target_radial_offset_um=sf['target']['signed_radial_surface_offset_um'])
    branches.append(branch)
    for name in ('observations.jsonl','actions.jsonl'):fingerprints[str(p/name)]=sha(p/name)
for i,m in enumerate(manifest):
    o,a=cache[m['source']];j=m['pre_observation'];motion,radial,speed=classify(o,j)
    assert j>=2 and j+16<=len(a)
    error=np.array(o[j]['signed_OCT_mm'][:3])*1000
    step=(np.array(o[j+1]['needle_site_world_mm'])-o[j]['needle_site_world_mm'])*1000
    after_speed=float(np.linalg.norm(step)/.05)
    future=o[j+1:j+17]
    r=dict(index=i,source=m['source'],episode=m['episode'],target=m['target'],kind=m['source_kind'],pre_observation=j,teacher_step=a[j]['teacher_step'],motion=motion,metadata_motion=m['input_class'],signed_OCT_um=error.tolist(),true_error_um=o[j]['true_error_um'],velocity_si=o[j]['actual_velocity_si'],incoming_world_speed_um_s=speed,incoming_radial_um_s=radial,accepted_action=a[j]['accepted_deg_deg_mm'],raw_action=a[j]['raw_deg_deg_mm'],quantized_target=a[j]['motor_record']['quantized_target_robot_ABCE'],encoder_before=o[j]['encoder_ABCE'],encoder_after=o[j+1]['encoder_ABCE'],executed_step_xyz_um=step.tolist(),executed_step_um=float(np.linalg.norm(step)),post_error_um=o[j+1]['true_error_um'],post_speed_um_s=after_speed,decelerated=bool(after_speed<speed-1e-6),future16_max_error_um=max(x['true_error_um'] for x in future),future16_final_error_um=future[-1]['true_error_um'],near20=bool(np.linalg.norm(error)<=20))
    rows.append(r)
save(OUT/'existing_window_audit.json',rows);save(OUT/'existing_branch_audit.json',branches);save(OUT/'existing_data_fingerprints.json',fingerprints)
# Nearest different-motion sample: keep full signed vector close, same target and source-kind.
# Pair counts are repeated, correlated windows, never independent sample counts.
pairs=[];triples=[]
for kind in ('v3_quantized_teacher','v2_axial_retention','mixed'):
 for target in ('E40','E42'):
    eligible=[r for r in rows if r['near20'] and r['target']==target and (kind=='mixed' or r['kind']==kind)]
    groups={k:[r for r in eligible if r['motion']==k] for k in ('stationary','approaching','retreating')}
    def nearest(r,pool):
        if not pool:return None
        vec=np.array([p['signed_OCT_um'] for p in pool]);err=np.array(r['signed_OCT_um']);delta=np.linalg.norm(vec-err,axis=1)
        sign_ok=np.all((np.sign(vec)==np.sign(err))|(np.abs(vec)<=.25)|(np.abs(err)<=.25),axis=1)
        delta[~sign_ok]=np.inf
        j=int(np.argmin(delta))
        return (pool[j],float(delta[j])) if delta[j]<=1 else None
    for ca,cb in (('stationary','approaching'),('stationary','retreating'),('approaching','retreating')):
      for r in groups[ca]:
        match=nearest(r,groups[cb])
        if match:
            s,gap=match;pairs.append(dict(kind=kind,target=target,classes=[ca,cb],indices=[r['index'],s['index']],episodes=[r['episode'],s['episode']],error_vector_gap_um=gap,action_C_difference_um=(s['accepted_action'][2]-r['accepted_action'][2])*1000,incoming_radial_um_s=[r['incoming_radial_um_s'],s['incoming_radial_um_s']],executed_step_um=[r['executed_step_um'],s['executed_step_um']],post_error_um=[r['post_error_um'],s['post_error_um']]))
    for r in groups['stationary']:
      am=nearest(r,groups['approaching']);rm=nearest(r,groups['retreating'])
      if am and rm:
        members=[r,am[0],rm[0]]
        # All pairwise distances <=1um, not merely each close to the stationary anchor.
        if np.linalg.norm(np.array(am[0]['signed_OCT_um'])-rm[0]['signed_OCT_um'])<=1:
            triples.append(dict(kind=kind,target=target,indices=[x['index'] for x in members],episodes=[x['episode'] for x in members],max_error_vector_gap_um=max(am[1],rm[1],float(np.linalg.norm(np.array(am[0]['signed_OCT_um'])-rm[0]['signed_OCT_um'])))))
save(OUT/'existing_matched_pairs.json',pairs);save(OUT/'existing_matched_triples.json',triples)
# Verify actual training tensor windows map to saved executed labels/history, all 5941.
import torch
data=torch.load(OLD/'relative_windows.pt',map_location='cpu',weights_only=False)['train']
maxlabel=0.;maxvel=0.
for r,m in zip(rows,manifest):
    i=r['index'];j=r['pre_observation'];o,a=cache[r['source']]
    y=torch.tensor([v['accepted_deg_deg_mm'] for v in a[j:j+16]],dtype=torch.float32)
    assert torch.equal(data['action'][i],y)
    states=torch.tensor([o[j-1]['state_deg_deg_mm'],o[j]['state_deg_deg_mm']],dtype=torch.float32)
    assert torch.equal(data['observation.state'][i],states)
    assert torch.equal(data['observation.velocity'][i],(states[1]-states[0])/.05)
    assert torch.equal(data['observation.previous_action'][i],torch.tensor(a[j-1]['accepted_deg_deg_mm'],dtype=torch.float32))
# Earlier branch holdout is not a blind split; audit family crossing without reusing it as new validation.
oldsplit=read(ROOT/'runs/20261128/xz_oscillation_v1/training_split.json')
def family(m):return (m['target'],re.sub(r'_(approaching|receding|retreating|hold|stationary)$','',m['episode']))
trainfamily={family(manifest[i]) for i in oldsplit['train_ids']};valfamily={family(manifest[i]) for i in oldsplit['val_ids']}
summary=dict(windows=len(rows),branches=len(branches),targets=sorted({r['target'] for r in rows}),tensor_action_history_exact=True,actual_velocity_finite_difference_check=True,near20_classes={k:dict(Counter(r['motion'] for r in rows if r['near20'] and r['kind']==k)) for k in ('v3_quantized_teacher','v2_axial_retention')},branch_summary={k:dict(branches=sum(b['kind']==k for b in branches),stationary_last40=sum(b['kind']==k and b['last40_stationary'] for b in branches),max_last40_step_um=max(b['last40_max_step_um'] for b in branches if b['kind']==k),max_endpoint_um=max(b['endpoint_um'] for b in branches if b['kind']==k)) for k in ('v3_quantized_teacher','v2_axial_retention')},pair_summary=[dict(kind=k,target=t,classes=[a,b],windows=sum(p['kind']==k and p['target']==t and p['classes']==[a,b] for p in pairs)) for k in ('v3_quantized_teacher','v2_axial_retention','mixed') for t in ('E40','E42') for a,b in (('stationary','approaching'),('stationary','retreating'),('approaching','retreating'))],triple_summary={k:{t:sum(x['kind']==k and x['target']==t for x in triples) for t in ('E40','E42')} for k in ('v3_quantized_teacher','v2_axial_retention','mixed')},v1_holdout_family_overlap=sorted(trainfamily&valfamily),v1_holdout_note='Warm start saw all branches. Shared motion families further limit independent interpretation; no current fit uses this holdout.',inference_changes=0,training_updates=0,window_counts_not_independent=True)
save(OUT/'existing_audit_summary.json',summary)
record('existing_training_label_audit',summary)
