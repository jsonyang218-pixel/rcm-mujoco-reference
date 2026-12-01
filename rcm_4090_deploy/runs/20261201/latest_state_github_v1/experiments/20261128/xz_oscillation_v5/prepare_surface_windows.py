"""Build segregated 16-step windows only from verified safe training episodes."""
import sys,json,hashlib
from pathlib import Path
import numpy as np,torch
P=Path(__file__).resolve().parent;ROOT=P.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3';COL=P/'surface_teacher_collection';sys.path[:0]=[str(P),str(OLD),str(ROOT)]
from common import read,save,record,sha
import campaign as c
import legacy_data as legacy
from surface_teacher_offline import coordinates

def assess(spec,eye):
 folder=COL/'data'/spec['id'];accept=folder/'surface_acceptance.json'
 if not accept.exists():return {'id':spec['id'],'accepted':False,'reason':'acceptance_missing'}
 receipt=read(accept);obs=legacy.read_rows(folder/'observations.jsonl');actions=legacy.read_rows(folder/'actions.jsonl');pts=np.load(folder/'audited_2ms.npz')['tip_world_mm'];assert len(obs)==len(actions)+1 and len(actions)==242 and pts.shape==(242,25,3)
 u=coordinates(pts,eye);outside=(np.linalg.norm(u,axis=2)>1)&(u[:,:,2]>=.9);u0=coordinates(np.array(obs[0]['needle_site_world_mm']),eye);initial=bool(np.linalg.norm(u0)>1 and u0[2]>=.9);err=np.array([x['true_error_um'] for x in obs[1:]]);assert int(outside.sum())==receipt['outside_samples'];assert abs(max(err[-200:])-receipt['last200_max_error_um'])<1e-6
 for i,a in enumerate(actions):
  assert a['pre_observation']==i and a['post_observation']==i+1
  if a['phase']=='teacher':assert a['teacher_diagnostic']['teacher_only'] and a['teacher_diagnostic']['truth_used'];np.testing.assert_allclose(a['raw_deg_deg_mm'],a['accepted_deg_deg_mm'],atol=1e-12,rtol=0)
 accepted=bool(receipt['eligible_for_training'] and not initial and not outside.any() and max(err[-200:])<=20.)
 return {'id':spec['id'],'accepted':accepted,'initial_outside':initial,'outside_samples':int(outside.sum()),'last200_max_error_um':float(max(err[-200:])),'fingerprints':{n:sha(folder/n) for n in ['surface_acceptance.json','observations.jsonl','actions.jsonl','audited_2ms.npz']}}

def main():
 card=read(P/'experiment_card.json');specs=[s for s in card['teacher_specs'] if s['side']=='below' and s['target'] in ('E40','E42')];assert len(specs)==12;eye=read(P/'eval_expand_original_data/dit/tasks/G01_s1926112701/fork_receipt.json')['eye_reference'];checks=[assess(s,eye) for s in specs];pending=[v for v in checks if not v['accepted']]
 if pending:
  result={'phase':'not_ready','eligible':len(checks)-len(pending),'required':len(checks),'pending':pending,'no_training_started':True};save(P/'surface_windows_status.json',result);record('surface_windows_gate_not_ready',result);print(json.dumps(result));return
 families={s['family'] for s in specs};validation=set()
 for target in ('E40','E42'):
  f=sorted([x for x in families if x.startswith(target+'_')],key=lambda x:hashlib.sha256(('surface_heldout_20261129:'+x).encode()).hexdigest());assert len(f)>=2;validation.add(f[0])
 keys=(*c.KEYS,'action');data={k:[] for k in keys};meta=[]
 for spec in specs:
  split='validation' if spec['family'] in validation else 'train';folder=COL/'data'/spec['id']
  for values,m in legacy.episode_windows(folder,spec,COL,split):
   m.update(family=spec['family'],split=split)
   for k,v in zip(keys,values):data[k].append(v)
   meta.append(m)
 train=[i for i,m in enumerate(meta) if m['split']=='train'];val=[i for i,m in enumerate(meta) if m['split']=='validation'];assert train and val;assert {meta[i]['family'] for i in train}.isdisjoint({meta[i]['family'] for i in val});assert {meta[i]['target'] for i in train}=={'E40','E42'}
 payload={k:torch.stack(v) for k,v in data.items()};path=P/'surface_teacher_windows.pt';assert not path.exists(),'dataset is frozen; create a new version to rebuild';torch.save({'windows':payload,'train_ids':train,'validation_ids':val},path)
 result={'phase':'ready','windows':len(meta),'train':len(train),'validation':len(val),'validation_families':sorted(validation),'train_targets':['E40','E42'],'source_receipts':checks,'dataset_sha256':sha(path),'scope':'privileged teacher labels only, sampled proxy safety; split by initial-condition family, not blind target validation'};save(P/'surface_teacher_windows_manifest.json',{'summary':result,'windows':meta});save(P/'surface_windows_status.json',result);record('surface_windows_ready',result);print(json.dumps(result))
if __name__=='__main__':main()
