"""Build continuous, group-separated windows from validated executed teacher rollouts."""
import sys,json,hashlib
from pathlib import Path
import numpy as np,torch
from common import OUT,ROOT,read,save,record,sha
OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3'
sys.path[:0]=[str(OLD),str(ROOT)]
import campaign as c
import legacy_data as legacy
card=read(OUT/'experiment_card.json');summary=read(OUT/'teacher_summary.json')
assert summary['teacher_label_proposal_valid'], 'Teacher must pass all original gates'
keys=(*c.KEYS,'action'); rows={k:[] for k in keys};meta=[]
families=sorted({x['family'] for x in card['teacher_specs']})
heldout=sorted(families,key=lambda x:hashlib.sha256(('heldout_20261129:'+x).encode()).hexdigest())[:2]
for spec in card['teacher_specs']:
 folder=OUT/'data'/spec['id'];out=read(folder/'summary.json');assert out['status']=='completed' and out['branch']==spec
 obs=legacy.read_rows(folder/'observations.jsonl');actions=legacy.read_rows(folder/'actions.jsonl')
 assert len(obs)==len(actions)+1==spec['teacher_steps']+3
 for i,a in enumerate(actions):
  assert a['pre_observation']==i and a['post_observation']==i+1 and a['motor_record']['driver']['variant']=='g10'
  np.testing.assert_array_equal(obs[i+1]['previous_accepted_deg_deg_mm'],a['accepted_deg_deg_mm'])
  if a['phase']=='teacher':assert a['teacher_diagnostic']['teacher_only'] and not a['teacher_diagnostic']['truth_used']
 for values,m in legacy.episode_windows(folder,spec,OUT,'train'):
  m.update(family=spec['family'],split=('validation' if spec['family'] in heldout else 'train'))
  for k,v in zip(keys,values):rows[k].append(v)
  meta.append(m)
assert rows['action'] and {x['target'] for x in meta}=={'E40','E42'}
train=[i for i,m in enumerate(meta) if m['split']=='train'];val=[i for i,m in enumerate(meta) if m['split']=='validation'];assert train and val
trainfam={meta[i]['family'] for i in train};valfam={meta[i]['family'] for i in val};assert trainfam.isdisjoint(valfam)
data={k:torch.stack(v) for k,v in rows.items()};torch.save({'windows':data,'train_ids':train,'validation_ids':val},OUT/'teacher_windows.pt')
summary=dict(status='passed',windows=len(meta),train=len(train),validation=len(val),heldout_families=heldout,train_families=sorted(trainfam),targets=['E40','E42'],source='real contiguous executed teacher actions',sha256=sha(OUT/'teacher_windows.pt'),notes='The initial policy saw E40/E42 historically; this is family-disjoint fine-tune validation, not blind generalization.')
save(OUT/'teacher_windows_manifest.json',dict(summary=summary,windows=meta));record('teacher_windows_ready',summary);print(json.dumps(summary,indent=2))
