"""Construct small high-speed training windows with target-held-out validation."""
import sys,json,traceback
from pathlib import Path
import torch
P=Path(__file__).resolve().parent;ROOT=P.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3';DATA=P/'high_speed_collection';sys.path[:0]=[str(P),str(OLD),str(ROOT)]
from common import read,save,record,sha
import campaign as c
import legacy_data as legacy
try:
 specs=read(DATA/'experiment_card.json')['teacher_specs'];assert {x['target'] for x in specs}=={'E40','E42'} and len(specs)==2
 pending=[]
 for spec in specs:
  folder=DATA/'data'/spec['id'];f=folder/'surface_acceptance.json'
  if not f.exists() or not read(f).get('eligible_for_training'):pending.append(spec['id'])
 if pending:
  result={'phase':'not_ready','pending':pending,'no_dataset_written':True};save(P/'high_speed_windows_status.json',result);record('high_speed_windows_not_ready',result)
 else:
  keys=(*c.KEYS,'action');data={k:[] for k in keys};meta=[]
  for spec in specs:
   split='train' if spec['target']=='E40' else 'validation'
   for values,m in legacy.episode_windows(DATA/'data'/spec['id'],spec,DATA,split):
    m.update(split=split,family=spec['family'])
    for k,v in zip(keys,values):data[k].append(v)
    meta.append(m)
  tr=[i for i,x in enumerate(meta) if x['split']=='train'];va=[i for i,x in enumerate(meta) if x['split']=='validation'];assert tr and va and {meta[i]['target'] for i in tr}=={'E40'} and {meta[i]['target'] for i in va}=={'E42'}
  path=P/'high_speed_windows.pt';assert not path.exists();torch.save({'windows':{k:torch.stack(v) for k,v in data.items()},'train_ids':tr,'validation_ids':va},path)
  result={'phase':'ready','train':len(tr),'validation':len(va),'dataset_sha256':sha(path),'train_target':'E40','validation_target':'E42','scope':'One accepted high-speed episode per target; small exploratory dataset, target-held-out for these new examples only; existing model previously saw both targets.'};save(P/'high_speed_windows_manifest.json',{'summary':result,'windows':meta});save(P/'high_speed_windows_status.json',result);record('high_speed_windows_ready',result)
except BaseException as e:record('high_speed_windows_failed',{'error':repr(e),'traceback':traceback.format_exc()});raise
