"""Compare two completed pilot rollouts with unchanged v2 teacher."""
import json, numpy as np
from pathlib import Path
from common import OUT,read,save,record
OLD=OUT.parent/'xz_oscillation_v2'
ids=['E40_C+50_stationary','E42_C+50_stationary']
def measure(folder):
 o=[json.loads(x) for x in (folder/'observations.jsonl').read_text().splitlines()]
 a=[json.loads(x) for x in (folder/'actions.jsonl').read_text().splitlines()]
 assert len(o)==243 and len(a)==242
 xyz=np.array([x['needle_site_world_mm'] for x in o]);target=np.array(o[0]['target_world_mm']);error=np.linalg.norm(xyz-target,axis=1)*1000
 step=np.linalg.norm(np.diff(xyz,axis=0),axis=1)*1000
 stationary=np.array([o[i]['encoder_ABCE']==o[i-1]['encoder_ABCE'] for i in range(1,len(o))])
 tail=step[-200:]; n=0
 for x in stationary[::-1]:
  if not x:break
  n+=1
 return dict(endpoint_um=float(error[-1]),last200_max_error_um=float(max(error[-200:])),last200_max_step_um=float(max(tail)),last200_mean_step_um=float(np.mean(tail)),last200_stationary=int(sum(stationary[-200:])),last_stationary_consecutive=n,passed=bool(max(error[-200:])<=5 and max(tail)<=.35 and n>=3))
r=[]
for job in ids:
 row=dict(id=job,baseline=measure(OLD/'data'/job),candidate=measure(OUT/'data'/job));r.append(row)
save(OUT/'pilot_comparison.json',r);record('pilot_independent_analysis',{'rows':r,'all_pass':all(x['candidate']['passed'] for x in r)})
print(json.dumps(r,indent=2))
