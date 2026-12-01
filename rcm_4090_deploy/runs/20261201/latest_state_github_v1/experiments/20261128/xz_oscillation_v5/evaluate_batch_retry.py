"""Prepare paired evaluation only after both learned checkpoints finish."""
import os,sys,subprocess,concurrent.futures,json
from common import OUT,ROOT,RUNTIME,read,save,sha,record
BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2';assert read(OUT/'training_orchestrator_status.json')['phase']=='training_complete'
jobs=[f'{t}_s{s}' for t in ['G00','G06','G07'] for s in [1926112701,1926112702]]
for arm in ('original_data','mixed_data'):
 folder=OUT/('eval_retry_'+arm);folder.mkdir(exist_ok=False);plan=read(BASE/'frozen_plan.json');plan['jobs']=[j for j in plan['jobs'] if j['id'] in jobs];assert len(plan['jobs'])==6
 plan['checkpoints']['near_dit_sha256']=sha(OUT/('trained_'+arm)/'checkpoint.pth');save(folder/'frozen_plan.json',plan);(folder/'forks').symlink_to(BASE/'forks',target_is_directory=True);[(folder/name).symlink_to(BASE/name) for name in ('evaluate.py','common.py','paper_adapter.py','surface.py')];save(folder/'experiment_card.json',{'plan_sha256':sha(folder/'frozen_plan.json'),'arm':arm})
def work(pair):
 arm,job=pair;log=OUT/'logs'/f'eval_retry_{arm}_{job}.log';log.parent.mkdir(exist_ok=True)
 with log.open('x') as f:r=subprocess.run([str(ROOT/'.venv/bin/python'),'-B',str(OUT/'evaluate_matched_retry.py'),'--arm',arm,'--job',job],cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=1800)
 result={'arm':arm,'job':job,'returncode':r.returncode};record('paired_episode_exit',result);return result
save(OUT/'paired_retry_status.json',{'phase':'running','jobs':jobs,'arms':['original_data','mixed_data'],'workers':4})
with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:result=list(pool.map(work,[(a,j) for a in ('original_data','mixed_data') for j in jobs]))
save(OUT/'paired_retry_results.json',result);ok=all(x['returncode']==0 for x in result);save(OUT/'paired_retry_status.json',{'phase':'episodes_complete' if ok else 'episodes_failed','results':result});record('paired_episode_batch_complete',{'success':ok,'episodes':len(result)});sys.exit(0 if ok else 1)
