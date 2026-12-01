import os,sys,subprocess,concurrent.futures,time
from pathlib import Path
from common import OUT,ROOT,RUNTIME,read,save,record,now
card=read(OUT/'experiment_card.json');assert read(OUT/'trained/training_result.json')['gate_passed']
(OUT/'logs').mkdir(exist_ok=True)
def work(arm,job):
 cmd=[str(ROOT/'.venv/bin/python'),'-B',str(OUT/'run_episode.py'),'--arm',arm,'--job',job]
 with (OUT/'logs'/f'{arm}_{job}.log').open('x') as log:
  p=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=log,stderr=subprocess.STDOUT,timeout=900)
 result=dict(arm=arm,job=job,returncode=p.returncode,command=cmd);record('paired_worker_exit',result);return result
save(OUT/'task_status.json',dict(status='paired_evaluation_running',planned_episodes=12,concurrency=12))
with concurrent.futures.ThreadPoolExecutor(max_workers=12) as pool:
 results=list(pool.map(lambda x:work(*x),[(arm,j) for arm in ['baseline','candidate'] for j in card['protocol']['jobs']]))
save(OUT/'worker_results.json',results)
assert all(r['returncode']==0 for r in results),'Failed worker; no automatic retry'
p=subprocess.run([str(ROOT/'.venv/bin/python'),'-B',str(OUT/'finalize.py')],cwd=ROOT);assert p.returncode==0
save(OUT/'task_status.json',dict(status='paired_evaluation_complete_pending_report',completed_episodes=12))
