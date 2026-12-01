"""One bounded teacher-only diagnostic batch; no policy training or inference."""
import os,subprocess,concurrent.futures
from common import *
(OUT/'logs').mkdir(exist_ok=True)
card=read(OUT/'experiment_card.json')
def work(spec):
 cmd=[str(ROOT/'.venv/bin/python'),'-B',str(OUT/'teacher_worker.py'),spec['id']]
 try:
  with (OUT/'logs'/f"teacher_{spec['id']}.log").open('x') as f:
   r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=1800)
  result=dict(id=spec['id'],returncode=r.returncode,command=cmd)
 except Exception as e:result=dict(id=spec['id'],returncode=None,error=repr(e),command=cmd)
 record('teacher_worker_exit',result)
 return result
save(OUT/'task_status.json',dict(status='teacher_diagnostics_running',planned=22,cycles_each=240,training_updates=0))
with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:results=list(pool.map(work,[s for s in card['teacher_specs'] if s['id'] not in card['pilot_ids']]))
save(OUT/'remaining_results.json',results)
assert all(r['returncode']==0 for r in results), 'Diagnostic failure retained; no retry'
save(OUT/'task_status.json',dict(status='teacher_diagnostics_complete_pending_analysis',completed=24,training_updates=0))
record('teacher_execution_batch_complete',dict(episodes=24,cycles_each=240,prefix_ticks_each=2,training_updates=0))
