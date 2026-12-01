"""Wait for resumed training, then run the existing gated paired evaluation."""
import os,sys,select,subprocess,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'resumed_training_coordinator_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 f=P/'resumed_training_coordinator_result.json';a=read(f) if f.exists() else {};b=a.get('training_result') or {}
 if a.get('status')!='finished' or a.get('returncode')!=0 or b.get('status')!='completed':result={'status':'not_started','reason':'resumed matched training did not finish both arms','training_status':b.get('status')}
 else:
  log=P/'resumed_pair_console.log';cmd=[str(ROOT/'.venv/bin/python'),'-u',str(P/'after_surface_training_eval.py')]
  with log.open('x') as f:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=12000)
  result={'status':'finished','returncode':r.returncode,'pair_result':read(P/'surface_pair_result.json') if (P/'surface_pair_result.json').exists() else None,'log':str(log)}
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'resumed_pair_result.json',result);record('resumed_pair_finished',result)
