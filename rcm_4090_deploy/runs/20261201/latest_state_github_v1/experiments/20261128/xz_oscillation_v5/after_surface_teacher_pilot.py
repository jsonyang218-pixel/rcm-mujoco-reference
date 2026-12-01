"""Start one training-data collection only after two pilot replay gates pass."""
import os,sys,select,subprocess,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'surface_teacher_pilot_audit_launch.json')['pid'];fd=os.pidfd_open(pid);select.select([fd],[],[]);os.close(fd)
try:
 f=P/'surface_teacher_pilot_replay_audit.json'
 if not f.exists():result={'status':'not_started','reason':'pilot audit output missing; no collection'}
 else:
  gate=read(f)
  if not gate.get('complete') or gate.get('sampled_gate_pass')!=2:result={'status':'not_started','reason':'pilot gate failed; no collection','pilot':gate}
  else:
   job='E40_C-50_approaching';cmd=[str(ROOT/'.venv/bin/python'),'-u',str(P/'collect_surface_teacher.py'),job];log=P/'surface_collection_one_console.log';record('surface_collection_one_started',{'job':job,'command':cmd,'reason':'both two-pilot gates passed'});
   with log.open('a') as stream:ret=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=2400)
   acceptance=P/'surface_teacher_collection/data'/job/'surface_acceptance.json';result={'status':'completed' if ret.returncode==0 else 'failed','returncode':ret.returncode,'job':job,'acceptance':read(acceptance) if acceptance.exists() else None,'log':str(log),'scope':'one training-target collection; no neural training'}
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'surface_collection_one_result.json',result);record('surface_collection_one_finished',result)
