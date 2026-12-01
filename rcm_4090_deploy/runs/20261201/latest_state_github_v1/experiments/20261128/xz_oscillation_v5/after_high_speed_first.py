"""Collect E42 high-speed teacher trajectory only after E40 passes."""
import os,sys,select,subprocess,json,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'high_speed_collection_trigger_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 f=P/'high_speed_collection_one_result.json';one=read(f) if f.exists() else {};acc=one.get('acceptance') or {}
 if one.get('status')!='completed' or not acc.get('eligible_for_training'):out={'status':'not_started','reason':'first high-speed episode failed verification'}
 else:
  gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15);status=json.loads(subprocess.run(['/home/him1/ccfa_state_prior_rcm_20261128/reproctl','status','--json'],capture_output=True,text=True,timeout=60,check=True).stdout);active=[x['id'] for x in status['queue'] if x.get('state')=='running' or (x.get('state')=='pending' and x.get('dependency_state')=='ready')]
  if gpu.returncode!=0 or gpu.stdout.strip() or active:out={'status':'not_started','reason':'GPU busy or reproduction queue active','gpu':gpu.stdout,'reproduction_jobs':active}
  else:
   job='E42_C-100_fast_approach';cmd=[str(ROOT/'.venv/bin/python'),'-u',str(P/'collect_high_speed.py'),job];log=P/'high_speed_collection_two.log';record('high_speed_collection_two_started',{'job':job,'command':cmd})
   with log.open('x') as f:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=2400)
   a=P/'high_speed_collection/data'/job/'surface_acceptance.json';out={'status':'completed' if r.returncode==0 else 'failed','returncode':r.returncode,'acceptance':read(a) if a.exists() else None,'log':str(log)}
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'high_speed_collection_two_result.json',out);record('high_speed_collection_two_finished',out)
