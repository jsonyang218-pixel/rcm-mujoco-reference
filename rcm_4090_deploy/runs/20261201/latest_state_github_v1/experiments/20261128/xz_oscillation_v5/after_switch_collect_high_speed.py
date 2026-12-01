"""After active switch test ends, collect one verified high-speed episode."""
import os,sys,select,subprocess,traceback,json
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'switch120_resume_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15);status=json.loads(subprocess.run(['/home/him1/ccfa_state_prior_rcm_20261128/reproctl','status','--json'],capture_output=True,text=True,timeout=60,check=True).stdout);active=[x['id'] for x in status['queue'] if x.get('state')=='running' or (x.get('state')=='pending' and x.get('dependency_state')=='ready')]
 if gpu.returncode!=0 or gpu.stdout.strip() or active:result={'status':'not_started','reason':'GPU busy, unavailable or reproduction queue active','gpu':gpu.stdout,'reproduction_jobs':active}
 else:
  job='E40_C-100_fast_approach';cmd=[str(ROOT/'.venv/bin/python'),'-u',str(P/'collect_high_speed.py'),job];log=P/'high_speed_collection_one.log';record('high_speed_collection_one_started',{'job':job,'command':cmd})
  with log.open('x') as f:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=2400)
  acc=P/'high_speed_collection/data'/job/'surface_acceptance.json';result={'status':'completed' if r.returncode==0 else 'failed','returncode':r.returncode,'acceptance':read(acc) if acc.exists() else None,'log':str(log)}
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'high_speed_collection_one_result.json',result);record('high_speed_collection_one_finished',result)
