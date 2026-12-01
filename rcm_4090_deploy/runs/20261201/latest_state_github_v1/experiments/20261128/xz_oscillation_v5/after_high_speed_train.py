"""Run matched high-speed training only after accepted windows are frozen."""
import os,sys,select,subprocess,traceback,json
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'after_high_speed_windows_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 f=P/'after_high_speed_windows_result.json';v=read(f) if f.exists() else {};w=v.get('window_status') or {}
 if v.get('status')!='completed' or w.get('phase')!='ready':out={'status':'not_started','reason':'high-speed data windows not accepted'}
 else:
  results=[]
  for arm in ['original_data','surface_data']:
   gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15);status=json.loads(subprocess.run(['/home/him1/ccfa_state_prior_rcm_20261128/reproctl','status','--json'],capture_output=True,text=True,timeout=60,check=True).stdout);active=[x['id'] for x in status['queue'] if x.get('state')=='running' or (x.get('state')=='pending' and x.get('dependency_state')=='ready')]
   if gpu.returncode!=0 or gpu.stdout.strip() or active:results.append({'arm':arm,'status':'not_started_resource_busy','gpu':gpu.stdout,'reproduction_jobs':active});break
   cmd=[str(ROOT/'.venv/bin/python'),'-u',str(P/'train_high_speed_matched.py'),arm];log=P/('high_speed_train_'+arm+'.log');record('high_speed_training_arm_started',{'arm':arm,'command':cmd})
   with log.open('x') as f:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=2400)
   path=P/('high_speed_train_'+arm)/'result.json';result={'arm':arm,'returncode':r.returncode,'result':read(path) if path.exists() else None,'log':str(log)};results.append(result);record('high_speed_training_arm_exit',result)
   if r.returncode!=0 or result['result'] is None:break
  passed=len(results)==2 and all(x.get('returncode')==0 for x in results)
  if passed:
   a,b=[x['result'] for x in results];assert all(a[k]==b[k] for k in ['steps','batch','seed','initial_checkpoint_sha256','surface_windows_sha256','original_data_sha256','training_code_sha256','sampler_sha256']);assert a['safe_replaced_slots']==0 and b['safe_replaced_slots']==3
  out={'status':'completed' if passed else 'stopped_or_failed','arms':results,'qualification':'small exploratory dataset; training loss does not demonstrate closed-loop performance or contact.'}
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'high_speed_training_result.json',out);record('high_speed_training_finished',out)
