"""Wait for complete accepted training data, then run budget-matched neural arms."""
import os,sys,select,subprocess,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'surface_collection_batch_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 path=P/'surface_collection_batch_result.json';batch=read(path) if path.exists() else {};manifest=P/'surface_teacher_windows_manifest.json'
 if batch.get('status')!='completed' or batch.get('windows_returncode')!=0 or not manifest.exists():result={'status':'not_started','reason':'complete accepted data or frozen windows unavailable','data_status':batch.get('status'),'windows_returncode':batch.get('windows_returncode')}
 else:
  results=[]
  for arm in ['original_data','surface_data']:
   gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15)
   if gpu.returncode!=0 or gpu.stdout.strip():results.append({'arm':arm,'status':'not_started_gpu_in_use','gpu_report':gpu.stdout,'stderr':gpu.stderr});break
   cmd=[str(ROOT/'.venv/bin/python'),'-u',str(P/'train_surface_matched.py'),arm];log=P/('surface_train_'+arm+'.log');record('surface_training_arm_started',{'arm':arm,'command':cmd});
   with log.open('x') as stream:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=2400)
   resultfile=P/('surface_train_'+arm)/'result.json';v={'arm':arm,'returncode':r.returncode,'result':read(resultfile) if resultfile.exists() else None,'log':str(log)};results.append(v);record('surface_training_arm_exit',v)
   if r.returncode!=0 or v['result'] is None:break
  passed=len(results)==2 and all(x.get('returncode')==0 for x in results)
  if passed:
   x,y=(z['result'] for z in results);assert all(x[k]==y[k] for k in ['steps','batch','seed','initial_checkpoint_sha256','surface_windows_sha256','original_data_sha256','training_code_sha256']);assert x['safe_replaced_slots']==0 and y['safe_replaced_slots']==3
  result={'status':'completed' if passed else 'stopped_or_failed','arms':results,'qualification':'Learned policy only; no closed-loop success implied'}
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'surface_training_batch_result.json',result);record('surface_training_batch_finished',result)
