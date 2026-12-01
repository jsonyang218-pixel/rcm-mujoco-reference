"""After one accepted collection, collect remaining training states in pairs."""
import os,sys,select,subprocess,concurrent.futures,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'surface_collection_trigger_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 previous=P/'surface_collection_one_result.json'
 if not previous.exists():result={'status':'not_started','reason':'one-episode result missing'}
 else:
  one=read(previous);a=one.get('acceptance') or {}
  if one.get('status')!='completed' or not a.get('eligible_for_training'):result={'status':'not_started','reason':'first collected episode not accepted','first_result':one}
  else:
   gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15)
   if gpu.returncode!=0 or gpu.stdout.strip():result={'status':'not_started','reason':'GPU in use or GPU status unavailable; protect existing processes','gpu_report':gpu.stdout,'stderr':gpu.stderr}
   else:
    specs=[s for s in read(P/'experiment_card.json')['teacher_specs'] if s['side']=='below' and s['target'] in ('E40','E42') and s['id']!=one['job']];assert len(specs)==11;logs=P/'surface_collection_logs';logs.mkdir(exist_ok=True);out=[]
    def collect(spec):
     job=spec['id'];cmd=[str(ROOT/'.venv/bin/python'),'-u',str(P/'collect_surface_teacher.py'),job];log=logs/(job+'.log');
     try:
      with log.open('x') as stream:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=2400)
      file=P/'surface_teacher_collection/data'/job/'surface_acceptance.json';acc=read(file) if file.exists() else None;return {'job':job,'returncode':r.returncode,'acceptance':acc,'log':str(log)}
     except BaseException as e:return {'job':job,'error':repr(e),'log':str(log)}
    for i in range(0,len(specs),2):
     group=specs[i:i+2];record('surface_collection_group_started',{'jobs':[s['id'] for s in group],'concurrency':len(group)});
     with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:batch=list(pool.map(collect,group))
     out.extend(batch);save(P/'surface_collection_batch_progress.json',{'completed_or_failed':len(out),'planned':len(specs),'results':out});record('surface_collection_group_completed',{'results':batch});
     if any(r.get('returncode')!=0 or not (r.get('acceptance') or {}).get('eligible_for_training') for r in batch):break
    passed=len(out)==len(specs) and all(r.get('returncode')==0 and (r.get('acceptance') or {}).get('eligible_for_training') for r in out)
    result={'status':'completed' if passed else 'failed_or_early_stop','results':out,'planned':len(specs),'scope':'training-target offline teacher data only'}
    if passed:
     cmd=[str(ROOT/'.venv/bin/python'),str(P/'prepare_surface_windows.py')];r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},capture_output=True,text=True,timeout=1800);result['windows_returncode']=r.returncode;result['windows_stdout_tail']=r.stdout[-4000:];result['windows_stderr_tail']=r.stderr[-4000:]
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'surface_collection_batch_result.json',result);record('surface_collection_batch_finished',result)
