import os,sys,select,subprocess,traceback
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,RUNTIME
pid=read(P/'high_speed_collection_two_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 f=P/'high_speed_collection_two_result.json';v=read(f) if f.exists() else {};a=v.get('acceptance') or {}
 if v.get('status')!='completed' or not a.get('eligible_for_training'):out={'status':'not_started','reason':'second episode missing or did not pass'}
 else:
  r=subprocess.run([str(ROOT/'.venv/bin/python'),str(P/'build_high_speed_windows.py')],cwd=ROOT,env={**os.environ,**RUNTIME},capture_output=True,text=True,timeout=1800);out={'status':'completed' if r.returncode==0 else 'failed','returncode':r.returncode,'window_status':read(P/'high_speed_windows_status.json') if (P/'high_speed_windows_status.json').exists() else None,'stderr_tail':r.stderr[-3000:]}
except BaseException as e:out={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'after_high_speed_windows_result.json',out);record('after_high_speed_windows_finished',out)
