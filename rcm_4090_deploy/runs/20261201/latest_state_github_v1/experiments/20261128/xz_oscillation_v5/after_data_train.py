"""Start matched training only after data passes and no foreign GPU task exists."""
import subprocess,sys,os
from common import OUT,ROOT,read,save,record,RUNTIME
save(OUT/'training_orchestrator_status.json',{'phase':'waiting_teacher_data','pid':32314})
subprocess.run(['tail','--pid=32314','-f','/dev/null'],check=True,timeout=7200)
status=read(OUT/'data_pipeline_status.json')
if status.get('phase')!='windows_ready':save(OUT/'training_orchestrator_status.json',{'phase':'stopped_data_not_ready','data_status':status});sys.exit(0)
gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,used_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=20)
if gpu.returncode!=0 or gpu.stdout.strip():save(OUT/'training_orchestrator_status.json',{'phase':'stopped_gpu_unavailable_or_busy','gpu_output':gpu.stdout,'error':gpu.stderr});sys.exit(0)
for arm in ('original_data','mixed_data'):
 save(OUT/'training_orchestrator_status.json',{'phase':'training','arm':arm})
 with (OUT/('training_'+arm+'.log')).open('x') as f:
  r=subprocess.run([str(ROOT/'.venv/bin/python'),'-B',str(OUT/'train_matched.py'),arm],cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=900)
 if r.returncode:
  record('matched_training_failed',{'arm':arm,'exit_code':r.returncode});save(OUT/'training_orchestrator_status.json',{'phase':'training_failed','arm':arm,'returncode':r.returncode});sys.exit(r.returncode)
save(OUT/'training_orchestrator_status.json',{'phase':'training_complete','arms':['original_data','mixed_data'],'note':'Closed-loop comparisons still required.'})
