import subprocess,os,sys
from common import OUT,ROOT,RUNTIME,read,save,record
save(OUT/'evaluation_orchestrator_status.json',{'phase':'waiting_training','pid':33132})
subprocess.run(['tail','--pid=33132','-f','/dev/null'],check=True,timeout=10000)
s=read(OUT/'training_orchestrator_status.json')
if s.get('phase')!='training_complete':save(OUT/'evaluation_orchestrator_status.json',{'phase':'stopped_training_incomplete','training_status':s});sys.exit(0)
gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,used_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=20)
if gpu.returncode or gpu.stdout.strip():save(OUT/'evaluation_orchestrator_status.json',{'phase':'stopped_gpu_busy','gpu_output':gpu.stdout});sys.exit(0)
save(OUT/'evaluation_orchestrator_status.json',{'phase':'running_evaluation'})
with (OUT/'evaluate_batch.log').open('w') as f:r=subprocess.run([str(ROOT/'.venv/bin/python'),'-B',str(OUT/'evaluate_batch.py')],cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=7200)
save(OUT/'evaluation_orchestrator_status.json',{'phase':'episodes_complete' if r.returncode==0 else 'evaluation_failed','returncode':r.returncode})
if r.returncode:record('paired_evaluation_failed',{'returncode':r.returncode,'log':str(OUT/'evaluate_batch.log')})
