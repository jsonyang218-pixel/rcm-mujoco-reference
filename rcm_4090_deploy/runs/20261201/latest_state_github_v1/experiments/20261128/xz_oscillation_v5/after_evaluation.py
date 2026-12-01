import os,subprocess,sys
from common import OUT,ROOT,read,save,record,RUNTIME
save(OUT/'analysis_orchestrator_status.json',{'phase':'waiting_evaluation','pid':35107})
subprocess.run(['tail','--pid=35107','-f','/dev/null'],check=True,timeout=7200)
s=read(OUT/'paired_retry_status.json')
if s.get('phase')!='episodes_complete':save(OUT/'analysis_orchestrator_status.json',{'phase':'stopped_evaluation_incomplete','evaluation_status':s});sys.exit(0)
save(OUT/'analysis_orchestrator_status.json',{'phase':'analyzing'})
with (OUT/'analyze_matched.log').open('w') as f:r=subprocess.run([str(ROOT/'.venv/bin/python'),'-B',str(OUT/'analyze_matched.py')],cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT,timeout=300)
save(OUT/'analysis_orchestrator_status.json',{'phase':'analysis_complete' if r.returncode==0 else 'analysis_failed','returncode':r.returncode})
if r.returncode:record('paired_analysis_failed',{'returncode':r.returncode,'log':str(OUT/'analyze_matched.log')})
