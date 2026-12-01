import subprocess,sys,os
from common import OUT,ROOT,read,save,record,RUNTIME
save(OUT/'data_pipeline_status.json',{'phase':'waiting_teacher_supervisor','pid':30430})
subprocess.run(['tail','--pid=30430','-f','/dev/null'],check=True,timeout=7200)
status=read(OUT/'autocontinue_status.json')
if status.get('phase')!='teacher_replay_complete':
 save(OUT/'data_pipeline_status.json',{'phase':'stopped_teacher_incomplete','teacher_status':status});sys.exit(1)
summary=read(OUT/'teacher_summary.json')
if not summary.get('teacher_label_proposal_valid'):
 save(OUT/'data_pipeline_status.json',{'phase':'stopped_teacher_gate_failed','teacher_summary':summary});sys.exit(0)
save(OUT/'data_pipeline_status.json',{'phase':'building_windows'})
with (OUT/'prepare_teacher_windows.log').open('w') as f:
 r=subprocess.run([str(ROOT/'.venv/bin/python'),'-B',str(OUT/'prepare_teacher_windows.py')],cwd=ROOT,env={**os.environ,**RUNTIME},stdout=f,stderr=subprocess.STDOUT)
save(OUT/'data_pipeline_status.json',{'phase':'windows_ready' if r.returncode==0 else 'window_build_failed','returncode':r.returncode})
if r.returncode:record('teacher_windows_build_failed',{'returncode':r.returncode,'log':str(OUT/'prepare_teacher_windows.log')})
