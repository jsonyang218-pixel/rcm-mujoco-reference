import os,subprocess,sys
from common import OUT,ROOT,save,read,record,RUNTIME
python=str(ROOT/'.venv/bin/python')
env={**os.environ,**RUNTIME}
def state(phase,**kw):save(OUT/'autocontinue_status.json',dict(phase=phase,**kw))
def call(script):
 with (OUT/(script+'.log')).open('a') as f:return subprocess.run([python,'-B',str(OUT/script)],cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
state('waiting_pilot_exit',pid=26213)
r=subprocess.run(['tail','--pid=26213','-f','/dev/null'],timeout=1900)
if not (OUT/'pilot_results.json').exists():state('stopped_pilot_failed_or_missing');sys.exit(1)
res=read(OUT/'pilot_results.json')
if len(res)!=2 or any(x.get('returncode')!=0 for x in res):state('stopped_pilot_failed',results=res);sys.exit(1)
state('analyzing_pilot');rc=call('analyze_pilot.py')
if rc:state('stopped_pilot_analysis_failed',returncode=rc);sys.exit(rc)
rows=read(OUT/'pilot_comparison.json')
if not all(x['candidate']['passed'] for x in rows):state('stopped_pilot_scientific_negative',comparison=rows);sys.exit(0)
state('running_remaining_22');rc=call('remaining.py')
if rc:state('stopped_remaining_execution_failed',returncode=rc);sys.exit(rc)
state('analyzing_all_24');rc=call('analyze_teachers.py')
if rc:state('stopped_final_analysis_failed',returncode=rc);sys.exit(rc)
summary=read(OUT/'teacher_summary.json');state('teacher_replay_complete',summary=summary)
