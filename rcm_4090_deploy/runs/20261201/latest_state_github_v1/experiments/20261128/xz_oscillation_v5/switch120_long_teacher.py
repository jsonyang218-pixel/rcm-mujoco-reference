"""Offline privileged 240-step feasibility trial at one historical 120um state."""
import sys,json,types,hashlib,traceback,os
from pathlib import Path
P=Path(__file__).resolve().parent;sys.path.insert(0,str(P));from common import record,save,sha
os.nice(10)
source=P/'switch120_counterfactual.py';text=source.read_text();assert text.count('range(3):')==1;text=text.replace('range(3):','range(240):');module=types.ModuleType('long_counterfactual');module.__file__=str(source);exec(compile(text,str(source),'exec'),module.__dict__)
try:
 r=module.replay('G02_s1926112702');steps=r['alternative'];assert len(steps)==240;errors=[x['error_um'] for x in steps];result={'status':'completed','job':r['job'],'start_error_um':r['initial_error_um'],'start_outside':r['initial_outside'],'steps':len(steps),'outside_samples':sum(x['outside_samples'] for x in steps),'infeasible_cycles':sum(not x['feasible'] for x in steps),'end_error_um':errors[-1],'last200_max_error_um':max(errors[-200:]),'last200_pass20':max(errors[-200:])<=20,'all_safe_samples':not r['initial_outside'] and all(x['outside_samples']==0 for x in steps),'source_sha256':sha(source),'modified_source_sha256':hashlib.sha256(text.encode()).hexdigest(),'qualification':'Privileged offline teacher on one previously used development state; 2ms ellipsoid proxy, not learned-policy or physical safety.'};save(P/'switch120_long_teacher_steps.json',{'steps':steps});save(P/'switch120_long_teacher_result.json',result);record('switch120_long_teacher_completed',result)
except BaseException as e:
 result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()};save(P/'switch120_long_teacher_failure.json',result);record('switch120_long_teacher_failed',result);raise
