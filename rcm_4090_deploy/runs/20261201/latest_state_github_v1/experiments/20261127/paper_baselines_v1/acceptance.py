"""One bounded launch handoff snapshot; never waits or chooses a model on G metrics."""
import os,sys,subprocess,time
from common import *
def live(pid):
 p=Path(f'/proc/{pid}')
 if not p.exists():return None
 try:return dict(pid=pid,start_ticks=(p/'stat').read_text().split()[21],command=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(),rss_kib=int(next(x.split()[1] for x in (p/'status').read_text().splitlines() if x.startswith('VmRSS:'))))
 except (FileNotFoundError,StopIteration):return None
def main():
 plan=read(OUT/'frozen_plan.json');evidence=[]
 for p in sorted(OUT.glob('gnome*receipt*.json')):
  r=read(p)
  if r.get('actual_start'):evidence.append(dict(path=str(p),returncode=r['returncode'],actual_start=r['actual_start']))
  for event in r.get('events',[]):
   if event.get('stage')=='first_optimizer_update':evidence.append(dict(path=str(p),returncode=r['returncode'],first_optimizer_update=event))
 processes=[]
 for path in Path('/proc').iterdir():
  if not path.name.isdigit():continue
  p=live(int(path.name))
  if p and str(OUT) in p['command'] and any(x in p['command'] for x in ('/evaluate.py','/train.py','/batch.py','/train_pipeline.py')):processes.append(p)
 workers=[p for p in processes if '/evaluate.py' in p['command'] or '/train.py' in p['command']]
 # Each method gets all20 task cards before any of its scheduled calls.
 for method in ('raw_v5','geometry','diffusion_policy','flow_policy'):
  for job in plan['jobs']:
   folder=OUT/method/'tasks'/job['id'];folder.mkdir(parents=True,exist_ok=True)
   p=folder/'task.json'
   if not p.exists():save(p,dict(time=now(),method=method,job=job,plan_sha256=sha(OUT/'frozen_plan.json'),cycles=1600,period_s=.05,start='exact standard0ABC; compare old dualDiT initial state before motor tick',K=1,exec=1,controller='unchanged G10 feedback, action clipping and safety preview',denominator_role='one of20, never replaced or dropped',output=str(folder),model_rule='original frozen v5' if method=='raw_v5' else ('existing sensor-based calibrated geometry' if method=='geometry' else 'fixed final3600 EMA checkpoint; no G selection')))
  save(OUT/method/'task.json',dict(method=method,jobs=20,task_root=str(OUT/method/'tasks'),training_config=None if method in ('raw_v5','geometry') else str(OUT/'training_config.json'),source_freeze=str(OUT/'frozen_inputs.json'),metrics=['last200 maximum post-action3D error including final','endpoint','first reach20um','longest and terminal20um hold','10s hold','actual postXYZ tip speed and path/net displacement','actual encoder speed'],truth='setup/scoring only; sensor observations and encoder-derived quantities for actions'))
 # Geometric training-goal isolation check uses original frozen setup coordinates only.
 source=ROOT/'runs/20261127/dit_quantization_recovery_v3';targets={t['task']['id']:t['task'] for t in read(source/'experiment_card.json')['targets']}
 dep=read(OUT/'data/data_dependency_manifest.json');audit=[]
 for folder in dep['sources']:
  obs=json.loads((Path(folder)/'observations.jsonl').read_text().splitlines()[0]);t=obs.get('target_id',read(Path(folder)/'summary.json')['branch']['target']);assert t in targets and t in ('E40','E42');assert obs['target_world_mm']==targets[t]['target_world_mm'];audit.append(dict(source=folder,target_id=t,target_world_mm=obs['target_world_mm']))
 import numpy as np
 distances={t:min(float(np.linalg.norm(np.asarray(task['target_robot_mm'])-np.asarray(g['target_robot_mm']))*1000) for g in plan['targets']) for t,task in targets.items()}
 assert all(v>0 for v in distances.values())
 save(OUT/'data/target_numeric_isolation.json',dict(time=now(),episodes=audit,minimum_training_target_to_G_distance_um=distances,all130_source_target_coordinates_match_frozen_E40_E42=True,used_for='provenance auditing only; never policy training or model selection'))
 probes={}
 for method in ('raw_v5','geometry'):
  p=OUT/method/'probes'/plan['jobs'][0]['id']/'summary.json'
  if p.exists():
   s=read(p);probes[method]={k:s[k] for k in ('status','rss_max_kib','cuda_peak_reserved_bytes','elapsed_s')}
 save(OUT/'memory_stability_analysis.json',dict(time=now(),probes=probes,stable_probe_cycles=80,host_rss_includes_EGL_and_native_buffers=True,torch_reserved_excludes_EGL='GPU process memory captured separately in launch_resource_snapshot.json',observed_workers=len(workers),maximum=12,admission='raw baseline admitted4 workers from measured2.83GB peak RSS plus35% margin and10GiB reserve; geometry independently admitted with current available memory; two native trainers are additional reserved processes; no request to force12',provenance='memory_admission histories also retained as exact-readback TEST_LOG records'))
 resource_snapshot=dict(time=now(),nvidia_smi=subprocess.run(['nvidia-smi'],capture_output=True,text=True).stdout,free=subprocess.run(['free','-h'],capture_output=True,text=True).stdout,processes=processes,active_experiment_workers=len(workers))
 save(OUT/'launch_resource_snapshot.json',resource_snapshot)
 assert len(workers)<=12
 # Validate exact appended-byte readback receipts without broad rereads of root log.
 receipts=[json.loads(x) for x in (OUT/'test_log_receipts.jsonl').read_text().splitlines()];count=0
 for entry in receipts:
  for r in entry['receipts']:
   with Path(r['path']).open('rb') as f:f.seek(r['offset']);line=f.read(r['bytes'])
   assert len(line)==r['bytes'] and line.startswith(b'\n- ') and line.endswith(b'\n')
   count+=1
 receipt=dict(time=now(),status='launched_not_complete',output=str(OUT),GNOME_evidence=evidence,active_processes=processes,active_experiment_workers=len(workers),max_workers=12,stable_memory_probes=probes,old_v3_plan_sha256=sha(OUT/'frozen_plan.json'),data=read(OUT/'data/data_ready.json'),numeric_target_isolation=distances,log_receipts_checked=len(receipts),log_spans_read_back=count,training_completion_not_claimed=True,closed_loop_completion_not_claimed=True,automatic_follow_on='each successful fixed-final checkpoint freezes hash then launches its20 G episodes; no G improvement gate or choice among checkpoints',status_sources=['raw_v5/tasks/*/progress.json','geometry/tasks/*/progress.json','diffusion_policy/training_progress.json','flow_policy/training_progress.json','*/pipeline_status.json','processes.jsonl','summary.json'])
 save(OUT/'launch_handoff.json',receipt);record('launch_handoff_verified',receipt)
 print(json.dumps(dict(path=str(OUT/'launch_handoff.json'),status=receipt['status'],workers=len(workers),processes=[dict(pid=p['pid'],command=p['command'],rss_kib=p['rss_kib']) for p in workers],GNOME_evidence=evidence),indent=2))
if __name__=='__main__':main()
