"""Compare 120um neural switch vs frozen 100um baseline on G02 seeds only."""
import os,sys,select,subprocess,traceback,shutil,json
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,sha,RUNTIME
pid=read(P/'full_start/full_start_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 baseline=P/'full_start';jobs=['G02_s1926112701','G02_s1926112702'];allbaseline=all((baseline/'tasks'/j/'summary.json').exists() for j in jobs)
 if not allbaseline:result={'status':'not_started','reason':'same-code 100um baseline episodes incomplete'}
 else:
  gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15)
  if gpu.returncode!=0 or gpu.stdout.strip():result={'status':'not_started','reason':'GPU busy or unknown; preserve existing jobs','gpu_report':gpu.stdout,'stderr':gpu.stderr}
  else:
   dest=P/'full_start_switch120';dest.mkdir(exist_ok=False);plan=read(baseline/'frozen_plan.json');plan['jobs']=[j for j in plan['jobs'] if j['id'] in jobs];assert len(plan['jobs'])==2;save(dest/'frozen_plan.json',plan);card=read(baseline/'experiment_card.json');card.update(name='learned_switch120_G02',hypothesis='Compare observable 120um versus 100um switching using identical learned far and near models',plan_sha256=sha(dest/'frozen_plan.json'),qualification='Two seeds of one previously used development target; exploratory; no geometry controller',output=str(dest),concurrency=2);card['checkpoints']['near']=card['fingerprints']['near']['path'];save(dest/'experiment_card.json',card)
   script=(baseline/'evaluate.py').read_text();old='norm<=.100';assert script.count(old)==1;script=script.replace(old,'norm<=.120').replace('len(active)<4','len(active)<2').replace('concurrency_max=4','concurrency_max=2');(dest/'evaluate.py').write_text(script);shutil.copy2(baseline/'replay_motor_substeps.py',dest/'replay_motor_substeps.py')
   cmd=[str(ROOT/'.venv/bin/python'),'-E','-B','-u',str(dest/'evaluate.py'),'run','--resume'];record('switch120_full_start_begin',{'jobs':jobs,'workers':2,'command':cmd,'no_geometry_or_teacher_control':True});
   with (dest/'batch_console.log').open('x') as stream:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=9000)
   summary=read(dest/'summary.json') if (dest/'summary.json').exists() else {};result={'status':'batch_failed','returncode':r.returncode,'summary':summary.get('total')}
   if r.returncode==0 and summary.get('workflow_status')=='complete':
    cmd2=[str(ROOT/'.venv/bin/python'),'-u',str(dest/'replay_motor_substeps.py')];
    with (dest/'substep_replay_console.log').open('x') as stream:r2=subprocess.run(cmd2,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=4000)
    audit=read(dest/'offline_motor_replay_2ms_audit.json') if (dest/'offline_motor_replay_2ms_audit.json').exists() else {};comparisons=[]
    for job in jobs:
     for threshold,root in [(100,baseline),(120,dest)]:
      folder=root/'tasks'/job;s=read(folder/'summary.json');rows=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];assert len(rows)==1600 and s['route_counts']['teacher']==s['route_counts']['geometry']==0;pt=np.array([x['post']['needle_site_world_mm'] for x in rows]);target=np.array(rows[0]['post']['target_world_mm']);error=np.linalg.norm((pt-target)*1000,axis=1);assert abs(max(error[-200:])-s['metrics']['last200_max_post_error_um'])<1e-6;switch=read(folder/'switch_receipt.json') if (folder/'switch_receipt.json').exists() else None;ar=next((x for x in audit.get('results',[]) if x['job']==job),None) if threshold==120 else None;comparisons.append({'job':job,'threshold_um':threshold,'endpoint_um':float(error[-1]),'last200_max_um':float(max(error[-200:])),'pass20':bool(max(error[-200:])<=20),'switch':switch,'outside_2ms_samples':ar.get('outside_samples') if ar and ar['status']=='completed' else None})
    result={'status':'completed' if r2.returncode==0 and audit.get('completed')==2 else 'replay_failed','comparisons':comparisons,'qualification':'Two seeds of one development target; learned far and near networks only. 2ms ellipsoid is a proxy, not continuous or physical retinal safety.'}
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'switch120_result.json',result);record('switch120_finished',result)
