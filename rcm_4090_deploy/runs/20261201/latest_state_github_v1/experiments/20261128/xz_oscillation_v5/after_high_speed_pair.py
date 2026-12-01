"""After matched training, independently compare five shared development forks."""
import os,sys,select,subprocess,traceback,concurrent.futures,statistics
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2';sys.path.insert(0,str(P));from common import read,save,record,sha,RUNTIME
pid=read(P/'high_speed_training_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 f=P/'high_speed_training_result.json';batch=read(f) if f.exists() else {}
 if batch.get('status')!='completed':result={'status':'not_started','reason':'matched training did not complete','training_status':batch.get('status')}
 else:
  gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15)
  rep=__import__('json').loads(subprocess.run(['/home/him1/ccfa_state_prior_rcm_20261128/reproctl','status','--json'],capture_output=True,text=True,timeout=60,check=True).stdout);active=[j['id'] for j in rep['queue'] if j.get('state')=='running' or (j.get('state')=='pending' and j.get('dependency_state')=='ready')]
  if gpu.returncode!=0 or gpu.stdout.strip() or active:result={'status':'not_started','reason':'GPU in use, status unknown, or reproduction active','gpu_report':gpu.stdout,'stderr':gpu.stderr,'reproduction_jobs':active}
  else:
   jobs=[f'{t}_s1926112701' for t in ['G00','G01','G04','G06','G07']];arms=['original_data','surface_data'];plan0=read(BASE/'frozen_plan.json')
   for arm in arms:
    folder=P/('eval_high_speed_'+arm);folder.mkdir(exist_ok=False);plan=read(BASE/'frozen_plan.json');plan['jobs']=[j for j in plan['jobs'] if j['id'] in jobs];assert len(plan['jobs'])==len(jobs);plan['checkpoints']['near_dit_sha256']=sha(P/('high_speed_train_'+arm)/'checkpoint.pth');save(folder/'frozen_plan.json',plan);(folder/'forks').symlink_to(BASE/'forks',target_is_directory=True)
    for name in ('evaluate.py','common.py','paper_adapter.py','surface.py'):(folder/name).symlink_to(BASE/name)
    save(folder/'experiment_card.json',{'plan_sha256':sha(folder/'frozen_plan.json'),'arm':arm,'qualification':'five development forks, not blind test'})
   logs=P/'high_speed_pair_logs';logs.mkdir(exist_ok=True)
   def work(pair):
    arm,job=pair;log=logs/(arm+'_'+job+'.log');cmd=[str(ROOT/'.venv/bin/python'),'-B',str(P/'evaluate_high_speed_pair.py'),'--arm',arm,'--job',job]
    try:
     with log.open('x') as stream:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=1800)
     out={'arm':arm,'job':job,'returncode':r.returncode,'log':str(log)}
    except Exception as e:out={'arm':arm,'job':job,'error':repr(e),'log':str(log)}
    record('high_speed_pair_episode_exit',out);return out
   record('high_speed_pair_started',{'jobs':jobs,'arms':arms,'workers':4});
   with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:runs=list(pool.map(work,[(a,j) for a in arms for j in jobs]))
   if not all(x.get('returncode')==0 for x in runs):result={'status':'failed','runs':runs}
   else:
    rows=[]
    for job in jobs:
     signatures=[]
     for arm in ['starting_checkpoint']+arms:
      if arm=='starting_checkpoint':folder=P/'eval_surface_surface_data/dit/tasks'/job
      else:folder=P/('eval_high_speed_'+arm)/'dit/tasks'/job
      s=read(folder/'summary.json');fork=read(folder/'fork_receipt.json');cycles=[__import__('json').loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];assert len(cycles)==240;signatures.append((fork['input_signature_sha256'],fork['frozen_state_sha256']));pts=np.array([r['post']['needle_site_world_mm'] for r in cycles]);target=np.array(s['job']['target_world_mm']);dist=np.linalg.norm((pts-target)*1000,axis=1);m=s['metrics'];assert abs(max(dist[-200:])-m['last200_max_post_error_um'])<1e-6;inner=np.load(folder/'g10_inner_25_steps.npz')['tip_world_mm'];assert inner.shape==(240,25,3);eye=fork['eye_reference'];u=((inner.reshape(-1,3)-np.array(eye['center_mm']))@np.array(eye['rotation'])/np.array(eye['radii_mm']));cross=(np.linalg.norm(u,axis=1)>1)&(u[:,2]>=.9);assert int(cross.sum())==m['inner_2ms_outside_posterior_proxy_samples'];rows.append({'arm':arm,'job':job,'initial_outside':m['initial_was_outside_posterior_proxy'],'outside_samples':int(cross.sum()),'last200_max_um':float(max(dist[-200:])),'endpoint_um':float(dist[-1]),'pass20':bool(max(dist[-200:])<=20),'mean_step_um':float(np.linalg.norm(np.diff(pts[-201:],axis=0),axis=1).mean()*1000)})
     assert len(set(signatures))==1,(job,signatures)
    agg={}
    for arm in ['starting_checkpoint']+arms:
     x=[r for r in rows if r['arm']==arm];agg[arm]={'episodes':len(x),'pass20':sum(r['pass20'] for r in x),'no_outside':sum(r['outside_samples']==0 and not r['initial_outside'] for r in x),'median_endpoint_um':statistics.median(r['endpoint_um'] for r in x),'mean_step_um':statistics.mean(r['mean_step_um'] for r in x)}
    candidate=agg['surface_data'];result={'status':'completed','jobs':jobs,'runs':runs,'aggregate':agg,'per_episode':rows,'promote_to_full_start':candidate['pass20']==len(jobs) and candidate['no_outside']==len(jobs),'qualification':'Five previously used development forks, 2ms discrete ellipsoid proxy; not blind, physical, continuous-safety, or standard-start evaluation.'}
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'high_speed_pair_result.json',result);record('high_speed_pair_finished',result)
