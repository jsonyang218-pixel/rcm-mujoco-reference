"""Promote sampled-safe learned policy to complete zero-start navigation only."""
import os,sys,select,subprocess,traceback,shutil,json
from pathlib import Path
import numpy as np
P=Path(__file__).resolve().parent;ROOT=P.parents[2];sys.path.insert(0,str(P));from common import read,save,record,sha,RUNTIME
pid=read(P/'surface_pair_launch.json')['pid']
try:fd=os.pidfd_open(pid)
except ProcessLookupError:fd=None
if fd is not None:select.select([fd],[],[]);os.close(fd)
try:
 pairpath=P/'surface_pair_result.json';pair=read(pairpath) if pairpath.exists() else {}
 if pair.get('status')!='completed' or not pair.get('promote_to_full_start'):result={'status':'not_started','reason':'five-development-fork position and 2ms proxy gate not met','pair_status':pair.get('status'),'aggregate':pair.get('aggregate')}
 else:
  gpu=subprocess.run(['nvidia-smi','--query-compute-apps=pid,process_name,used_gpu_memory','--format=csv,noheader'],capture_output=True,text=True,timeout=15)
  if gpu.returncode!=0 or gpu.stdout.strip():result={'status':'not_started','reason':'GPU busy or unknown; preserve other jobs','gpu_report':gpu.stdout,'stderr':gpu.stderr}
  else:
   src=P/'full_start';dest=P/'surface_full_start';dest.mkdir(exist_ok=False);shutil.copy2(src/'frozen_plan.json',dest/'frozen_plan.json');card=read(src/'experiment_card.json');model=P/'surface_train_surface_data/checkpoint.pth';card['fingerprints']['near']={'path':str(model),'sha256':sha(model)};card.update(name='surface_trained_full_start',plan_sha256=sha(dest/'frozen_plan.json'),qualification='Previously used development targets, learned far and near policy, no geometric takeover.');save(dest/'experiment_card.json',card)
   s=(src/'evaluate.py').read_text();old="NEAR=OUT.parent/'trained_original_data/checkpoint.pth'";assert s.count(old)==1;s=s.replace(old,"NEAR=OUT.parent/'surface_train_surface_data/checkpoint.pth'");(dest/'evaluate.py').write_text(s);shutil.copy2(src/'replay_motor_substeps.py',dest/'replay_motor_substeps.py')
   cmd=[str(ROOT/'.venv/bin/python'),'-E','-B','-u',str(dest/'evaluate.py'),'run','--resume'];record('surface_full_start_begin',{'jobs':20,'workers':4,'checkpoint_sha256':sha(model),'command':cmd});
   with (dest/'batch_console.log').open('x') as stream:r=subprocess.run(cmd,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=18400)
   summary=read(dest/'summary.json') if (dest/'summary.json').exists() else {};result={'status':'batch_failed','batch_returncode':r.returncode,'summary':summary.get('total')}
   if r.returncode==0 and summary.get('workflow_status')=='complete':
    cmd2=[str(ROOT/'.venv/bin/python'),'-u',str(dest/'replay_motor_substeps.py')];record('surface_full_start_motor_replay_begin',{'command':cmd2})
    with (dest/'substep_replay_console.log').open('x') as stream:r2=subprocess.run(cmd2,cwd=ROOT,env={**os.environ,**RUNTIME},stdout=stream,stderr=subprocess.STDOUT,timeout=10000)
    audit=read(dest/'offline_motor_replay_2ms_audit.json') if (dest/'offline_motor_replay_2ms_audit.json').exists() else {};details=[]
    for job in read(dest/'frozen_plan.json')['jobs']:
     folder=dest/'tasks'/job['id'];v=read(folder/'summary.json');cycles=[json.loads(x) for x in (folder/'cycles.jsonl').read_text().splitlines()];assert len(cycles)==1600;pt=np.array([x['post']['needle_site_world_mm'] for x in cycles]);target=np.array(cycles[0]['post']['target_world_mm']);errs=np.linalg.norm((pt-target)*1000,axis=1);assert abs(max(errs[-200:])-v['metrics']['last200_max_post_error_um'])<1e-6;assert v['route_counts']['teacher']==0 and v['route_counts']['geometry']==0;assert read(folder/'weights_after.json')['bit_exact'];details.append({'job':job['id'],'last200_max_um':float(max(errs[-200:])),'pass20':bool(max(errs[-200:])<=20)})
    result={'status':'completed' if r2.returncode==0 and audit.get('completed')==20 else 'substep_replay_failed','batch_returncode':r.returncode,'audit_returncode':r2.returncode,'episodes':len(details),'pass20':sum(x['pass20'] for x in details),'proxy_outside_episodes':audit.get('outside_episodes'),'details':details,'sampled_development_gate_pass':len(details)==20 and all(x['pass20'] for x in details) and audit.get('completed')==20 and audit.get('outside_episodes')==0,'scope':'20 development episodes (10 targets, 2 seeds), 2ms sampled ellipsoid proxy; no independent blind target or physical retinal validation.'}
except BaseException as e:result={'status':'failed','error':repr(e),'traceback':traceback.format_exc()}
save(P/'surface_full_start_result.json',result);record('surface_full_start_finished',result)
