"""Frozen inference-only controlled comparison. No training or target selection."""
import sys,os,json,time,hashlib,subprocess,concurrent.futures,csv
from pathlib import Path
import numpy as np
R=Path('/workspace/rcm_4090_deploy');OLD=R/'runs/20261209/surface_multitarget48';OUT=R/'runs/20261209/four_method_shaft_v1'
sys.path[:0]=[str(R),str(OLD),str(R/'runs/20261209')]
from four_method_weights import save,sha,record
METHODS=['pure','head','dual','adaptive']

def prepare():
 import study_io
 study_io.setup();p=study_io.verify()
 weights=json.loads((OUT/'WEIGHTS_ACTUAL.json').read_text());m=json.loads((OLD/'target_manifest.json').read_text())
 cases=[]
 for case in m['cases']:
  c=dict(case,stratum='local');cases.append(c)
 cal=json.loads((OLD/'calibration.json').read_text())
 for t in m['targets']:
  c=dict(next(c for c in m['cases'] if c['target']==t['id']))
  axis=np.array(t['world_mm'])-cal['rcm_world_mm'];axis/=np.linalg.norm(axis)
  c.update(id=t['id']+'_FAR200',stratum='approach',initial_world_mm=(np.array(t['world_mm'])-.2*axis).tolist())
  cases.append(c)
 plan=dict(methods=METHODS,cases=cases,targets=m['targets'],cycles=80,tail_cycles=40,workers=4,attempts=128,
   weights=weights,normalization='near20um; far retains audited original normalization',
   rules='Common analytic-J endpoint ContactHold config for ALL arms; raw policies differ. No learned head map in common hold.',
   hold=p['hold'],execution='software continuous preserve-pending 25x2ms tau.04',outward_upper_limit_um=1,
   dual='far6cc to near23b <=100um observed distance, one way, history preserved; NOT historical near97d',
   scope='development controlled ablation:24local +8approach starts, same8 targets; not blind/final10x evidence',
   failures='retain failed endpoints, no retry',sources={str(Path(__file__)):sha(__file__),str(OUT/'WEIGHTS_ACTUAL.json'):sha(OUT/'WEIGHTS_ACTUAL.json'),str(OLD/'PROTOCOL.json'):sha(OLD/'PROTOCOL.json')})
 if (OUT/'PROTOCOL.json').exists():assert json.loads((OUT/'PROTOCOL.json').read_text())==plan
 else:save('PROTOCOL.json',plan)
 save('PROTOCOL_SHA.json',dict(sha256=sha(OUT/'PROTOCOL.json')))
 record('four_method_protocol_frozen','passed',dict(cases=32,attempts=128,weights_verified=True,training=0))

class Raw:
 def __init__(self,method,cal):
  self.method=method;self.cal=cal;self.weights=np.eye(3)*4;self.history=[];self.last={};self.cycle=0;self.previous=None;self.switch=None
  if method!='adaptive':
   from load_contact_hold import load
   self.bundle=load();self.policy=self.bundle.head.base if method!='head' else self.bundle.head
   self.policy.reset_buffer(seed=434341)
  if method=='dual':
   import campaign
   self.far=campaign.evaluator();self.far.reset_buffer(seed=434341);self.active=False
  from rcm.adaptive_navigation_response_v3b import NormalizedOnlineResponse
  self.rls=NormalizedOnlineResponse()
 def reset_buffer(self,seed=434341):
  self.history=[];self.cycle=0;self.previous=None;self.switch=None;self.last={}
  if hasattr(self,'policy'):self.policy.reset_buffer(seed=seed)
  if hasattr(self,'far'):self.far.reset_buffer(seed=seed);self.active=False
 def record_applied_action(self,a):
  if hasattr(self,'policy'):self.policy.record_applied_action(a)
  if hasattr(self,'far'):self.far.record_applied_action(a)
 def get_action(self,rgb,state,octv):
  from rcm.adaptive_navigation import public_jacobian,pending_response,LIMIT
  J=public_jacobian(state,self.cal);self.history.append(np.array(octv));self.history=self.history[-2:]
  if self.method=='adaptive':
   from scipy.optimize import least_squares
   if self.previous is not None:
    q,o,j,c=self.previous
    if c<10:self.rls.update(np.array(state)-q,octv[:3]-o+j@(np.array(state)-q))
   if len(self.history)<2:raw=np.zeros(3)
   else:
    def objective(a):
     end,_,_=pending_response(self.actual,self.pending,a,self.actual+a)
     dq=end-self.actual
     return np.r_[(octv[:3]-(J-self.rls.weights)@dq)/.02,.002*a/LIMIT]
    raw=least_squares(objective,np.zeros(3),bounds=(-LIMIT,LIMIT),max_nfev=20).x
   self.previous=(np.array(state),octv[:3].copy(),J.copy(),self.cycle)
  elif self.method=='dual':
   if not self.active and octv[3]>.5 and np.linalg.norm(octv[:3])<=.1:
    self.policy.obs_buffer=list(self.far.obs_buffer)
    self.policy.previous_action=self.far.previous_action.copy()
    self.policy.regression_previous_action=self.far.regression_previous_action.copy()
    self.active=True;self.switch=dict(cycle=self.cycle,distance_um=float(np.linalg.norm(octv[:3])*1000),history=len(self.policy.obs_buffer))
   raw=(self.policy if self.active else self.far).get_action(rgb,state,octv)
  else:raw=self.policy.get_action(rgb,state,octv)
  self.cycle+=1
  self.last=dict(head_weight=1.,method=self.method,route=('near' if self.active else 'far') if self.method=='dual' else self.method,
    switch=self.switch,source_raw=np.asarray(raw).tolist(),clipped=bool(np.any(abs(raw)>LIMIT)))
  return np.clip(raw,-LIMIT,LIMIT)

def worker(index,method):
 import study_io
 study_io.setup();p=study_io.verify()
 from geometry_setup import initialize,CaseGate
 from measured_execution import UNIT
 from wrapper import ContactHold
 from rcm.adaptive_navigation import public_jacobian
 plan=json.loads((OUT/'PROTOCOL.json').read_text())
 for path,h in plan['sources'].items():assert sha(path)==h
 c=plan['cases'][index];t=next(t for t in plan['targets'] if t['id']==c['target']);key=c['id']+'_'+method
 folder=OUT/'episodes'/key;folder.mkdir(parents=True,exist_ok=False)
 def output(name,data):
  with (folder/name).open('w') as f:json.dump(data,f,default=lambda x:x.tolist(),allow_nan=False);f.flush();os.fsync(f.fileno())
 scene,e=initialize(c,t);sensor=None;native=[];commands=[];frames=[];status='completed';failure=None
 initial=scene.site_mm('needle_tip').copy()
 try:
  cal=json.loads((OLD/'calibration.json').read_text());raw=Raw(method,cal);wrapper=ContactHold(raw,plan['hold']);wrapper.reset_buffer(seed=c['seed'])
  gate=CaseGate(scene,p,c,t);gate.enforce();_,legacy=study_io.modules();sensor=legacy.sensor_for(scene)
  for k in range(-1,80):
   sensor.observation_time_s=.05 if k<0 else .1+k*.05;obs=sensor.observe();nav=obs['oct_navigation_depth']
   if nav is None:raise ValueError('Missing original RGBD shaft observation')
   rgb=np.asarray(obs['rgb']);depth=np.asarray(obs['depth']);octv=np.r_[np.array(nav['delta_xyz_m'])*1000,1].astype(np.float32);q=scene.current_task()/UNIT
   with (folder/(str(k)+'.npz')).open('wb') as f:np.savez_compressed(f,rgb=rgb,depth_m=depth,oct_mm=octv,state=q)
   frames.append(dict(cycle=k,oct_mm=octv.tolist(),rgb_sha256=hashlib.sha256(rgb.tobytes()).hexdigest(),depth_sha256=hashlib.sha256(depth.tobytes()).hexdigest()))
   J=public_jacobian(q,cal);wrapper.task_per_oct_mm=np.linalg.inv(J).T;wrapper.oct_mm_per_task=J.T
   raw.actual=e.native.copy();raw.pending=e.target.copy()
   a=wrapper.get_action(rgb,q,octv)
   if k<0:
    assert np.all(a==0);wrapper.record_applied_action(a);continue
   commands.append(dict(cycle=k,action=a.copy(),raw=raw.last.copy(),phase=wrapper.last['phase']))
   def measure():
    m=gate.measure();native.append(dict(cycle=k,native=e.native.copy(),world_mm=scene.site_mm('needle_tip').copy(),**m));gate.enforce(m);return m
   e.step(a,measure);wrapper.record_applied_action(a)
 except BaseException as exc:status='failed';failure=repr(exc)
 finally:
  world=np.array([n['world_mm'] for n in native]) if native else np.array([initial]);err=(world[-1]-np.array(t['world_mm']))*1000
  enough=len(native)>=1001;diff=np.diff(world[-1001:],axis=0);d=np.diff(world[-1000:],axis=0)
  result=dict(key=key,case=c['id'],method=method,stratum=c['stratum'],status=status,failure=failure,cycles=len(commands),samples=len(native),endpoint_xyz_um=err.tolist(),endpoint_3d_um=float(np.linalg.norm(err)),tail_assessed=enough,
   tail_exact_stop=bool(enough and np.all(diff==0)),tail_xyz_reversals=[int(np.sum(np.diff(np.sign(x[x!=0]))!=0)) for x in d.T],
   tail_all_point_covered=bool(enough and all(n['point_to_needle_signed_um']<=0 for n in native[-1000:])),
   max_outward_upper_um=max([n['distal_outward_upper_um'] for n in native],default=0.),
   wrapper_overrides=sum(x['phase']=='hold_preserve_pending' or x['phase']=='single_contact_endpoint' for x in commands),
   route_counts={route:sum(x['raw']['route']==route for x in commands) for route in ['far','near','pure','head','adaptive']})
  output('native.json',native);output('commands.json',commands);output('frames.json',frames);output('result.json',result)
  record('four_method_episode',status,result)
  if sensor:sensor.close()
  scene.close()
 return result

def run_one(index,method):
 key=str(index)+'_'+method
 with (OUT/(key+'.log')).open('wb') as f:
  result=subprocess.run([sys.executable,'-B',__file__,'worker',str(index),method],stdout=f,stderr=subprocess.STDOUT,timeout=600)
 return result.returncode

def main():
 plan=json.loads((OUT/'PROTOCOL.json').read_text());jobs=[(i,m) for i in range(len(plan['cases'])) for m in METHODS]
 with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
  futures={pool.submit(run_one,*job):job for job in jobs}
  for n,f in enumerate(concurrent.futures.as_completed(futures),1):
   try:code=f.result()
   except BaseException as exc:code=repr(exc)
   save('STATUS.json',dict(completed_processes=n,total=len(jobs),last_job=futures[f],exit=code))
 results=[json.loads(p.read_text()) for p in (OUT/'episodes').glob('*/result.json')]
 summary={}
 for s in ['local','approach']:
  summary[s]={}
  for m in METHODS:
   rr=[r for r in results if r['method']==m and r['stratum']==s];xyz=np.array([r['endpoint_xyz_um'] for r in rr]);norm=np.linalg.norm(xyz,axis=1)
   summary[s][m]=dict(count=len(rr),completed=sum(r['status']=='completed' for r in rr),xyz_mae_um=np.mean(abs(xyz),axis=0).tolist(),mean_3d_um=float(norm.mean()),p95_3d_um=float(np.percentile(norm,95)),max_3d_um=float(norm.max()),stopped=sum(r['tail_exact_stop'] for r in rr),covered=sum(r['tail_all_point_covered'] for r in rr),reversals=[sum(r['tail_xyz_reversals'][j] for r in rr) for j in range(3)])
 save('RESULTS.json',dict(expected=128,recorded=len(results),summary=summary,failures=[r for r in results if r['status']!='completed']))
 record('four_method_comparison_completed','completed',dict(records=len(results),expected=128,summary=summary))
 print(json.dumps(summary))

if __name__=='__main__':
 if sys.argv[1]=='prepare':prepare()
 elif sys.argv[1]=='worker':worker(int(sys.argv[2]),sys.argv[3])
 else:main()
