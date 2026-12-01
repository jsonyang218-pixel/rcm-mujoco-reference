"""Fixed-final-step official-core paper adapters. No G plans or results are loaded."""
import argparse,copy,math,os,signal,time,traceback,resource,fcntl
from common import *
from policy_adapter import make,fit_normalizer,batch
import torch,numpy as np
from diffusion_policy.model.diffusion.ema_model import EMAModel
STOP=False
def signal_stop(signum,frame):
 global STOP
 STOP=True
def atomic_torch(path,value):
 path=Path(path);tmp=path.with_suffix(path.suffix+f'.{os.getpid()}.tmp');torch.save(value,tmp);tmp.replace(path)
def run(method,resume=False,preflight=False):
 acquire_resource_slot("training_"+method)
 folder=OUT/method;folder.mkdir(exist_ok=True);began=time.monotonic();torch.set_num_threads(1)
 torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False;torch.backends.cudnn.benchmark=False;torch.backends.cudnn.deterministic=True
 cfg=read(OUT/'training_config.json');seed=cfg['seed'];torch.manual_seed(seed);torch.cuda.manual_seed_all(seed);np.random.seed(seed)
 data_ready=read(OUT/'data/data_ready.json');assert data_ready['status']=='passed' and data_ready['training_targets']==['E40','E42']
 data=torch.load(OUT/'data/training_tensors.pt',map_location='cpu',weights_only=False);images=torch.from_numpy(np.load(OUT/'data/real_rgb84_uint8.npy',mmap_mode='r').copy())
 model=make(method);fit_normalizer(model,data);model=model.cuda();model.train();horizon=model.horizon
 params=sum(p.numel() for p in model.parameters());trainable=sum(p.numel() for p in model.parameters() if p.requires_grad)
 initial=dict(time=now(),method=method,parameter_count=params,trainable_parameters=trainable,data_windows=len(images),training_targets=['E40','E42'],training_initialization='random from seed; no original or near v3 weights loaded',horizon=horizon,config_sha256=sha(OUT/'training_config.json'),data_ready=data_ready,seed=seed,source_sha256={str(p):sha(p) for p in (OUT/'train.py',OUT/'policy_adapter.py',OUT/'flowpolicy_rgb.py')})
 save(folder/'model_data_receipt.json',initial);record('training_model_initialized',initial,folder)
 scaler=torch.amp.GradScaler('cuda',enabled=method!='flow_policy')
 if preflight:
  ids=torch.arange(2);b=batch(data,images,ids,horizon);b={k:({x:v.cuda() for x,v in vv.items()} if isinstance(vv,dict) else vv.cuda()) for k,vv in b.items()}
  with torch.amp.autocast('cuda',dtype=torch.float16,enabled=method!='flow_policy'):loss=model.compute_loss(b);loss=loss[0] if isinstance(loss,tuple) else loss
  assert torch.isfinite(loss);loss.backward();gn=torch.nn.utils.clip_grad_norm_(model.parameters(),1.);assert torch.isfinite(gn)
  model.eval()
  with torch.no_grad():
   torch.cuda.synchronize();t=time.perf_counter();pred=model.predict_action(b['obs']);torch.cuda.synchronize();latency=time.perf_counter()-t
  assert torch.isfinite(pred['action_pred']).all()
  result=dict(status='passed',method=method,loss=float(loss.detach()),gradient_norm=float(gn),parameters=params,horizon=horizon,action_shape=list(pred['action_pred'].shape),cuda_peak_allocated=torch.cuda.max_memory_allocated(),cuda_peak_reserved=torch.cuda.max_memory_reserved(),rss_max_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,sampling_wall_s_batch2=latency,objective_and_sampler='official code with documented observation-interface adaptation; no G observations used',time=now())
  save(folder/'training_preflight.json',result);record('paper_policy_training_preflight_passed',result,folder);return
 ema_model=copy.deepcopy(model).eval();ema=EMAModel(ema_model,power=.75,max_value=.9999)
 optimizer=torch.optim.AdamW([p for p in model.parameters() if p.requires_grad],lr=cfg['learning_rate'],betas=(.95,.999),eps=1e-8,weight_decay=1e-6)
 g=torch.Generator().manual_seed(seed);step=0;updates=int(cfg['updates']);effective_batch=int(cfg['effective_batch']);micro=int(cfg['microbatch']);start_state=folder/'training_state.pth'
 if resume and start_state.exists():
  cp=torch.load(start_state,map_location='cuda',weights_only=False);model.load_state_dict(cp['model']);ema_model.load_state_dict(cp['ema']);optimizer.load_state_dict(cp['optimizer']);scaler.load_state_dict(cp['scaler']);step=cp['step'];ema.optimization_step=step;g.set_state(cp['sampler_rng'].cpu());torch.set_rng_state(cp['cpu_rng'].cpu());torch.cuda.set_rng_state_all([x.cpu() for x in cp['cuda_rng']]);record('training_resumed',dict(method=method,step=step,path=str(start_state)),folder)
 elif start_state.exists():raise RuntimeError('Existing training state requires explicit --resume')
 def checkpoint(final=False):
  with (OUT/'.checkpoint_io.lock').open('a') as lock:
   fcntl.flock(lock,fcntl.LOCK_EX)
   state=dict(method=method,step=step,model=model.state_dict(),ema=ema_model.state_dict(),optimizer=optimizer.state_dict(),scaler=scaler.state_dict(),cpu_rng=torch.get_rng_state(),cuda_rng=torch.cuda.get_rng_state_all(),sampler_rng=g.get_state(),config=cfg)
   atomic_torch(start_state,state)
   atomic_torch(folder/('checkpoint.pth' if final else f'step_{step:06d}.pth'),dict(method=method,step=step,ema=ema_model.state_dict(),config=cfg,selection='fixed final3600 EMA; intermediate snapshots never selected using G',data_receipt_sha256=sha(OUT/'data/data_ready.json')))
  save(folder/'training_progress.json',dict(time=now(),pid=os.getpid(),method=method,step=step,expected=updates,elapsed_s=time.monotonic()-began,selection_rule='fixed final step3600; no G metric access',parameter_count=params,scaler_scale=scaler.get_scale(),checkpoint=str(start_state)))
 try:
  while step<updates:
   if STOP:checkpoint();record('training_interrupted',dict(method=method,step=step,resume=str(start_state)),folder);return
   if time.monotonic()-began>cfg['training_timeout_s']:raise TimeoutError('Training wall cap, resumable checkpoint retained')
   ids=torch.randint(len(images),(effective_batch,),generator=g);optimizer.zero_grad(set_to_none=True);total=0.
   for offset in range(0,effective_batch,micro):
    ix=ids[offset:offset+micro];b=batch(data,images,ix,horizon);b={k:({x:v.cuda(non_blocking=True) for x,v in vv.items()} if isinstance(vv,dict) else vv.cuda(non_blocking=True)) for k,vv in b.items()}
    with torch.amp.autocast('cuda',dtype=torch.float16,enabled=method!='flow_policy'):loss=model.compute_loss(b);loss=loss[0] if isinstance(loss,tuple) else loss;weighted=loss*(len(ix)/effective_batch)
    assert torch.isfinite(loss),f'nonfinite loss at{step+1}'
    scaler.scale(weighted).backward();total+=float(weighted.detach())
   scaler.unscale_(optimizer);gn=torch.nn.utils.clip_grad_norm_(model.parameters(),1.);assert torch.isfinite(gn),'nonfinite gradient'
   ratio=min((step+1)/cfg['warmup_steps'],1.)*.5*(1+math.cos(math.pi*max(0,step-cfg['warmup_steps'])/max(1,updates-cfg['warmup_steps'])))
   for group in optimizer.param_groups:group['lr']=cfg['learning_rate']*ratio
   old_scale=scaler.get_scale();scaler.step(optimizer);scaler.update();assert scaler.get_scale()>=old_scale,'AMP skipped an update; preserve checkpoint and report rather than count it as update'
   ema.step(model);step+=1
   if step==1 and os.environ.get('PAPER_TRAIN_ACK_FIFO'):
    fd=os.open(os.environ['PAPER_TRAIN_ACK_FIFO'],os.O_WRONLY|os.O_NONBLOCK);os.write(fd,(json.dumps(dict(stage='first_optimizer_update',method=method,pid=os.getpid(),step=step,time=now(),loss=total,parameter_count=params))+'\n').encode());os.close(fd)
   append(folder/'training_curve.jsonl',dict(time=now(),step=step,loss=total,gradient_norm=float(gn),lr=optimizer.param_groups[0]['lr'],elapsed_s=time.monotonic()-began,scaler=scaler.get_scale()))
   if step%20==0 or step==1:
    progress=dict(time=now(),method=method,pid=os.getpid(),step=step,expected=updates,loss=total,elapsed_s=time.monotonic()-began,parameters=params,windows=len(images),effective_batch=effective_batch,microbatch=micro,cuda_peak_reserved=torch.cuda.max_memory_reserved(),rss_max_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss);save(folder/'training_progress.json',progress);print(json.dumps(progress),flush=True)
   if step%600==0:checkpoint(final=step==updates);record('training_checkpoint_saved',dict(method=method,step=step,selected=step==updates),folder)
  if not (folder/'checkpoint.pth').exists():checkpoint(final=True)
  result=dict(status='completed',time=now(),method=method,updates=step,parameter_count=params,training_windows=len(images),sampled_windows=step*effective_batch,elapsed_s=time.monotonic()-began,checkpoint_sha256=sha(folder/'checkpoint.pth'),selection='fixed final3600 EMA; no E41/G-based selection',effective_batch=effective_batch,microbatch=micro,training_targets=['E40','E42'],eval_G_read_by_training=False,initialization='random, no v3 checkpoints',cuda_peak_reserved=torch.cuda.max_memory_reserved(),rss_max_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
  save(folder/'training_summary.json',result);record('paper_policy_training_completed',result,folder)
 except BaseException as error:
  failure=dict(time=now(),status='failed_or_interrupted',method=method,completed_updates=step,error=repr(error),traceback=traceback.format_exc(),elapsed_s=time.monotonic()-began,checkpoint_retained=start_state.exists(),evaluation_blocked=True)
  save(folder/f'training_failure_{time.time_ns()}.json',failure);record('paper_policy_training_failed',failure,folder);raise
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--method',required=True,choices=['diffusion_policy','flow_policy']);p.add_argument('--resume',action='store_true');p.add_argument('--preflight',action='store_true');a=p.parse_args()
 for s in (signal.SIGTERM,signal.SIGINT,signal.SIGHUP):signal.signal(s,signal_stop)
 run(a.method,a.resume,a.preflight)
