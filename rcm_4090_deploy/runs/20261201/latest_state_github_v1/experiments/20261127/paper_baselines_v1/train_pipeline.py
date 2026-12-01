"""Launch both official-core adapters in GNOME; independent train->frozen final->20loops."""
import sys,subprocess,os,time,fcntl,selectors,traceback,argparse,threading
from common import *
PYTHON=str(ROOT/'.venv/bin/python')
def child(method,resume=False):
 folder=OUT/method;folder.mkdir(exist_ok=True);env={**os.environ,**RUNTIME}
 for stage,args,timeout in [('training_preflight',['--preflight'],1800),('training',(['--resume'] if resume else []),173000)]:
  if stage=='training_preflight' and resume and (folder/'training_preflight.json').exists() and read(folder/'training_preflight.json')['status']=='passed':continue
  if stage=='training' and (folder/'training_summary.json').exists() and read(folder/'training_summary.json')['status']=='completed':continue
  cmd=[PYTHON,'-E','-B','-u',str(OUT/'train.py'),'--method',method]+args
  log=folder/f'{stage}_{time.time_ns()}.log'
  with log.open('x') as f:
   p=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
   receipt=dict(time=now(),method=method,stage=stage,pid=p.pid,command=cmd,log=str(log),start_ticks=Path(f'/proc/{p.pid}/stat').read_text().split()[21]);append(OUT/'processes.jsonl',receipt);save(folder/'pipeline_status.json',receipt);record('paper_method_process_started',receipt,folder)
   try:rc=p.wait(timeout)
   except subprocess.TimeoutExpired:
    import signal
    os.killpg(p.pid,signal.SIGTERM)
    try:rc=p.wait(90)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);rc=p.wait()
  record('paper_method_process_exit',dict(method=method,stage=stage,pid=p.pid,returncode=rc,log=str(log)),folder)
  if rc!=0:
   value=dict(time=now(),status='failed_stage',method=method,stage=stage,returncode=rc,evaluation_jobs=20,evaluation_status='blocked_by_training_failure',log=str(log));save(folder/'pipeline_status.json',value)
   fifo=os.environ.get('PAPER_TRAIN_ACK_FIFO')
   if fifo:
    fd=os.open(fifo,os.O_WRONLY|os.O_NONBLOCK);os.write(fd,(json.dumps(value)+'\n').encode());os.close(fd)
   return
 # Selection is frozen before invoking the evaluator. No metric threshold on G.
 summary=read(folder/'training_summary.json');assert summary['updates']==3600 and sha(folder/'checkpoint.pth')==summary['checkpoint_sha256']
 save(folder/'evaluation_model_frozen.json',dict(time=now(),method=method,checkpoint=str(folder/'checkpoint.pth'),sha256=summary['checkpoint_sha256'],selection='fixed final3600EMA',no_G_metric_selection=True))
 cmd=[PYTHON,'-E','-B','-u',str(OUT/'batch.py'),'run','--methods',method]+(['--resume'] if resume else [])
 with (folder/'evaluation_supervisor.log').open('a') as f:
  p=subprocess.Popen(cmd,cwd=ROOT,env={**env,'PAPER_STARTUP_FIFO':''},stdout=f,stderr=subprocess.STDOUT);append(OUT/'processes.jsonl',dict(time=now(),method=method,stage='evaluation20',pid=p.pid,command=cmd));record('trained_method_evaluation20_started',dict(method=method,pid=p.pid,command=cmd),folder);rc=p.wait()
 save(folder/'pipeline_status.json',dict(time=now(),status='pipeline_ended',method=method,evaluation_supervisor_returncode=rc))
def run(resume=False,methods=None):
 methods=methods or ['diffusion_policy','flow_policy']
 with (OUT/('.train_pipeline_'+('_'.join(methods))+'.lock')).open('a') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  start=dict(time=now(),pid=os.getpid(),ppid=os.getppid(),methods=methods,resume=resume)
  save(OUT/'training_actual_start.json',start);record('GNOME_training_pipeline_actual_start',start)
  fifo=os.environ.get('PAPER_TRAIN_ACK_FIFO')
  if fifo:
   fd=os.open(fifo,os.O_WRONLY|os.O_NONBLOCK);os.write(fd,(json.dumps(dict(stage='pipeline_actual_start',**start))+'\n').encode());os.close(fd)
  threads=[threading.Thread(target=child,args=(m,resume)) for m in start['methods']]
  for t in threads:t.start()
  for t in threads:t.join()
  record('paper_training_pipelines_ended',dict(time=now(),methods=start['methods']))
def launch(resume=False,methods=None):
 methods=methods or ['diffusion_policy','flow_policy']
 fifo=OUT/f'train_startup_{time.time_ns()}.fifo';os.mkfifo(fifo);fd=os.open(fifo,os.O_RDWR|os.O_NONBLOCK)
 cmd=['gnome-terminal','--window','--title=Paper DP and FlowPolicy official-core train then20loops','--working-directory='+str(ROOT),'--','bash',str(OUT/'launch_train.sh'),str(fifo),'--methods',','.join(methods)]+(['--resume'] if resume else [])
 done=subprocess.run(cmd,env={**os.environ,**DESKTOP},capture_output=True,text=True,timeout=20);receipt=dict(time=now(),command=cmd,returncode=done.returncode,stdout=done.stdout,stderr=done.stderr,events=[])
 if done.returncode==0:
  sel=selectors.DefaultSelector();sel.register(fd,selectors.EVENT_READ);deadline=time.monotonic()+600;buffer=''
  while time.monotonic()<deadline:
   if sel.select(min(20,max(0,deadline-time.monotonic()))):
    buffer+=os.read(fd,65536).decode()
    while '\n' in buffer:
     line,buffer=buffer.split('\n',1)
     if line:
      event=json.loads(line);receipt['events'].append(event);print('STARTUP_EVENT '+json.dumps(event),flush=True)
   acknowledged={e.get('method') for e in receipt['events'] if e.get('stage')=='first_optimizer_update' or e.get('status')=='failed_stage'}
   if acknowledged==set(methods):break
  sel.close()
 os.close(fd);save(OUT/f'gnome_training_receipt_{time.time_ns()}.json',receipt);record('GNOME_training_launch_receipt',receipt)
 assert done.returncode==0 and any(e.get('stage')=='pipeline_actual_start' for e in receipt['events']),'No actual GNOME training pipeline start; no background fallback'
 print(json.dumps(receipt,indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('mode',choices=['launch','run']);p.add_argument('--resume',action='store_true');p.add_argument('--methods',default='diffusion_policy,flow_policy');a=p.parse_args();(launch if a.mode=='launch' else run)(a.resume,a.methods.split(','))
