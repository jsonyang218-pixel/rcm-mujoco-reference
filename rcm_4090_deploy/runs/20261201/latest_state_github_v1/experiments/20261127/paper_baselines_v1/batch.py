"""GNOME supervisor: measured memory, bounded children, durable resumable outcomes."""
import sys,os,time,subprocess,signal,fcntl,selectors,traceback,argparse
from common import *
PYTHON=str(ROOT/'.venv/bin/python')
def proc_receipt(p,cmd,kind):
 return dict(time=now(),pid=p.pid,command=cmd,kind=kind,start_ticks=Path(f'/proc/{p.pid}/stat').read_text().split()[21],boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip())
def state(**v):save(OUT/'task_status.json',dict(time=now(),pid=os.getpid(),**v))
def run(methods,resume=False):
 with (OUT/('.batch_'+('_'.join(methods))+'.lock')).open('a') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  start=dict(time=now(),pid=os.getpid(),ppid=os.getppid(),methods=methods,resume=resume)
  save(OUT/('actual_start_'+('_'.join(methods))+'.json'),start)
  fifo=os.environ.get('PAPER_STARTUP_FIFO')
  if fifo:
   fd=os.open(fifo,os.O_WRONLY|os.O_NONBLOCK);os.write(fd,(json.dumps(start)+'\n').encode());os.close(fd)
  record('GNOME_batch_actual_start',start)
  env={**os.environ,**RUNTIME};jobs=read(OUT/'frozen_plan.json')['jobs'];peaks=[];blocked=[]
  for m in methods:
   folder=OUT/m;folder.mkdir(exist_ok=True)
   record('memory_probe_start',dict(method=m,cycles=80,scope='interface and stable memory; not included as extra target results'),folder)
   cmd=[PYTHON,'-E','-B','-u',str(OUT/'evaluate.py'),'--method',m,'--job',jobs[0]['id'],'--probe']+(['--resume'] if resume else [])
   with (folder/'memory_probe.log').open('a') as f:
    p=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);append(OUT/'processes.jsonl',proc_receipt(p,cmd,'memory_probe'))
    try:rc=p.wait(timeout=1800)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);rc=p.wait(timeout=60)
   result=folder/'probes'/jobs[0]['id']/'summary.json'
   if rc==0 and result.exists():
    s=read(result);peaks.append(dict(method=m,rss_bytes=s['rss_max_kib']*1024,cuda_reserved_bytes=s['cuda_peak_reserved_bytes']));record('memory_probe_passed',s,folder)
   else:blocked.append(m);record('memory_probe_failed',dict(method=m,returncode=rc,log=str(folder/'memory_probe.log'),denominator=20),folder)
  methods=[m for m in methods if m not in blocked]
  rss=max([x['rss_bytes'] for x in peaks]+[2*1024**3]);gpu=max([x['cuda_reserved_bytes'] for x in peaks]+[2*1024**3])
  # Reserve headroom for one training process; measured RSS includes native/EGL buffers.
  avail=int(next(s.split()[1] for s in Path('/proc/meminfo').read_text().splitlines() if s.startswith('MemAvailable:')))*1024
  capacity=max(1,min(10,12,int(max(0,avail-10*1024**3)/(rss*1.35)),int(30*1024**3/(gpu*1.25))))
  save(OUT/'memory_admission.json',dict(time=now(),measurements=peaks,available_host_bytes=avail,host_reserve_bytes=10*1024**3,gpu_reserve_bytes=18*1024**3,headroom_factor=1.35,concurrency=capacity,global_max=12,scope='40 existing-model baseline jobs; max10 to reserve one training and controller slot'))
  record('memory_admission_frozen',read(OUT/'memory_admission.json'))
  queue=[]
  for j in jobs:
   for m in methods:
    result=OUT/m/'tasks'/j['id']/'summary.json'
    if not (result.exists() and read(result)['status']=='completed'):queue.append((m,j))
  active=[];done=[]
  try:
   while queue or active:
    while queue and len(active)<capacity:
     m,j=queue.pop(0);log=OUT/m/'logs'/f'{j["id"]}_{time.time_ns()}.log';log.parent.mkdir(exist_ok=True);f=log.open('x')
     cmd=[PYTHON,'-E','-B','-u',str(OUT/'evaluate.py'),'--method',m,'--job',j['id']]+(['--resume'] if resume else [])
     p=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);receipt=proc_receipt(p,cmd,'episode');append(OUT/'processes.jsonl',receipt);active.append((m,j,p,f,time.monotonic()));record('episode_process_started',receipt,OUT/m)
    for item in active[:]:
     m,j,p,f,t=item;rc=p.poll()
     if rc is None and time.monotonic()-t>14400:os.killpg(p.pid,signal.SIGTERM);rc=p.wait(60)
     if rc is not None:f.close();active.remove(item);done.append(dict(method=m,job=j['id'],returncode=rc));record('episode_process_exit',done[-1],OUT/m)
    state(stage='baseline_evaluation',methods=methods,blocked_methods=blocked,active=[dict(method=m,job=j['id'],pid=p.pid) for m,j,p,f,t in active],pending=len(queue),exit_receipts=len(done),concurrency=capacity)
    time.sleep(2)
  finally:
   for m,j,p,f,t in active:
    if p.poll() is None:os.killpg(p.pid,signal.SIGTERM)
    p.wait(60);f.close()
   subprocess.run([PYTHON,'-E','-B',str(OUT/'summarize.py')],cwd=ROOT,env=env,check=False)
   state(stage='batch_ended',methods=methods,blocked_methods=blocked,exit_receipts=done)
def launch(methods,resume=False):
 tag='_'.join(methods);fifo=OUT/('startup_'+tag+f'_{time.time_ns()}.fifo');os.mkfifo(fifo);fd=os.open(fifo,os.O_RDWR|os.O_NONBLOCK)
 cmd=['gnome-terminal','--window','--title=Paper baselines '+tag,'--working-directory='+str(ROOT),'--','bash',str(OUT/'launch.sh'),','.join(methods),str(fifo)]+(['--resume'] if resume else [])
 save(OUT/('gnome_request_'+tag+f'_{time.time_ns()}.json'),dict(time=now(),command=cmd))
 done=subprocess.run(cmd,capture_output=True,text=True,env={**os.environ,**DESKTOP},timeout=20)
 receipt=dict(time=now(),command=cmd,returncode=done.returncode,stdout=done.stdout,stderr=done.stderr)
 if done.returncode==0:
  sel=selectors.DefaultSelector();sel.register(fd,selectors.EVENT_READ);ready=sel.select(25);message=os.read(fd,65536).decode() if ready else '';sel.close();receipt['actual_start']=json.loads(message.splitlines()[0]) if message else None
 os.close(fd);save(OUT/('gnome_receipt_'+tag+f'_{time.time_ns()}.json'),receipt);record('GNOME_launch_receipt',receipt);assert done.returncode==0 and receipt.get('actual_start'),'No GNOME actual-start acknowledgement; no background fallback'
 print(json.dumps(receipt,indent=2))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('mode',choices=['launch','run']);p.add_argument('--methods',default='raw_v5,geometry');p.add_argument('--resume',action='store_true');a=p.parse_args();(launch if a.mode=='launch' else run)(a.methods.split(','),a.resume)
