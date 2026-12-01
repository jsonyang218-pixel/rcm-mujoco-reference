"""Task-local durable audit primitives; never modifies historical artifacts."""
import json,os,hashlib,fcntl,sys
from pathlib import Path
from datetime import datetime
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[2]
def now():return datetime.now().astimezone().isoformat()
def default(v):
 if hasattr(v,'tolist'):return v.tolist()
 if isinstance(v,Path):return str(v)
 raise TypeError(str(type(v)))
def read(p):return json.loads(Path(p).read_text())
def sha(p):
 h=hashlib.sha256()
 with Path(p).open('rb') as f:
  for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
 return h.hexdigest()
def save(p,v):
 p=Path(p);assert p.resolve().is_relative_to(OUT)
 p.parent.mkdir(parents=True,exist_ok=True);tmp=p.with_suffix(p.suffix+f'.{os.getpid()}.tmp')
 with tmp.open('w') as f:json.dump(v,f,default=default,ensure_ascii=False,allow_nan=False,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
 tmp.replace(p)
def append(p,v):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('a') as f:
  fcntl.flock(f,fcntl.LOCK_EX);f.write(json.dumps(v,default=default,ensure_ascii=False,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
def record(stage,result,folder=None):
 row=dict(time=now(),experiment='paper_baselines_v1',stage=stage,result=result,command=sys.argv,output=str(OUT))
 line=('\n- '+json.dumps(row,default=default,ensure_ascii=False,allow_nan=False)+'\n').encode();receipts=[]
 paths=[OUT/'TEST_LOG.md',ROOT/'TEST_LOG.md']
 if folder is not None:paths.append(Path(folder)/'TEST_LOG.md')
 for p in paths:
  p.parent.mkdir(parents=True,exist_ok=True)
  with p.open('a+b') as f:
   fcntl.flock(f,fcntl.LOCK_EX);f.seek(0,2);offset=f.tell();f.write(line);f.flush();os.fsync(f.fileno());f.seek(offset);assert f.read(len(line))==line
  receipts.append(dict(path=str(p),offset=offset,bytes=len(line),exact_readback=True))
 append(OUT/'test_log_receipts.jsonl',dict(stage=stage,time=now(),receipts=receipts));print(json.dumps(row,default=default,ensure_ascii=False),flush=True)
RUNTIME=dict(CUDA_VISIBLE_DEVICES='0',CUDA_DEVICE_ORDER='PCI_BUS_ID',MUJOCO_GL='egl',MUJOCO_EGL_DEVICE_ID='0',RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',TORCH_DISABLE_NATIVE_JIT='1',MPLBACKEND='Agg')
DESKTOP=dict(DISPLAY=':1',XDG_RUNTIME_DIR='/run/user/1000',DBUS_SESSION_BUS_ADDRESS='unix:path=/run/user/1000/bus')
