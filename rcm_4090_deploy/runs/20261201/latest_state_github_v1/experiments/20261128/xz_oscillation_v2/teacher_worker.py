"""Execute unchanged teacher/collector; only fresh training-side starts and horizon differ."""
import os,sys,time,json,traceback,importlib.util
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];OLD=ROOT/'runs/20261127/dit_quantization_recovery_v3'
sys.path[:0]=[str(OUT),str(OLD),str(ROOT)]
from common import *
os.environ.update(RUNTIME)
spec=next(s for s in read(OUT/'experiment_card.json')['teacher_specs'] if s['id']==sys.argv[1])
module_spec=importlib.util.spec_from_file_location('unchanged_collector',OLD/'collection_helper.py')
m=importlib.util.module_from_spec(module_spec);module_spec.loader.exec_module(m)
def compatible_save(path,value,update=False):return save(path,value)
m.__dict__.update(OUT=OUT,os=os,time=time,json=json,traceback=traceback,save=compatible_save,read=read,sha=sha,append=append,record=record,now=now,default=default)
m.campaign_collect(spec)
