"""Evaluate learned checkpoints at identical recorded near-field forks."""
import os,sys,importlib.util,argparse
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2'
sys.path[:0]=[str(OUT),str(BASE),str(ROOT)]
import common
os.environ.update(common.RUNTIME)
p=argparse.ArgumentParser();p.add_argument('--arm',choices=['original_data','mixed_data'],required=True);p.add_argument('--job',required=True);a=p.parse_args()
common.OUT=OUT/('eval_expand_'+a.arm)
spec=importlib.util.spec_from_file_location('matched_evaluation',BASE/'evaluate.py');ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev);ev.OUT=common.OUT;ev.NEAR_CHECKPOINT=OUT/('trained_'+a.arm)/'checkpoint.pth'
ev.run_episode('dit',a.job)
