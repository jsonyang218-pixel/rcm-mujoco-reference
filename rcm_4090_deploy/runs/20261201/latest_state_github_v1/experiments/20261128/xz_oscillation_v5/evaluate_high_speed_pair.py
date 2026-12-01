"""Evaluate a learned surface-data or control model on shared recorded forks."""
import os,sys,importlib.util,argparse
from pathlib import Path
P=Path(__file__).resolve().parent;ROOT=P.parents[2];BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2';sys.path[:0]=[str(P),str(BASE),str(ROOT)]
import common
os.environ.update(common.RUNTIME)
p=argparse.ArgumentParser();p.add_argument('--arm',choices=['original_data','surface_data'],required=True);p.add_argument('--job',required=True);a=p.parse_args();common.OUT=P/('eval_high_speed_'+a.arm)
spec=importlib.util.spec_from_file_location('surface_matched_eval',BASE/'evaluate.py');ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev);ev.OUT=common.OUT;ev.NEAR_CHECKPOINT=P/('high_speed_train_'+a.arm)/'checkpoint.pth';ev.run_episode('dit',a.job)
