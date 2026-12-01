"""Call the unchanged matched-start evaluator with the selected learned policy."""
import os,sys,importlib.util,argparse
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[2];BASE=ROOT/'runs/20261128/nearfield_matched_surface_v2'
sys.path[:0]=[str(OUT),str(BASE),str(ROOT)]
import common
os.environ.update(common.RUNTIME)
p=argparse.ArgumentParser();p.add_argument('--arm',choices=['baseline','candidate'],required=True);p.add_argument('--job',required=True);a=p.parse_args()
common.OUT=OUT/a.arm
spec=importlib.util.spec_from_file_location('matched_evaluation',BASE/'evaluate.py');ev=importlib.util.module_from_spec(spec);spec.loader.exec_module(ev);ev.OUT=common.OUT
if a.arm=='candidate':
 ev.NEAR_CHECKPOINT=OUT/'trained/checkpoint.pth'
 original=ev.make_policy
 def make(method,seed):
  evaluator,agent=original(method,seed)
  from candidate_policy import install
  install(evaluator.model)
  return evaluator,agent
 ev.make_policy=make
 prime=ev.prime_policy
 def prime_candidate(*args):
  result=prime(*args);result['policy_inputs']='two signed optical OCT observations, previous accepted action; velocity masked inside trained conditioner; original RGB/state masks retained'
  result['velocity_branch_masked']=True
  return result
 ev.prime_policy=prime_candidate
result=ev.run_episode('dit',a.job)
