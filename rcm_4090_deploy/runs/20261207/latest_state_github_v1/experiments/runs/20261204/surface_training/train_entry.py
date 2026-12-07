"""Launch only the public qualified module using the explicit isolated overlay."""
from evidence import ROOT, OUT
import os,subprocess,sys

mode=sys.argv[1] if len(sys.argv)>1 else 'train'
assert mode in ('train','preflight')
env=os.environ.copy();env['PYTHONPATH']=os.pathsep.join([str(OUT/'implementation'),str(OUT),str(ROOT)])
dest=OUT/('guarded_training' if mode=='train' else 'public_preflight')
command=[sys.executable,'-u','-B','-m','scripts.research.train_terminal_policy_guarded',
    '--plan',str(OUT/'training_plan.json'),'--output-dir',str(dest),
    '--train' if mode=='train' else '--preflight-only']
# -m puts cwd ahead of PYTHONPATH. Start inside the explicit overlay, otherwise
# the unchanged production entry correctly rejects this new recipe.
os.chdir(OUT/'implementation');os.execve(sys.executable,command,env)
