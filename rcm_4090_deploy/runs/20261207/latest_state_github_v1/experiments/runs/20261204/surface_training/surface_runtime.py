"""Explicit new-label checkpoint/runtime identity; always restore20um after installer."""
import json, sys
from pathlib import Path
from surface_admission import BASE_SHA, RECIPE, sha, digest


def load(plan, checkpoint=None):
    from evidence import ROOT
    import torch
    from scripts.research.terminal_oct_contract import install20,assert_model20
    baseline=json.loads(Path(plan['baseline_plan']['path']).read_text())
    if sha(plan['baseline_plan']['path'])!=plan['baseline_plan']['sha256']:raise ValueError('Baseline plan changed')
    path=Path(checkpoint) if checkpoint else Path(plan['initial_checkpoint'])
    cp=torch.load(path,map_location='cpu',mmap=True,weights_only=False)
    if checkpoint:
        if (cp.get('surface_training_plan_sha256')!=digest(plan) or cp.get('surface_contract')!=plan['surface_contract']
            or cp.get('normalization_contract')!=dict(schema='surface-OCT20-checkpoint/v1',configuration=plan['normalization'],recipe=RECIPE)
            or cp.get('actual_updates')!=1200):raise ValueError('New model/config/label/execution identity mismatch')
    elif sha(path)!=BASE_SHA:raise ValueError('Wrong initial model')
    sys.path.insert(0,str(ROOT/'runs/20261201/policy_terminal_braking_v5/implementation'))
    import common_v5 as original
    e=original.policy(path);install20(e.model,baseline);assert_model20(e.model)
    for k,t in e.model.state_dict().items():
        if not torch.equal(t.detach().cpu(),cp['model'][k]):raise ValueError('Loaded tensor mismatch:'+k)
    action=e.get_action
    def checked(*args,**kwargs):assert_model20(e.model);return action(*args,**kwargs)
    e.get_action=checked
    return e
