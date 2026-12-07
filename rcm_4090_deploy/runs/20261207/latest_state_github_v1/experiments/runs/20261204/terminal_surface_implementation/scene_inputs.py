"""CPU scene construction and lossless existing-state replay, never import a policy."""
import builtins, os, sys, json
import numpy as np
from evidence import ROOT

os.environ.update(CUDA_VISIBLE_DEVICES='', RCM_DRIVER_VARIANT='g10')
_import = builtins.__import__


def no_torch(name, *args, **kwargs):
    if name == 'torch' or name.startswith('torch.'):
        raise RuntimeError('No model, optimizer or checkpoint import in this phase')
    return _import(name, *args, **kwargs)


builtins.__import__ = no_torch
sys.path.insert(0, str(ROOT / 'runs/20261201/policy_terminal_braking_v7'))
import cpu_scene_v7 as cpu


def existing_row(index):
    folder = ROOT / 'runs/20261204/oct20_preserve100/endpoint_contract_audit'
    row = json.loads((folder / ('rows/%02d.json' % index)).read_text())
    scene = cpu.engine.RCMSceneV9()
    scene.set_target_world(row['world_target_mm'])
    scene.enable_motor_execution()
    # JSON evidence loses tuples and ndarray types; load the hash-verified,
    # original binary snapshot rather than coercing a diagnostic JSON copy.
    snapshot = cpu.snapshot_api.load_snapshot(row['selection']['observation'])
    cpu.snapshot_api.restore_state(scene, snapshot)
    return scene, np.asarray(row['world_target_mm']), row['selection']['id']


def terminal_case(case):
    gold = ROOT / 'runs/20261202/terminal_stability_repair/precision_oct20/validation14_20261203'
    spec = next(x for x in json.loads((gold / 'evaluation_plan.json').read_text())['cases'] if x['id'] == case)
    observations = [json.loads(s) for s in (Path(spec['folder']) / 'observations.jsonl').read_text().splitlines()]
    world = np.asarray(json.loads((Path(spec['folder']) / 'spec.json').read_text())['world_mm'])
    scene = cpu.engine.RCMSceneV9()
    scene.set_target_world(world)
    scene.enable_motor_execution()
    cpu.snapshot_api.restore_state(scene, cpu.snapshot_api.load_snapshot(observations[spec['index']]))
    rows = json.loads((gold / 'closed_loop/oct20/E41_probes' / case / 'cycles.json').read_text())
    for row in rows:
        motion, _, _ = cpu.preview(scene, row['raw'])
        for key in ('handles_ABCE', 'quantized_target_robot_ABCE', 'actual_before_robot_ABCE', 'actual_after_robot_ABCE'):
            assert motion.record[key] == row['motor'][key], (case, key)
        scene.apply_prepared_motor(motion)
    return scene, world, case


from pathlib import Path
