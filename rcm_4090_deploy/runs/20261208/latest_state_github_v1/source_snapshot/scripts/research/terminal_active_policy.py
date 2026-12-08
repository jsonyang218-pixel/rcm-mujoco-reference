"""Authoritative research baseline, never infer a checkpoint/scale from filenames."""
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
ACTIVE=ROOT/'configs/research/terminal_precision_active.json'


def resolve(manifest_path=ACTIVE):
    from lerobot_training.label_integrity import sha
    from scripts.research.terminal_oct_contract import validate_normalization,OCT20_RECIPE
    active=json.loads(Path(manifest_path).read_text())
    if active.get('schema')!='terminal-active-research-baseline/v1' or active.get('normalization_um')!=20:
        raise ValueError('The adopted research baseline must explicitly identify20um')
    if active.get('scope')!='research-baseline' or active.get('checkpoint_step')!=1200:
        raise ValueError('Unknown baseline scope/checkpoint contract')
    if active.get('runtime')!='scripts.research.terminal_oct_runtime.load':
        raise ValueError('Unregistered active inference entry')
    if active.get('entrypoint_sha256')!=sha(__file__):raise ValueError('Active loader source drift')
    for name in ['plan','configuration','checkpoint']:
        ref=active[name]
        if set(ref)!={'path','sha256'} or sha(ref['path'])!=ref['sha256']:
            raise ValueError('Active baseline identity mismatch: '+name)
    plan=json.loads(Path(active['plan']['path']).read_text())
    if plan['recipe']!=OCT20_RECIPE or plan['normalization']!=active['configuration']:
        raise ValueError('Active plan/configuration mismatch')
    validate_normalization(plan)
    return active,plan


def load(manifest_path=ACTIVE):
    from scripts.research.terminal_oct_runtime import load as load20
    active,plan=resolve(manifest_path)
    return load20(Path(active['checkpoint']['path']),plan)
