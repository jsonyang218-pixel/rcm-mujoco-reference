"""Durable task-local records and inherited candidate identity verification."""
import importlib.util
import sys
from pathlib import Path
OUT = Path(__file__).resolve().parent
G = OUT.parent
ROOT = G.parents[2]
V1 = G/'contact_hold_v1'
FINE = G/'fine_interface_contact_v1'
SHORT = G/'short_apex_v1'
HEAD = G/'local_response_head_v1'
spec = importlib.util.spec_from_file_location('_velocity_io', FINE/'io_contact.py')
io = importlib.util.module_from_spec(spec)
spec.loader.exec_module(io)
io.OUT = OUT
read, sha, save, write, append, log, check, environment, modules = (
    getattr(io, k) for k in ('read','sha','save','write','append','log','check','environment','modules'))
for path in (ROOT, FINE, SHORT, V1):
    sys.path.insert(0, str(path))
sys.path.insert(0, str(OUT))
environment()

def verify():
    p = read(OUT/'PROTOCOL.json')
    assert sha(OUT/'PROTOCOL.json') == (OUT/'PROTOCOL.sha256').read_text().strip()
    assert sha(OUT/'source_lock.json') == p['source_lock_sha256']
    effective = read(OUT/'source_lock.json')
    for amendment_path in sorted(OUT.glob('CODE_AMENDMENT_*.json')):
        assert sha(amendment_path)==amendment_path.with_suffix('.sha256').read_text().strip()
        amendment=read(amendment_path)
        for path, change in amendment['source_changes'].items():
            assert Path(path).parent==OUT and Path(path).suffix=='.py'
            assert effective[path]==change['before']
            effective[path]=change['after']
    for path, digest in {**p['pins'], **effective, **p['original_v1_artifacts']}.items():
        if sha(path) != digest:
            raise ValueError('Frozen identity changed: '+path)
    original = read(V1/'PROTOCOL.json')
    for key in original:
        if key=='pins':
            assert all(p['pins'][path]==digest for path,digest in original['pins'].items())
        else:
            assert p[key] == original[key], key
    plan = read(p['original_evaluation_plan'])
    assert p['cases'] == plan['cases']
    return p

def stage(name, detail, completed=None, achieved=False):
    save(OUT/'STATUS.json',dict(stage=name,detail=detail,goal_achieved=achieved))
