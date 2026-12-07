from pathlib import Path
import datetime
import json
import os
import sys
import hashlib

ROOT = Path('/home/him1/mujoco_bc/rcm_4090_deploy')
TASK = ROOT / 'runs/20261202/terminal_stability_repair'
OUT = Path(__file__).resolve().parent
PRIOR = TASK / 'precision_consistent_targets'
V7 = ROOT / 'runs/20261201/policy_terminal_braking_v7'
DEADLINE = datetime.datetime.fromisoformat('2026-12-03T22:52:08.988116+08:00')
sys.path.insert(0, str(ROOT))


def read(path):
    return json.loads(Path(path).read_text())


def save(name, value):
    path = OUT / name
    assert path.resolve().is_relative_to(OUT)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2,
                                   allow_nan=False, default=lambda x: x.tolist() if hasattr(x, 'tolist') else str(x)) + '\n')
    os.replace(temporary, path)


def log(stage, result):
    from scripts.research.train_terminal_policy_guarded import record
    record(OUT, stage, result)


def available_kib():
    return int(next(line.split()[1] for line in Path('/proc/meminfo').read_text().splitlines()
                    if line.startswith('MemAvailable:')))


def training_result_path():
    pointer = OUT / 'active_training_run.json'
    if pointer.exists():
        return Path(read(pointer)['result_path'])
    return OUT / 'guarded_training/training/result.json'


def probe_result_path():
    return OUT / 'E41_probes/result.json'


def verify_parents():
    from lerobot_training.label_integrity import sha
    for path,expected in read(OUT/'contract.json')['sources'].items():
        assert sha(path)==expected,path
