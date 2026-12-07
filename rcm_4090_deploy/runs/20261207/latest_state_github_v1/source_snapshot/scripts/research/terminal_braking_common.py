"""Isolated terminal-data experiment: durable records and read-only admission."""
from __future__ import annotations

import fcntl
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
from datetime import datetime

ROOT = Path(__file__).resolve().parents[2]
V5 = ROOT / 'runs/20261128/xz_oscillation_v5'
OLD = ROOT / 'runs/20261127/dit_quantization_recovery_v3'
HOST = ROOT / 'runs/20261201/policy_braking_host_v2'
KEYS = ('observation.image', 'observation.state', 'observation.oct',
        'observation.velocity', 'observation.previous_action')
RUNTIME = dict(CUDA_VISIBLE_DEVICES='0', CUDA_DEVICE_ORDER='PCI_BUS_ID',
               MUJOCO_GL='egl', MUJOCO_EGL_DEVICE_ID='0', RCM_DRIVER_VARIANT='g10',
               OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1',
               PYTHONDONTWRITEBYTECODE='1', MPLBACKEND='Agg')

def read(path):
    return json.loads(Path(path).read_text())

def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()

def default(value):
    if hasattr(value, 'tolist'):
        return value.tolist()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(type(value).__name__)

def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as f:
        json.dump(value, f, indent=2, ensure_ascii=False, allow_nan=False, default=default)
        f.write('\n')
        f.flush()
        os.fsync(f.fileno())
    return path

def record(out, stage, result):
    out = Path(out).resolve()
    event = dict(time=datetime.now().astimezone().isoformat(), stage=stage,
                 experiment='terminal_braking_v3', command=sys.argv, output=str(out),
                 result=result)
    line = ('\n- ' + json.dumps(event, ensure_ascii=False, allow_nan=False, default=default) + '\n').encode()
    receipts = []
    for p in (ROOT / 'TEST_LOG.md', out / 'TEST_LOG.md'):
        p.parent.mkdir(parents=True, exist_ok=True)
        with p.open('a+b') as f:
            fcntl.flock(f, fcntl.LOCK_EX)
            f.seek(0, 2)
            offset = f.tell()
            f.write(line)
            f.flush()
            os.fsync(f.fileno())
            f.seek(offset)
            assert f.read(len(line)) == line, 'TEST_LOG readback failed'
        receipts.append(dict(path=str(p), offset=offset, bytes=len(line), sha256=hashlib.sha256(line).hexdigest()))
    with (out / 'log_readback.jsonl').open('a') as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        f.write(json.dumps(dict(stage=stage, receipts=receipts)) + '\n')
        f.flush()
        os.fsync(f.fileno())
    print(json.dumps(dict(stage=stage, result=result), ensure_ascii=False, default=default), flush=True)
    return event

def verify_logs(out):
    receipts = [json.loads(s) for s in (Path(out) / 'log_readback.jsonl').read_text().splitlines()]
    count = 0
    for row in receipts:
        for r in row['receipts']:
            with Path(r['path']).open('rb') as f:
                f.seek(r['offset'])
                assert hashlib.sha256(f.read(r['bytes'])).hexdigest() == r['sha256']
            count += 1
    return dict(events=len(receipts), copies=count, exact_readback=True)

def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module

def resources():
    result = dict(time=datetime.now().astimezone().isoformat(), load_average=os.getloadavg(),
                  process_visibility='current namespace; no signals or process changes')
    commands = dict(gpu=['nvidia-smi', '--query-gpu=name,memory.used', '--format=csv,noheader,nounits'],
                    compute=['nvidia-smi', '--query-compute-apps=pid,process_name,used_gpu_memory', '--format=csv,noheader'],
                    reproduction=['/home/him1/ccfa_state_prior_rcm_20261128/reproctl', 'status', '--json'],
                    processes=['ps', '-eo', 'pid,ppid,pcpu,pmem,etime,comm'])
    for name, command in commands.items():
        try:
            p = subprocess.run(command, text=True, capture_output=True, timeout=20)
            result[name] = dict(returncode=p.returncode, stdout=p.stdout, stderr=p.stderr)
        except Exception as e:
            result[name] = dict(error=repr(e))
    try:
        repro = json.loads(result['reproduction']['stdout'])
        active = [x['id'] for x in repro['queue'] if x['state'] == 'running' or
                  (x['state'] == 'pending' and x.get('dependency_state') == 'ready')]
        result['reproduction_active_or_ready'] = active
        result['disk_reserve_ok'] = repro['disk']['reserve_ok']
        result['reproduction_clear'] = not active and result['disk_reserve_ok']
    except Exception as e:
        result.update(reproduction_clear=False, reproduction_error=repr(e))
    import torch
    result['torch_cuda_available'] = torch.cuda.is_available()
    result['admitted'] = bool(result['reproduction_clear'] and result['torch_cuda_available'] and
        result['gpu'].get('returncode') == 0 and '4090' in result['gpu']['stdout'] and
        float(result['gpu']['stdout'].strip().split(',')[1]) < 4096 and
        result['compute'].get('returncode') == 0 and not result['compute']['stdout'].strip() and
        result['load_average'][0] <= max(4, (os.cpu_count() or 1) / 2))
    return result
