"""Phase-owned outputs and independently reopened project/phase test logs."""
from pathlib import Path
import datetime, fcntl, hashlib, json, os

ROOT = Path('/home/him1/mujoco_bc/rcm_4090_deploy')
OUT = Path(__file__).resolve().parent


def default(x):
    if hasattr(x, 'tolist'):
        return x.tolist()
    raise TypeError(type(x).__name__)


def save(name, value):
    path = OUT / name
    assert path.resolve().is_relative_to(OUT)
    path.parent.mkdir(exist_ok=True, parents=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False, default=default))
    os.replace(tmp, path)


def sha(path):
    with Path(path).open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def log(stage, result):
    event = dict(time=datetime.datetime.now().astimezone().isoformat(),
                 experiment='surface_contact_implementation_zero_training', stage=stage, result=result)
    line = ('\n- ' + json.dumps(event, ensure_ascii=False, allow_nan=False, default=default) + '\n').encode()
    receipts = []
    for path in (ROOT / 'TEST_LOG.md', OUT / 'TEST_LOG.md'):
        with path.open('a+b', buffering=0) as f:
            fcntl.flock(f, fcntl.LOCK_EX)
            f.seek(0, 2)
            offset = f.tell()
            assert f.write(line) == len(line)
            os.fsync(f.fileno())
        with path.open('rb') as f:
            f.seek(offset)
            assert f.read(len(line)) == line
        receipts.append(dict(path=str(path), offset=offset, bytes=len(line), sha256=hashlib.sha256(line).hexdigest()))
    with (OUT / 'log_readback.jsonl').open('a') as f:
        f.write(json.dumps(dict(stage=stage, receipts=receipts)) + '\n')
    print(json.dumps(event, ensure_ascii=False, default=default), flush=True)
