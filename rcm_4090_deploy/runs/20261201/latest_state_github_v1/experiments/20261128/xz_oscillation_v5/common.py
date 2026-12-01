"""Durable audit helpers for the matched near-field surface evaluation."""
from __future__ import annotations

import fcntl
import hashlib
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
V3 = ROOT / "runs/20261127/dit_v3_generalization_v1"
RECOVERY = ROOT / "runs/20261127/dit_quantization_recovery_v3"
PAPER = ROOT / "runs/20261127/paper_baselines_v1"
NEAR_CHECKPOINT = RECOVERY / "candidate2/checkpoint.pth"
DP_CHECKPOINT = PAPER / "diffusion_policy/checkpoint.pth"
FLOW_CHECKPOINT = PAPER / "flow_policy/checkpoint.pth"
METHODS = ("dit", "diffusion_policy", "flow_policy")
JOB_COUNT = 20
CYCLES = 240
CONTROL_PERIOD_S = 0.05
INNER_STEPS = 25

RUNTIME = dict(
    CUDA_VISIBLE_DEVICES="0",
    CUDA_DEVICE_ORDER="PCI_BUS_ID",
    MUJOCO_GL="egl",
    MUJOCO_EGL_DEVICE_ID="0",
    RCM_DRIVER_VARIANT="g10",
    OMP_NUM_THREADS="1",
    OPENBLAS_NUM_THREADS="1",
    MKL_NUM_THREADS="1",
    PYTHONDONTWRITEBYTECODE="1",
    TORCH_DISABLE_NATIVE_JIT="1",
    MPLBACKEND="Agg",
)
DESKTOP = dict(
    DISPLAY=":1",
    XDG_RUNTIME_DIR="/run/user/1000",
    DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/1000/bus",
)


def now() -> str:
    return datetime.now().astimezone().isoformat()


def read(path) -> dict:
    return json.loads(Path(path).read_text())


def sha(path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def default(value):
    if hasattr(value, "tolist"):
        return value.tolist()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(type(value).__name__)


def _json(value, compact=False) -> str:
    if compact:
        return json.dumps(value, default=default, ensure_ascii=False, allow_nan=False)
    return json.dumps(value, default=default, ensure_ascii=False, allow_nan=False, indent=2)


def save(path, value) -> Path:
    path = Path(path)
    assert path.resolve().is_relative_to(OUT)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + f".{os.getpid()}.tmp")
    with temporary.open("w") as stream:
        stream.write(_json(value) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)
    return path


def dump_compact(path, value) -> Path:
    path = Path(path)
    assert path.resolve().is_relative_to(OUT)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + f".{os.getpid()}.tmp")
    with temporary.open("w") as stream:
        stream.write(_json(value, compact=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)
    return path


def append(path, value) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.write(_json(value, compact=True) + "\n")
        stream.flush()
        os.fsync(stream.fileno())


def record(stage: str, result, folder=None) -> dict:
    event_id = f"{time.time_ns()}-{os.getpid()}-{hashlib.sha256((stage + now()).encode()).hexdigest()[:16]}"
    row = dict(
        event_id=event_id,
        time=now(),
        experiment=OUT.name,
        stage=stage,
        result=result,
        command=sys.argv,
        output=str(OUT),
    )
    line = ("\n- " + _json(row, compact=True) + "\n").encode()
    receipt_rows = []
    paths = [OUT / "TEST_LOG.md", ROOT / "TEST_LOG.md"]
    if folder is not None:
        paths.append(Path(folder) / "TEST_LOG.md")
    for path in paths:
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("a+b") as stream:
            fcntl.flock(stream, fcntl.LOCK_EX)
            stream.seek(0, 2)
            offset = stream.tell()
            stream.write(line)
            stream.flush()
            os.fsync(stream.fileno())
            stream.seek(offset)
            assert stream.read(len(line)) == line
        receipt_rows.append(
            dict(
                event_id=event_id,
                path=str(path),
                offset=offset,
                bytes=len(line),
                exact_readback=True,
            )
        )
    append(OUT / "test_log_receipts.jsonl", dict(event_id=event_id, stage=stage, time=now(), receipts=receipt_rows))
    print(_json(row, compact=True), flush=True)
    return row


def proc_start_ticks(pid: int) -> str:
    return Path(f"/proc/{pid}/stat").read_text().split()[21]


def acquire_resource_slot(kind: str) -> None:
    pid = os.getpid()
    ticks = proc_start_ticks(pid)

    def alive(row):
        try:
            return proc_start_ticks(row["pid"]) == row["start_ticks"]
        except (FileNotFoundError, IndexError):
            return False

    lock_path = OUT / ".resource_admission.lock"
    slot_path = OUT / "resource_slots.json"
    while True:
        with lock_path.open("a") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            rows = read(slot_path)["active"] if slot_path.exists() else []
            rows = [row for row in rows if alive(row)]
            if any(row["pid"] == pid and row["start_ticks"] == ticks for row in rows):
                return
            if len(rows) < 9:
                new = dict(
                    pid=pid,
                    start_ticks=ticks,
                    kind=kind,
                    admitted_at=now(),
                )
                rows.append(new)
                save(slot_path, dict(time=now(), maximum=9, active=rows))
                append(
                    OUT / "resource_admission_history.jsonl",
                    dict(time=now(), admitted=new, active_count=len(rows)),
                )
                return
        time.sleep(0.5)

