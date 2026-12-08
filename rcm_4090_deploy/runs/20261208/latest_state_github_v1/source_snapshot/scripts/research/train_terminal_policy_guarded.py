"""Supported terminal replay training entry: label admission precedes GPU/model setup."""
from __future__ import annotations

import argparse
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import sys

from lerobot_training.label_integrity import LabelIntegrityError, ROOT, enforce, sha


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')


def record(out, stage, result):
    event = dict(time=datetime.now().astimezone().isoformat(), experiment='label_integrity',
                 stage=stage, command=sys.argv, result=result)
    raw = ('\n- ' + json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n').encode()
    for path in [ROOT / 'TEST_LOG.md', Path(out) / 'TEST_LOG.md']:
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('a+b') as stream:
            fcntl.flock(stream, fcntl.LOCK_EX)
            stream.seek(0, 2)
            offset = stream.tell()
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        with path.open('rb') as stream:
            stream.seek(offset)
            if stream.read(len(raw)) != raw:
                raise RuntimeError('TEST_LOG append readback failed')
    print(json.dumps(event, ensure_ascii=False), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', required=True, type=Path)
    parser.add_argument('--output-dir', required=True, type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--preflight-only', action='store_true')
    mode.add_argument('--train', action='store_true')
    args = parser.parse_args(argv)
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    try:
        plan = json.loads(args.plan.read_text())
        # No policy import, CUDA setup, optimizer or training contract before this call.
        bundles, receipt = enforce(plan)
    except LabelIntegrityError as exc:
        write(out / 'label_admission.json', exc.report)
        record(out, 'training_entry_rejected', dict(report=str(out/'label_admission.json'),
               errors=exc.report['errors'], optimizer_steps=0, model_initialized=False,
               conflict_pairs=exc.report.get('conflict_pairs', 0)))
        return 2
    except Exception as exc:
        receipt = dict(status='rejected', errors=[repr(exc)], optimizer_steps=0, model_initialized=False)
        write(out / 'label_admission.json', receipt)
        record(out, 'training_entry_read_failure', receipt)
        return 2
    receipt.update(plan_sha256=sha(args.plan), preflight_only=not args.train)
    write(out / 'label_admission.json', receipt)
    record(out, 'training_entry_admitted', dict(report=str(out/'label_admission.json'),
           optimizer_steps=0, model_initialized=False, preflight_only=not args.train))
    if not args.train:
        return 0
    # Engineering fixtures can demonstrate admission, never train a real policy.
    if plan.get('purpose') != 'physical_training' or any(
            b['manifest'].get('purpose') != 'physical_training' for b in bundles.values()):
        record(out, 'training_execution_rejected', dict(reason='not certified physical training sources', optimizer_steps=0))
        return 2
    # Importing this module is deliberately downstream of the enforced label gate.
    from scripts.research.terminal_policy_recipe import train
    train(bundles, plan, out)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
