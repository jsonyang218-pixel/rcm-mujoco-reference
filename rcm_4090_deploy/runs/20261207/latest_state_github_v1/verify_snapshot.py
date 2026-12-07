"""Check publication bytes and formats without running project experiments."""

import argparse
import ast
import hashlib
import json
from pathlib import Path
import re


def verify(root):
    manifest = json.loads((root / "manifest.json").read_bytes())
    expected = {item["path"]: item for item in manifest["files"]}
    actual = {
        str(p.relative_to(root))
        for p in root.rglob("*")
        if p.is_file() and p.name != "manifest.json"
    }
    # Nested experiment manifests are ordinary evidence and must be checked too.
    actual.update(
        str(p.relative_to(root))
        for p in root.rglob("manifest.json")
        if p != root / "manifest.json"
    )
    assert set(expected) == actual, "Snapshot file set differs from manifest"
    counts = {"files": 0, "bytes": 0, "python": 0, "json": 0, "jsonl": 0}
    forbidden = {".pth", ".pt", ".ckpt", ".safetensors", ".npz", ".npy", ".pyc", ".pem", ".key"}
    secrets = [
        rb"-----BEGIN (?:OPENSSH|RSA|EC|DSA) PRIVATE KEY-----",
        rb"gh[pousr]_[A-Za-z0-9]{30,}",
        rb"github_pat_[A-Za-z0-9_]{30,}",
        rb"sk-[A-Za-z0-9_-]{30,}",
    ]
    for relative, item in sorted(expected.items()):
        path = root / relative
        assert not path.is_symlink() and path.suffix not in forbidden, relative
        assert path.name not in {"id_rsa", "id_ed25519", "auth.json", "credentials.json"}, relative
        assert not path.name.startswith(".env"), relative
        data = path.read_bytes()
        assert len(data) == item["bytes"], relative
        assert hashlib.sha256(data).hexdigest() == item["sha256"], relative
        assert not any(re.search(pattern, data) for pattern in secrets), relative
        if path.suffix == ".py":
            ast.parse(data, filename=relative)
            counts["python"] += 1
        elif path.suffix == ".json":
            json.loads(data)
            counts["json"] += 1
        elif path.suffix == ".jsonl":
            for line in data.splitlines():
                if line.strip():
                    json.loads(line)
            counts["jsonl"] += 1
        counts["files"] += 1
        counts["bytes"] += len(data)
    inventory = json.loads((root / "capture_inventory.json").read_bytes())
    for item in inventory["files"]:
        archived = expected[item["path"]]
        assert (item["bytes"], item["sha256"]) == (archived["bytes"], archived["sha256"]), item["path"]
    state = json.loads((root / "current_state.json").read_bytes())
    assert state["validation14"]["passed"] == 14
    assert state["generalization9"]["passed"] == 8
    assert state["failed_cases"][0]["id"] == "G06_s1926112701_surface_start0"
    return {"status": "passed", "counts": counts, "snapshot_at": inventory["snapshot_at"]}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot-dir", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(verify(args.snapshot_dir), ensure_ascii=False, indent=2))
