from pathlib import Path
import hashlib,json,numpy as np
def j(p):return json.loads(p.read_text())
def l(p):return [json.loads(x) for x in p.read_text().splitlines()]
a={}
for c in sorted(Path("fresh_trajectory_v1").glob("*/contract.json")):
 m=j(c); p=c.parent/"evaluation"/m["case"]
 assert m["checkpoint_sha256"]==hashlib.sha256(Path("train_trajectory_v1/final.pth").read_bytes()).hexdigest()
 o=j(p/"outcome.json");n=l(p/"native.jsonl");f=l(p/"fork_inputs.jsonl");w=l(p/"commands.jsonl")
 assert np.array_equal([r["action"] for r in w],[r["action"] for r in f])
 x=np.array([r["world_mm"] for r in n],dtype=np.float64)
 e=np.linalg.norm(x-np.array(m["goal_world_mm"],dtype=np.float64),axis=1)
 nerr=np.array([r["point_to_tip_reference_um"] for r in n])
 assert np.max(abs(e*1000-nerr))<1e-7
 v=np.array([r["realized_native_velocity_deg_deg_mm_per_s"] for r in n]);ok=o["status"]=="completed"
 if ok: assert len(n)==4000 and len(w)==160 and all(r["gate_pass"] for r in n)
 elif not any(s in o.get("error","") for s in ("outward-retina gate","reentry gate","nominal")):raise RuntimeError(o)
 a[m["case"]]=dict(target=m["target"],regime=m["regime"],status=o["status"],reason=o.get("error"),substeps=len(n),endpoint_um=float(e[-1]*1000) if ok else None,abort_last_um=float(e[-1]*1000) if not ok else None,tail_max_um=float(e[-1000:].max()*1000) if ok else None,tail_stationary=(bool((v[-1000:]==0).all()) if ok else False),strict_pass=ok and bool((v[-1000:]==0).all()) and bool((e[-1000:]<.00035).all()),exact_zero_2s=ok and bool((e[-1000:]==0).all()) and bool((v[-1000:]==0).all()),p95_model_ms=float(np.percentile([r["inference_ms"] for r in f[1:]],95)) if len(f)>1 else None)
assert len(a)==12
with Path("fresh_trajectory_v1_audit.json").open("x") as f:json.dump(a,f,indent=2)
print(json.dumps(a))
