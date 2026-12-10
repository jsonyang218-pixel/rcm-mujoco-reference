"""One guarded, same-snapshot development diagnostic, never used for training."""
from pathlib import Path
import hashlib,json,os,sys,types
import numpy as np
import torch

D=Path('/workspace/rcm_4090_deploy/runs/20261209/dot_near_dit_zero_v1/direct_midnight')
DEST=Path(__file__).resolve().parent
R=D.parents[3]
OLD=R/"runs/20261208/zero_error_goal/contact_hold_velocity_v2"
ARM,INDEX=sys.argv[1],int(sys.argv[2]) if sys.argv[2]!="list" else -1
assert ARM=="rebuild"
probe_path=D/"guard_probe_result.json"
F=R/"runs/20261208/zero_error_goal/fine_supervision_v1"
S=R/"runs/20261204/surface_training"
rows=json.loads((S/"selection.json").read_text())["rows"]
splits={x["raw_ordinal"]:x["split"] for x in json.loads((S/"dataset_manifest.json").read_text())["rows"]}
old_sources={x["snapshot_sha256"] for x in json.loads((F/"dataset_manifest.json").read_text())["rows"]}
old_sources.update(x["snapshot_sha256"] for x in json.loads((D/"paired_manifest.json").read_text())["rows"])
old_sources.update(x["source_sha256"] for x in json.loads(probe_path.read_text())["cases"])
fm=D/"unseen_dev_snapshot_manifest.json"
fmsha=hashlib.sha256(fm.read_bytes()).hexdigest()
assert fmsha=="ed72eee898a08d372da152dc18084332a5e09155cf83794ae705e81de998bd4a"
manifest=json.loads(fm.read_text())
for path,digest in manifest["manifests"].items():
    with Path(path).open("rb") as f:assert hashlib.file_digest(f,"sha256").hexdigest()==digest
frozen={s["idx"]:(site,s) for site,sites in manifest["starts"].items() for s in sites}
chosen=list(frozen)
assert set(chosen)=={429,1785,2112,525,664,309,1721,1720} and INDEX in chosen
source=rows[INDEX]
target,entry=frozen[INDEX]
assert source["metadata"]["target"]==target
assert source["observation"]["snapshot_sha256"]==entry["snapshot"]
assert source["observation"]["sensor_sha256"]==entry["sensor"]
START=0
PREFIX=[]
OUT_DIR=DEST/"frozen_trajectory_v1"/f"{target}_{INDEX}"
protect=json.loads((DEST/"train_trajectory_v1/contract.json").read_text())["rows"]
assert not {x["snapshot"] for x in protect}&{s["snapshot"] for _,s in frozen.values()}
assert not {rows[x["ordinal"]]["metadata"]["folder"] for x in protect}&{rows[i]["metadata"]["folder"] for i in chosen}
for field in ("snapshot","sensor"):
    with Path(source["observation"][field+"_path"]).open("rb") as f:
        assert hashlib.file_digest(f,"sha256").hexdigest()==source["observation"][field+"_sha256"]
assert D.is_relative_to(R/"runs/20261209/dot_near_dit_zero_v1")
sys.path[:0]=[str(OLD),str(R),str(D.parent/"night"),str(R/"runs/20261127/dit_quantization_recovery_v3")]
from load_contact_hold import load
from scripts.research.terminal_oct_contract import assert_model20
from pending_conditioning import install,sample
from model import integrate

def sha(p):
    with Path(p).open("rb") as f: return hashlib.file_digest(f,"sha256").hexdigest()
def convert(x):
    if isinstance(x,Path): return str(x)
    if hasattr(x,"tolist"): return x.tolist()
    raise TypeError(type(x).__name__)
def save(path,obj,exclusive=False):
    path=Path(path).resolve()
    assert path.is_relative_to(OUT_DIR)
    with path.open("x" if exclusive else "w") as f:
        json.dump(obj,f,default=convert,allow_nan=False)
        f.flush();os.fsync(f.fileno())
def append(path,obj):
    path=Path(path).resolve()
    assert path.is_relative_to(OUT_DIR)
    with path.open("a") as f:
        f.write(json.dumps(obj,default=convert,allow_nan=False)+"\n")
        f.flush();os.fsync(f.fileno())
def event(*a):
    append(OUT_DIR/"phase.jsonl",a)

gpu=torch.cuda.get_device_name(0)
assert "4090" in gpu
from near_dit_rebuild import NearDiT
from time import perf_counter_ns
from measured_execution import LIMIT
train_dir=DEST/"train_trajectory_v1"
assert json.loads((train_dir/"result.json").read_text())["updates"]==2400
ck=train_dir/"final.pth"
payload=torch.load(ck,weights_only=True,map_location="cpu")
assert payload["contract_sha"]==sha(train_dir/"contract.json")
torch.set_num_threads(1)
m=NearDiT().cuda().eval()
m.load_state_dict(payload["model"],strict=True)
norm=payload["norm"].cuda()
z=torch.randn((1,16,3),generator=torch.Generator(device="cuda").manual_seed(2026121023),device="cuda")
class RebuildPolicy:
    def reset_buffer(self,seed): pass
    def record_applied_action(self,action): pass
    def get_action(self,*x): return np.zeros(3,np.float32) # setup assertion only; no dispatch
    @torch.no_grad()
    def command(self,prev_oct,octv,v,p,previous):
        x=np.r_[prev_oct,octv,v,p,previous].astype(np.float32)
        assert x.shape==(17,) and np.isfinite(x).all()
        plan=m.decode(torch.as_tensor(x,device="cuda")[None]/norm,z).cpu().numpy()[0]
        raw=np.clip(plan[0],-LIMIT,LIMIT).astype(np.float32)
        for j in range(3):
            if abs(float(raw[j]))>LIMIT[j]:raw[j]=np.nextafter(raw[j],np.float32(0))
        return raw,plan
def load_conditioned():return RebuildPolicy()
case=f"{target}_{INDEX}"
src=(OLD/"run.py").read_text().split("if __name__ == '__main__':")[0]
def swap(a,b):
    global src
    assert src.count(a)==1,a
    src=src.replace(a,b)
swap("folder = OUT/'evaluation'/case_id","folder = NEW/'evaluation'/case_id")
swap("policy = load()","policy = load_conditioned()")
# The supplementary signed-gap calculation uses the frozen ellipsoid, not local target tangents.
# Give the existing geometry helper its original exact on-surface anchor; keep the requested goal for all scoring.
swap("        surface = old.Surface(dict(source, world_mm=p['goal_world_mm']))","""        for key in ('center_mm','rotation','radii_mm'):
            np.testing.assert_allclose(source['eye'][key],p['eye'][key],rtol=0,atol=1e-9)
        surface = old.Surface(dict(source,world_mm=read(OUT/'PROTOCOL.json')['goal_world_mm']))""")

swap("    case = next(c for c in p['cases'] if c['id'] == case_id)","""    case=SELECTED_SOURCE['metadata']
    p=dict(p,goal_world_mm=case['world_mm'])""")
swap("    past, current = records[case['index']-1:case['index']+1]","""    found=[j for j,r in enumerate(records) if r['snapshot_sha256']==SELECTED_SOURCE['observation']['snapshot_sha256'] and r['sensor_sha256']==SELECTED_SOURCE['observation']['sensor_sha256']]
    assert len(found)==1 and found[0]>0
    j=found[0]
    past,current=records[j-1:j+1]""")
swap("        assert gate.expected == read(OUT/'preflight.json')['integration']['mesh_fingerprint']","        assert gate.expected == fingerprint(s)")
swap("        gate = RetinaGate(s, p)","""        from gate import fingerprint
        world=p['goal_world_mm']
        s.set_target_world(read(OUT/'PROTOCOL.json')['goal_world_mm'])
        assert fingerprint(s)==read(OUT/'preflight.json')['integration']['mesh_fingerprint'], "Geometry differs after normalizing only the goal site"
        s.set_target_world(world)
        p.update(eye=mods.common_v5.eye_frame(s))
        gate = RetinaGate(s,p)""")
swap("        e = FineExecution(s, software_only=True)","        e = FineExecution(s, software_only=True)")
swap("        rgb, state, octv = observe(-1, .05)", "        rgb, state, octv = observe(-1, .05)\n        previous_observed_state=np.float32(state)\n        previous_oct_for_reference=octv.copy()")
swap("            raw = np.asarray(policy.get_action(rgb, state, octv))","""            observed_state=np.float32(state)
            velocity=(observed_state-previous_observed_state)/np.float32(.05)
            previous_observed_state=observed_state
            previous=np.asarray(current['previous_accepted_deg_deg_mm'] if k==0 else previous_action_for_label)
            prev_oct=octv if k==0 else previous_oct_for_reference
            begin_ns=perf_counter_ns()
            raw,plan=policy.command(prev_oct,octv,velocity,e.target-e.native,previous)
            latency_ms=(perf_counter_ns()-begin_ns)/1e6
            previous_oct_for_reference=octv.copy()

            assert FORK_AT==0
            append(folder/'fork_inputs.jsonl',dict(cycle=k,source="rebuild_trajectory_DiT",
                 oct=np.asarray(octv),previous_oct=prev_oct,velocity=velocity,pending=np.float32(e.target-e.native),
                 previous=current['previous_accepted_deg_deg_mm'] if k==0 else previous_action_for_label,
                 native=e.native,action=raw,flow_plan=plan,inference_ms=latency_ms))
            previous_action_for_label=raw.copy()
            append(folder/'model_io.jsonl',dict(k=k,action=raw,pending_before=e.target-e.native,velocity_measured=e.last_velocity))""")
swap("for k in range(80):","for k in range(160):")
swap("cycles=80, substeps=native_count","cycles=160, substeps=native_count")
swap("decision=policy.last,","decision={'source':REF_ARM},")
swap("endpoint_source='motorfeedback plus learned local action; median plus one explicit C advance'","endpoint_source='rebuild_trajectory_DiT_only'")
line=next(x for x in src.splitlines() if "phase={policy.last" in x)
swap(line,"                print(f'{case_id} cycles={k+1} source={REF_ARM}', flush=True)")
g=dict(__name__="dot_conditioned_eval",NEW=OUT_DIR,PREFIX=PREFIX,FORK_AT=START,REF_ARM=ARM,load_conditioned=load_conditioned,perf_counter_ns=perf_counter_ns,SELECTED_SOURCE=source)
exec(compile(src,str(OLD/"run.py"),"exec"),g)
g.update(save=save,append=append,stage=event,log=event)
OUT_DIR.mkdir(parents=True,exist_ok=False)
save(OUT_DIR/"contract.json",dict(case=case,gpu=gpu,software_only=True,original_evaluator=sha(OLD/"run.py"),original_protocol=sha(OLD/"PROTOCOL.json"),
    frozen_regression_only=True, frozen_manifest_sha256=fmsha, checkpoint_sha256=sha(ck), snapshot_sha256=source["observation"]["snapshot_sha256"],mode=ARM,source_folder=source["metadata"]["folder"], goal_world_mm=source["metadata"]["world_mm"],
    selection=chosen, fork_cycle=START, cycles=160, pure_DiT=True))
g["run_case"](case)
