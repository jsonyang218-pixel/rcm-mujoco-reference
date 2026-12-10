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
fm=DEST/"fresh_v1_manifest.json"
fmsha=hashlib.sha256(fm.read_bytes()).hexdigest()
assert sys.argv[3]==fmsha
manifest=json.loads(fm.read_text())
chosen=[c["id"] for c in manifest["cases"]]
assert len(chosen)==12 and 0<=INDEX<len(chosen)
spec=manifest["cases"][INDEX]
target=spec["target"]
source={"metadata":{"id":spec["id"],"world_mm":spec["goal_mm"]}}
START=0
PREFIX=[]
OUT_DIR=DEST/"fresh_trajectory_v1"/spec["id"]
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
assert sha(ck)==manifest["checkpoint_sha256"]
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
case=spec["id"]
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
swap("    records = [__import__('json').loads(x) for x in (Path(case['folder'])/'observations.jsonl').read_text().splitlines()]", "    records=None")
swap("    past, current = records[case['index']-1:case['index']+1]", "    past=current=dict(previous_accepted_deg_deg_mm=np.zeros(3))")
a=src.index("    for r in (past, current):")
b=src.index("    s = ShortApexScene",a)
src=src[:a]+src[b:]
swap("        mods.data_v5.restore_state(s, mods.data_v5.load_snapshot(current))","        pass # no archived start or previous target")
swap("        assert gate.expected == read(OUT/'preflight.json')['integration']['mesh_fingerprint']","        assert gate.expected == fingerprint(s)")
swap("        gate = RetinaGate(s, p)","""        from gate import fingerprint
        world=p['goal_world_mm']
        s.set_target_world(read(OUT/'PROTOCOL.json')['goal_world_mm'])
        assert fingerprint(s)==read(OUT/'preflight.json')['integration']['mesh_fingerprint'], "Geometry differs after normalizing only the goal site"
        s.set_target_world(world)
        p.update(eye=mods.common_v5.eye_frame(s))
        gate = RetinaGate(s,p)""")
swap("        gate.enforce()\n        e = FineExecution(s, software_only=True)","""        assert gate.expected==FRESH_SPEC['mesh']
        e=FineExecution(s,software_only=True)
        q=s.validate_task(s.task_from_state(s.nominal.inverse(s.world_to_robot(FRESH_SPEC['initial_world_mm']),enforce_limits=False)))
        e.native=e.from_task(q)
        np.testing.assert_allclose(e.native,FRESH_SPEC['native'],atol=1e-12,rtol=0)
        e.target=e.native.copy()
        e.pose(e.native); e.time=.1
        initial_geometry=gate.enforce()
        assert abs(initial_geometry['point_to_tip_reference_um']-FRESH_SPEC['actual_initial_um'])<1e-8""")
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
g=dict(__name__="dot_conditioned_eval",NEW=OUT_DIR,PREFIX=PREFIX,FORK_AT=START,REF_ARM=ARM,load_conditioned=load_conditioned,perf_counter_ns=perf_counter_ns,SELECTED_SOURCE=source,FRESH_SPEC=spec)
exec(compile(src,str(OLD/"run.py"),"exec"),g)
g.update(save=save,append=append,stage=event,log=event)
OUT_DIR.mkdir(parents=True,exist_ok=False)
save(OUT_DIR/"contract.json",dict(case=case,gpu=gpu,software_only=True,original_evaluator=sha(OLD/"run.py"),original_protocol=sha(OLD/"PROTOCOL.json"),
    fresh_simulation_pilot=True, frozen_manifest_sha256=fmsha, checkpoint_sha256=sha(ck), regime=spec["regime"],target=spec["target"],mode=ARM,goal_world_mm=source["metadata"]["world_mm"],
    selection=chosen, fork_cycle=START, cycles=160, pure_DiT=True))
g["run_case"](case)
