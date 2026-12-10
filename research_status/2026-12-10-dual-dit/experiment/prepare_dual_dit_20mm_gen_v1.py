from pathlib import Path
import json,hashlib,sys
import numpy as np
D=Path.cwd();R=D.parents[2]; G=R/"runs/20261208/zero_error_goal"
sys.path[:0]=[str(G/"contact_hold_velocity_v2"),str(R)]
from hold_io import verify,modules
from scene import ShortApexScene
from gate import RetinaGate,fingerprint
from measured_execution import FineExecution,UNIT
p=verify(); mods,old=modules()
_,_,orig,_,_=old.inputs()
surface=old.Surface(dict(orig,world_mm=p["goal_world_mm"]))
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
PIN="db7447f141bc2430726ee21a9ef237e5391705560fc54a8bc356237671058649"
assert sha(D/"train_trajectory_v1/final.pth")==PIN
paths={R/"runs/20261204/surface_training/selection.json",R/"runs/20261204/surface_training/generalization_plan.json",R/"runs/20261209/surface_multitarget48/target_manifest.json",G/"contact_hold_velocity_v2/PROTOCOL.json"}
paths.update(R.glob("runs/2026112*/**/frozen_plan.json"))
paths.update(G.glob("*/PROTOCOL.json"))
paths.update(R.glob("configs/*target*.json"))
paths.update(R.glob("runs/20261209/*/target_manifest.json"))
paths.add(D/"fresh_v1_manifest.json")
s=ShortApexScene(50)
try:
    eye=p["eye"]; center,rot,radii=(np.asarray(eye[k]) for k in ("center_mm","rotation","radii_mm"))
    def project(w):
        q=(w-center)@rot
        den=np.sqrt(np.sum((q/radii)**2))
        return center+q/den@rot.T
    def walk(o):
        if isinstance(o,dict):
            for k,v in o.items():
                if (k in {"world_mm","goal_world_mm","target_world_mm","reachable_target_world_mm","point_mm","goal_mm"} and isinstance(v,list) and len(v)==3 and all(isinstance(z,(float,int)) for z in v)):
                    q=np.asarray(v)
                    if np.isfinite(q).all():
                        if np.linalg.norm(q-center)<60:yield q
                        if np.linalg.norm(q)<55:yield s.robot_to_world(q)
                elif isinstance(v,(dict,list)):
                    yield from walk(v)
        elif isinstance(o,list):
            for v in o:yield from walk(v)
    historic=[]
    pin={}
    for f in sorted(paths):
        assert f.is_file(),f
        o=json.loads(f.read_text());historic.extend(walk(o));pin[str(f.relative_to(R))]=sha(f)
        if f.name=="target_manifest.json" and isinstance(o.get("novelty"),dict):
            historic.extend(np.asarray(o["novelty"].get("raw_and_projected_goals_world_mm",[])))
    prior=np.unique(np.array(historic),axis=0)
    assert len(prior)>100
    prior=np.unique(np.vstack((prior,[project(x) for x in prior if np.linalg.norm(x-center)>.001])),axis=0)
    rcm=s.rcm_mm.copy()
finally:s.close()

def geometry(goal):
    q=(goal-center)@rot
    n=rot@(q/(radii*radii));n/=np.linalg.norm(n)
    u=np.cross(n,[0,0,1]);u/=np.linalg.norm(u)
    return n,u,np.cross(n,u)
def initialize(goal,initial):
    s=ShortApexScene(50)
    s.set_target_world(goal);s.enable_motor_execution()
    e=FineExecution(s,software_only=True)
    q=s.validate_task(np.zeros(3,dtype=float))
    e.native=e.from_task(q);e.target=e.native.copy();e.pose(e.native);e.time=.1
    np.testing.assert_allclose(s.current_task()/UNIT,np.zeros(3),atol=1e-8,rtol=0)
    return s,e
def preflight(goal,initial):
    s=e=sensor=None
    try:
        s,e=initialize(goal,initial)
        g=RetinaGate(s,dict(p,goal_world_mm=goal)); m=g.enforce()
        gap=float(surface.gaps(np.array([s.site_mm("needle_tip")]))[0])
        if gap < -2:raise ValueError("initial nominal gate")
        if not 18000<m["point_to_tip_reference_um"]<22000:raise ValueError("initial distance outside predeclared range")
        sensor=old.sensor_for(s)
        sensor.observation_time_s=.05
        obs=sensor.observe()
        assert not obs["simulator_ids_used_for_control"] and not obs["hidden_geometry_render_used_for_control"]
        nav=obs["oct_navigation_depth"]
        if nav is None:raise ValueError("no initial OCT")
        assert nav["unit"]=="m" and nav["definition"]=="target_minus_tip"
        return dict(native=e.native.tolist(),target_native=e.target.tolist(),mesh=g.expected,actual_initial_um=m["point_to_tip_reference_um"],initial_oct_um=(np.asarray(nav["delta_xyz_m"])*1e6).tolist(),initial_nominal_gap_um=gap)
    finally:
        if sensor:sensor.close()
        if s:s.close()
by={x["metadata"]["target"]:np.asarray(x["metadata"]["world_mm"]) for x in json.loads((R/"runs/20261204/surface_training/selection.json").read_text())["rows"] if x["metadata"]["target"] in {"E00","E02","E40","E42"}}
rng=np.random.default_rng(2026121097)
cases=[];targets=[];rejected=[]
for i,site in enumerate(("E00","E02","E40","E42")):
    base=project(by[site]);n,u,v=geometry(base)
    for j in range(32):
        angle=rng.uniform(0,2*np.pi)
        radius=rng.uniform(.16,.65)
        goal=project(base+radius*(np.cos(angle)*u+np.sin(angle)*v))
        d=float(np.linalg.norm(prior-goal,axis=1).min()*1000)
        if d<50 or any(np.linalg.norm(goal-t["goal_mm"])<.08 for t in targets):continue
        n,tu,tv=geometry(goal)
        axis=(goal-rcm)/np.linalg.norm(goal-rcm)
        ready=[]
        try:
            ready.append(dict(id=f"K{i+1:02d}_S0",target=f"K{i+1:02d}",regime="historical_ABC_zero",goal_mm=goal.tolist(),**preflight(goal,None)))
        except ValueError as exc:
            msg=str(exc)
            if not any(k in msg.lower() for k in ("gate","outside","range","limit","no initial oct")):raise
            rejected.append(dict(site=site,world_mm=goal.tolist(),reason=msg));continue
        targets.append(dict(target=ready[0]["target"],center_site=site,goal_mm=goal.tolist(),nominal_ring_radius_um=radius*1000,known_goal_min_separation_um=d))
        cases.extend(ready)
        print("locked_candidate",i+1,d,flush=True)
        break
    else:raise RuntimeError(("preflight candidates exhausted",site))
assert len(cases)==4 and len(targets)==4
with (D/"dual_dit_20mm_gen_v1_manifest.json").open("x",encoding="utf-8") as f:
    json.dump(dict(scope="same-eye spatial development transfer from historical ABC zero; no closed-loop outcomes used for candidate selection; not exhaustive historical lineage or formal confirmation",checkpoint_sha256=PIN,seed=2026121097,prior_points=len(prior),provenance=pin,targets=targets,cases=cases,rejected_preflight=rejected,threshold_um=.35,stationary_last_s=2.,handoff_um=100, budget_s=80., far_checkpoint_sha256="6cc389df3786f1f34c43cf65d6dc17fe910ab342fae8d84c8e37cea6a7db6c11",clock_ms=50,substep_ms=2),f,indent=2,allow_nan=False)
