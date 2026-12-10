from pathlib import Path
import hashlib,json,os,sys
import numpy as np
import torch
from torch.nn import functional as F
from near_dit_rebuild import NearDiT
D=Path(__file__).resolve().parent
R=D.parents[2]
OLD=R/"runs/20261209/dot_near_dit_zero_v1/direct_midnight"
OUT=D/"train_trajectory_v1"
OUT.mkdir(exist_ok=False)
SEED=2026121021
torch.manual_seed(SEED);torch.set_num_threads(2)
torch.set_float32_matmul_precision("high")
gpu=torch.cuda.get_device_name(0);assert "4090" in gpu
dev="cuda"
def read(p): return json.loads(p.read_text())
def sha(p):
    with p.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()
def save(name,o):
    with (OUT/name).open("x") as f:json.dump(o,f,indent=2,allow_nan=False)
base=R/"runs/20261204/surface_training"
q=read(base/"selection.json")["rows"]
byhash={r["observation"]["snapshot_sha256"]:r["metadata"]["folder"] for r in q}
p=read(OLD/"unseen_dev_snapshot_manifest.json")
blocked={v["snapshot"] for vv in p["starts"].values() for v in vv}
blocked_folders={q[j]["metadata"]["folder"] for j in (1905,2273,47,1710,429,1785,2112,525,664,309,1721,1720)}
blocked_folders|={byhash[h] for h in blocked if h in byhash}
sources=["paired_dataset","render_relabel_v2","render_symmetric_v1","render_moving_v1","render_correction_rollin_v1","render_plateau_rollin_v1"]
keys=("oct","velocity","pending","previous","action")
groups={}; hashes={}; samples=[]; conflicts=set(); seen={}
valfolders={q[r["ordinal"]]["metadata"]["folder"] for r in read(OLD/"paired_manifest.json")["rows"] if r["split"]=="validation"}
for name in sources:
    f=OLD/(name+".npz");m=read(OLD/(("paired_manifest" if name=="paired_dataset" else name)+".json"))
    hashes[name]=sha(f);assert m["data_sha256"]==hashes[name]
    data=np.load(f,allow_pickle=False);rows=m["rows"]
    assert len(rows)==len(data["action"]) and set(keys)<=set(data.files)
    for i,r in enumerate(rows):
        assert r["row"]==i and r["target"] in ("E00","E02","E40","E42")
        folder=q[r["ordinal"]]["metadata"]["folder"]
        if r["snapshot_sha256"] in blocked or folder in blocked_folders:continue
        if (r["split"]=="train" and folder in valfolders) or (name!="paired_dataset" and r["split"]!="train"):continue
        if name!="paired_dataset":assert r["certified_16_cycle_max_outward_um"]<=1
        o,v,pd,prev,a=[np.asarray(data[k][i],np.float32) for k in keys]
        if o.shape!=(2,4) or not (o[:,3]==1).all() or a.shape!=(16,3):continue
        if not (np.abs(a)<=np.array([.2,.1,.03])+1e-9).all():continue
        x=np.r_[o.ravel(),v,pd,prev].astype(np.float32)
        x[x==0]=0
        assert np.isfinite(x).all() and np.isfinite(a).all()
        h=hashlib.sha256(x.tobytes()).hexdigest()
        if h in seen:
            old=seen[h]
            if old[1]["split"]!=r["split"] or not np.array_equal(a,old[3]):conflicts.add(h)
        else:seen[h]=(name,r,x,a,folder,h)
samples=[v for h,v in seen.items() if h not in conflicts]
x=np.stack([v[2] for v in samples]); a=np.stack([v[3] for v in samples])
tr=[i for i,v in enumerate(samples) if v[1]["split"]=="train"]; va=[i for i,v in enumerate(samples) if v[1]["split"]=="validation"]
assert len(tr)>=200 and len(va)>=20 and not ({samples[i][4] for i in tr}&{samples[i][4] for i in va})
assert not ({samples[i][1]["snapshot_sha256"] for i in tr}&{samples[i][1]["snapshot_sha256"] for i in va})
norm=np.maximum(np.quantile(abs(x[tr]),.9,axis=0),np.array([1e-3]*3+[1]+[1e-3]*3+[1]+[.005]*3+[.0002]*3+[.0002]*3)).astype(np.float32)
xx=torch.tensor(x/norm,device=dev); yy=torch.tensor(a,device=dev)
net=NearDiT().to(dev); assert len([p for p in net.parameters() if p.requires_grad])>30
opt=torch.optim.AdamW(net.parameters(),lr=3e-4,weight_decay=.01)
rng=np.random.default_rng(SEED)
floor=np.array([8e-5,8e-5,8e-6])
move=(np.abs(a[:,0])>floor).any(1)
groups=[np.asarray([i for i in tr if move[i]]),np.asarray([i for i in tr if not move[i]]),np.asarray([i for i in tr if samples[i][0] in ("render_correction_rollin_v1","render_plateau_rollin_v1")])]
assert min(map(len,groups))>0
save("contract.json",dict(gpu=gpu,seed=SEED,updates=2400,archive_hashes=hashes,rows=[dict(source=n,ordinal=r["ordinal"],source_row=r["row"],split=r["split"],snapshot=r["snapshot_sha256"],effective_input=h) for n,r,x,a,folder,h in samples],training=len(tr),validation=len(va),dropped_conflicting=len(conflicts),fixed_frozen_excluded=True,paired_pilot_admitted=False,training_mode="full new NearDiT rectified flow, archived certified 16-step and paired labels, grouped split, no old DiT weights"))
print("started",gpu,len(tr),len(va),"groups",[len(g) for g in groups],flush=True)
torch.backends.cuda.sdp_kernel
weights=torch.linspace(1.8,.6,16,device=dev)[None,:,None]
g=torch.Generator(device=dev).manual_seed(SEED+1)
vnoise=torch.randn((len(va),16,3),generator=g,device=dev)
I=torch.tensor(va,device=dev)
def checkpoint(name,step,score):
    with (OUT/name).open("xb") as f:torch.save(dict(model=net.state_dict(),norm=torch.tensor(norm),step=step,score=score,contract_sha=sha(OUT/"contract.json")),f)
best=float("inf")
for step in range(1,2401):
    ix=np.concatenate([rng.choice(gr,q,replace=True) for gr,q in zip(groups,[32,16,16])])
    y=yy[ix]/net.scale
    noise=torch.randn_like(y); t=torch.rand(len(ix),device=dev)
    z=noise+(y-noise)*t[:,None,None]
    u,stop=net(xx[ix],z,t)
    v=(weights*torch.nn.functional.smooth_l1_loss(u,y-noise,reduction="none")).mean()
    true_zero=(y==0).float()
    bce=F.binary_cross_entropy_with_logits(stop,true_zero,reduction="none")
    loss=v+.35*(weights*bce*(1+2*(1-true_zero))).mean()
    assert torch.isfinite(loss)
    opt.zero_grad();loss.backward();torch.nn.utils.clip_grad_norm_(net.parameters(),1.);opt.step()
    if step==1 or step%300==0:
        net.eval()
        with torch.no_grad():
            pred=net.decode(xx[I],vnoise)
            e=torch.abs((pred[:,0]-yy[I,0])/net.scale).mean(1)
            moving=torch.tensor(move[va],device=dev)
            ea=e[moving].mean().item() if moving.any() else e.mean().item()
            eb=e[~moving].mean().item() if (~moving).any() else e.mean().item()
            score=(ea+eb)*.5
        net.train()
        print(dict(step=step,loss=loss.item(),val_balanced_first_action=score,val_motion=ea,val_hold=eb),flush=True)
        if score<best:
            best=score;checkpoint(f"iter_{step:04d}.pth",step,score)
checkpoint("final.pth",step,score)
save("result.json",dict(updates=step,best_balanced_first_action=best,final_balanced_first_action=score,closed_loop_not_run=True))
