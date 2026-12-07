"""Build one new-semantic dataset; split connected raw/identical-input groups."""
import json, hashlib
import numpy as np
from evidence import OUT, save, log, sha


def input_hash(octv, velocity, previous):
    valid=octv[:,3:4]>.5
    safe=np.concatenate([np.where(valid,octv[:,:3],np.float32(0)),valid.astype(np.float32)],axis=1)
    safe=safe/np.array([.02,.02,.02,1],np.float32)
    v=np.broadcast_to(velocity,(2,3))/np.float32(.1)
    p=np.broadcast_to(previous,(2,3))/np.float32(.005)
    f=np.concatenate([safe,v,p],axis=1).astype(np.float32);f[f==0]=0
    return hashlib.sha256(f.tobytes()).hexdigest()


def main():
    from evidence import ROOT
    import sys
    sys.path.append(str(ROOT))
    from rcm.reference import Reference
    config=json.loads((ROOT/'config.json').read_text())
    reference=Reference({**config,'motor_execution':{'enabled':False}})
    unit=np.array([np.pi/180,np.pi/180,.001])
    selected=json.loads((OUT/'selection.json').read_text())['rows']
    assert json.loads((OUT/'relabel_complete.json').read_text())['status']=='passed'
    arrays={k:[] for k in ['oct','velocity','previous','action']};metadata=[]; artifacts={}
    for n,source in enumerate(selected):
        path=OUT/('labels/%04d.npz'%n);meta_path=path.with_suffix('.json')
        meta=json.loads(meta_path.read_text());assert sha(path)==meta['npz_sha256']
        assert meta['raw_snapshot_sha256']==source['observation']['snapshot_sha256']
        data=np.load(path)
        # PolicyEvaluator differentiates float32 observed states, not the
        # higher-precision simulator task. Rebuild this channel from the saved
        # actual encoders; teacher labels and their physical traces stay intact.
        hint=np.asarray(source['observation']['state_deg_deg_mm'])*unit
        states=[np.asarray(reference.task_from_encoders(meta['evidence'][0]['actual_before'][:3],reference_task=hint)/unit,np.float32)]
        for ev in meta['evidence']:
            hint=reference.task_from_encoders(ev['actual_after'][:3],reference_task=hint)
            states.append(np.asarray(hint/unit,np.float32))
        velocities=[data['velocity'][0]]+[np.asarray((states[t]-states[t-1])/np.float32(.05),np.float32) for t in range(1,len(states))]
        for i,offset in enumerate(meta['offsets']):
            observed_velocity=velocities[offset]
            for key in arrays:arrays[key].append(observed_velocity if key=='velocity' else data[key][i])
            metadata.append(dict(row=len(metadata),raw_ordinal=n,raw_id=meta['raw_id'],target=meta['raw_target'],
                snapshot_path=meta['raw_snapshot'],snapshot_sha256=meta['raw_snapshot_sha256'],offset=offset,
                evidence_path=str(meta_path),evidence_sha256=sha(meta_path),
                effective_input_sha256=input_hash(data['oct'][i],observed_velocity,data['previous'][i]),
                label_sha256=hashlib.sha256(data['action'][i].tobytes()).hexdigest()))
        artifacts[str(path)]=sha(path);artifacts[str(meta_path)]=sha(meta_path)
    arrays={k:np.asarray(v,dtype=np.float32) for k,v in arrays.items()}
    parent=list(range(len(selected)))
    def find(i):
        while parent[i]!=i:parent[i]=parent[parent[i]];i=parent[i]
        return i
    def union(i,j):
        i,j=find(i),find(j)
        if i!=j:parent[max(i,j)]=min(i,j)
    seen={}
    for row in metadata:
        h=row['effective_input_sha256']
        if h in seen:
            prior=seen[h]
            if row['label_sha256']!=prior['label_sha256']:
                raise ValueError('Same model input has conflicting new labels: '+str((row,prior)))
            union(row['raw_ordinal'],prior['raw_ordinal'])
        else:seen[h]=row
    clusters={}
    for i,r in enumerate(selected):clusters.setdefault(find(i),[]).append(r['observation']['snapshot_sha256'])
    val_roots={i for i,hashes in clusters.items() if int(min(hashes)[:8],16)%10==0}
    train=[];val=[]
    for row in metadata:
        split='validation' if find(row['raw_ordinal']) in val_roots else 'train'
        row['split']=split;(val if split=='validation' else train).append(row['row'])
    assert train and val and not set(train)&set(val)
    np.savez(OUT/'dataset.npz',**arrays,train_ids=np.asarray(train,np.int64),validation_ids=np.asarray(val,np.int64))
    from pathlib import Path
    import sys
    sys.path.insert(0,str(OUT))
    from surface_contract import CONTRACT
    manifest=dict(schema='surface-teacher-dataset/v1',purpose='physical_training',contract=CONTRACT,
        dataset=dict(path=str(OUT/'dataset.npz'),sha256=sha(OUT/'dataset.npz')),
        rows=metadata,raw_source_selection=dict(path=str(OUT/'selection.json'),sha256=sha(OUT/'selection.json')),
        physical_evidence=artifacts,training_ids=train,validation_ids=val,
        old_label_sources=[],all_targets_reexecuted=True,split_rule='connected-effective-input-and-raw-snapshot/hash10',
        observation_derivation='original observations then simulation:fixed-bias OCT;velocity=f32-state-difference/.05;not-new-sensor-data')
    save('dataset_manifest.json',manifest)
    result=dict(status='passed',raw_sources=len(selected),windows=len(metadata),train=len(train),validation=len(val),
        effective_input_conflicts=0,raw_or_effective_input_split_leaks=0,old_supervision_sources=0)
    save('dataset_summary.json',result);log('surface_dataset_packed',result)


if __name__=='__main__':
    try:main()
    except BaseException as e:log('surface_dataset_packed',dict(status='failed',error=repr(e)));raise
