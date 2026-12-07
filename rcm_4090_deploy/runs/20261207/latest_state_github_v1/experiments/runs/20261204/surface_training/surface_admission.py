"""CPU-only fail-closed admission, before any model or optimizer import."""
from pathlib import Path
import json, hashlib, sys
import numpy as np

RECIPE='terminal-surface-oct20-fixed1200/v1'
BASE_SHA='0071e6f0c3ca5055a9bac1bf26d44f48f90fcc00e8a5b33ac6ce2b9e4cdd7160'


def sha(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()


def digest(value):return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def enforce(plan):
    from lerobot_training.label_integrity import ROOT, INPUT20, LabelIntegrityError
    try:
        required={'schema','recipe','purpose','input_contract','surface_contract','implementation','dataset_manifest',
            'initial_checkpoint','initial_sha256','normalization','baseline_plan','finetune','selection','loss','evaluation'}
        if set(plan)!=required:raise ValueError('Unknown or missing plan fields')
        if plan['schema']!='surface-training-plan/v1' or plan['recipe']!=RECIPE or plan['purpose']!='physical_training':raise ValueError('Unknown surface recipe/schema')
        if plan['input_contract']!=INPUT20:raise ValueError('Only existing20um H2/RF4/predict16/execute1 contract allowed')
        if plan['initial_sha256']!=BASE_SHA or sha(plan['initial_checkpoint'])!=BASE_SHA:raise ValueError('Wrong baseline')
        for name in ('normalization','baseline_plan','dataset_manifest'):
            ref=plan[name]
            if set(ref)!={'path','sha256'} or sha(ref['path'])!=ref['sha256']:raise ValueError('Unpinned '+name)
        if plan['normalization']['sha256']!='032d69e26574bfee41a466b0061be9091db9fec12de9684db721e1fc00090ea6':raise ValueError('Wrong OCT configuration')
        if plan['finetune']!=dict(updates=1200,lr=1e-5,weight_decay=1e-4,batch_size=16,seed=2026120401,
            precision='FP32',max_grad_norm=1.,parameters='all-nonvision',sampling='8-new-move+8-new-zero'):
            raise ValueError('Unregistered training changes')
        if plan['selection']!=dict(step=1200,mode='fixed-final',fallback=False):raise ValueError('No checkpoint selection on E41')
        if plan['loss']!=dict(first=1.,sequence=.02,rf=.002,old_auxiliary_sources=[]):raise ValueError('Unknown losses or old label mixing')
        evaluation=plan['evaluation']
        if ({k:v for k,v in evaluation.items() if k!='plan'}!=dict(cycles=240,world_limit_um=12.5,
            maximum_penetration_um=2.,tail_zero_cycles=200,approach_speed='deferred',raw_margin='diagnostic-only')):
            raise ValueError('Unregistered evaluation criteria')
        if sha(evaluation['plan']['path'])!=evaluation['plan']['sha256']:raise ValueError('Evaluation starts changed')
        impl=Path(plan['dataset_manifest']['path']).parent;sys.path.insert(0,str(impl))
        from surface_contract import validate_contract
        validate_contract(plan['surface_contract'])
        if not plan['implementation']:raise ValueError('Missing implementation identity')
        for p,h in plan['implementation'].items():
            if sha(p)!=h:raise ValueError('Code drift: '+p)
        manifest=json.loads(Path(plan['dataset_manifest']['path']).read_text())
        if manifest['schema']!='surface-teacher-dataset/v1' or manifest['purpose']!='physical_training':raise ValueError('Old or unverified dataset')
        validate_contract(manifest['contract'])
        if manifest['contract']!=plan['surface_contract'] or manifest['old_label_sources'] or manifest['all_targets_reexecuted'] is not True:raise ValueError('Label semantic conflict')
        if sha(manifest['raw_source_selection']['path'])!=manifest['raw_source_selection']['sha256']:raise ValueError('Raw selection drift')
        selected=json.loads(Path(manifest['raw_source_selection']['path']).read_text())
        raw=selected['raw_dataset']
        if sha(raw['path'])!=raw['sha256']:raise ValueError('Original raw observation source drift')
        if sha(manifest['dataset']['path'])!=manifest['dataset']['sha256']:raise ValueError('Dataset bytes mismatch')
        for p,h in manifest['physical_evidence'].items():
            if sha(p)!=h:raise ValueError('Physical label evidence changed')
        data=np.load(manifest['dataset']['path'],allow_pickle=False)
        if set(data.files)!={'oct','velocity','previous','action','train_ids','validation_ids'}:raise ValueError('Unknown tensor sources')
        n=len(manifest['rows'])
        for k,shape in [('oct',(n,2,4)),('velocity',(n,3)),('previous',(n,3)),('action',(n,16,3))]:
            if data[k].shape!=shape or data[k].dtype!=np.float32 or not np.isfinite(data[k]).all():raise ValueError('Bad tensor '+k)
        train=data['train_ids'].tolist();val=data['validation_ids'].tolist()
        if train!=manifest['training_ids'] or val!=manifest['validation_ids'] or set(train)&set(val) or set(train)|set(val)!=set(range(n)):raise ValueError('Split drift')
        hashes={};origins={};physical={};snapshots={}
        sys.path.insert(0,str(Path(manifest['dataset']['path']).parent))
        from pack_dataset import input_hash
        for row in manifest['rows']:
            i=row['row'];split='train' if i in train else 'validation'
            if row['split']!=split or row['target']=='E41' or row['target'].startswith('G'):raise ValueError('Evaluation leakage')
            if row['snapshot_path'] not in snapshots:
                if sha(row['snapshot_path'])!=row['snapshot_sha256']:raise ValueError('Snapshot mismatch')
                snapshots[row['snapshot_path']]=row['snapshot_sha256']
            if row['evidence_path'] not in physical:
                meta=json.loads(Path(row['evidence_path']).read_text());validate_contract(meta['contract'])
                if meta['raw_snapshot_sha256']!=row['snapshot_sha256'] or len(meta['evidence'])!=32:raise ValueError('Bad re-execution provenance')
                for ev in meta['evidence']:
                    if not ev['float32_exact_substeps'] or not ev['geometry']['penetration_pass']:raise ValueError('Unverified physical label')
                physical[row['evidence_path']]=meta
            label=hashlib.sha256(data['action'][i].tobytes()).hexdigest()
            if label!=row['label_sha256']:raise ValueError('Per-row label mismatch')
            h=input_hash(data['oct'][i],data['velocity'][i],data['previous'][i])
            if h!=row['effective_input_sha256']:raise ValueError('Input mismatch')
            if h in hashes and hashes[h]!=(split,label):raise ValueError('Effective-input conflict or split leak')
            hashes[h]=(split,label)
            origin=row['snapshot_sha256']
            if origin in origins and origins[origin]!=split:raise ValueError('Raw snapshot split leak')
            origins[origin]=split
        if len(snapshots)!=2458 or n!=12290:raise ValueError('Incomplete declared source coverage')
        receipt=dict(status='admitted',rows=n,raw_sources=len(snapshots),train=len(train),validation=len(val),
            recipe=RECIPE,plan_sha256=digest(plan),old_supervision_sources=0,model_initialized=False,optimizer_steps=0)
        return dict(data={k:data[k] for k in data.files},manifest=manifest,plan_digest=digest(plan)),receipt
    except Exception as e:
        if isinstance(e,LabelIntegrityError):raise
        raise LabelIntegrityError(dict(status='rejected',errors=[str(e)],model_initialized=False,optimizer_steps=0)) from e
