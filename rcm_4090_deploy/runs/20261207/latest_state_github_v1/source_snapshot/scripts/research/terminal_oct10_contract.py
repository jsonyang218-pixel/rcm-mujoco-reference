"""Explicit OCT10 identity shared by admission, training, checkpoint and inference."""
import hashlib
import json
from pathlib import Path

OCT10_RECIPE='terminal-consistent-steady-oct10-fixed-final/v1'
OCT10_CONFIG=dict(schema='terminal-oct-normalization/v1',xyz_scale_mm=[.01,.01,.01],
    validity_scale=1.,oct_mean=[0.,0.,0.,0.],history=2,
    invalid_xyz='zero-if-valid<=0.5',state='masked-zero',velocity_scale=[.1,.1,.1],
    previous_action_scale=[.005,.005,.005],scope='explicit-10um-model-variant')


def sha(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()


def validate_normalization(plan):
    if plan.get('recipe')!=OCT10_RECIPE:
        if 'normalization' in plan:raise ValueError('normalization override requires explicit OCT10 recipe')
        return
    ref=plan.get('normalization',{})
    if set(ref)!={'path','sha256'} or sha(ref['path'])!=ref['sha256']:
        raise ValueError('Missing or stale normalization configuration identity')
    if json.loads(Path(ref['path']).read_text())!=OCT10_CONFIG:
        raise ValueError('Unregistered OCT10 normalization')


def install10(model,plan):
    import torch
    validate_normalization(plan)
    if plan.get('recipe')!=OCT10_RECIPE:raise ValueError('Explicit OCT10 plan required')
    if not getattr(model,'_relative_installed',False):raise ValueError('Relative preprocessing not installed')
    with torch.no_grad():model.oct_std.copy_(model.oct_std.new_tensor([.01,.01,.01,1.]))
    assert_model10(model)


def assert_model10(model):
    import torch
    for field,expected in [('oct_std',[.01,.01,.01,1.]),('oct_mean',[0.]*4),
        ('velocity_std',[.1]*3),('previous_action_std',[.005]*3)]:
        actual=getattr(model,field)
        if not torch.equal(actual.flatten(),actual.new_tensor(expected)):
            raise ValueError('Runtime normalization mismatch: '+field)
    if model.n_obs_steps!=2 or model.use_local_oct_branch or model.oct_symlog_enabled:
        raise ValueError('Runtime architecture/preprocessing mismatch')


def checkpoint_identity(plan):
    validate_normalization(plan)
    return dict(schema='terminal-OCT10-checkpoint/v1',recipe=OCT10_RECIPE,
        normalization=plan['normalization'],input_contract=plan['input_contract'],
        label_sources=plan['sources'])


def validate_checkpoint(cp,plan):
    import torch
    if cp.get('normalization_contract')!=checkpoint_identity(plan):
        raise ValueError('Checkpoint/config/label identity mismatch; no50um fallback')
    # The inspected model registers normalization with persistent=False.
    # Bind its identity through the pinned metadata and reconstruct it explicitly
    # at inference; a state_dict alone cannot identify preprocessing.
    if 'oct_std' in cp['model']:
        actual=cp['model']['oct_std']
        if not torch.equal(actual.flatten(),actual.new_tensor([.01,.01,.01,1.])):
            raise ValueError('Checkpoint tensor normalization is not10um')
    for ref in plan['sources'].values():
        if sha(ref['path'])!=ref['sha256']:raise ValueError('Checkpoint label manifest drift')


def validate_derivation(manifest,expected_input):
    """10um manifests derive only preprocessing from already certified raw labels."""
    ref=manifest.get('normalization_parent',{})
    if set(ref)!={'path','sha256'} or sha(ref['path'])!=ref['sha256']:
        raise ValueError('Missing/stale certified normalization parent')
    old=json.loads(Path(ref['path']).read_text())
    if old.get('verification')!='verified':raise ValueError('Unverified label parent')
    semantics=dict(old['semantics']);semantics['observation']=expected_input
    if manifest['semantics']!=semantics:raise ValueError('OCT10 derivation changed teacher/action semantics')
    for field in ['dataset','mapping_sha256','split_sha256','supervision','purpose']:
        if manifest[field]!=old[field]:raise ValueError('OCT10 derivation changed raw source: '+field)

