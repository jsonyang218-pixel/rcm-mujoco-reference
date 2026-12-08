"""Fail-closed provenance and target checks for the fixed terminal replay recipe.

This is intentionally not a generic dataset validator. Unknown preprocessing,
losses, sources, axes or horizons require a reviewed adapter, not a warning.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import resource
from scripts.research.terminal_checkpoint_contract import FIXED_RECIPE, validate_selection
from scripts.research.terminal_steady_coverage import STEADY_RECIPE, validate_steady
from scripts.research.terminal_oct_contract import OCT20_RECIPE, validate_derivation
from scripts.research.terminal_oct10_contract import OCT10_RECIPE, validate_derivation as validate_derivation10

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = 'terminal-label-manifest/v1'
RECIPE = 'terminal-joint-replay/v1'
INPUT = dict(history=2, image='constant-zero-tokens', state='masked-zero',
             oct='xyz=0-if-valid<=0.5;valid=bool;divide=[.05,.05,.05,1]',
             velocity='broadcast-history-if-needed;divide=.1',
             previous='broadcast-history-if-needed;divide=.005',
             dtype='float32', local_oct=False, oct_symlog=False, rf_steps=4,
             predicted_steps=16, executed_steps=1)
INPUT20 = dict(INPUT, oct='xyz=0-if-valid<=0.5;valid=bool;divide=[.02,.02,.02,1]')
INPUT10 = dict(INPUT, oct='xyz=0-if-valid<=0.5;valid=bool;divide=[.01,.01,.01,1]')
ACTION = dict(axes=['A', 'B', 'C'], units=['deg', 'deg', 'mm'],
              meaning='delta-task-command-from-current-feedback', steps=16)
BINS = ['high_speed', 'upper_A', 'medium_brake', 'balanced_negative_retract',
        'balanced_plateau', 'outside_recovery', 'far_stalled', 'far_recovery']
OLD_BINS = ['high_speed', 'medium_brake', 'negative_retract', 'plateau',
            'outside_recovery', 'far_stalled', 'far_recovery']


def use(source, split, steps, axes, selector='all'):
    return dict(source=source, split=split, steps=steps, axes=axes, selector=selector)


# Every target read by the engine is registered, including derived zero targets.
USES = dict(first=use('main', 'train', [0], [0, 1, 2]),
            sequence=use('main', 'train', list(range(16)), [0, 1, 2]),
            rf=use('main', 'train', list(range(16)), [0, 1, 2]),
            zero=use('main', 'train', [0], [0, 1, 2], 'entire-sequence-zero'),
            legacy_ab=use('replay', 'train', [0], [0, 1]),
            new_validation=use('main', 'validation', [0], [0, 1, 2]),
            legacy_validation=use('replay', 'validation', [0], [0, 1, 2]))
CODE_PATHS = [
    'lerobot_training/label_integrity.py',
    'scripts/research/train_terminal_policy_guarded.py',
    'scripts/research/terminal_policy_recipe.py',
    'scripts/research/terminal_checkpoint_contract.py',
    'scripts/research/terminal_steady_coverage.py',
    'scripts/research/terminal_oct_contract.py',
    'scripts/research/terminal_oct_runtime.py',
    'scripts/research/terminal_oct10_contract.py',
    'scripts/research/terminal_oct10_runtime.py',
    'runs/20261201/policy_terminal_braking_v5/implementation/common_v5.py',
    'runs/20261127/dit_quantization_recovery_v3/model.py',
    'runs/20261127/dit_quantization_recovery_v3/campaign.py',
    'lerobot_training/dit_rectified_flow.py',
    'lerobot_training/dit_state_attention.py',
    'lerobot_training/eval_policy.py',
]
EXECUTION_PATHS = [
    'rcm/motor_execution.py', 'mujoco_model/motor_backend.py',
    'mujoco_model/driver_loader.py', 'mujoco_model/source_manifest.json',
    'mujoco_model/vendor/simulation_driver/ros_msg/src/robot_control/kinematics.py',
]


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def identity(value):
    return hashlib.sha256(canonical(value)).hexdigest()


def sha(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def implementation_identity():
    return {name: sha(ROOT / name) for name in CODE_PATHS}


def execution_identity():
    return {str(ROOT / name):sha(ROOT / name) for name in EXECUTION_PATHS}


class LabelIntegrityError(RuntimeError):
    def __init__(self, report):
        super().__init__('Label integrity rejected: ' + ', '.join(report['errors']))
        self.report = report


class AdmittedSources(dict):
    """Receipt-bound objects; the internal engine cannot accept arbitrary datasets."""
    def __init__(self, bundles, plan, steady_schedule=None):
        super().__init__(bundles)
        self.plan_sha256 = identity(plan)
        self.steady_schedule = steady_schedule
        self.steady_sha256 = identity(steady_schedule)

    def require_plan(self, plan):
        if self.plan_sha256 != identity(plan):
            raise RuntimeError('plan changed after label admission')
        if self.steady_sha256 != identity(self.steady_schedule):
            raise RuntimeError('steady schedule changed after label admission')


def resource_check():
    available = int(next(s.split()[1] for s in Path('/proc/meminfo').read_text().splitlines()
                         if s.startswith('MemAvailable:')))
    if available < 5 * 1024**2 or resource.getrusage(resource.RUSAGE_SELF).ru_maxrss > 1280 * 1024:
        raise RuntimeError('label guard memory floor/cap reached')


def effective_input(windows, index, oct_scale_mm=.05):
    """Exact fixed model preprocessing, before learned projections; all history kept."""
    import torch
    octv = windows['observation.oct'][index]
    if octv.shape != (2, 4) or octv.dtype != torch.float32:
        raise ValueError('Only float32 H2 OCT supported')
    valid = octv[:, 3:4] > .5
    features = [torch.cat((torch.where(valid, octv[:, :3], 0.), valid.to(octv.dtype)), -1)
                / torch.tensor([oct_scale_mm]*3+[1.], dtype=torch.float32)]
    for key, scale in [('observation.velocity', .1), ('observation.previous_action', .005)]:
        value = windows[key][index]
        if value.shape == (3,):
            value = value[None].expand(2, -1)
        if value.shape != (2, 3) or value.dtype != torch.float32:
            raise ValueError('Only float32 H2 motion features supported')
        features.append(value / torch.tensor(scale, dtype=torch.float32))
    value = torch.cat(features, -1).contiguous()
    if not torch.isfinite(value).all():
        raise ValueError('Nonfinite effective input')
    value[value == 0] = 0.  # +0 and -0 are the same actual condition.
    return hashlib.sha256(value.numpy().tobytes()).hexdigest()


def mapping(metadata, train, validation):
    """Source identity and split are bound to every tensor row, not its filename."""
    return [dict(row=i, id=m['id'], target=m['target'],
                 origin=[str(Path(m['folder']).resolve()), m['index'], m.get('snapshot_sha256')],
                 split='train' if i in train else 'validation' if i in validation else 'unused')
            for i, m in enumerate(metadata)]


def load_dataset(spec):
    import torch
    resource_check()
    dataset = torch.load(spec['path'], map_location='cpu', weights_only=False, mmap=True)
    if spec['metadata'] == 'embedded':
        meta = dataset['metadata']
    else:
        external = spec['metadata']
        if sha(external['path']) != external['sha256']:
            raise ValueError('metadata SHA mismatch')
        meta = json.loads(Path(external['path']).read_text())['metadata']
    train, validation = list(dataset['train_ids']), list(dataset['validation_ids'])
    n = len(meta)
    if len(set(train)) != len(train) or len(set(validation)) != len(validation):
        raise ValueError('duplicate split index')
    if set(train) & set(validation) or set(train) | set(validation) != set(range(n)):
        raise ValueError('split overlap or missing/out-of-range rows')
    if any(meta[i]['target'] == 'E41' for i in train):
        raise ValueError('E41 train leakage')
    if any('split' in m and m['split'] != ('train' if i in train else 'validation')
           for i, m in enumerate(meta)):
        raise ValueError('metadata split disagrees with tensor split')
    windows = dataset['windows']
    if set(windows) != {'observation.image', 'observation.state', 'observation.oct',
                        'observation.velocity', 'observation.previous_action', 'action'}:
        raise ValueError('unknown/missing input or target tensor')
    if any(t.shape[0] != n for t in windows.values()):
        raise ValueError('tensor row count mismatch')
    if windows['observation.state'].shape != (n, 2, 3) or windows['observation.state'].dtype != torch.float32:
        raise ValueError('unsupported state history shape')
    # constant_visual consumes only the batch dimension; archived data also uses
    # compact image placeholders. Their shape/values are not visible features.
    if windows['action'].shape != (n, 16, 3) or windows['action'].dtype != torch.float32:
        raise ValueError('unsupported action units/dtype/horizon layout')
    if not torch.isfinite(windows['action']).all():
        raise ValueError('nonfinite targets')
    return dict(data=dataset, metadata=meta, train=train, validation=validation,
                mapping=mapping(meta, set(train), set(validation)))


def enforce(plan):
    """Return the actual admitted CPU objects used by training, or raise with evidence."""
    errors, conflicts, leaks = [], [], []
    report = dict(status='rejected', errors=errors, conflicts=conflicts, split_leaks=leaks,
                  optimizer_steps=0, model_initialized=False, recipe=plan.get('recipe'))
    allowed = {'schema', 'recipe', 'input_contract', 'implementation', 'uses', 'sources',
               'purpose', 'initial_checkpoint', 'initial_sha256'}
    if plan.get('recipe') in {FIXED_RECIPE, STEADY_RECIPE, OCT20_RECIPE, OCT10_RECIPE}:
        allowed.add('selection')
    if plan.get('recipe') in {STEADY_RECIPE, OCT20_RECIPE, OCT10_RECIPE}:
        allowed.add('steady_supervision')
    if plan.get('recipe') in {OCT20_RECIPE, OCT10_RECIPE}:
        allowed.add('normalization')
    if set(plan) - allowed:
        errors.append('unknown plan options/configuration')
    if plan.get('purpose') not in {'physical_training', 'engineering_fixture'}:
        errors.append('unknown/missing data purpose')
    if plan.get('schema') != 'terminal-training-plan/v1' or plan.get('recipe') not in {RECIPE, FIXED_RECIPE, STEADY_RECIPE, OCT20_RECIPE, OCT10_RECIPE}:
        errors.append('unknown plan schema/recipe')
    try:
        validate_selection(plan)
    except ValueError as exc:
        errors.append(str(exc))
    if plan.get('uses') != USES:
        errors.append('missing, unregistered or changed supervision (including aux)')
    expected_input = INPUT10 if plan.get('recipe') == OCT10_RECIPE else INPUT20 if plan.get('recipe') == OCT20_RECIPE else INPUT
    if plan.get('input_contract') != expected_input:
        errors.append('unsupported input preprocessing/configuration')
    if plan.get('implementation') != implementation_identity():
        errors.append('implementation SHA mismatch; re-review manifest/recipe')
    if set(plan.get('sources', {})) != {'main', 'replay'}:
        errors.append('missing/unregistered source')
    # No tensor/model load on unknown execution semantics.
    if errors:
        raise LabelIntegrityError(report)
    bundles, versions, rows = {}, {}, []
    for name, ref in plan['sources'].items():
        try:
            if sha(ref['path']) != ref['sha256']:
                raise ValueError('manifest SHA mismatch')
            manifest = json.loads(Path(ref['path']).read_text())
            if manifest.get('schema') != SCHEMA:
                raise ValueError('unknown source schema')
            if manifest.get('verification') != 'verified':
                errors.append(name + ': unverified provenance')
            if manifest.get('purpose') != plan.get('purpose'):
                errors.append(name + ': source purpose differs from plan')
            semantics = manifest.get('semantics', {})
            required = {'teacher', 'rules', 'parameters', 'parameter_evidence', 'execution',
                        'observation', 'action'}
            if set(semantics) != required or any(not semantics[k] for k in required):
                errors.append(name + ': incomplete immutable semantic identity')
            else:
                if semantics['observation'] != expected_input or semantics['action'] != ACTION:
                    errors.append(name + ': unsupported observation/action semantics')
                if plan['recipe'] == OCT20_RECIPE:
                    validate_derivation(manifest, expected_input)
                elif plan['recipe'] == OCT10_RECIPE:
                    validate_derivation10(manifest, expected_input)
                if not all(semantics['execution'].get(path) == digest for path,digest in execution_identity().items()):
                    errors.append(name + ': execution/quantization content identity incomplete or stale')
                for category in ['teacher', 'rules', 'execution', 'parameter_evidence']:
                    if not isinstance(semantics[category], dict) or not semantics[category]:
                        raise ValueError('missing content identities: ' + category)
                    for path, expected in semantics[category].items():
                        if sha(path) != expected:
                            errors.append(name + ': ' + category + ' content SHA mismatch')
            version = identity(semantics)
            versions[name] = version
            if manifest.get('version') != version:
                errors.append(name + ': stale semantic version digest')
            expected_uses = {k:v for k,v in USES.items() if v['source'] == name}
            if manifest.get('supervision') != expected_uses:
                errors.append(name + ': manifest supervision range mismatch')
            spec = manifest['dataset']
            if sha(spec['path']) != spec['sha256']:
                raise ValueError('dataset SHA mismatch')
            bundle = load_dataset(spec)
            if any(r['origin'][2] is None for r in bundle['mapping']):
                errors.append(name + ': unverified row provenance; snapshot SHA absent')
            if name == 'main':
                pools = bundle['data']['pools']
                if any(not pools.get(b) or not set(pools[b]).issubset(bundle['train']) for b in BINS):
                    raise ValueError('main sampling pool empty or crosses train split')
            elif set(m['bin'] for i,m in enumerate(bundle['metadata']) if i in bundle['train']) != set(OLD_BINS):
                raise ValueError('replay bins do not match fixed recipe')
            if manifest.get('mapping_sha256') != identity(bundle['mapping']):
                errors.append(name + ': stale row/source/split mapping')
            split = dict(train=bundle['train'], validation=bundle['validation'])
            if manifest.get('split_sha256') != identity(split):
                errors.append(name + ': stale split manifest')
            bundles[name] = bundle
            bundle['manifest'] = manifest
            for split_name in ['train', 'validation']:
                ids = bundle[split_name]
                for i in ids:
                    if i % 128 == 0:
                        resource_check()
                    target = bundle['data']['windows']['action'][i]
                    selected = [v for v in expected_uses.values() if v['split'] == split_name
                                and (v['selector'] == 'all' or bool(target.eq(0).all()))]
                    scope = sorted({(step, axis) for v in selected for step in v['steps'] for axis in v['axes']})
                    row = dict(source=name, version=version, sample_id=bundle['metadata'][i]['id'],
                               row=i, split=split_name, input_sha256=effective_input(bundle['data']['windows'], i, .01 if plan['recipe']==OCT10_RECIPE else .02 if plan['recipe']==OCT20_RECIPE else .05),
                               origin=bundle['mapping'][i]['origin'], scope=scope,
                               targets={(s,a):float(target[s,a]) for s,a in scope})
                    rows.append(row)
        except (KeyError, ValueError, TypeError, OSError, RuntimeError) as exc:
            errors.append(name + ': ' + str(exc))
    if len(set(versions.values())) != 1:
        errors.append('source semantic versions differ')
    grouped = {}
    for row in rows:
        grouped.setdefault(row['input_sha256'], []).append(row)
    same_origin_pairs, same_origin_conflicts = 0, 0
    for group in grouped.values():
        resource_check()
        for j, right in enumerate(group):
            for left in group[:j]:
                def reference(r):
                    return {k:r[k] for k in ['source', 'version', 'sample_id', 'row', 'split']}
                if left['split'] != right['split']:
                    leaks.append(dict(left=reference(left), right=reference(right), reason='same effective input across train/validation'))
                    continue
                shared = set(left['targets']) & set(right['targets'])
                changed = [dict(step=s, axis=ACTION['axes'][a], left=left['targets'][s,a],
                                right=right['targets'][s,a], difference=right['targets'][s,a]-left['targets'][s,a])
                           for s,a in sorted(shared) if left['targets'][s,a] != right['targets'][s,a]]
                if left['source'] != right['source'] and left['origin'] == right['origin'] and left['split'] == 'train':
                    same_origin_pairs += 1
                    same_origin_conflicts += any(d['step'] == 0 and d['axis'] in ['A', 'B'] for d in changed)
                if changed:
                    conflicts.append(dict(left=reference(left), right=reference(right),
                        supervised_overlap=[dict(step=s, axis=ACTION['axes'][a]) for s,a in sorted(shared)],
                        differences=changed, input_sha256=left['input_sha256']))
    # Provenance leakage also matters when numerical inputs differ.
    origins = {}
    for row in rows:
        key = tuple(row['origin'])
        if key in origins and origins[key]['split'] != row['split']:
            leaks.append(dict(left=origins[key], right={k:row[k] for k in ['source','sample_id','split']},
                              reason='same raw provenance across train/validation'))
        origins[key] = {k:row[k] for k in ['source','sample_id','split']}
    if conflicts:
        errors.append('different targets for identical effective input and supervised axis/step')
    if leaks:
        errors.append('training/validation leakage')
    steady_schedule = None
    if not errors and plan['recipe'] in {STEADY_RECIPE, OCT20_RECIPE, OCT10_RECIPE}:
        try:
            steady_schedule = validate_steady(plan, bundles['main'])
            report['steady_coverage'] = dict(pool_count=len(steady_schedule['pool']),
                draws=sum(steady_schedule['counts']),
                active_updates=sum(n > 0 for n in steady_schedule['counts']),
                schedule_sha256=identity(steady_schedule), source='main', weight=4.0)
        except (KeyError, ValueError, TypeError, OSError, RuntimeError) as exc:
            errors.append('steady supervision: ' + str(exc))
    report.update(sources=versions, checked_rows=len(rows), conflict_pairs=len(conflicts),
                  same_origin_training_source_pairs=same_origin_pairs,
                  same_origin_training_first_AB_conflicts=same_origin_conflicts,
                  peak_RSS_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    if errors:
        raise LabelIntegrityError(report)
    report['status'] = 'admitted'
    return AdmittedSources(bundles, plan, steady_schedule), report
