"""One fixed recipe: restore zero4 cadence using current certified training labels."""
import json
from pathlib import Path
from scripts.research.terminal_oct_contract import OCT20_RECIPE
from scripts.research.terminal_oct10_contract import OCT10_RECIPE

STEADY_RECIPE = 'terminal-consistent-steady-fixed-final/v1'
STEADY_RECIPES = {STEADY_RECIPE, OCT20_RECIPE, OCT10_RECIPE}
STEADY_SEED = 2026120105


def registration(plan):
    if plan.get('recipe') not in STEADY_RECIPES:
        if 'steady_supervision' in plan:
            raise ValueError('steady supervision requires its explicit recipe')
        return
    spec = plan.get('steady_supervision', {})
    expected = dict(source='main', split='train', selector='entire-sequence-zero',
                    steps=[0], axes=[0, 1, 2], weight=4.0, seed=STEADY_SEED,
                    pool_count=474, expected_draws=1535, expected_active_updates=991,
                    rng_isolation='fork-cpu-and-current-cuda-per-update')
    if set(spec) != set(expected) | {'schedule', 'pool_sha256'}:
        raise ValueError('missing/unregistered steady supervision configuration')
    if any(spec[k] != v for k, v in expected.items()):
        raise ValueError('steady supervision contract changed')
    if set(spec['schedule']) != {'path', 'sha256'}:
        raise ValueError('steady schedule must be content pinned')


def validate_steady(plan, main):
    from lerobot_training.label_integrity import identity, sha
    import torch
    registration(plan)
    spec = plan['steady_supervision']
    ref = spec['schedule']
    if sha(ref['path']) != ref['sha256']:
        raise ValueError('steady schedule SHA mismatch')
    schedule = json.loads(Path(ref['path']).read_text())
    if set(schedule) != {'schema', 'seed', 'pool', 'counts', 'ids', 'cadence'}:
        raise ValueError('unknown steady schedule fields')
    if schedule['schema'] != 'terminal-steady-schedule/v1' or schedule['seed'] != STEADY_SEED:
        raise ValueError('unknown steady schedule schema/seed')
    windows = main['data']['windows']
    pool = [int(i) for i in main['train'] if bool(windows['action'][i].eq(0).all())]
    if len(pool) != 474 or schedule['pool'] != pool or identity(pool) != spec['pool_sha256']:
        raise ValueError('steady pool differs from current whole-sequence-zero training set')
    if any(main['metadata'][i]['target'] == 'E41' for i in pool):
        raise ValueError('E41 in steady training pool')
    cadence_ref = schedule['cadence']
    if set(cadence_ref) != {'path', 'sha256'} or sha(cadence_ref['path']) != cadence_ref['sha256']:
        raise ValueError('historical cadence SHA mismatch')
    cadence = json.loads(Path(cadence_ref['path']).read_text())
    if cadence.get('schema') != 'terminal-zero-cadence/v1':
        raise ValueError('unknown cadence schema')
    if not isinstance(cadence.get('sources'), dict) or not cadence['sources']:
        raise ValueError('missing historical cadence source evidence')
    counts = schedule['counts']
    if len(counts) != 1200 or any(type(n) is not int or not 0 <= n <= 10 for n in counts):
        raise ValueError('invalid steady per-update counts')
    if counts != cadence['counts'] or sum(counts) != 1535 or sum(n > 0 for n in counts) != 991:
        raise ValueError('steady coverage does not match frozen historical cadence')
    for path, digest in cadence['sources'].items():
        if sha(path) != digest:
            raise ValueError('historical cadence evidence changed')
    if len(schedule['ids']) != 1200:
        raise ValueError('steady schedule must have1200 updates')
    generator = torch.Generator().manual_seed(STEADY_SEED)
    for n, ids in zip(counts, schedule['ids']):
        expected = [pool[i] for i in torch.randint(len(pool), (n,), generator=generator).tolist()]
        if any(type(i) is not int for i in ids) or ids != expected:
            raise ValueError('steady draws differ from frozen seed/pool/cadence')
    return schedule


def isolated_zero_loss(model, integrate, data, keys, ids, std, step):
    import torch
    if not ids:
        return std.new_zeros(())
    cuda_devices = [std.device.index] if std.device.type == 'cuda' else []
    # This extra forward must not change the main/RF/replay random streams.
    with torch.random.fork_rng(devices=cuda_devices):
        torch.manual_seed(STEADY_SEED + step)
        # A one-row backward selects a Triton JIT kernel needing unavailable
        # Python headers. The duplicate row is excluded from the objective.
        compute_ids = ids if len(ids) > 1 else ids * 2
        prediction = integrate(model, tuple(data[k][compute_ids] for k in keys))[:len(ids), 0]
        return (prediction / std).square().mean()
