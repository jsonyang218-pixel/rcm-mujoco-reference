"""Extract observations only; never read an old action tensor as supervision."""
from pathlib import Path
import json
import numpy as np
from evidence import ROOT, OUT, save, sha, log


def main():
    import torch
    original = ROOT / 'runs/20261204/oct20_preserve100/full_source_interval_admission/selection2458.json'
    selection = json.loads(original.read_text())
    source = selection['raw_dataset']
    assert sha(source['path']) == source['sha256']
    dataset = torch.load(source['path'], map_location='cpu', mmap=True, weights_only=False)
    selected = selection['rows']
    assert len(selected) == 2458 and all(r['metadata']['target'] != 'E41' for r in selected)
    arrays = dict(oct=[], velocity=[], previous=[])
    for row in selected:
        i = row['row']
        assert i in dataset['train_ids']
        for key, oldkey in [('oct','observation.oct'),('velocity','observation.velocity'),('previous','observation.previous_action')]:
            a = dataset['windows'][oldkey][i].numpy().copy()
            if key != 'oct' and a.ndim == 2: a = a[-1]
            assert a.shape == ((2,4) if key == 'oct' else (3,))
            assert np.isfinite(a).all()
            arrays[key].append(a)
    np.savez(OUT / 'raw_observations.npz', **{k: np.asarray(v, np.float32) for k,v in arrays.items()})
    save('selection.json', dict(rows=selected, source_selection=dict(path=str(original),sha256=sha(original)),
        raw_dataset=source, observation_arrays=dict(path=str(OUT/'raw_observations.npz'),sha256=sha(OUT/'raw_observations.npz')),
        old_action_tensors_used_as_targets=False))
    log('extract_raw_observations', dict(status='passed', rows=2458, old_targets_read=False))


if __name__ == '__main__':
    try: main()
    except BaseException as e: log('extract_raw_observations',dict(status='failed',error=repr(e)));raise
