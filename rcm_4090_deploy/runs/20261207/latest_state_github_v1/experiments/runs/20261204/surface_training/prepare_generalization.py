"""Freeze9 geometric transfer starts before reading their candidate outcomes."""
import json,gzip,pickle,sys,gc,ctypes
import numpy as np
from evidence import ROOT,OUT,save,log,sha
sys.path.insert(0,str(ROOT/'runs/20261204/terminal_surface_implementation'))
from scene_inputs import cpu


def main():
    source=ROOT/'runs/20261128/nearfield_matched_surface_v2/frozen_plan.json'
    frozen=json.loads(source.read_text())
    jobs=['G00_s1926112701','G04_s1926112701','G06_s1926112701']
    cases=[]
    for job in jobs:
        original=next(j for j in frozen['jobs'] if j['id']==job)
        for i,octv in enumerate(([0,0,15],[3,0,15],[-3,0,25])):
            name=job+'_surface_start'+str(i)
            folder=OUT/'generalization_inputs'/name;folder.mkdir(parents=True,exist_ok=False)
            # The frozen CPU helper indexes G by target_id, not seeded job id.
            scene,world,meta=cpu.make_scene(original['target_id'],octv,prefix=[[0,0,0],[0,0,0]],tolerance_um=3.)
            np.testing.assert_allclose(world,original['target_world_mm'],atol=1e-12,rtol=0)
            try:
                path=folder/'initial_state.pkl.gz'
                with gzip.open(path,'wb') as f:pickle.dump(cpu.snapshot_api.capture_state(scene),f,protocol=5)
                save(str((folder/'spec.json').relative_to(OUT)),dict(world_mm=world,eye=cpu.EYE,requested_oct_um=octv,
                    actual_initial_oct_um=cpu.oct_at(world,cpu.engine.tip(scene)),placement_residual_um=meta['placement_residual_um'],
                    initial_snapshot_path=str(path),initial_snapshot_sha256=sha(path),source_job=job,
                    target_analytic_gap_um=cpu.gap(world)))
                cases.append(dict(id=name,target=original['target_id'],bin='geometric_generalization',folder=str(folder),index=1))
                log('generalization_start_frozen',dict(status='passed',id=name,placement_residual_um=meta['placement_residual_um'],policy_calls=0))
            finally:
                scene.close();del scene;gc.collect();ctypes.CDLL('libc.so.6').malloc_trim(0)
    save('generalization_plan.json',dict(schema='surface-geometric-generalization/v1',cases=cases,
        frozen_source=dict(path=str(source),sha256=sha(source)),model_selection=False,training_targets=['E00','E02','E40','E42'],
        requested_initial_oct_um=[[0,0,15],[3,0,15],[-3,0,25]],placement_tolerance_um=3.,
        scope='geometric transfer of this finetune;historical development G locations,not-blind-final-test',
        cycles=240,position_limit_um=12.5,penetration_limit_um=2.,tail_zero_cycles=200))
    save('generalization_plan_ref.json',dict(path=str(OUT/'generalization_plan.json'),sha256=sha(OUT/'generalization_plan.json')))


if __name__=='__main__':
    try:main()
    except BaseException as e:log('generalization_start_preparation_failed',dict(status='failed',error=repr(e)));raise
