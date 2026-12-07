"""All new labels are re-executed teacher trajectories, never old target aliases."""
import json, sys, traceback, time
import numpy as np
from evidence import ROOT, OUT, log, save, sha
IMPL = ROOT/'runs/20261204/terminal_surface_implementation'
sys.path.insert(0,str(IMPL))
sys.path.insert(0,str(OUT))
from scene_inputs import cpu
from surface_teacher import propose, trace_preview
from surface_execution import SurfaceExecution, UNIT
from surface_contract import CONTRACT

OFFSETS = (0,2,4,8,16)


def one(scene, row, inputs):
    world = np.asarray(row['metadata']['world_mm'])
    scene.set_target_world(world)
    cpu.snapshot_api.restore_state(scene,cpu.snapshot_api.load_snapshot(row['observation']))
    executor = SurfaceExecution(scene)
    octh = inputs['oct'].copy(); velocity = inputs['velocity'].copy(); previous = inputs['previous'].copy()
    bias = octh[-1,:3]*1000 - cpu.oct_at(world,cpu.engine.tip(scene))
    observations=[]; actions=[]; evidence=[]
    for tick in range(32):
        observations.append(dict(oct=octh.copy(), velocity=velocity.copy(), previous=previous.copy()))
        old_handles=tuple(scene.motor_execution.backend.handles)
        motion, trace, diagnostic = propose(scene,world,cpu.gap)
        target=tuple(motion.record['handles_ABCE'])
        raw=np.asarray(diagnostic['raw_relative_representative_deg_deg_mm'],dtype=np.float32)
        for axis in range(3):
            if target[axis] == old_handles[axis]:raw[axis]=0.
        actual, actual_trace, _ = trace_preview(scene,lambda:executor.preview_action(raw))
        assert actual.record['handles_ABCE'] == motion.record['handles_ABCE'], (tick,raw.tolist(),actual.record['handles_ABCE'],motion.record['handles_ABCE'])
        np.testing.assert_array_equal([r['robot'] for r in actual_trace],[r['robot'] for r in trace])
        np.testing.assert_array_equal([r['native'] for r in actual_trace],[r['native'] for r in trace])
        q=scene.current_task().copy()
        executor.apply(actual)
        velocity=np.asarray((scene.current_task()-q)/UNIT/.05,dtype=np.float32)
        previous=raw.copy()
        oct_new=np.r_[cpu.oct_at(world,cpu.engine.tip(scene),bias)/1000,1.].astype(np.float32)
        octh=np.stack([octh[-1],oct_new])
        actions.append(raw)
        evidence.append(dict(tick=tick, handles=target, actual_before=actual.record['actual_before_robot_ABCE'],
            actual_after=actual.record['actual_after_robot_ABCE'], geometry=diagnostic['geometry'],
            mode=diagnostic['mode'], zero_is_continuation=bool(np.all(raw==0)),
            actual_settled=scene.motor_execution.settled(), float32_exact_substeps=True))
    values=dict(oct=np.stack([observations[i]['oct'] for i in OFFSETS]),
                velocity=np.stack([observations[i]['velocity'] for i in OFFSETS]),
                previous=np.stack([observations[i]['previous'] for i in OFFSETS]),
                action=np.stack([actions[i:i+16] for i in OFFSETS]).astype(np.float32))
    assert values['action'].shape==(5,16,3)
    metadata=dict(raw_id=row['id'], raw_target=row['metadata']['target'], raw_snapshot=row['observation']['snapshot_path'],
        raw_snapshot_sha256=row['observation']['snapshot_sha256'], contract=CONTRACT, offsets=OFFSETS,
        original_target_surface_gap_um=cpu.gap(world), target_world_mm=world.tolist(),
        derived_observations='simulation:fixed-original-OCT-bias;not-new-sensor-data',
        teacher_label_provenance='new32step-reexecution;no-legacy-action-targets', evidence=evidence)
    return values,metadata


def main():
    selection=json.loads((OUT/'selection.json').read_text()); rows=selection['rows']
    arrays=np.load(OUT/'raw_observations.npz'); assert sha(OUT/'raw_observations.npz')==selection['observation_arrays']['sha256']
    scene=cpu.engine.RCMSceneV9();scene.enable_motor_execution()
    started=time.monotonic(); resumed=0
    try:
        for n,row in enumerate(rows):
            datafile=OUT/('labels/%04d.npz'%n); metafile=OUT/('labels/%04d.json'%n)
            if datafile.exists() and metafile.exists():
                meta=json.loads(metafile.read_text())
                assert meta['contract']==CONTRACT and meta['raw_snapshot_sha256']==row['observation']['snapshot_sha256']
                assert sha(datafile)==meta['npz_sha256']; resumed+=1;continue
            assert not datafile.exists() and not metafile.exists(), 'Incomplete source artifact requires explicit review'
            save('progress.json',dict(stage='teacher_relabel',ordinal=n,total=len(rows),id=row['id'],elapsed_s=time.monotonic()-started))
            values,metadata=one(scene,row,{k:arrays[k][n] for k in arrays.files})
            datafile.parent.mkdir(exist_ok=True)
            np.savez(datafile,**values); metadata['npz_sha256']=sha(datafile)
            save(str(metafile.relative_to(OUT)),metadata)
            log('new_teacher_source_verified',dict(status='passed',ordinal=n,id=row['id'],labels=5,horizon=16,
                source_snapshot_sha256=metadata['raw_snapshot_sha256'],float32_full_substep_parity=True))
        save('relabel_complete.json',dict(status='passed',sources=len(rows),windows=5*len(rows),elapsed_s=time.monotonic()-started,resumed_sources=resumed))
        log('new_teacher_relabel_complete',dict(status='passed',sources=len(rows),windows=5*len(rows)))
    finally:scene.close()


if __name__=='__main__':
    try:main()
    except BaseException as e:
        failure=dict(status='failed',error=repr(e),traceback=traceback.format_exc())
        save('relabel_failure.json',failure);log('new_teacher_relabel_failed',failure);raise
