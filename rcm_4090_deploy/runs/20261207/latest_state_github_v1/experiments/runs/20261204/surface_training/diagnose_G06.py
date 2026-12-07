"""Counterfactual read-only motor/teacher diagnosis; never substitutes a model result."""
from evidence import ROOT,OUT,save,log
import sys,json,traceback,copy
from pathlib import Path
import numpy as np
sys.path.insert(0,str(ROOT/'runs/20261204/terminal_surface_implementation'))
from scene_inputs import cpu
sys.path.insert(0,str(OUT))
from surface_execution import SurfaceExecution
from surface_teacher import propose,trace_preview


def main():
    name='G06_s1926112701_surface_start0'
    folder=OUT/'generalization/G_probes'/name
    cycles=json.loads((folder/'cycles.json').read_text())
    result=json.loads((folder/'surface_result.json').read_text())
    tail=np.array([c['motor']['actual_after_robot_ABCE'][2] for c in cycles[-200:]])
    periods=[p for p in range(1,41) if np.array_equal(tail[p:],tail[:-p])]
    assert periods and periods[0]==5
    spec=next(s for s in json.loads((OUT/'generalization_plan.json').read_text())['cases'] if s['id']==name)
    observations=[json.loads(s) for s in (Path(spec['folder'])/'observations.jsonl').read_text().splitlines()]
    world=np.asarray(json.loads((Path(spec['folder'])/'spec.json').read_text())['world_mm'])
    scene=cpu.engine.RCMSceneV9();scene.set_target_world(world);scene.enable_motor_execution()
    try:
        cpu.snapshot_api.restore_state(scene,cpu.snapshot_api.load_snapshot(observations[spec['index']]))
        execution=SurfaceExecution(scene)
        for c in cycles[:100]:
            motion=execution.preview_action(c['raw'])
            for key in ('handles_ABCE','quantized_target_robot_ABCE','actual_before_robot_ABCE','actual_after_robot_ABCE'):
                assert motion.record[key]==c['motor'][key]
            execution.apply(motion)
        snapshot=cpu.snapshot_api.capture_state(scene);branches={}
        for mode in ('zero_continue_diagnostic_only','new_teacher_oracle'):
            cpu.snapshot_api.restore_state(scene,copy.deepcopy(snapshot))
            executor=SurfaceExecution(scene);points=[];enc=[]
            for t in range(20):
                if mode=='new_teacher_oracle':motion,trace,_=propose(scene,world,cpu.gap)
                else:motion,trace,_=trace_preview(scene,lambda:executor.preview_action([0.,0.,0.]))
                executor.apply(motion)
                points.extend(r['world_mm'] for r in trace);enc.extend(r['robot'] for r in trace)
            changes=np.diff(np.asarray(enc),axis=0)
            branches[mode]=dict(final_error_um=float(np.linalg.norm(cpu.engine.tip(scene)-world)*1000),
                settled=scene.motor_execution.settled(),tail250_motion_counts=np.abs(changes[-250:,:3]).sum(0),
                maximum_penetration_um=max(0.,-min(cpu.gap(p) for p in points)),
                not_a_policy_fix=True,not_substituted_into_generalization_results=True)
            assert branches[mode]['settled'] and np.all(changes[-250:,:3]==0)
        diagnosis=dict(status='diagnostic_verified',case=name,neural_actual_C_encoder_period=5,
            model_tail_C_reversals=result['ABC_tail_reversals'][2],model_tail_moving_cycles=result['ABC_tail_moving_cycles'][2],
            branches=branches,training_updates=0,weights_unchanged=True,original_model_generalization_status=result['status'],
            conclusion='Motor and new teacher can settle from the same state; learned policy repeatedly retargets adjacent C handles at this G06 lattice phase. This is an observed policy transfer failure, not proof that attention architecture is required.')
        save('G06_COUNTERFACTUAL_DIAGNOSIS.json',diagnosis);log('G06_same_state_teacher_and_zero_diagnosis',diagnosis)
    finally:scene.close()


if __name__=='__main__':
    try:main()
    except BaseException as e:
        r=dict(status='failed',error=repr(e),traceback=traceback.format_exc());save('G06_diagnosis_failure.json',r);log('G06_diagnosis_failed',r);raise
