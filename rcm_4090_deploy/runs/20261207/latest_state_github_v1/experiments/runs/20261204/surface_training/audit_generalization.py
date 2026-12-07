"""Independent CPU re-execution of saved policy commands and common physical scoring."""
import sys,json,traceback
import numpy as np
from pathlib import Path
from evidence import ROOT,OUT,log,save,sha
sys.path.insert(0,str(ROOT/'runs/20261204/terminal_surface_implementation'))
from scene_inputs import cpu
sys.path.insert(0,str(OUT))
from surface_execution import SurfaceExecution
from surface_teacher import trace_preview


def main():
    plan=json.loads((OUT/'training_plan.json').read_text())
    specs=json.loads((OUT/'generalization_plan.json').read_text())['cases']
    trained=json.loads((OUT/'training_result.json').read_text())
    assert sha(trained['checkpoint'])==trained['sha256']
    scene=cpu.engine.RCMSceneV9();scene.enable_motor_execution();completed=[]
    try:
        for spec in specs:
            name=spec['id'];folder=OUT/'generalization/G_probes'/name
            if not (folder/'surface_result.json').exists():raise RuntimeError('Missing completed evaluation: '+name)
            result=json.loads((folder/'surface_result.json').read_text())
            assert result['checkpoint_sha256']==trained['sha256']
            cycles=json.loads((folder/'cycles.json').read_text())
            saved_points=np.load(folder/'inner_steps.npz')['tip_world_mm']
            original=json.loads((folder/'result.json').read_text())
            source=Path(spec['folder'])
            observations=[json.loads(s) for s in (source/'observations.jsonl').read_text().splitlines()]
            world=np.asarray(original['target_world_mm']);scene.set_target_world(world)
            cpu.snapshot_api.restore_state(scene,cpu.snapshot_api.load_snapshot(observations[spec['index']]))
            execution=SurfaceExecution(scene);maxdiff=0.
            for i,cycle in enumerate(cycles):
                motion,trace,_=trace_preview(scene,lambda:execution.preview_action(cycle['raw']))
                for k in ('handles_ABCE','quantized_target_robot_ABCE','actual_before_robot_ABCE','actual_after_robot_ABCE'):
                    assert motion.record[k]==cycle['motor'][k],(name,i,k)
                points=np.asarray([r['world_mm'] for r in trace])
                diff=float(np.max(np.abs(points-saved_points[i])));maxdiff=max(maxdiff,diff)
                assert diff<=1e-10,(name,i,diff)
                execution.apply(motion)
            assert len(cycles)==240 and saved_points.shape==(240,25,3)
            xyz=(np.asarray([c['post_tip'] for c in cycles])-world)*1000
            np.testing.assert_allclose(np.linalg.norm(xyz,axis=1),[c['error_um'] for c in cycles],atol=1e-7,rtol=0)
            changes=np.asarray([np.asarray(c['motor']['actual_after_robot_ABCE'])-np.asarray(c['motor']['actual_before_robot_ABCE']) for c in cycles])[:,:3]
            def reversals(v):
                s=np.sign(v);s=s[s!=0];return int(np.sum(s[1:]!=s[:-1]))
            settled=all(c['motor']['actual_after_robot_ABCE']==c['motor']['quantized_target_robot_ABCE']
                        and np.all(np.abs(c['motor']['actual_velocity_rad_rad_m_per_s'])<1e-12) for c in cycles[-3:])
            inner_range=np.ptp(saved_points[-200:].reshape(-1,3),axis=0)*1000
            gaps=np.asarray([cpu.gap(p) for p in saved_points.reshape(-1,3)])
            inner_error=float(np.linalg.norm(saved_points[-200:]-world,axis=2).max()*1000)
            post_error=float(np.linalg.norm(xyz[-200:],axis=1).max())
            gates=dict(position=post_error<=12.5,inner_position=inner_error<=12.5,
                depth=float(np.maximum(-gaps,0).max())<=2.,tail_ABC_zero=bool(np.all(changes[-200:]==0)),
                tail_inner_xyz_zero=bool(np.all(inner_range==0)),stopped_final_three=settled,
                C_full_le4=reversals(changes[:,2])<=4)
            save('generalization_audit/'+name+'_before_independent_scoring.json',result)
            result.pop('evaluator_source_sha256',None)
            result.update(status='passed' if all(gates.values()) else 'physical_gate_failed',gates=gates,
                terminal_xyz_signed_um=xyz[-1],terminal_xyz_abs_um=np.abs(xyz[-1]),terminal_3d_error_um=float(np.linalg.norm(xyz[-1])),
                tail200_xyz_mae_um=np.abs(xyz[-200:]).mean(0),tail200_max_3d_error_um=post_error,
                maximum_penetration_um=float(np.maximum(-gaps,0).max()),outside_substeps=int(np.sum(gaps<0)),
                ABC_full_reversals=[reversals(changes[:,a]) for a in range(3)],ABC_tail_reversals=[reversals(changes[-200:,a]) for a in range(3)],
                ABC_tail_moving_cycles=np.sum(changes[-200:]!=0,axis=0),final_three_encoder_targets_reached=settled,
                tail_inner_xyz_range_um=inner_range,independent_replay_substeps=6000,independent_replay_max_abs_mm=maxdiff,
                scoring_source_sha256=sha(__file__),execution_adapter_sha256=sha(OUT/'surface_execution.py'),
                model_runtime_sha256=sha(OUT/'surface_runtime.py'))
            save('generalization/G_probes/'+name+'/surface_result.json',result)
            row=dict(id=name,status=result['status'],substeps=6000,max_abs_world_difference_mm=maxdiff,gates=gates)
            completed.append(row);log('surface_generalization_independent_motor_replay_and_scoring',row)
        save('generalization_audit_result.json',dict(status='verified',cases=len(completed),substeps=6000*len(completed),results=completed))
        log('surface_generalization_replay_complete',dict(status='passed',cases=len(completed),substeps=6000*len(completed)))
    finally:scene.close()


if __name__=='__main__':
    try:main()
    except BaseException as e:
        r=dict(status='failed',error=repr(e),traceback=traceback.format_exc());save('generalization_audit_failure.json',r);log('surface_generalization_replay_failed',r);raise
