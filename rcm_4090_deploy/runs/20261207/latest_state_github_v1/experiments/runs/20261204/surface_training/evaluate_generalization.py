"""Reuse real RGBD/OCT14-start pipeline, changing only model/execution and explicit task gates."""
import os,sys,json,types,importlib.util,gc
import numpy as np
from pathlib import Path
from evidence import ROOT,OUT,log,save,sha


def main(case_id):
    os.environ.update(CUDA_VISIBLE_DEVICES='0',CUDA_DEVICE_ORDER='PCI_BUS_ID',MUJOCO_GL='egl',MUJOCO_EGL_DEVICE_ID='0',
                     RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1')
    plan=json.loads((OUT/'training_plan.json').read_text())
    from surface_admission import enforce
    _,receipt=enforce(plan);assert receipt['status']=='admitted'
    trained=json.loads((OUT/'training_result.json').read_text());assert sha(trained['checkpoint'])==trained['sha256']
    t=ROOT/'runs/20261202/terminal_stability_repair'
    path=OUT/'generic_sensor_probe.py'
    specmod=importlib.util.spec_from_file_location('_surface_probe_original',path)
    legacy=importlib.util.module_from_spec(specmod);sys.modules[specmod.name]=legacy;specmod.loader.exec_module(legacy)
    actual=legacy.original;proxy=types.SimpleNamespace(**vars(actual));legacy.original=proxy
    destination=OUT/'generalization';destination.mkdir(exist_ok=True)
    from surface_runtime import load
    proxy.policy=lambda path:load(plan,trained['checkpoint'])
    from surface_execution import SurfaceExecution
    from surface_teacher import trace_preview
    def execute(scene,raw,commit=True):
        execution=SurfaceExecution(scene)
        motion,trace,_=trace_preview(scene,lambda:execution.preview_action(raw))
        if commit:execution.apply(motion)
        samples=[dict(tip_world_mm=r['world_mm'],encoder_ABCE=r['robot'],native=r['native']) for r in trace]
        return motion,samples
    proxy.execute_trace=execute
    legacy.OUT=destination
    legacy.save=lambda name,value:save('generalization/'+name,value)
    legacy.log=lambda stage,value:log('surface_real_sensor_'+stage,json.loads(json.dumps(value,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x))))
    selection=OUT/'candidate_selection.json'
    if not selection.exists():save('candidate_selection.json',dict(selected=trained))
    legacy.training_result_path=lambda:selection
    evalref=json.loads((OUT/'generalization_plan_ref.json').read_text());assert sha(evalref['path'])==evalref['sha256']
    spec=next(r for r in json.loads(Path(evalref['path']).read_text())['cases'] if r['id']==case_id)
    result=legacy.probe(spec)
    if result['status']=='engineering_failed':raise RuntimeError(result)
    result.update(runtime_overrides=1,execution_contract=plan['surface_contract']['execution'],
                  gate_scope='legacy diagnostics; explicit surface contract scored separately')
    save('generalization/G_probes/'+case_id+'/result.json',result)
    folder=destination/'G_probes'/case_id
    cycles=json.loads((folder/'cycles.json').read_text())
    points=np.load(folder/'inner_steps.npz')['tip_world_mm']
    assert points.shape==(240,25,3)
    world=np.asarray(result['target_world_mm'])
    xyz=(np.asarray([r['post_tip'] for r in cycles])-world)*1000
    changes=np.array([np.asarray(r['motor']['actual_after_robot_ABCE'])-np.asarray(r['motor']['actual_before_robot_ABCE']) for r in cycles])[:,:3]
    sys.path.insert(0,str(ROOT/'runs/20261201/policy_terminal_braking_v7'))
    # Import only the geometric function; CPU helper's renderer/import override
    # must never enter the active real-sensor process.
    from scipy.optimize import brentq
    eye=actual.eye_frame
    # Eye geometry was saved with the raw starting observation's source spec.
    source_spec=json.loads((Path(spec['folder'])/'spec.json').read_text());eye=source_spec['eye']
    R=np.asarray(eye['rotation']);a=np.asarray(eye['radii_mm']);center=np.asarray(eye['center_mm'])
    def gap(p):
        x=(p-center)@R;aa=a*a;level=np.sum(x*x/aa)
        if abs(level-1)<1e-14:return 0.
        def f(lam):return np.sum(aa*x*x/(aa+lam)**2)-1
        root=brentq(f,0,float(aa.max())) if level>1 else brentq(f,-float(aa.min())+1e-10,0)
        return float(np.linalg.norm(aa*x/(aa+root)-x)*1000*(1 if level<1 else -1))
    gaps=np.array([gap(p) for p in points.reshape(-1,3)])
    def reversals(v):
        s=np.sign(v);s=s[s!=0];return int(np.sum(s[1:]!=s[:-1]))
    tail_inner_range=np.ptp(points[-200:].reshape(-1,3),axis=0)*1000
    endpoint_settled=all(r['motor']['actual_after_robot_ABCE']==r['motor']['quantized_target_robot_ABCE']
        and np.all(np.abs(r['motor']['actual_velocity_rad_rad_m_per_s'])<1e-12) for r in cycles[-3:])
    gates=dict(position=result['last200_max_true_error_um']<=12.5,inner_position=result['last200_max_inner_true_error_um']<=12.5,
        depth=float(np.maximum(-gaps,0).max())<=2.,tail_ABC_zero=bool(np.all(changes[-200:]==0)),
        tail_inner_xyz_zero=bool(np.all(tail_inner_range==0)),
        stopped_final_three=bool(np.all(changes[-3:]==0)) and endpoint_settled,C_full_le4=reversals(changes[:,2])<=4)
    scored=dict(status='passed' if all(gates.values()) else 'physical_gate_failed',id=case_id,gates=gates,
        kind='trained_model_with_real_RGBD_OCT_sensor',checkpoint_sha256=trained['sha256'],normalization_um=20,
        evaluator_source_sha256=sha(__file__),legacy_sensor_probe_sha256=sha(path),
        terminal_xyz_signed_um=xyz[-1],terminal_xyz_abs_um=np.abs(xyz[-1]),tail200_xyz_mae_um=np.abs(xyz[-200:]).mean(0),
        terminal_3d_error_um=float(np.linalg.norm(xyz[-1])),tail200_max_3d_error_um=result['last200_max_true_error_um'],
        maximum_penetration_um=float(np.maximum(-gaps,0).max()),outside_substeps=int(np.sum(gaps<0)),
        final_three_encoder_targets_reached=endpoint_settled,tail_inner_xyz_range_um=tail_inner_range,
        ABC_full_reversals=[reversals(changes[:,i]) for i in range(3)],ABC_tail_reversals=[reversals(changes[-200:,i]) for i in range(3)],
        ABC_tail_moving_cycles=np.sum(changes[-200:]!=0,axis=0),last50_max_abs_rawC_um=result['last50_max_abs_rawC_um'],
        approach_speed_gate='deferred',puncture_safety_verified=False,old_gates_retained_as_legacy_diagnostics=result['gates'])
    np.savez_compressed(folder/'xyz_errors.npz',error_xyz_um=xyz,time_s=np.arange(1,241)*.05)
    save('generalization/G_probes/'+case_id+'/surface_result.json',scored)
    log('surface_model_real_sensor_case',scored)


if __name__=='__main__':
    try:main(sys.argv[1])
    except BaseException as e:
        import traceback
        r=dict(status='engineering_failed',case=sys.argv[1],error=repr(e),traceback=traceback.format_exc())
        save('eval_failure_'+sys.argv[1]+'.json',r);log('surface_evaluation_failed',r);raise
