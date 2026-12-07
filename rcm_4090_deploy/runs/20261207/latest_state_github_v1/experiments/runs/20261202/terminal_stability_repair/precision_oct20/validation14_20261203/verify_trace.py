"""Independent CPU replay of one saved240x25 trajectory, no policy inference."""
from common import *
import argparse
import importlib.util
import numpy as np


def main(arm,case):
    os.environ.update(CUDA_VISIBLE_DEVICES='',RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
    sys.path.insert(0,str(V7))
    source=TASK/'precision_joint_learning_replay/audit_probe_results.py'
    specmod=importlib.util.spec_from_file_location('_independent_OCT20_motor_audit',source)
    audit=importlib.util.module_from_spec(specmod);sys.modules[specmod.name]=audit;specmod.loader.exec_module(audit)
    from lerobot_training.label_integrity import sha
    selected=read(OUT/'pair_checkpoints.json')[arm]
    spec=next(x for x in read(OUT/'evaluation_plan.json')['cases'] if x['id']==case)
    folder=OUT/'closed_loop'/arm/'E41_probes'/case
    metrics=audit.audit(folder,spec,selected['sha256'])
    score=read(OUT/'closed_loop'/arm/(case+'_worker_result.json'));rows=read(folder/'cycles.json')
    assert metrics['motor_replay_exact'] and metrics['outside_samples']==score['outside_samples']
    assert abs(metrics['tail200_max_true_error_um']-score['last200_max_true_error_um'])<1e-9
    assert metrics['C_tail_reversals']==score['C_reversals_tail200']
    goal=np.asarray(score['target_task_si'])/np.array([np.pi/180,np.pi/180,.001])
    states=np.asarray([r['post_state'] for r in rows]);error=np.abs(goal-states[-1])*[1,1,1000]
    np.testing.assert_allclose(error,score['terminal_ABC_abs_Adeg_Bdeg_Cum'],atol=1e-8,rtol=0)
    delta=np.asarray([r['motor']['actual_after_robot_ABCE'] for r in rows])-np.asarray([r['motor']['actual_before_robot_ABCE'] for r in rows])
    def flips(values):
        s=np.sign(values);s=s[s!=0];return int((s[1:]*s[:-1]<0).sum())
    assert [flips(delta[-200:,i]) for i in range(3)]==score['ABC_actual_reversals_tail200']
    assert [(delta[-200:,i]!=0).sum() for i in range(3)]==score['ABC_tail_moving_cycles']
    result=dict(status='passed',arm=arm,case=case,motor_replay_exact=True,cycles=240,physical_substeps=6000,
        final_ABC_Adeg_Bdeg_Cum=error.tolist(),tail_reversals=score['ABC_actual_reversals_tail200'],
        source_auditor_sha256=sha(source),cycles_sha256=sha(folder/'cycles.json'),points_sha256=sha(folder/'inner_steps.npz'))
    save('independent_replay/'+arm+'_'+case+'.json',result);log('OCT20_independent_saved_motor_replay',result)


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--arm',required=True);parser.add_argument('--case',required=True);args=parser.parse_args()
    try:main(args.arm,args.case)
    except BaseException as exc:
        import traceback
        result=dict(status='failed',arm=args.arm,case=args.case,error=repr(exc),traceback=traceback.format_exc());save('independent_replay/'+args.arm+'_'+args.case+'_failure.json',result);log('OCT20_independent_replay_failed',result);raise
