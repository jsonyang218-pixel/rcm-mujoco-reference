"""Three predeclared paired E41 diagnostics; fixed CPs even if offline rejected."""
from common import *
import argparse
import gc
import importlib.util
import types
import numpy as np


import common as _common

def log(stage,value):
    plain=json.loads(json.dumps(value,allow_nan=False,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x)))
    _common.log(stage,plain)

def main(arm,case_id):
    os.environ.update(CUDA_VISIBLE_DEVICES='0',CUDA_DEVICE_ORDER='PCI_BUS_ID',MUJOCO_GL='egl',MUJOCO_EGL_DEVICE_ID='0',
        RCM_DRIVER_VARIANT='g10',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',MPLBACKEND='Agg')
    from lerobot_training import label_integrity as guard
    verify_parents()
    selection=read(OUT/'pair_checkpoints.json')[arm];assert guard.sha(selection['checkpoint'])==selection['sha256']
    spec=next(x for x in read(OUT/'evaluation_plan.json')['cases'] if x['id']==case_id)
    assert spec['target']=='E41'
    source=TASK/'precision_consistent_targets/probe_consistent_policy.py'
    contract=read(OUT/'evaluation_contract.json');assert guard.sha(source)==contract['original_probe_sha256']
    specmod=importlib.util.spec_from_file_location('_OCT20_original_probe',source)
    legacy=importlib.util.module_from_spec(specmod);sys.modules[specmod.name]=legacy;specmod.loader.exec_module(legacy)
    actual=legacy.original;proxy=types.SimpleNamespace(**vars(actual));legacy.original=proxy
    destination=OUT/'closed_loop'/arm;destination.mkdir(parents=True,exist_ok=True)
    legacy.OUT=destination
    legacy.save=lambda name,value:save('closed_loop/'+arm+'/'+name,value)
    legacy.log=lambda stage,value:log('OCT20_pair_'+stage,dict(arm=arm,evidence=value))
    legacy.training_result_path=lambda:OUT/('pair_'+arm+'.json')
    scale=20 if arm=='oct20' else 50
    if arm=='oct20':
        from scripts.research.terminal_active_policy import load as load_active
        proxy.policy=lambda path:load_active()
    else:
        def baseline(path):
            e=actual.policy(path)
            import torch
            assert torch.equal(e.model.oct_std,e.model.oct_std.new_tensor([.05,.05,.05,1.]))
            action=e.get_action
            def checked(*args,**kwargs):
                assert torch.equal(e.model.oct_std,e.model.oct_std.new_tensor([.05,.05,.05,1.]))
                return action(*args,**kwargs)
            e.get_action=checked
            return e
        proxy.policy=baseline
    trace=actual.execute_trace
    def capture(scene,raw,commit=True):
        actual.append(destination/'E41_probes'/case_id/'attempts.jsonl',dict(raw=np.asarray(raw),
            state_task_si=scene.current_task(),normalization_um=scale,checkpoint_sha256=selection['sha256']))
        return trace(scene,raw,commit=commit)
    proxy.execute_trace=capture
    result=legacy.probe(spec)
    if result['status']=='engineering_failed':
        save('closed_loop/'+arm+'/'+case_id+'_worker_result.json',result)
        log('OCT20_pair_case_failed',dict(arm=arm,case=case_id,result=result))
        return
    score_result(arm,result)


def score_result(arm,result):
    case_id=result['id'];destination=OUT/'closed_loop'/arm
    selection=read(OUT/'pair_checkpoints.json')[arm];scale=20 if arm=='oct20' else 50
    folder=destination/'E41_probes'/case_id;rows=read(folder/'cycles.json')
    assert len(rows)==240 and result['checkpoint_sha256']==selection['sha256']
    states=np.asarray([r['post_state'] for r in rows]);goal=np.asarray(result['target_task_si'])/np.array([np.pi/180,np.pi/180,.001])
    signed=(goal-states)*[1,1,1000]
    np.testing.assert_allclose(np.abs(signed[-1]),result['terminal_ABC_abs_Adeg_Bdeg_Cum'],atol=1e-8,rtol=0)
    delta=np.array([r['motor']['actual_after_robot_ABCE'] for r in rows])-np.array([r['motor']['actual_before_robot_ABCE'] for r in rows])
    def reversals(x):
        s=np.sign(x);s=s[s!=0];return int((s[1:]*s[:-1]<0).sum())
    result.update(normalization_um=scale,training_run=7 if arm=='oct20' else 6,
        checkpoint_normalization_validated=True,diagnostic_only=True,
        final_signed_ABC_Adeg_Bdeg_Cum=signed[-1].tolist(),
        tail200_mean_abs_ABC_Adeg_Bdeg_Cum=np.abs(signed[-200:]).mean(0).tolist(),
        tail200_peak_abs_ABC_Adeg_Bdeg_Cum=np.abs(signed[-200:]).max(0).tolist(),
        ABC_actual_reversals_full=[reversals(delta[:,a]) for a in range(3)],
        ABC_actual_reversals_tail200=[reversals(delta[-200:,a]) for a in range(3)],
        ABC_tail_moving_cycles=[int((delta[-200:,a]!=0).sum()) for a in range(3)])
    save('closed_loop/'+arm+'/'+case_id+'_worker_result.json',result)
    log('OCT20_pair_actual_ABC_scored',dict(arm=arm,result=result))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--arm',choices=['oct20'],required=True);parser.add_argument('--case',required=True);parser.add_argument('--score-existing',action='store_true');args=parser.parse_args()
    try:
        if args.score_existing:score_result(args.arm,read(OUT/'closed_loop'/args.arm/'E41_probes'/args.case/'result.json'))
        else:main(args.arm,args.case)
    except BaseException as exc:
        import traceback
        result=dict(status='engineering_failed',arm=args.arm,case=args.case,error=repr(exc),traceback=traceback.format_exc())
        save('closed_loop/'+args.arm+'/'+args.case+'_worker_result.json',result);log('OCT20_pair_worker_failed',result);raise
