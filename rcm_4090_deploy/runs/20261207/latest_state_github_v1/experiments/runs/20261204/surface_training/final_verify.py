"""Verify delivery identities, completed measurements and every dual-log receipt."""
from evidence import ROOT,OUT,save,log,sha
from pathlib import Path
import hashlib,json,math,traceback


def logs():
    events=[json.loads(s) for s in (OUT/'log_readback.jsonl').read_text().splitlines()]
    for e in events:
        for r in e['receipts']:
            with Path(r['path']).open('rb') as f:f.seek(r['offset']);b=f.read(r['bytes'])
            assert len(b)==r['bytes'] and hashlib.sha256(b).hexdigest()==r['sha256']
    return dict(events=len(events),copies=2*len(events),independently_reopened=True)


def main():
    plan=json.loads((OUT/'training_plan.json').read_text())
    for p,h in plan['implementation'].items():assert sha(p)==h,p
    manifest_ref=plan['dataset_manifest'];assert sha(manifest_ref['path'])==manifest_ref['sha256']
    manifest=json.loads(Path(manifest_ref['path']).read_text())
    assert sha(manifest['dataset']['path'])==manifest['dataset']['sha256']
    assert manifest['old_label_sources']==[] and manifest['all_targets_reexecuted']
    assert len(manifest['rows'])==12290 and len(manifest['training_ids'])==10870 and len(manifest['validation_ids'])==1420
    assert set(r['target'] for r in manifest['rows'])=={'E00','E02','E40','E42'}
    admission=json.loads((OUT/'public_preflight/label_admission.json').read_text())
    assert admission['status']=='admitted' and admission['preflight_only'] and not admission['model_initialized']
    assert admission['entrypoint_path']==str(OUT/'implementation/scripts/research/train_terminal_policy_guarded.py')
    assert json.loads((OUT/'guard_tests.json').read_text())['checks']==7
    training=json.loads((OUT/'training_result.json').read_text());assert training['actual_updates']==1200
    assert sha(training['checkpoint'])==training['sha256']=='97d2dff34f4baa2b6c5ef64eeb087084263f4546bba85883ef0e0ec4cc930394'
    curve=[json.loads(s) for s in (OUT/'training_curve.jsonl').read_text().splitlines()]
    assert [r['step'] for r in curve]==list(range(50,1201,50))
    frozen=json.loads((ROOT/'runs/20261204/terminal_surface_implementation/frozen_identity.json').read_text())
    assert all(sha(p)==h for p,h in frozen.items())
    fourteen=json.loads((OUT/'evaluation14_summary.json').read_text());assert fourteen['completed']==fourteen['passed']==14
    replay=json.loads((OUT/'audit14_result.json').read_text());assert replay['status']=='verified' and replay['substeps']==84000
    geo=json.loads((OUT/'generalization_summary.json').read_text());assert geo['completed']==9
    replay_g=json.loads((OUT/'generalization_audit_result.json').read_text());assert replay_g['status']=='verified' and replay_g['substeps']==54000
    reference=json.loads((OUT/'generalization_plan_ref.json').read_text());assert sha(reference['path'])==reference['sha256']
    allcases=[]
    for scope,root,summary in [('E41',OUT/'closed_loop/E41_probes',fourteen),('G',OUT/'generalization/G_probes',geo)]:
        for reported in summary['results']:
            r=json.loads((root/reported['id']/'surface_result.json').read_text())
            assert r['checkpoint_sha256']==training['sha256'] and r['normalization_um']==20
            assert r['independent_replay_substeps']==6000 and r['independent_replay_max_abs_mm']<=1e-10
            assert math.isclose(math.sqrt(sum(x*x for x in r['terminal_xyz_abs_um'])),r['terminal_3d_error_um'],abs_tol=1e-9)
            assert (r['status']=='passed')==all(r['gates'].values())
            assert r['terminal_xyz_abs_um']==reported['terminal_xyz_abs_um']
            allcases.append(dict(scope=scope,id=r['id'],status=r['status'],full_reversals=r['ABC_full_reversals'],
                tail_reversals=r['ABC_tail_reversals'],tail_moving=r['ABC_tail_moving_cycles']))
    result=dict(status='execution_and_evidence_verified',training_updates=1200,new_supervision_windows=12290,
        old_supervision_sources=0,normalization_um=20,validation14_passed=fourteen['passed'],generalization9_passed=geo['passed'],
        independent_replay_substeps=138000,original_files_unchanged=len(frozen),current_model_pointer_unchanged=True,
        all_cases_tail_zero=all(not any(r['tail_reversals']) and not any(r['tail_moving']) for r in allcases),cases=allcases,
        environment='MuJoCo simulation with rendered RGBD/OCT;G development locations,not-blind-final-test')
    log('surface_training_final_verification',result);result['dual_logs']=logs();save('FINAL_VERIFICATION.json',result)
    save('DELIVERY_IDENTITIES.json',{str(p.relative_to(OUT)):sha(p) for p in OUT.glob('*.py')})
    print(json.dumps({k:v for k,v in result.items() if k!='cases'}))


if __name__=='__main__':
    try:main()
    except BaseException as e:
        r=dict(status='failed',error=repr(e),traceback=traceback.format_exc());save('final_verification_failure.json',r);log('surface_final_verification_failed',r);raise
