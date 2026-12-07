"""Serial independent replay then optional predeclared9-case transfer evaluation."""
import json,sys,time,subprocess,datetime
from pathlib import Path
from evidence import OUT,ROOT,save,log


def run(name,*args):
    save('followup_status.json',dict(status='running',stage=name,args=list(args),time=datetime.datetime.now().astimezone().isoformat()))
    p=subprocess.run([sys.executable,'-u','-B',str(OUT/'run_checks.py'),name,*args],cwd=ROOT)
    if p.returncode:raise RuntimeError('Followup stage failed: '+name+' '+str(args))


def main():
    while True:
        state=json.loads((OUT/'pipeline_status.json').read_text())
        if state['status']=='completed':break
        if state['status']=='failed':raise RuntimeError('Primary pipeline failed; inspect before continuing')
        time.sleep(10)
    run('audit14');run('report_results')
    result=json.loads((OUT/'evaluation14_summary.json').read_text())
    if result['status']!='passed':
        save('followup_status.json',dict(status='completed',stage='validation14_failed_no_generalization',passed=result['passed']))
        return
    run('prepare_generalization')
    for spec in json.loads((OUT/'generalization_plan.json').read_text())['cases']:
        try:
            run('observe_generalization_start',spec['id']);run('evaluate_generalization',spec['id'])
        except RuntimeError as e:log('generalization_case_engineering_failure_retained',dict(id=spec['id'],error=str(e)))
    # A complete trace can be independently replayed even when physical gates fail.
    if len(list((OUT/'generalization/G_probes').glob('*/surface_result.json')))==9:run('audit_generalization')
    run('report_generalization')
    save('followup_status.json',dict(status='completed',stage='generalization',passed=json.loads((OUT/'generalization_summary.json').read_text())['passed']))


if __name__=='__main__':
    try:main()
    except BaseException as e:
        import traceback
        result=dict(status='failed',error=repr(e),traceback=traceback.format_exc());save('followup_status.json',result);log('surface_followup_failed',result);raise
