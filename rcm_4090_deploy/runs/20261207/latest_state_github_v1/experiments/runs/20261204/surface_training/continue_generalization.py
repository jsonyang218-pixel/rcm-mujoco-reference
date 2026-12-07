"""Resume only the failed pre-evaluation initialization, preserving the1200-step model."""
from followup import run
from evidence import OUT,save,log
import json,traceback


def main():
    assert json.loads((OUT/'evaluation14_summary.json').read_text())['status']=='passed'
    assert json.loads((OUT/'audit14_result.json').read_text())['substeps']==84000
    run('prepare_generalization')
    for spec in json.loads((OUT/'generalization_plan.json').read_text())['cases']:
        try:run('observe_generalization_start',spec['id']);run('evaluate_generalization',spec['id'])
        except RuntimeError as e:log('generalization_case_engineering_failure_retained',dict(id=spec['id'],error=str(e)))
    if len(list((OUT/'generalization/G_probes').glob('*/surface_result.json')))==9:run('audit_generalization')
    run('report_generalization')
    save('followup_status.json',dict(status='completed',stage='generalization',passed=json.loads((OUT/'generalization_summary.json').read_text())['passed']))


if __name__=='__main__':
    try:main()
    except BaseException as e:
        result=dict(status='failed',error=repr(e),traceback=traceback.format_exc());save('followup_status.json',result);log('surface_generalization_resume_failed',result);raise
