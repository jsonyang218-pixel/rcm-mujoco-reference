"""Own sequential run; no checkpoint selection or parallel workers."""
from evidence import ROOT,OUT,save,log
import datetime,json,os,subprocess,sys,time,traceback


def run(name,*args):
    save('pipeline_status.json',dict(status='running',stage=name,args=list(args),time=datetime.datetime.now().astimezone().isoformat()))
    p=subprocess.run([sys.executable,'-u','-B',str(OUT/'run_checks.py'),name,*args],cwd=ROOT)
    if p.returncode:raise RuntimeError('Stage failed: '+name+' '+str(args))


def main():
    with (OUT/'pipeline_claim.json').open('x') as f:json.dump(dict(pid=os.getpid(),started=datetime.datetime.now().astimezone().isoformat()),f)
    save('pipeline_status.json',dict(status='waiting',stage='teacher_relabel'))
    while not (OUT/'generate_labels_exit.json').exists():
        deadline=datetime.datetime.fromisoformat(json.loads((OUT/'operation_window.json').read_text())['deadline']).timestamp()
        if time.time()>deadline:raise RuntimeError('Run deadline reached while waiting labels')
        time.sleep(10)
    if json.loads((OUT/'generate_labels_exit.json').read_text())['returncode']!=0:raise RuntimeError('Label generation failed; no training')
    run('pack_dataset');run('build_plan');run('test_guard');run('train_entry','preflight');run('train_entry','train')
    plan=json.loads((OUT/'training_plan.json').read_text())
    cases=json.loads(open(plan['evaluation']['plan']['path']).read())['cases']
    for case in cases:
        try:run('evaluate_case',case['id'])
        except RuntimeError as e:
            log('surface14_case_engineering_failure_retained',dict(id=case['id'],error=str(e)))
    run('report_results')
    summary=json.loads((OUT/'evaluation14_summary.json').read_text())
    save('pipeline_status.json',dict(status='completed',stage='validation14',physical_status=summary['status'],
        completed=summary['completed'],passed=summary['passed'],generalization_pending=summary['status']=='passed'))
    log('surface_training_pipeline_finished',dict(status='completed',physical_status=summary['status'],completed=summary['completed'],passed=summary['passed']))


if __name__=='__main__':
    try:main()
    except BaseException as e:
        r=dict(status='failed',error=repr(e),traceback=traceback.format_exc());save('pipeline_failure.json',r);save('pipeline_status.json',r);log('surface_pipeline_failed',r);raise
