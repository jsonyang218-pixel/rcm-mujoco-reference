"""Finite14-case validation, exactly11 new model episodes, no optimization."""
from common import *
import concurrent.futures
import subprocess
import time


def launch(name,command,rss,timeout):
    assert not (OUT/name).exists(),name
    assert available_kib()>=8*1024**2
    if rss>=3072:
        free=int(subprocess.check_output(['nvidia-smi','--query-gpu=memory.free','--format=csv,noheader,nounits'],text=True).splitlines()[0]);assert free>=6144
    env=os.environ.copy();env.update(DISPLAY=':1',XAUTHORITY='/run/user/1000/gdm/Xauthority',DBUS_SESSION_BUS_ADDRESS='unix:path=/run/user/1000/bus',XDG_RUNTIME_DIR='/run/user/1000')
    subprocess.run(['gnome-terminal','--title='+name,'--working-directory='+str(ROOT),'--',str(ROOT/'.venv/bin/python'),'-u','-B',str(OUT/'run_stage.py'),'--name',name,'--rss-mib',str(rss),'--timeout',str(timeout),'--',*command],env=env,check=True)
    status=OUT/name/'supervisor_result.json'
    while not status.exists():
        if datetime.datetime.now(DEADLINE.tzinfo)>=DEADLINE:raise TimeoutError('Validation deadline reached')
        time.sleep(1)
    result=read(status)
    if result['status']!='passed':raise RuntimeError((name,result))
    return result


def main():
    from scripts.research.terminal_active_policy import resolve
    verify_parents();active,plan=resolve();python=str(ROOT/'.venv/bin/python')
    launch('preflight01',[python,'-u','-B','-m','scripts.research.train_terminal_policy_guarded','--plan',active['plan']['path'],'--output-dir',str(OUT/'preflight'),'--preflight-only'],1280,180)
    receipt=read(OUT/'preflight/label_admission.json');assert receipt['status']=='admitted' and receipt['conflict_pairs']==0
    log('OCT20_full14_preflight_passed',dict(conflicts=0,model_initialized=False,optimizer_steps=0))
    contract=read(OUT/'contract.json');cases=read(OUT/'evaluation_plan.json')['cases'];cached=set(contract['cached_cases'])
    collected={case['id']:read(OUT/'closed_loop/oct20'/(case['id']+'_worker_result.json')) for case in cases if case['id'] in cached}
    save('progress.json',dict(planned=14,completed=len(collected),cached=3,new_completed=0,results=list(collected.values())))
    new=[case for case in cases if case['id'] not in cached]
    def model(case):
        launch('eval_'+case['id'],[python,'-u','-B',str(OUT/'probe.py'),'--arm','oct20','--case',case['id']],3072,480)
        return case['id'],read(OUT/'closed_loop/oct20'/(case['id']+'_worker_result.json'))
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        pending={pool.submit(model,case):case for case in new}
        for future in concurrent.futures.as_completed(pending):
            case_id,result=future.result();collected[case_id]=result
            ordered=[collected[c['id']] for c in cases if c['id'] in collected]
            save('progress.json',dict(planned=14,completed=len(collected),cached=3,new_completed=len(collected)-3,results=ordered))
            log('OCT20_full14_case_finished',dict(case=case_id,completed=len(collected),status=result['status'],
                final_ABC=result.get('terminal_ABC_abs_Adeg_Bdeg_Cum'),tail_reversals=result.get('ABC_actual_reversals_tail200')))
    assert len(collected)==14
    save('all_cases.json',dict(results=[collected[c['id']] for c in cases],cached_cases=sorted(cached),new_model_episodes=11))
    with (OUT/'WORK_PLAN.md').open('a') as f:f.write('\n[完成2]公共入口准入通过，11条新增闭环与3条缓存结果已齐，固定14例不筛选；开始全部轨迹独立重放。\n')
    successful=[case for case in cases if 'terminal_ABC_abs_Adeg_Bdeg_Cum' in collected[case['id']]]
    def replay(case):
        launch('replay_'+case['id'],[python,'-u','-B',str(OUT/'verify_trace.py'),'--arm','oct20','--case',case['id']],1280,120)
        return read(OUT/'independent_replay'/('oct20_'+case['id']+'.json'))
    replays=[]
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        for value in pool.map(replay,successful):replays.append(value)
    save('replay_result.json',dict(status='passed',episodes=len(replays),substeps=sum(r['physical_substeps'] for r in replays),
        incomplete_cases=[case['id'] for case in cases if case not in successful]))
    verify_parents()
    log('OCT20_full14_trajectories_verified',dict(completed=14,scored=len(successful),replayed=len(replays),new_model_episodes=11,training_updates=0))
    subprocess.run([python,'-u','-B',str(OUT/'summarize.py')],cwd=ROOT,check=True)


if __name__=='__main__':
    try:main()
    except BaseException as exc:
        import traceback
        r=dict(status='failed',error=repr(exc),traceback=traceback.format_exc());save('validation_failure.json',r);log('OCT20_full14_validation_failed',r);raise
