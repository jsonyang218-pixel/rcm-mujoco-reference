"""Own-process CPU resource supervision and visible terminal test launcher."""
from evidence import *
import signal, subprocess, sys, time, traceback


def available():
    return int(next(l.split()[1] for l in Path('/proc/meminfo').read_text().splitlines()
                    if l.startswith('MemAvailable:')))


def main():
    assert available() >= 8 * 1024**2, 'Insufficient available memory at start'
    name = sys.argv[1]
    if name in ('train_entry','evaluate_case','observe_generalization_start','evaluate_generalization'):
        gpu_free=int(subprocess.check_output(['nvidia-smi','--query-gpu=memory.free','--format=csv,noheader,nounits'],text=True).splitlines()[0])
        assert gpu_free>=6144, 'Insufficient GPU free memory'
    assert name in ('prepare_sources','generate_labels','pack_dataset','test_guard','build_plan','train_entry','evaluate_case','report_results','audit14','prepare_generalization','observe_generalization_start','evaluate_generalization','audit_generalization','report_generalization','final_verify','diagnose_G06')
    output = OUT / (name + '_' + str(time.time_ns()) + '.log')
    env = os.environ.copy();env['PYTHONPATH']=os.pathsep.join([str(OUT),str(ROOT)])
    env.update(CUDA_VISIBLE_DEVICES='', RCM_DRIVER_VARIANT='g10', OMP_NUM_THREADS='1',
               OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
    with output.open('x') as f:
        child = subprocess.Popen([sys.executable, '-u', '-B', str(OUT / (name + '.py')), *sys.argv[2:]],
                                 cwd=ROOT, env=env, stdout=f, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        save('OWNER_CHECK.json', dict(pid=child.pid, supervisor_pid=os.getpid(), stage=name))
        started = time.monotonic(); peak = 0; peak_gpu = 0; last_gpu_check = 0
        try:
            while child.poll() is None:
                status = Path('/proc/%s/status' % child.pid)
                if status.exists():
                    lines = status.read_text().splitlines()
                    rss = next((int(l.split()[1]) for l in lines if l.startswith('VmRSS:')), 0)
                    peak = max(peak, rss)
                if name in ('train_entry','evaluate_case','observe_generalization_start','evaluate_generalization') and time.monotonic()-last_gpu_check>2:
                    last_gpu_check=time.monotonic()
                    usage=subprocess.check_output(['nvidia-smi','--query-compute-apps=pid,used_gpu_memory','--format=csv,noheader,nounits'],text=True)
                    for row in usage.splitlines():
                        fields=row.split(',')
                        if fields[0].strip()==str(child.pid):peak_gpu=max(peak_gpu,int(fields[1].strip()))
                    if peak_gpu>3072:raise RuntimeError('Owned process GPU memory cap exceeded')
                if peak > (3072 if name in ('train_entry','evaluate_case','observe_generalization_start','evaluate_generalization') else 1280) * 1024 or available() < 5 * 1024**2 or time.monotonic() - started > 14400 or time.time()>datetime.datetime.fromisoformat(json.loads((OUT/'operation_window.json').read_text())['deadline']).timestamp():
                    raise RuntimeError('Owned test exceeded CPU memory/time budget')
                time.sleep(.5)
        except BaseException:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
                try: child.wait(timeout=5)
                except subprocess.TimeoutExpired: os.killpg(child.pid, signal.SIGKILL); child.wait()
            raise
    receipt = dict(status='passed' if child.returncode == 0 else 'failed',
                   returncode=child.returncode, output=str(output), peak_rss_kib=peak,peak_gpu_mib=peak_gpu,
                   seconds=time.monotonic() - started, training_updates=(json.loads((OUT/'training_progress.json').read_text())['step'] if name=='train_entry' and (OUT/'training_progress.json').exists() else 0))
    save(name + '_exit.json', receipt)
    log(name + '_supervised_exit', receipt)
    return child.returncode


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as e:
        log('supervisor_failed', dict(error=repr(e), traceback=traceback.format_exc()))
        raise
