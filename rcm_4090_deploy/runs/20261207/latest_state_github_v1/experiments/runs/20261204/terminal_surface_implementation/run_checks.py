"""Own-process CPU resource supervision and visible terminal test launcher."""
from evidence import *
import signal, subprocess, sys, time, traceback


def available():
    return int(next(l.split()[1] for l in Path('/proc/meminfo').read_text().splitlines()
                    if l.startswith('MemAvailable:')))


def main():
    assert available() >= 8 * 1024**2, 'Insufficient available memory at start'
    name = sys.argv[1]
    assert name in ('reproduce_zero', 'test_surface', 'validate_teacher', 'finalize')
    output = OUT / (name + '_' + str(time.time_ns()) + '.log')
    env = os.environ.copy()
    env.update(CUDA_VISIBLE_DEVICES='', RCM_DRIVER_VARIANT='g10', OMP_NUM_THREADS='1',
               OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
    with output.open('x') as f:
        child = subprocess.Popen([sys.executable, '-u', '-B', str(OUT / (name + '.py')), *sys.argv[2:]],
                                 cwd=ROOT, env=env, stdout=f, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        save('OWNER_CHECK.json', dict(pid=child.pid, supervisor_pid=os.getpid(), stage=name))
        started = time.monotonic(); peak = 0
        try:
            while child.poll() is None:
                status = Path('/proc/%s/status' % child.pid)
                if status.exists():
                    lines = status.read_text().splitlines()
                    rss = next((int(l.split()[1]) for l in lines if l.startswith('VmRSS:')), 0)
                    peak = max(peak, rss)
                if peak > 1280 * 1024 or available() < 5 * 1024**2 or time.monotonic() - started > 1200:
                    raise RuntimeError('Owned test exceeded CPU memory/time budget')
                time.sleep(.5)
        except BaseException:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGTERM)
                try: child.wait(timeout=5)
                except subprocess.TimeoutExpired: os.killpg(child.pid, signal.SIGKILL); child.wait()
            raise
    receipt = dict(status='passed' if child.returncode == 0 else 'failed',
                   returncode=child.returncode, output=str(output), peak_rss_kib=peak,
                   seconds=time.monotonic() - started, training_updates=0)
    save(name + '_exit.json', receipt)
    log(name + '_supervised_exit', receipt)
    return child.returncode


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as e:
        log('supervisor_failed', dict(error=repr(e), traceback=traceback.format_exc()))
        raise
