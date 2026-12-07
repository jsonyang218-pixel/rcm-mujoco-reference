"""GNOME-owned bounded stage runner; never starts a replacement automatically."""
from common import *
import argparse
import signal
import subprocess
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--name', required=True)
    parser.add_argument('--rss-mib', type=int, required=True)
    parser.add_argument('--timeout', type=int, required=True)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    assert command and available_kib() >= 8 * 1024**2
    directory = OUT / args.name
    directory.mkdir(exist_ok=False)
    begin = time.monotonic()
    reason = None
    peak = 0
    with (directory / 'terminal.log').open('x') as output:
        proc = subprocess.Popen(command, cwd=ROOT, stdout=output, stderr=subprocess.STDOUT,
                                start_new_session=True)
        save(args.name + '/live_child.json', dict(pid=proc.pid, supervisor_pid=os.getpid(),
             command=command, started=datetime.datetime.now().astimezone().isoformat()))
        log('stage_started', dict(name=args.name, pid=proc.pid, command=command))
        while proc.poll() is None:
            try:
                rss = int(next(s.split()[1] for s in Path(f'/proc/{proc.pid}/status').read_text().splitlines()
                               if s.startswith('VmRSS:')))
            except (FileNotFoundError, StopIteration, ProcessLookupError):
                rss = 0
            peak = max(peak, rss)
            if rss > args.rss_mib * 1024:
                reason = 'RSS cap'
            if available_kib() < 5 * 1024**2:
                reason = 'MemAvailable below5GiB'
            if time.monotonic() - begin > args.timeout or datetime.datetime.now().astimezone() >= DEADLINE:
                reason = 'stage timeout or absolute deadline'
            if reason:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                break
            time.sleep(.1)
        code = proc.wait()
    result = dict(status='passed' if code == 0 and reason is None else 'failed_or_interrupted',
                  returncode=code, reason=reason, peak_RSS_kib=peak,
                  seconds=time.monotonic() - begin, command=command)
    save(args.name + '/supervisor_result.json', result)
    log('stage_finished', dict(name=args.name, **result))
    return 0 if result['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
