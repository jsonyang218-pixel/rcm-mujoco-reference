"""Reproduce original zero semantics on an actual G10 plant before testing the adapter."""
import copy, os, sys
from pathlib import Path
from evidence import ROOT, save, log
os.environ['RCM_DRIVER_VARIANT'] = 'g10'
sys.path.insert(0, str(ROOT / 'mujoco_model'))
from motor_backend import MotorBackend


def main():
    rows = []
    for axis in range(3):
        for direction in (-1, 1):
            for phase_ms in (2, 10, 20, 50):
                b = MotorBackend(needle_profile='legacy')
                h = [0, 0, 0, 0]
                h[axis] = direction
                b.consume(b.kin.make_control_message(h, 'hold'), 0.)
                for i in range(phase_ms // 2):
                    b.step(.002, (i + 1) * .002)
                if b.robot == b.target:
                    continue
                legacy = copy.copy(b); legacy.history = []
                old_target = b.target
                receipt = legacy.consume(legacy.command_for_robot_target(legacy.robot), phase_ms / 1000)
                keep = copy.copy(b); keep.history = []
                kept = keep.consume(keep.kin.make_control_message(keep.handles, 'hold'), phase_ms / 1000)
                assert kept['duplicate'] and keep.target == old_target
                rows.append(dict(axis='ABC'[axis], direction=direction, phase_ms=phase_ms,
                                 actual=b.robot, pending=old_target, native=b._native,
                                 legacy_zero_target=legacy.target, cancelled=legacy.target != old_target,
                                 continue_target=keep.target, legacy_duplicate=receipt['duplicate']))
    result = dict(pending_cases=len(rows), cancelled=sum(r['cancelled'] for r in rows), rows=rows)
    save('reproduction.json', result)
    assert result['cancelled'] > 0, 'Hypothesis not reproduced'
    log('original_zero_reproduction', dict(status='passed', pending_cases=len(rows),
                                         cancellation_witnesses=result['cancelled']))


if __name__ == '__main__':
    try:
        main()
    except BaseException as e:
        log('original_zero_reproduction', dict(status='failed', error=repr(e)))
        raise
