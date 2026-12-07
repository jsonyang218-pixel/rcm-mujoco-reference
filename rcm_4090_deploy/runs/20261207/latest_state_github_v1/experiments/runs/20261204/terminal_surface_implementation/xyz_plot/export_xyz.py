"""Recover world XYZ from saved actual encoder feedback; no rollout or policy."""
import csv, json, sys, traceback
from pathlib import Path
from evidence import OUT, ROOT, save, log, sha
PARENT = OUT.parent
sys.path.insert(0, str(PARENT))
from scene_inputs import cpu
import numpy as np


def main():
    scene = cpu.engine.RCMSceneV9()
    scene.enable_motor_execution()
    try:
        backend = scene.motor_execution.backend
        rows = []; cases = []; hashes = {}
        source = ROOT / 'runs/20261204/oct20_preserve100/endpoint_contract_audit'
        target_audit = ROOT / 'runs/20261204/oct20_preserve100/target_audit/cases'
        for path in sorted((PARENT / 'cases').glob('*.json')):
            case = json.loads(path.read_text()); hashes[str(path)] = sha(path)
            kind, value = case['source_spec'].split(':', 1)
            target_path = target_audit / (value + '.json') if kind == 'terminal' else source / ('rows/%02d.json' % int(value))
            target_data = json.loads(target_path.read_text()); hashes[str(target_path)] = sha(target_path)
            world = np.asarray(target_data['terminal']['true_world_mm'] if kind == 'terminal' else target_data['world_target_mm'])
            ticks = case['trace_ticks']; first = ticks[0]['motor']
            start = first['start_time_s']; previous_robot = first['actual_before_robot_ABCE']
            samples = [(start, previous_robot, case['initial_world_error_um'])]
            for tick in ticks:
                motor = tick['motor']
                assert previous_robot == motor['actual_before_robot_ABCE']
                assert abs(motor['duration_s'] - .05) < 1e-12
                samples.append((motor['end_time_s'], motor['actual_after_robot_ABCE'], tick['actual_error_um']))
                previous_robot = motor['actual_after_robot_ABCE']
            worst = 0.
            for i, (time, robot, expected) in enumerate(samples):
                point = scene.robot_to_world(np.asarray(backend.kin.model_tip_from_robot_encoders(
                    robot, backend.tip_offset_mm, backend.offset_sign)))
                error = (point - world) * 1000
                norm = float(np.linalg.norm(error)); worst = max(worst, abs(norm - expected))
                assert abs(norm - expected) < 1e-5, (case['case'], i, norm, expected)
                rows.append(dict(case=case['case'], sample=i, time_s=time-start,
                    error_x_um=error[0], error_y_um=error[1], error_z_um=error[2],
                    error_3d_um=norm, actual_x_mm=point[0], actual_y_mm=point[1], actual_z_mm=point[2],
                    target_x_mm=world[0], target_y_mm=world[1], target_z_mm=world[2]))
            cases.append(dict(case=case['case'], samples=len(samples),
                final_xyz_um=[rows[-1]['error_x_um'], rows[-1]['error_y_um'], rows[-1]['error_z_um']],
                final_3d_um=rows[-1]['error_3d_um'], norm_parity_max_um=worst))
        assert len(cases) == 4
        with (OUT / 'xyz_errors.csv').open('w', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)
        save('export_verification.json', dict(status='passed', cases=cases, samples=len(rows),
            coordinate_frame='MuJoCo world XYZ', signed_error='actual minus original surface target',
            sampling='control feedback at 50ms; no interpolation of missing substeps', source_sha256=hashes,
            csv_sha256=sha(OUT / 'xyz_errors.csv'), training_updates=0, rollouts_reexecuted=0))
        log('xyz_error_export', dict(status='passed', cases=4, samples=len(rows),
            max_norm_parity_error_um=max(c['norm_parity_max_um'] for c in cases), training_updates=0))
    finally:
        scene.close()


if __name__ == '__main__':
    try: main()
    except BaseException as e:
        log('xyz_error_export', dict(status='failed', error=repr(e), traceback=traceback.format_exc()))
        raise
