"""Minimal existing-state closed-loop teacher check, not learned-policy validation."""
import json, sys, traceback
import numpy as np
from evidence import save, log, sha, OUT
from scene_inputs import cpu, existing_row, terminal_case
from surface_execution import SurfaceExecution, UNIT
from surface_teacher import propose, trace_preview


def main(spec):
    kind, value = spec.split(':', 1)
    scene, world, name = terminal_case(value) if kind == 'terminal' else existing_row(int(value))
    try:
        execution = SurfaceExecution(scene)
        backend = scene.motor_execution.backend
        start = cpu.engine.tip(scene).copy()
        initial_error = float(np.linalg.norm(start - world) * 1000)
        goal = scene.target_task(validate=True)
        initial_axes = (np.abs((scene.current_task() - goal) / UNIT) * [1, 1, 1000]).tolist()
        encoders = [list(backend.robot)]
        points = [start]
        ticks = []
        near_surface_zero_checks = []
        steady_ticks = 0
        for tick in range(40):
            before = cpu.snapshot_api.capture_state(scene)
            motion, trace, diagnostic = propose(scene, world, cpu.gap)
            after = cpu.snapshot_api.capture_state(scene)
            assert before['backend'] == after['backend'], 'Teacher mutated live motor in preview'
            np.testing.assert_array_equal(before['task'], after['task'])
            if diagnostic['pending_target_retained'] and np.linalg.norm(cpu.engine.tip(scene) - world) * 1000 <= 3:
                zero, zero_rows, _ = trace_preview(scene, lambda: execution.preview_action([0., 0., 0.]))
                assert zero.record['handles_ABCE'] == motion.record['handles_ABCE']
                np.testing.assert_array_equal([r['robot'] for r in zero_rows], [r['robot'] for r in trace])
                np.testing.assert_array_equal([r['native'] for r in zero_rows], [r['native'] for r in trace])
                near_surface_zero_checks.append(dict(tick=tick, velocity_si=scene.motor_execution.actual_velocity.copy(),
                    pending=backend.robot != backend.target,
                    actual_encoder_settled=scene.motor_execution.settled(),
                    world_error_um=float(np.linalg.norm(cpu.engine.tip(scene) - world) * 1000),
                    zero_is_continue_not_actual_stop=True, exact_target_and_substep_parity=True,
                    training_label_admitted=False))
            execution.apply(motion)
            encoders.extend(r['robot'] for r in trace)
            points.extend(np.asarray(r['world_mm']) for r in trace)
            steady_ticks = steady_ticks + 1 if diagnostic['mode'] == 'settled' and scene.motor_execution.settled() else 0
            ticks.append(dict(tick=tick, diagnostic=diagnostic, motor=motion.record,
                              actual_error_um=float(np.linalg.norm(cpu.engine.tip(scene) - world) * 1000)))
            if steady_ticks >= 10:
                break
        points = np.asarray(points)
        changes = np.diff(np.asarray(encoders), axis=0)[:, :3]
        reversals = []
        for axis in range(3):
            signs = np.sign(changes[:, axis]); signs = signs[signs != 0]
            reversals.append(int(np.sum(signs[1:] != signs[:-1])))
        gaps = np.array([cpu.gap(p) for p in points])
        final_error = float(np.linalg.norm(cpu.engine.tip(scene) - world) * 1000)
        result = dict(kind='offline_teacher_closed_loop_not_learned_policy', case=name,
                      source_spec=spec, ticks=len(ticks), substeps=len(points) - 1,
                      initial_world_error_um=initial_error, final_world_error_um=final_error,
                      initial_axis_abs_Adeg_Bdeg_Cum=initial_axes,
                      final_axis_abs_Adeg_Bdeg_Cum=(np.abs((scene.current_task() - goal) / UNIT) * [1, 1, 1000]).tolist(),
                      maximum_actual_penetration_um=float(np.maximum(-gaps, 0).max()),
                      maximum_preview_including_asym_penetration_um=max(t['diagnostic']['geometry']['maximum_penetration_um'] for t in ticks),
                      outside_actual_substeps=int(np.sum(gaps[1:] < 0)),
                      encoder_settled=scene.motor_execution.settled(), stable_teacher_ticks=steady_ticks,
                      full_axis_direction_reversals=reversals,
                      tail250_axis_motion_counts=np.abs(changes[-250:]).sum(axis=0).tolist(),
                      final_local_search_error_um=ticks[-1]['diagnostic']['endpoint_error_um'],
                      global_optimality_proven=False, approach_speed_gate='deferred',
                      puncture_safety_verified=False, training_updates=0, trace_ticks=ticks)
        result['near_surface_zero_checks'] = near_surface_zero_checks
        result['near_surface_moving_zero_checks'] = sum(not r['actual_encoder_settled'] for r in near_surface_zero_checks)
        checks = dict(settled=result['encoder_settled'] and steady_ticks >= 10,
                      tail_no_motion=bool(np.all(changes[-250:] == 0)),
                      geometric_depth=result['maximum_actual_penetration_um'] <= 2,
                      preview_depth=result['maximum_preview_including_asym_penetration_um'] <= 2,
                      original_world_error=final_error <= 12.5,
                      no_error_regression=final_error <= initial_error + 1e-7)
        result['checks'] = checks
        result['status'] = 'passed' if all(checks.values()) else 'failed'
        save('cases/' + name + '.json', result)
        log('surface_teacher_case', {k: v for k, v in result.items() if k != 'trace_ticks'})
        assert all(checks.values()), checks
    finally:
        scene.close()


if __name__ == '__main__':
    try:
        main(sys.argv[1])
    except BaseException as e:
        failure = dict(status='failed', source_spec=sys.argv[1], error=repr(e), traceback=traceback.format_exc())
        save('teacher_failure_' + sys.argv[1].replace(':', '_') + '.json', failure)
        log('surface_teacher_exception', failure)
        raise
