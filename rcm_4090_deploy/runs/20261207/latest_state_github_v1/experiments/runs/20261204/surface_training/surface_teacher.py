"""Bounded local, privileged offline teacher for original surface goals.

This is an offline label candidate, not an inference controller. A finite search
does not establish global lattice optimality or tissue/contact safety.
"""
import itertools
import numpy as np
from surface_contract import CONTRACT
from surface_execution import SurfaceExecution, UNIT, ACTION_LIMIT


def trace_preview(scene, prepare):
    """Record exactly the substeps used by the shared MotorExecution preview."""
    cls = type(scene.motor_execution.backend)
    original = cls.step
    trace = []

    def capture(backend, dt, now_s=None):
        feedback = original(backend, dt, now_s)
        trace.append(dict(robot=list(backend.robot), native=list(backend._native),
                          world_mm=scene.robot_to_world(np.asarray(backend.tip_mm()))))
        return feedback

    # shortcut: single-worker offline runner only; use an instance hook before concurrency.
    cls.step = capture
    try:
        motion = prepare()
    finally:
        cls.step = original
    assert len(trace) == motion.record['integration_steps']
    backend = motion.backend
    endpoint = scene.robot_to_world(np.asarray(backend.kin.model_tip_from_robot_encoders(
        backend.target, backend.tip_offset_mm, backend.offset_sign)))
    return motion, trace, endpoint


def geometry(points, world, gap):
    points = np.asarray(points, dtype=float)
    world = np.asarray(world, dtype=float)
    if world.shape != (3,) or not np.isfinite(world).all():
        raise ValueError('Geometry requires a finite world-space goal')
    if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
        raise ValueError('Geometry requires finite world-space points')
    gaps = np.array([gap(p) for p in points], dtype=float)
    if not np.isfinite(gaps).all():
        raise ValueError('Nonfinite signed surface distance')
    errors = np.linalg.norm(points - world, axis=1) * 1000
    return dict(min_gap_um=float(gaps.min()), maximum_penetration_um=float(np.maximum(-gaps, 0).max()),
                outside_count=int((gaps < 0).sum()), world_error_max_um=float(errors.max()),
                endpoint_error_um=float(errors[-1]),
                penetration_pass=bool(gaps.min() >= -CONTRACT['maximum_penetration_um']),
                speed_gate='deferred', puncture_safety_verified=False)


def propose(scene, world, gap):
    world = np.asarray(world, dtype=float)
    if world.shape != (3,) or not np.isfinite(world).all():
        raise ValueError('Expected finite true surface goal')
    if abs(gap(world)) > CONTRACT['target_surface_representation_tolerance_um']:
        raise ValueError('Target must be on the original surface')
    backend = scene.motor_execution.backend
    execution = SurfaceExecution(scene)
    q = scene.current_task().copy()
    goal = scene.target_task(validate=True)
    rendered_goal = scene.robot_to_world(scene.nominal.forward(scene.state_from_task(goal), enforce_limits=False))
    if np.linalg.norm(rendered_goal - world) > 1e-8:
        raise ValueError('Scene goal and supplied true world goal differ')
    initial_point = scene.robot_to_world(np.asarray(backend.tip_mm()))
    initial_error = float(np.linalg.norm(initial_point - world) * 1000)
    if gap(initial_point) < -CONTRACT['maximum_penetration_um']:
        raise ValueError('Initial penetration exceeds contract; dedicated recovery required')
    kin = backend.kin
    # Search both the original goal lattice and a bounded progress target. Never
    # shift the metric reference or retain a legacy axial platform/inset.
    desired = q + np.clip((goal - q) / UNIT, -ACTION_LIMIT, ACTION_LIMIT) * UNIT
    goal_robot = tuple(int(round(float(v))) for v in scene.encoders(goal)) + (0,)
    desired_robot = tuple(int(round(float(v))) for v in scene.encoders(desired)) + (0,)
    goal_h = [getattr(backend.command_for_robot_target(goal_robot), 'handleEncoder' + a) for a in 'ABCE']
    progress_h = [getattr(backend.command_for_robot_target(desired_robot), 'handleEncoder' + a) for a in 'ABCE']
    candidates = {tuple(backend.handles)}
    for center, radius in ((goal_h, 2), (progress_h, 1), (backend.handles, 1)):
        for offset in itertools.product(range(-radius, radius + 1), repeat=3):
            candidates.add(tuple(int(center[i] + offset[i]) for i in range(3)) + (int(center[3]),))
    ranked = []
    for handles in candidates:
        try:
            delta = tuple(h - a for h, a in zip(handles, backend._anchor_handles))
            robot = kin.validate_manual_jog(backend._anchor_robot, delta)
            target_q = scene.task_from_encoders(robot[:3], reference_task=q)
            if np.any(np.abs((target_q - q) / UNIT) > ACTION_LIMIT):
                continue
            endpoint = scene.robot_to_world(np.asarray(kin.model_tip_from_robot_encoders(
                robot, backend.tip_offset_mm, backend.offset_sign)))
            if gap(endpoint) < -CONTRACT['maximum_penetration_um']:
                continue
            distance = float(np.linalg.norm(endpoint - world) * 1000)
            # Retain the current command on equal-distance endpoints, preventing
            # a tie from replacing a still-settling goal with another lattice cell.
            rank = (round(distance, 8), handles != tuple(backend.handles), handles)
            ranked.append((rank, handles))
        except ValueError:
            continue
    ranked.sort()
    rejected = []
    for rank, handles in ranked:
        try:
            motion, trace, endpoint = trace_preview(scene, lambda: execution.preview_handles(handles))
        except ValueError as e:
            rejected.append(dict(handles=handles, reason=str(e)))
            continue
        points = np.vstack([initial_point, [r['world_mm'] for r in trace], endpoint])
        checked = geometry(points, world, gap)
        if not checked['penetration_pass']:
            rejected.append(dict(handles=handles, reason='transient_penetration'))
            continue
        if initial_error <= CONTRACT['world_error_limit_um'] and checked['world_error_max_um'] > CONTRACT['world_error_limit_um']:
            rejected.append(dict(handles=handles, reason='transient_world_error'))
            continue
        target_q = scene.task_from_encoders(motion.backend.target[:3], reference_task=q)
        same_target = tuple(backend.target) == tuple(motion.backend.target)
        return motion, trace, dict(contract=dict(CONTRACT), geometry=checked,
            initial_error_um=initial_error, endpoint_error_um=rank[0],
            endpoint_axis_abs_Adeg_Bdeg_Cum=(np.abs((target_q - goal) / UNIT) * [1, 1, 1000]).tolist(),
            chosen_handles=list(handles), pending_target_retained=same_target,
            mode='settled' if same_target and scene.motor_execution.settled() else 'continue' if same_target else 'move',
            candidates_enumerated=len(candidates), endpoints_ranked=len(ranked),
            candidates_preview_rejected=rejected, global_lattice_optimum_proven=False,
            raw_relative_representative_deg_deg_mm=((target_q - q) / UNIT).tolist(),
            training_label_admitted=False, offline_privileged_teacher=True)
    raise RuntimeError(dict(reason='No admissible finite surface-teacher candidate', rejected=rejected,
                            initial_error_um=initial_error, enumerated=len(candidates)))
