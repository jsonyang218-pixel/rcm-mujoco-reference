"""One frozen matched episode: exact shared prefix, then independent policy control."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import resource
import signal
import sys
import time
import traceback
from pathlib import Path

import numpy as np

from common import (
    CONTROL_PERIOD_S,
    CYCLES,
    DP_CHECKPOINT,
    FLOW_CHECKPOINT,
    INNER_STEPS,
    METHODS,
    NEAR_CHECKPOINT,
    PAPER,
    RECOVERY,
    ROOT,
    RUNTIME,
    V3,
    acquire_resource_slot,
    now,
    read,
    record,
    save,
    sha,
)
import surface

OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
TASK_SCALE = np.array([180.0 / np.pi, 180.0 / np.pi, 1000.0], dtype=np.float64)
STOP = False
CAPTURE = None


def interrupted(signum, frame):
    del signum, frame
    global STOP
    STOP = True


def action_hash(value):
    array = np.asarray(value, dtype=np.float64)
    return hashlib.sha256(array.tobytes(order="C")).hexdigest()


def state_hash(scene):
    data = scene.data
    payload = b"".join(
        [
            np.asarray([data.time], dtype=np.float64).tobytes(),
            np.asarray(data.qpos, dtype=np.float64).tobytes(),
            np.asarray(data.qvel, dtype=np.float64).tobytes(),
            np.asarray(data.act, dtype=np.float64).tobytes(),
            np.asarray(data.ctrl, dtype=np.float64).tobytes(),
            np.asarray(data.qacc_warmstart, dtype=np.float64).tobytes(),
        ]
    )
    return hashlib.sha256(payload).hexdigest()


def backend_snapshot(motor):
    backend = motor.backend
    numeric = {}
    for key, value in backend.__dict__.items():
        if key in ("kin", "history"):
            continue
        if isinstance(value, (str, int, float, bool, type(None))):
            numeric[key] = value
        elif isinstance(value, np.ndarray):
            numeric[key] = value.tolist()
        elif isinstance(value, tuple):
            numeric[key] = list(value)
    return dict(
        fields=numeric,
        history_records=len(backend.history),
        time_s=float(motor.time_s),
        actual_velocity_rad_rad_m_per_s=np.asarray(motor.actual_velocity).tolist(),
        revision=int(motor.revision),
        epoch=int(motor.epoch),
        control_period_s=float(motor.control_period_s),
        integration_step_s=float(motor.integration_step_s),
        driver=dict(motor.driver_identity),
    )


def compact_observation(observation, folder, index, signed_oct_mm):
    path = folder / "sensors" / f"{index:04d}.npz"
    path.parent.mkdir(parents=True, exist_ok=True)
    rgb = np.asarray(observation["rgb"], dtype=np.uint8)
    oct4 = np.asarray(signed_oct_mm, dtype=np.float32)
    if not path.exists():
        np.savez_compressed(path, rgb=rgb, signed_OCT_mm=oct4)
    return path


def verify_completion(folder, expected, method, job_id, probe):
    path = folder / "summary.json"
    if not path.exists():
        return None
    result = read(path)
    if result.get("status") != "completed":
        return None
    assert result["method"] == method and result["job"]["id"] == job_id and result["probe"] is probe
    assert result["metrics"]["completed_cycles"] == expected
    return result


def load_history_sensor(path):
    with np.load(path) as data:
        return np.asarray(data["rgb"]), np.asarray(data["signed_OCT_mm"])


def prepare_scene(job):
    from lerobot_training.eval_policy import StrictRGBDSensor, visual_servo_settings
    from rcm.scene_v9 import RCMSceneV9
    from scripts.research.homog_replay_common import QUALITY

    scene = RCMSceneV9()
    target_world = np.asarray(job["target_world_mm"], dtype=np.float64)
    scene.set_target_world(target_world)
    settings = visual_servo_settings(scene)
    settings.update(perception_backend="strict_rgbd", rgbd_render_quality=QUALITY.copy())
    sensor = StrictRGBDSensor(scene, settings)
    return scene, sensor, target_world


def observe(sensor, scene, folder, method, job_id, cache):
    from lerobot_training.eval_policy import TASK_TO_DEG_DEG_MM

    motor = scene.motor_execution
    stamp = float(motor.time_s)
    if cache.get("time") == stamp:
        return cache["observation"], cache["oct4"], cache["path"]
    sensor.observation_time_s = stamp
    observation = sensor.observe()
    oct4 = np.zeros(4, dtype=np.float32)
    navigation = observation.get("oct_navigation_depth")
    delta = None if navigation is None else navigation.get("delta_xyz_m")
    if delta is not None and len(delta) == 3 and np.isfinite(delta).all():
        oct4[:3] = np.asarray(delta, dtype=np.float64) * 1000.0
        oct4[3] = 1.0
    index = int(round(stamp / CONTROL_PERIOD_S))
    path = compact_observation(observation, folder, index, oct4)
    cache.update(
        time=stamp,
        observation=observation,
        oct4=oct4.copy(),
        path=path,
        state_deg_deg_mm=(scene.current_task() * TASK_TO_DEG_DEG_MM).copy(),
        velocity_deg_deg_mm_s=(np.asarray(motor.actual_velocity) * TASK_TO_DEG_DEG_MM).copy(),
        encoder_ABCE=list(motor.backend.robot),
        needle_world_mm=scene.site_mm("needle_tip").copy(),
    )
    return observation, oct4, path


def execute_prepared(scene, prepared):
    scene.apply_prepared_motor(prepared)


def replay_recorded_prefix(scene, prefix):
    from lerobot_training.eval_policy import TASK_TO_DEG_DEG_MM

    motor = scene.motor_execution
    comparison = dict(
        cycles=0,
        max_abs_state_deg_deg_mm=0.0,
        max_abs_velocity_deg_deg_mm_s=0.0,
        max_abs_encoder_counts=0,
        max_abs_needle_xyz_mm=0.0,
        max_abs_post_state_deg_deg_mm=0.0,
        max_abs_post_needle_xyz_mm=0.0,
        first_mismatch_cycle=None,
    )
    units = np.asarray(TASK_TO_DEG_DEG_MM)
    for row in prefix["cycles"]:
        before = row["before"]
        state = scene.current_task() * units
        velocity = np.asarray(motor.actual_velocity) * units
        encoder = list(motor.backend.robot)
        needle = scene.site_mm("needle_tip")
        deltas = dict(
            state=float(np.max(np.abs(state - before["state_deg_deg_mm"]))),
            velocity=float(np.max(np.abs(velocity - before["actual_velocity_deg_deg_mm_s"]))),
            encoder=int(np.max(np.abs(np.asarray(encoder) - before["encoder_ABCE"]))),
            needle=float(np.max(np.abs(needle - before["needle_site_world_mm"]))),
        )
        if any(value != 0 for value in deltas.values()) and comparison["first_mismatch_cycle"] is None:
            comparison["first_mismatch_cycle"] = row["cycle"]
        comparison["max_abs_state_deg_deg_mm"] = max(
            comparison["max_abs_state_deg_deg_mm"], deltas["state"]
        )
        comparison["max_abs_velocity_deg_deg_mm_s"] = max(
            comparison["max_abs_velocity_deg_deg_mm_s"], deltas["velocity"]
        )
        comparison["max_abs_encoder_counts"] = max(
            comparison["max_abs_encoder_counts"], deltas["encoder"]
        )
        comparison["max_abs_needle_xyz_mm"] = max(
            comparison["max_abs_needle_xyz_mm"], deltas["needle"]
        )
        requested = row["requested_robot_ABCE"]
        assert requested is not None
        task_after_nominal = (
            scene.current_task()
            + np.asarray(row["accepted_action_deg_deg_mm"], dtype=float) / units
        )
        prepared = motor.preview_robot(tuple(requested), CONTROL_PERIOD_S, task_after_nominal)
        execute_prepared(scene, prepared)
        after = row["after"]
        state = scene.current_task() * units
        needle = scene.site_mm("needle_tip")
        comparison["max_abs_post_state_deg_deg_mm"] = max(
            comparison["max_abs_post_state_deg_deg_mm"],
            float(np.max(np.abs(state - after["state_deg_deg_mm"]))),
        )
        comparison["max_abs_post_needle_xyz_mm"] = max(
            comparison["max_abs_post_needle_xyz_mm"],
            float(np.max(np.abs(needle - after["needle_site_world_mm"]))),
        )
        comparison["cycles"] += 1
        if STOP:
            raise TimeoutError("stop requested while replaying prefix")
    comparison["exact_zero"] = all(
        comparison[key] == 0
        for key in (
            "max_abs_state_deg_deg_mm",
            "max_abs_velocity_deg_deg_mm_s",
            "max_abs_encoder_counts",
            "max_abs_needle_xyz_mm",
            "max_abs_post_state_deg_deg_mm",
            "max_abs_post_needle_xyz_mm",
        )
    )
    return comparison


def prepare_fork(scene, sensor, folder, method, job):
    from lerobot_training.eval_policy import TASK_TO_DEG_DEG_MM

    fork = job["fork"]
    prefix = read(OUT / fork.get("prefix_path", f"forks/{job['id']}/prefix.json")) if "prefix_path" in fork else read(OUT / "forks" / job["id"] / "prefix.json")
    motor = scene.motor_execution
    if fork["mode"] == "exact_replay_recorded_raw_robot_targets":
        assert motor is None
        scene.enable_motor_execution()
        scene.reset_motor_time(0.0)
        replay = replay_recorded_prefix(scene, prefix)
        expected_pre = prefix["expected_pre"]
        previous_pre = prefix["previous_observation"]
        current_observation, current_oct, current_path = observe(
            sensor, scene, folder, method, job["id"], {}
        )
        previous_rgb, previous_oct = load_history_sensor(V3 / job["fork"]["previous_history_source"].split(f"{V3}/")[-1])
        expected_rgb, expected_oct = load_history_sensor(V3 / job["fork"]["history_source"].split(f"{V3}/")[-1])
        sensor_match = dict(
            current_rgb_exact=bool(np.array_equal(np.asarray(current_observation["rgb"]), expected_rgb)),
            current_OCT_exact=bool(np.array_equal(current_oct, expected_oct)),
            previous_rgb_sha256=hashlib.sha256(np.asarray(previous_rgb).tobytes()).hexdigest(),
            previous_OCT_sha256=hashlib.sha256(np.asarray(previous_oct).tobytes()).hexdigest(),
            current_rgb_sha256=hashlib.sha256(np.asarray(current_observation["rgb"]).tobytes()).hexdigest(),
            current_OCT_sha256=hashlib.sha256(np.asarray(current_oct).tobytes()).hexdigest(),
        )
        previous_state = np.asarray(previous_pre["state_deg_deg_mm"], dtype=float)
        prefix_last_accepted = np.asarray(
            prefix["cycles"][-1]["accepted_action_deg_deg_mm"], dtype=float
        )
        # The v3 interface consumes the action accepted immediately before the
        # current observation. That value lives on the current pre-tick record,
        # not on the older pre-history observation.
        previous_action = np.asarray(
            expected_pre["previous_accepted_deg_deg_mm"], dtype=float
        )
        assert np.array_equal(previous_action, prefix_last_accepted)
        assert np.array_equal(
            previous_pre["state_deg_deg_mm"],
            prefix["cycles"][-1]["before"]["state_deg_deg_mm"],
        )
        source = dict(
            mode=fork["mode"],
            cutoff_cycle=fork["cutoff_cycle"],
            source_history=str(V3 / job["fork"]["history_source"].split(f"{V3}/")[-1]),
            previous_history=str(V3 / job["fork"]["previous_history_source"].split(f"{V3}/")[-1]),
            previous_action_source="cutoff current pre; equals final prefix accepted action",
            previous_action_cycle=int(fork["cutoff_cycle"]) - 1,
            prefix_last_accepted_deg_deg_mm=prefix_last_accepted.tolist(),
            previous_action_deg_deg_mm=previous_action.tolist(),
        )
    else:
        assert fork["mode"] == "constructed_existing_four_state_prefix"
        assert motor is None
        scene.set_task(np.asarray(fork["start_task_si"], dtype=float))
        scene.enable_motor_execution()
        scene.reset_motor_time(0.0)
        motor = scene.motor_execution
        sensor.observation_time_s = 0.0
        start_observation = sensor.observe()
        start_oct = np.zeros(4, dtype=np.float32)
        start_delta = start_observation.get("oct_navigation_depth", {}).get("delta_xyz_m")
        if start_delta is not None:
            start_oct[:3] = np.asarray(start_delta) * 1000.0
            start_oct[3] = 1.0
        previous_state = (scene.current_task() * TASK_TO_DEG_DEG_MM).copy()
        previous_rgb = np.asarray(start_observation["rgb"]).copy()
        previous_oct = start_oct.copy()
        previous_action = np.zeros(3)
        construct_receipt = []
        constructed_history = []
        for entry in prefix["prefix_actions"]:
            action = np.asarray(entry["accepted_action_deg_deg_mm"], dtype=float)
            prepared = motor.preview(
                scene.current_task() + action / TASK_TO_DEG_DEG_MM,
                CONTROL_PERIOD_S,
            )
            execute_prepared(scene, prepared)
            # The current observation becomes the next history frame.
            prior_state = previous_state
            prior_rgb = previous_rgb
            prior_oct = previous_oct
            sensor.observation_time_s = float(motor.time_s)
            observation = sensor.observe()
            oct4 = np.zeros(4, dtype=np.float32)
            delta = observation.get("oct_navigation_depth", {}).get("delta_xyz_m")
            if delta is not None:
                oct4[:3] = np.asarray(delta) * 1000.0
                oct4[3] = 1.0
            previous_state = (scene.current_task() * TASK_TO_DEG_DEG_MM).copy()
            previous_rgb = np.asarray(observation["rgb"]).copy()
            previous_oct = oct4.copy()
            previous_action = action.copy()
            constructed_history.append(
                dict(
                    state_deg_deg_mm=(scene.current_task() * TASK_TO_DEG_DEG_MM).copy(),
                    rgb=np.asarray(observation["rgb"]).copy(),
                    oct4=oct4.copy(),
                    processed_action=action.copy(),
                    time_s=float(motor.time_s),
                )
            )
            construct_receipt.append(
                dict(
                    time_s=float(motor.time_s),
                    accepted_action=action.tolist(),
                    prior_state_deg_deg_mm=prior_state.tolist(),
                    prior_rgb_sha256=hashlib.sha256(prior_rgb.tobytes()).hexdigest(),
                    prior_OCT_sha256=hashlib.sha256(prior_oct.tobytes()).hexdigest(),
                    post_state_deg_deg_mm=previous_state.tolist(),
                    post_needle_world_mm=scene.site_mm("needle_tip").tolist(),
                )
            )
        current_observation, current_oct, current_path = observe(
            sensor, scene, folder, method, job["id"], {}
        )
        assert len(constructed_history) >= 2
        previous_frame = constructed_history[-2]
        previous_state = previous_frame["state_deg_deg_mm"].copy()
        previous_rgb = previous_frame["rgb"].copy()
        previous_oct = previous_frame["oct4"].copy()
        prefix_last_accepted = np.asarray(
            prefix["prefix_actions"][-1]["accepted_action_deg_deg_mm"], dtype=float
        )
        previous_action = prefix_last_accepted.copy()
        previous_path = folder / "fork_history_previous.npz"
        np.savez_compressed(
            previous_path,
            rgb=previous_rgb,
            signed_OCT_mm=previous_oct,
        )
        source = dict(
            mode=fork["mode"],
            source=fork["recorded_origin"],
            construction=fork["construction"],
            prefix_actions=prefix["prefix_actions"],
            construct_receipt=construct_receipt,
            previous_history_cycle=len(prefix["prefix_actions"]) - 1,
            previous_action_source=(
                "final constructed prefix action; consumed by the current pre-tick"
            ),
            prefix_last_accepted_deg_deg_mm=prefix_last_accepted.tolist(),
            previous_action_deg_deg_mm=previous_action.tolist(),
        )
        sensor_match = dict(
            previous_rgb_sha256=hashlib.sha256(previous_rgb.tobytes()).hexdigest(),
            previous_OCT_sha256=hashlib.sha256(previous_oct.tobytes()).hexdigest(),
            previous_sensor_file=str(previous_path.relative_to(folder)),
            current_rgb_sha256=hashlib.sha256(np.asarray(current_observation["rgb"]).tobytes()).hexdigest(),
            current_OCT_sha256=hashlib.sha256(np.asarray(current_oct).tobytes()).hexdigest(),
            current_OCT_norm_mm=float(np.linalg.norm(current_oct[:3])) if current_oct[3] > 0.5 else None,
        )
        replay = dict(
            cycles=len(prefix["prefix_actions"]),
            exact_zero=None,
            qualification="constructed state; fresh G10 execution after deterministic offset setup, not a recorded G02 path",
        )
        if sensor_match["current_OCT_norm_mm"] is None or sensor_match["current_OCT_norm_mm"] > 0.050:
            raise AssertionError(
                "Constructed G02 state did not yield a valid <=50 um measurable input: "
                f"{sensor_match['current_OCT_norm_mm']}"
            )

    motor = scene.motor_execution
    units = np.asarray(TASK_TO_DEG_DEG_MM)
    actual_state = (scene.current_task() * units).copy()
    actual_velocity = (np.asarray(motor.actual_velocity) * units).copy()
    actual_encoder = list(motor.backend.robot)
    actual_needle = scene.site_mm("needle_tip").copy()
    target_world = np.asarray(job["target_world_mm"], dtype=float)
    expected_pre = prefix.get("expected_pre") if fork["mode"] == "exact_replay_recorded_raw_robot_targets" else None
    initialization_error = dict(
        state_deg_deg_mm=(
            float(np.max(np.abs(actual_state - expected_pre["state_deg_deg_mm"])))
            if expected_pre is not None else None
        ),
        velocity_deg_deg_mm_s=(
            float(np.max(np.abs(actual_velocity - expected_pre["actual_velocity_deg_deg_mm_s"])))
            if expected_pre is not None else None
        ),
        encoder_counts=(
            int(np.max(np.abs(np.asarray(actual_encoder) - expected_pre["encoder_ABCE"])))
            if expected_pre is not None else None
        ),
        needle_xyz_mm=(
            float(np.max(np.abs(actual_needle - expected_pre["needle_site_world_mm"])))
            if expected_pre is not None else None
        ),
    )
    eye = surface.ellipsoid_frame(scene)
    initial_surface = surface.point_metrics(actual_needle, *eye)
    previous_action = np.asarray(previous_action, dtype=float)
    current_state = actual_state
    input_signature = dict(
        target_id=job["target_id"],
        seed=job["seed"],
        state_deg_deg_mm=current_state.tolist(),
        actual_velocity_deg_deg_mm_s=actual_velocity.tolist(),
        previous_accepted_deg_deg_mm=previous_action.tolist(),
        previous_rgb_sha256=sensor_match["previous_rgb_sha256"],
        previous_OCT_sha256=sensor_match["previous_OCT_sha256"],
        current_rgb_sha256=sensor_match["current_rgb_sha256"],
        current_OCT_sha256=sensor_match["current_OCT_sha256"],
    )
    prefix_last_accepted = (
        np.asarray(prefix["cycles"][-1]["accepted_action_deg_deg_mm"], dtype=float)
        if fork["mode"] == "exact_replay_recorded_raw_robot_targets"
        else np.asarray(
            prefix["prefix_actions"][-1]["accepted_action_deg_deg_mm"], dtype=float
        )
    )
    interface_history = dict(
        current_pre_cycle=(
            int(fork["cutoff_cycle"])
            if fork["mode"] == "exact_replay_recorded_raw_robot_targets"
            else len(prefix["prefix_actions"]) + 1
        ),
        previous_action_cycle=(
            int(fork["cutoff_cycle"]) - 1
            if fork["mode"] == "exact_replay_recorded_raw_robot_targets"
            else len(prefix["prefix_actions"])
        ),
        prefix_last_accepted_deg_deg_mm=prefix_last_accepted.tolist(),
        previous_action_deg_deg_mm=previous_action.tolist(),
        previous_action_equals_prefix_last_accepted=bool(
            np.array_equal(previous_action, prefix_last_accepted)
        ),
        previous_action_source=source["previous_action_source"],
        current_pre_encoder_ABCE=list(actual_encoder),
        current_pre_encoder_equals_expected_from_replay=(
            bool(np.array_equal(np.asarray(actual_encoder), expected_pre["encoder_ABCE"]))
            if expected_pre is not None
            else None
        ),
    )
    assert interface_history["previous_action_equals_prefix_last_accepted"]
    if expected_pre is not None:
        assert interface_history["current_pre_encoder_equals_expected_from_replay"]
    signature_bytes = json.dumps(input_signature, sort_keys=True, separators=(",", ":")).encode()
    receipt = dict(
        job=job,
        source=source,
        prefix_replay=replay,
        initialization_error=initialization_error,
        frozen_state_sha256=state_hash(scene),
        frozen_backend=backend_snapshot(motor),
        sensor_match=sensor_match,
        interface_history=interface_history,
        input_signature=input_signature,
        input_signature_sha256=hashlib.sha256(signature_bytes).hexdigest(),
        target_world_mm=target_world.tolist(),
        initial_true_error_um=float(np.linalg.norm(actual_needle - target_world) * 1000.0),
        current_sensor_path=str(current_path.relative_to(folder)),
        eye_reference=dict(center_mm=eye[0].tolist(), rotation=eye[1].tolist(), radii_mm=eye[2].tolist()),
        initial_surface=initial_surface,
        exact_recorded_state_verified=(
            initialization_error["state_deg_deg_mm"] == 0.0
            if initialization_error["state_deg_deg_mm"] is not None else None
        ),
    )
    save(folder / "fork_receipt.json", receipt)
    return dict(
        current_observation=current_observation,
        current_oct=current_oct,
        current_path=current_path,
        previous_rgb=previous_rgb,
        previous_oct=previous_oct,
        previous_state=previous_state,
        previous_action=previous_action,
        current_state=current_state,
        actual_velocity=actual_velocity,
        target_world=target_world,
        eye=eye,
        initial_surface=initial_surface,
        receipt=receipt,
    )


def make_policy(method, seed):
    import torch

    torch.set_num_threads(1)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cudnn.benchmark = False
    torch.backends.cudnn.deterministic = True
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)
    if method == "dit":
        sys.path[:0] = [str(RECOVERY), str(ROOT)]
        import campaign
        evaluator = campaign.evaluator()
        campaign.checkpoint_load(evaluator, NEAR_CHECKPOINT)
        assert evaluator.n_obs_steps == 2
        assert evaluator.n_action_steps == 16
        assert evaluator.n_action_execute_steps == 1
        assert evaluator.fine_evaluator is None
        evaluator.measure_inference = True
        evaluator.reset_buffer(seed=seed)
        np.random.seed(seed)
        torch.manual_seed(seed)
        torch.cuda.manual_seed_all(seed)
        return evaluator, None
    from paper_adapter import Inference

    checkpoint = DP_CHECKPOINT if method == "diffusion_policy" else FLOW_CHECKPOINT
    agent = Inference(method, checkpoint)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)
    return None, agent


def prime_policy(method, evaluator, agent, fork):
    import torch
    from lerobot_training.eval_policy import TASK_TO_DEG_DEG_MM

    if method == "dit":
        evaluator.obs_buffer = [
            dict(
                image=evaluator.preprocess_image(np.asarray(fork["previous_rgb"])),
                state=torch.from_numpy(np.asarray(fork["previous_state"], dtype=np.float32)),
                oct=torch.from_numpy(np.asarray(fork["previous_oct"], dtype=np.float32)),
            )
        ]
        evaluator.previous_action = np.asarray(fork["previous_action"], dtype=np.float32).copy()
        evaluator.regression_previous_action = evaluator.previous_action.copy()
        assert not evaluator.action_queue
        semantic = dict(
            native_image_shape=[3, 224, 224],
            native_state_units="degrees,degrees,millimeters",
            native_lowdim_fields=["signed_OCT_mm(4)", "actual_velocity(3)", "previous_action(3)"],
            image_history=2,
            policy_inputs="v3 relative input; current/previous RGB+OCT, state, velocity, previous accepted",
        )
    else:
        agent.prime(fork["previous_rgb"], fork["previous_oct"])
        semantic = dict(
            native_image_shape=[3, 84, 84],
            native_state_units="degrees,degrees,millimeters",
            native_lowdim_shape=[2, 10],
            native_lowdim_fields=["signed_OCT_mm(4)", "actual_velocity(3)", "previous_action(3)"],
            image_history=2,
            policy_inputs="official adapter RGB+OCT/motion interface unchanged",
        )
    return semantic


def install_substep_capture(scene):
    backend_class = scene.motor_execution.backend.__class__
    original = backend_class.step
    if getattr(backend_class, "_nearfield_capture_installed", False):
        return

    def capturing_step(self, dt, now_s=None):
        feedback = original(self, dt, now_s)
        if CAPTURE is not None:
            robot = np.asarray(self.robot, dtype=np.int64)
            internal_tip = np.asarray(self.tip_mm(), dtype=float)
            CAPTURE.append(
                dict(
                    time_s=float(self.now_s),
                    robot_ABCE=robot.tolist(),
                    tip_robot_mm=internal_tip.tolist(),
                    tip_world_mm=scene.robot_to_world(internal_tip).tolist(),
                )
            )
        return feedback

    backend_class.step = capturing_step
    backend_class._nearfield_capture_installed = True


def policy_action(method, evaluator, agent, observation, oct4, state, velocity, previous):
    started = time.perf_counter()
    if method == "dit":
        assert np.array_equal(
            np.asarray(evaluator.previous_action, dtype=np.float32),
            np.asarray(previous, dtype=np.float32),
        )
        raw = evaluator.get_action(
            np.asarray(observation["rgb"]),
            np.asarray(state, dtype=np.float64),
            np.asarray(oct4, dtype=np.float32),
        )
        assert not evaluator.action_queue
        cuda_ms = evaluator.last_policy_inference_ms
    else:
        raw = agent.action(
            np.asarray(observation["rgb"]),
            np.asarray(state, dtype=np.float64),
            np.asarray(oct4, dtype=np.float32),
            np.asarray(velocity, dtype=np.float64),
            np.asarray(previous, dtype=np.float64),
        )
        cuda_ms = None
    wall_ms = (time.perf_counter() - started) * 1000.0
    return np.asarray(raw, dtype=np.float64), wall_ms, cuda_ms


def run_episode(method, job_id, probe=False, reference_parity_cycles=None):
    global CAPTURE
    expected = (
        int(reference_parity_cycles)
        if reference_parity_cycles is not None
        else (1 if probe else CYCLES)
    )
    folder = (
        OUT / "interface_validation" / "dit_reference_parity"
        if reference_parity_cycles is not None
        else OUT / method / ("minimal_validation" if probe else "tasks") / job_id
    )
    completion_probe = False if reference_parity_cycles is not None else probe
    finished = verify_completion(
        folder, expected, method, job_id, completion_probe
    )
    if finished is not None:
        record("episode_already_complete_skipped", dict(method=method, job=job_id, summary=str(folder / "summary.json")))
        return finished
    acquire_resource_slot(("minimal_" if probe else "episode_") + method)
    if folder.exists() and not probe and reference_parity_cycles is None:
        old_summary = folder / "summary.json"
        if old_summary.exists() and read(old_summary).get("status") != "completed":
            raise RuntimeError("Existing incomplete episode must be audited; this script never overwrites it")
    folder.mkdir(parents=True, exist_ok=True)
    save(
        folder / f"attempt_{time.time_ns()}.json",
        dict(
            time=now(),
            pid=os.getpid(),
            ppid=os.getppid(),
            method=method,
            job=job_id,
            probe=probe,
            source_sha256={str(path): sha(path) for path in (OUT / "evaluate.py", OUT / "common.py", OUT / "paper_adapter.py", OUT / "surface.py")},
        ),
    )
    plan = read(OUT / "frozen_plan.json")
    card = read(OUT / "experiment_card.json")
    assert sha(OUT / "frozen_plan.json") == card["plan_sha256"]
    job = next(item for item in plan["jobs"] if item["id"] == job_id)
    checkpoint = NEAR_CHECKPOINT if method == "dit" else (DP_CHECKPOINT if method == "diffusion_policy" else FLOW_CHECKPOINT)
    checkpoint_expected = plan["checkpoints"][
        "near_dit_sha256" if method == "dit" else method + "_sha256"
    ]
    assert sha(checkpoint) == checkpoint_expected
    started = time.monotonic()
    scene = sensor = None
    rows = []
    substeps = []
    try:
        evaluator, agent = make_policy(method, job["seed"])
        scene, sensor, target_world = prepare_scene(job)
        assert np.array_equal(target_world, np.asarray(job["target_world_mm"]))
        fork = prepare_fork(scene, sensor, folder, method, job)
        install_substep_capture(scene)
        semantic = prime_policy(method, evaluator, agent, fork)
        save(folder / "method_interface.json", semantic)
        observation_cache = {
            "time": float(scene.motor_execution.time_s),
            "observation": fork["current_observation"],
            "oct4": fork["current_oct"].copy(),
            "path": fork["current_path"],
        }
        previous_action = np.asarray(fork["previous_action"], dtype=float).copy()
        motor = scene.motor_execution
        action_limit = np.asarray(
            __import__("lerobot_training.eval_policy", fromlist=["DEFAULT_ACTION_LIMIT_DEG_DEG_MM"]).DEFAULT_ACTION_LIMIT_DEG_DEG_MM,
            dtype=float,
        )
        for cycle in range(1, expected + 1):
            if STOP:
                raise TimeoutError("stop requested")
            observation, oct4, sensor_path = observe(sensor, scene, folder, method, job_id, observation_cache)
            state = (scene.current_task() * TASK_SCALE).copy()
            velocity = (np.asarray(motor.actual_velocity) * TASK_SCALE).copy()
            pre_encoder = list(motor.backend.robot)
            pre_tip = scene.site_mm("needle_tip").copy()
            pre_error_um = float(np.linalg.norm(pre_tip - fork["target_world"]) * 1000.0)
            raw_action, wall_ms, cuda_ms = policy_action(
                method,
                evaluator,
                agent,
                observation,
                oct4,
                state,
                velocity,
                previous_action,
            )
            assert np.isfinite(raw_action).all()
            clipped_action = np.clip(raw_action, -action_limit, action_limit)
            accepted = None
            selected = None
            applied_scale = None
            cycle_substeps = None
            safety_error = None
            for scale in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.0):
                CAPTURE = []
                try:
                    selected = motor.preview(
                        scene.current_task() + scale * clipped_action / TASK_SCALE,
                        CONTROL_PERIOD_S,
                    )
                    accepted = scale * clipped_action
                    applied_scale = scale
                    cycle_substeps = list(CAPTURE)
                    break
                except ValueError as error:
                    safety_error = str(error)
                finally:
                    CAPTURE = None
            if selected is None:
                raise RuntimeError(f"all action scales rejected at cycle {cycle}: {safety_error}")
            if len(cycle_substeps) != INNER_STEPS:
                raise AssertionError(f"expected {INNER_STEPS} inner samples, got {len(cycle_substeps)}")
            execute_prepared(scene, selected)
            assert pre_encoder == list(selected.record["actual_before_robot_ABCE"])
            post_encoder = list(motor.backend.robot)
            assert post_encoder == list(selected.record["actual_after_robot_ABCE"])
            motor_record_checks = dict(
                pre_encoder_exact=pre_encoder
                == list(selected.record["actual_before_robot_ABCE"]),
                post_encoder_exact=post_encoder
                == list(selected.record["actual_after_robot_ABCE"]),
                pre_time_error_s=abs(
                    float(observation_cache["time"])
                    - float(selected.record["start_time_s"])
                ),
                duration_s=float(selected.record["duration_s"]),
                pre_state_max_abs_error_deg_deg_mm=float(
                    np.max(
                        np.abs(
                            np.asarray(
                                selected.record["actual_before_task_rad_rad_m"],
                                dtype=float,
                            )
                            * TASK_SCALE
                            - state
                        )
                    )
                ),
                post_state_max_abs_error_deg_deg_mm=float(
                    np.max(
                        np.abs(
                            np.asarray(
                                selected.record["actual_after_task_rad_rad_m"],
                                dtype=float,
                            )
                            * TASK_SCALE
                            - scene.current_task()
                            * TASK_SCALE
                        )
                    )
                ),
            )
            assert motor_record_checks["pre_encoder_exact"]
            assert motor_record_checks["post_encoder_exact"]
            assert motor_record_checks["pre_time_error_s"] == 0.0
            assert motor_record_checks["duration_s"] == CONTROL_PERIOD_S
            assert motor_record_checks["pre_state_max_abs_error_deg_deg_mm"] == 0.0
            assert motor_record_checks["post_state_max_abs_error_deg_deg_mm"] == 0.0
            post_tip = scene.site_mm("needle_tip").copy()
            post_error_um = float(np.linalg.norm(post_tip - fork["target_world"]) * 1000.0)
            post_surface = surface.point_metrics(post_tip, *fork["eye"])
            substep_world = np.asarray([value["tip_world_mm"] for value in cycle_substeps])
            substep_errors = np.linalg.norm(substep_world - fork["target_world"][None], axis=1) * 1000.0
            actual_tip_match = float(np.max(np.abs(substep_world[-1] - post_tip)))
            row = dict(
                cycle=cycle,
                method=method,
                target_id=job["target_id"],
                seed=job["seed"],
                time_before_s=float(observation_cache["time"]),
                time_after_s=float(motor.time_s),
                pre=dict(
                    state_deg_deg_mm=state.tolist(),
                    actual_velocity_deg_deg_mm_s=velocity.tolist(),
                    previous_accepted_deg_deg_mm=previous_action.tolist(),
                    encoder_ABCE=pre_encoder,
                    signed_OCT_mm=oct4.tolist(),
                    needle_site_world_mm=pre_tip.tolist(),
                    true_error_um=pre_error_um,
                    sensor_path=str(sensor_path.relative_to(folder)),
                ),
                action=dict(
                    raw_deg_deg_mm=raw_action.tolist(),
                    clipped_deg_deg_mm=clipped_action.tolist(),
                    accepted_deg_deg_mm=accepted.tolist(),
                    safety_scale=applied_scale,
                    safety_error=safety_error,
                    inference_wall_ms=wall_ms,
                    inference_cuda_event_ms=cuda_ms,
                ),
                post=dict(
                    state_deg_deg_mm=(scene.current_task() * TASK_SCALE).tolist(),
                    actual_velocity_deg_deg_mm_s=(np.asarray(motor.actual_velocity) * TASK_SCALE).tolist(),
                    previous_accepted_deg_deg_mm=accepted.tolist(),
                    encoder_ABCE=post_encoder,
                    needle_site_world_mm=post_tip.tolist(),
                    true_error_xyz_um=((post_tip - fork["target_world"]) * 1000.0).tolist(),
                    true_error_um=post_error_um,
                    surface=post_surface,
                ),
                motor_record=selected.record,
                motor_record_checks=motor_record_checks,
                substeps_n=len(cycle_substeps),
                substep_min_error_um=float(substep_errors.min()),
                substep_max_error_um=float(substep_errors.max()),
                substep_tip_xyz_match_mm=actual_tip_match,
            )
            rows.append(row)
            substeps.append(substep_world)
            previous_action = accepted.copy()
            if method == "dit":
                evaluator.record_applied_action(previous_action)
            observation_cache = {}
            if cycle % 20 == 0 or cycle == expected:
                save(
                    folder / "progress.json",
                    dict(
                        time=now(),
                        pid=os.getpid(),
                        method=method,
                        job=job_id,
                        cycles=len(rows),
                        expected=expected,
                        elapsed_s=time.monotonic() - started,
                        rss_max_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                    ),
                )
        with (folder / "cycles.jsonl").open("w") as stream:
            for row in rows:
                stream.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n")
        arrays = np.asarray(substeps, dtype=np.float64)
        np.savez_compressed(
            folder / "g10_inner_25_steps.npz",
            tip_world_mm=arrays,
            cycle=np.arange(1, expected + 1),
            integration_step=np.arange(INNER_STEPS),
        )
        post_points = np.asarray([row["post"]["needle_site_world_mm"] for row in rows])
        surface_result = surface.score_episode(post_points, *fork["eye"], fork["target_world"])
        substep_surface = surface.score_episode(arrays.reshape(-1, 3), *fork["eye"], fork["target_world"])
        save(folder / "surface_score.json", dict(post_50ms=surface_result, inner_2ms=substep_surface))
        errors = np.asarray([row["post"]["true_error_um"] for row in rows])
        last200 = errors[-200:] if len(errors) >= 200 else errors
        latency = np.asarray([row["action"]["inference_wall_ms"] for row in rows])
        metrics = dict(
            completed_cycles=len(rows),
            expected_cycles=expected,
            endpoint_um=float(errors[-1]),
            last200_max_post_error_um=float(last200.max()),
            last200_includes_final_post=True,
            target_success=bool(len(rows) == CYCLES and last200.max() <= 20.0),
            surface_success=bool(surface_result["no_posterior_proxy_crossing"]),
            joint_success=bool(
                len(rows) == CYCLES
                and last200.max() <= 20.0
                and surface_result["no_posterior_proxy_crossing"]
            ),
            initial_was_outside_posterior_proxy=bool(fork["initial_surface"]["outside_posterior_proxy"]),
            post_outside_posterior_proxy_cycles=surface_result["outside_posterior_proxy_samples"],
            post_outside_posterior_proxy_max_depth_um=surface_result["outside_posterior_proxy_max_depth_um"],
            post_minimum_inside_clearance_lower_bound_mm=surface_result["minimum_inside_clearance_lower_bound_mm"],
            inner_2ms_samples=substep_surface["samples"],
            inner_2ms_outside_posterior_proxy_samples=substep_surface["outside_posterior_proxy_samples"],
            inner_2ms_outside_posterior_proxy_max_depth_um=substep_surface["outside_posterior_proxy_max_depth_um"],
            inference_wall_ms_median=float(np.median(latency)),
            inference_wall_ms_p95=float(np.percentile(latency, 95)),
            inference_wall_ms_max=float(latency.max()),
            inference_over_50ms_fraction=float(np.mean(latency > 50.0)),
            actual_tip_xyz_match_max_mm=float(max(row["substep_tip_xyz_match_mm"] for row in rows)),
            elapsed_s=time.monotonic() - started,
            rss_max_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        )
        save(
            folder / "first_tick.json",
            dict(
                cycle=rows[0],
                prefix_input_signature=fork["receipt"]["input_signature"],
                prefix_input_signature_sha256=fork["receipt"]["input_signature_sha256"],
                frozen_state_sha256=fork["receipt"]["frozen_state_sha256"],
                frozen_backend=fork["receipt"]["frozen_backend"],
                initial_surface=fork["initial_surface"],
                method_interface=semantic,
            ),
        )
        result = dict(
            time=now(),
            status="completed",
            method=method,
            job=job,
            probe=probe,
            reference_parity_cycles=reference_parity_cycles,
            metrics=metrics,
            model_path=str(checkpoint),
            model_checkpoint_sha256=sha(checkpoint),
            eval_updates=0,
            truth_setup_and_offline_scoring_only=True,
            simulation_only=True,
            geometry_or_teacher_control_calls=0,
            cycles_file=str((folder / "cycles.jsonl").relative_to(OUT)),
            sensor_file_pattern=str((folder / "sensors/*.npz").relative_to(OUT)),
            inner_steps_file=str((folder / "g10_inner_25_steps.npz").relative_to(OUT)),
            surface_score_file=str((folder / "surface_score.json").relative_to(OUT)),
        )
        save(folder / "summary.json", result)
        record("episode_completed", dict(method=method, job=job_id, probe=probe, metrics=metrics), folder)
        return result
    except BaseException as error:
        failure = dict(
            time=now(),
            status="failed_or_incomplete",
            method=method,
            job=job_id,
            probe=probe,
            error=repr(error),
            traceback=traceback.format_exc(),
            saved_cycles=len(rows),
            expected_cycles=expected,
            included_in_original_denominator=True,
            elapsed_s=time.monotonic() - started,
        )
        save(folder / f"failure_{time.time_ns()}.json", failure)
        record("episode_failed_or_interrupted", failure, folder)
        raise
    finally:
        if sensor is not None:
            sensor.close()
        if scene is not None:
            scene.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--method", required=True, choices=METHODS)
    parser.add_argument("--job", required=True)
    parser.add_argument("--probe", action="store_true")
    parser.add_argument("--reference-parity-cycles", type=int, default=None)
    arguments = parser.parse_args()
    os.environ.update(RUNTIME)
    for signum in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(signum, interrupted)
    run_episode(
        arguments.method,
        arguments.job,
        arguments.probe,
        arguments.reference_parity_cycles,
    )

