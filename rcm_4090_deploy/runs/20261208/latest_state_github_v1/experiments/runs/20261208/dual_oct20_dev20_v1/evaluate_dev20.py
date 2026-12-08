"""Evaluate original far policy plus December4 OCT20 surface policy on E00--E19."""

import argparse
from datetime import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
SOURCE = ROOT / "runs/20261204/surface_training"
TARGETS = ROOT / "configs/v12_reachable_development_targets_0p35um.json"
os.environ.update(CUDA_VISIBLE_DEVICES="0", CUDA_DEVICE_ORDER="PCI_BUS_ID",
                  MUJOCO_GL="egl", MUJOCO_EGL_DEVICE_ID="0", RCM_DRIVER_VARIANT="g10",
                  OMP_NUM_THREADS="1", MKL_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1",
                  MPLBACKEND="Agg", MPLCONFIGDIR=str(OUT / "cache/matplotlib"),
                  XDG_CACHE_HOME=str(OUT / "cache"),
                  TORCH_HOME=str(ROOT / "runs/20261201/policy_terminal_braking_v7/cache/torch"))
sys.path[:0] = [str(ROOT), str(SOURCE), str(OUT)]


def sha(path):
    with Path(path).open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def default(value):
    if hasattr(value, "tolist"):
        return value.tolist()
    raise TypeError(type(value).__name__)


def write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False, default=default) + "\n")
    temporary.replace(path)


def record(stage, result):
    event = dict(time=datetime.now().astimezone().isoformat(), experiment="dual_oct20_dev20_v1",
                 stage=stage, command=sys.argv, output=str(OUT), result=result)
    payload = ("\n- " + json.dumps(event, ensure_ascii=False, allow_nan=False, default=default) + "\n").encode()
    for path in (ROOT / "TEST_LOG.md", OUT / "TEST_LOG.md"):
        with path.open("a+b", buffering=0) as stream:
            fcntl.flock(stream, fcntl.LOCK_EX)
            stream.seek(0, 2)
            offset = stream.tell()
            stream.write(payload)
            os.fsync(stream.fileno())
        with path.open("rb") as stream:
            stream.seek(offset)
            assert stream.read(len(payload)) == payload
    print(json.dumps(event, ensure_ascii=False, default=default), flush=True)


def preflight():
    import ast
    plan = json.loads((SOURCE / "training_plan.json").read_text())
    trained = json.loads((SOURCE / "training_result.json").read_text())
    assert sha(trained["checkpoint"]) == trained["sha256"] == "97d2dff34f4baa2b6c5ef64eeb087084263f4546bba85883ef0e0ec4cc930394"
    targets = json.loads(TARGETS.read_text())["targets"][:20]
    assert len(targets) == len({r["id"] for r in targets}) == 20
    assert all("development" in r["roles"] for r in targets)
    assert sha(TARGETS) == "fcc4872a9d5b58bb7158b36d3c0ab6d7452e4d8d747317dfb077b6e7bbc815c7"
    prepared = json.loads((OUT / "prepared_protocol.json").read_text())
    far = prepared["far_model"]
    assert sha(far["path"]) == far["sha256"] == "6cc389df3786f1f34c43cf65d6dc17fe910ab342fae8d84c8e37cea6a7db6c11"
    identities = {str(path): digest for path, digest in plan["implementation"].items()}
    identities[far["path"]] = far["sha256"]
    identities[trained["checkpoint"]] = trained["sha256"]
    for path in [OUT / "dual_policy.py", OUT / "prepared_protocol.json",
                 ROOT / "runs/20261128/xz_oscillation_v5/full_start/evaluate.py",
                 ROOT / "runs/20261126/neural_paired_terminal_minifit_v1/experiment_card.json"]:
        identities[str(path)] = sha(path)
    smoke_spec = ROOT / "runs/20261202/terminal_stability_repair/data/collection/E41_upper_r0_s1/spec.json"
    identities[str(smoke_spec)] = sha(smoke_spec)
    for ref in (plan["normalization"], plan["baseline_plan"], plan["dataset_manifest"], plan["evaluation"]["plan"]):
        identities[ref["path"]] = ref["sha256"]
    identities.update({str(TARGETS): sha(TARGETS), str(SOURCE / "training_plan.json"): sha(SOURCE / "training_plan.json"),
                       str(SOURCE / "surface_runtime.py"): sha(SOURCE / "surface_runtime.py"),
                       str(Path(__file__).resolve()): sha(__file__),
                       str(ROOT / "configs/research/terminal_precision_active.json"): sha(ROOT / "configs/research/terminal_precision_active.json"),
                       str(ROOT / "scripts/research/gpu_episode_pool.py"): sha(ROOT / "scripts/research/gpu_episode_pool.py")})
    for path, digest in identities.items():
        assert sha(path) == digest, path
    ast.parse(Path(__file__).read_text())
    for name in ("surface_runtime.py", "surface_execution.py", "surface_teacher.py"):
        ast.parse((SOURCE / name).read_text())
    card = dict(schema="dual-surface-dev20/v1", hypothesis="Measure original far plus December4 OCT20 near policy from full start on E00-E19",
                far_model=far, switch_mm=.1, routing="valid observed OCT norm <=0.1mm, one-way, continuous history and motor state",
                model=trained, training_plan=str(SOURCE / "training_plan.json"), training_updates=0,
                target_manifest=str(TARGETS), targets=targets, seeds=list(range(42, 62)),
                initial_state="Fresh RCMSceneV9 default ABC zero; no target-relative initial offset",
                controller="far historical feedback; near surface-zero-axis-preserve-pending/v1", driver="g10",
                far_action_limits_deg_deg_mm=[.2897999882698059,.14434358477592468,.04271206632256508],
                control_period_s=.05, max_steps=1600, action_limits_deg_deg_mm=[.2, .1, .03],
                history=2, rf_steps=4, predicted_actions=16, executed_actions=1, action_samples=1,
                sensor="StrictRGBDSensor rendered RGBD/OCT; no analytic OCT replacement",
                canonical_success="Error <=0.35um and MotorExecution.settled for 3 consecutive observations; stop on success",
                surface_metrics="12.5um position; maximum geometric penetration<=2um; tail200 ABC/XYZ zero motion; final3 settled; C reversals<=4. Tail200 unavailable if early success before200 actions",
                sequence=["E00 far12 and E41 switch12 engineering smoke", "E00-E09 screen10", "E10-E19 completion of requested dev20"],
                gates="Smoke checks initialization/rendering/finite trajectory only; no metric-based target selection. All20 independent cases run unless engineering failure/timeout/interruption",
                workers=4, max_workers=4, per_case_timeout_s=2400, per_stage_timeout_s=7200,
                runtime_budget="Expected30-90min; hard cap3h including setup; no retries",
                baseline=str(ROOT / "runs/20261121/clean_oct_dev20_authorized_v1/dev20/summary.json"),
                baseline_role="historical reference only; policy/execution differ, no same-method paired improvement claim",
                development_not_blind=True, E00_E02_used_for_training=True,
                output_dir=str(OUT), identities=identities,
                process_isolation="One scene per task, one process per worker; trace hook never shared across threads")
    if (OUT / "experiment_card.json").exists():
        assert json.loads((OUT / "experiment_card.json").read_text()) == card
    else:
        write(OUT / "experiment_card.json", card)
    write(OUT / "preflight.json", dict(status="passed", checked_files=len(identities), model_sha256=trained["sha256"],
                                        target_count=20, default_model_unchanged=True, time=datetime.now().astimezone().isoformat()))
    return card


def geometric_penetration(points, eye):
    """Distance outside the ellipsoid; vectorized root with an independent check."""
    import numpy as np
    from scipy.optimize import brentq
    local = (points - eye["center_mm"]) @ np.asarray(eye["rotation"])
    aa = np.asarray(eye["radii_mm"]) ** 2
    level = np.sum(local ** 2 / aa, axis=1)
    outside = level > 1
    distances = np.zeros(len(local))
    q = local[outside]
    if len(q):
        lo = np.zeros(len(q)); hi = np.full(len(q), aa.max())
        def f(lam):
            return np.sum(aa * q ** 2 / (aa + lam[:, None]) ** 2, axis=1) - 1
        while np.any(f(hi) > 0): hi[f(hi) > 0] *= 2
        for _ in range(60):
            mid = (lo + hi) / 2
            positive = f(mid) > 0
            lo = np.where(positive, mid, lo); hi = np.where(positive, hi, mid)
        nearest = aa * q / (aa + ((lo + hi) / 2)[:, None])
        distances[outside] = np.linalg.norm(q - nearest, axis=1) * 1000
        for index in np.unique(np.linspace(0, len(q) - 1, min(5, len(q)), dtype=int)):
            point = q[index]
            root = brentq(lambda lam: np.sum(aa * point ** 2 / (aa + lam) ** 2) - 1, 0, float(hi[index] + 1), xtol=1e-13)
            expected = np.linalg.norm(point - aa * point / (aa + root)) * 1000
            np.testing.assert_allclose(distances[np.flatnonzero(outside)[index]], expected, atol=1e-7, rtol=0)
    return distances


class Worker:
    def __init__(self, spec):
        import numpy as np
        import torch
        self.spec = spec
        self.card = json.loads((OUT / "experiment_card.json").read_text())
        for path, digest in self.card["identities"].items(): assert sha(path) == digest, path
        assert torch.cuda.is_available() and "4090" in torch.cuda.get_device_name(0)
        from surface_runtime import load
        from dual_policy import DualPolicy
        # Redirect only caches owned by the legacy loader, preserving source files.
        sys.path.insert(0, str(ROOT / "runs/20261201/policy_terminal_braking_v5/implementation"))
        import common_v5
        common_v5.RUNTIME.update(XDG_CACHE_HOME=str(OUT / "cache"), MPLCONFIGDIR=str(OUT / "cache/matplotlib"))
        plan = json.loads(Path(self.card["training_plan"]).read_text())
        # Two independently loaded networks; only the selected network infers each cycle.
        near = load(plan, self.card["model"]["checkpoint"])
        import campaign
        assert str(campaign.REF) == self.card["far_model"]["path"]
        far = campaign.evaluator()
        self.policy = DualPolicy(far, near, self.card["switch_mm"])
        assert str(self.policy.device).startswith("cuda")
        self.policy.rgbd_render_quality = dict(offsamples=0, numslices=112, numstacks=64)
        self.np = np
        print("TWO_MODELS_READY far=" + self.card["far_model"]["sha256"] + " near=" + self.card["model"]["sha256"], flush=True)

    def run(self, task, output):
        np = self.np
        from rcm.scene_v9 import RCMSceneV9
        from lerobot_training.eval_policy import StrictRGBDSensor, visual_servo_settings
        from surface_execution import SurfaceExecution, ACTION_LIMIT, UNIT
        from surface_teacher import trace_preview
        import common_v5
        index = task["episode_index"]
        target = self.card["targets"][index]
        steps = task["steps"]
        seed = 42 + index
        rows, allpoints, motion_records = [], [], []
        scene, sensor = RCMSceneV9(), None
        started = time.monotonic()
        complete = False
        try:
            np.testing.assert_allclose(scene.current_task(), np.zeros(3), atol=1e-12, rtol=0)
            world = scene.robot_to_world(np.asarray(target["reachable_target_robot_mm"]))
            if task.get("near_smoke"):
                smoke_spec = json.loads((ROOT / "runs/20261202/terminal_stability_repair/data/collection/E41_upper_r0_s1/spec.json").read_text())
                world = np.asarray(smoke_spec["world_mm"])
                scene.set_task(np.asarray(smoke_spec["spec"]["initial_task_si"]))
            scene.set_target_world(world)
            scene.enable_motor_execution()
            scene.reset_motor_time(0.0)
            goal = scene.target_task(validate=True)
            eye = common_v5.eye_frame(scene)
            settings = visual_servo_settings(scene)
            settings.update(perception_backend="strict_rgbd", rgbd_render_quality=self.policy.rgbd_render_quality.copy())
            sensor = StrictRGBDSensor(scene, settings)
            execution = SurfaceExecution(scene)
            self.policy.reset_buffer(seed=seed)
            if task.get("near_smoke"):
                # Warm one genuine observation through the far evaluator. No motion is committed.
                sensor.observation_time_s = float(scene.motor_execution.time_s)
                warm = sensor.observe()
                delta = warm.get("oct_navigation_depth", {}).get("delta_xyz_m")
                assert delta is not None and np.isfinite(delta).all()
                warm_oct = np.array([*(np.asarray(delta) * 1000), 1.], np.float32)
                self.policy.warm_far(warm["rgb"], scene.current_task() / UNIT, warm_oct)
            streak, canonical_success = 0, False
            for tick in range(steps):
                sensor.observation_time_s = float(scene.motor_execution.time_s)
                obs = sensor.observe()
                delta = obs.get("oct_navigation_depth", {}).get("delta_xyz_m")
                octv = np.zeros(4, np.float32)
                if delta is not None and np.asarray(delta).shape == (3,) and np.isfinite(delta).all():
                    octv[:3] = np.asarray(delta) * 1000
                    octv[3] = 1
                q = scene.current_task() / UNIT
                error = float(np.linalg.norm(scene.site_mm("needle_tip") - world) * 1000)
                assert np.isfinite(q).all() and np.isfinite(error)
                streak = streak + 1 if error <= .35 and scene.motor_execution.settled() else 0
                if streak >= 3:
                    canonical_success = True
                    break
                if error > 30000:
                    raise RuntimeError("Canonical divergence stop: error exceeds30mm")
                before_route = (tuple(scene.motor_execution.backend.robot), tuple(scene.motor_execution.backend.target), scene.motor_execution.time_s)
                raw = self.policy.get_action(obs["rgb"], q, octv)
                after_route = (tuple(scene.motor_execution.backend.robot), tuple(scene.motor_execution.backend.target), scene.motor_execution.time_s)
                assert before_route == after_route, "Policy handoff changed physical state"
                assert np.isfinite(raw).all()
                if self.policy.active:
                    action = np.clip(raw, -ACTION_LIMIT, ACTION_LIMIT)
                    motion, trace, _ = trace_preview(scene, lambda: execution.preview_action(action))
                    execution.apply(motion)
                else:
                    action = np.clip(raw, -np.asarray(self.card["far_action_limits_deg_deg_mm"]), np.asarray(self.card["far_action_limits_deg_deg_mm"]))
                    # Preserve the historical far evaluator's read-only scale attempts.
                    selected = None
                    for scale in (1., .5, .25, .125, .0625, 0.):
                        try:
                            accepted = action * scale
                            selected = trace_preview(scene, lambda: scene.motor_execution.preview((q + accepted) * UNIT, .05))
                        except ValueError:
                            continue
                        break
                    if selected is None:
                        raise RuntimeError("Far motor rejected all historical scales")
                    motion, trace, _ = selected
                    action = accepted
                    scene.apply_prepared_motor(motion)
                assert len(trace) == 25
                self.policy.record_applied_action(action)
                points = np.asarray([r["world_mm"] for r in trace])
                post = scene.site_mm("needle_tip").copy()
                np.testing.assert_allclose(points[-1], post, atol=1e-6, rtol=0)
                allpoints.append(points); motion_records.append(motion.record)
                row = dict(tick=tick + 1, route=self.policy.route, raw=raw, action=action, input_OCT=octv, input_state=q,
                           motor=motion.record, post_tip=post, post_state=scene.current_task() / UNIT,
                           error_um=float(np.linalg.norm(post - world) * 1000))
                rows.append(row)
                if tick == 0 or (tick + 1) % 100 == 0:
                    progress = dict(case=task["id"], cycle=tick + 1, max_steps=steps, error_um=row["error_um"],
                                    elapsed_s=time.monotonic() - started, sensor_valid=bool(octv[3]), route=self.policy.route, switched=self.policy.active)
                    write(output / "progress.json", progress)
                    print("PROGRESS " + json.dumps(progress), flush=True)
            complete = True
            assert rows and (len(rows) == steps or canonical_success)
            points = np.stack(allpoints)
            xyz = (np.array([r["post_tip"] for r in rows]) - world) * 1000
            state = np.asarray([r["post_state"] for r in rows])
            changes = np.array([np.subtract(r["actual_after_robot_ABCE"], r["actual_before_robot_ABCE"])[:3] for r in motion_records])
            penetration = geometric_penetration(points.reshape(-1, 3), eye)
            def reversals(v):
                signs = np.sign(v); signs = signs[signs != 0]
                return int(np.count_nonzero(np.diff(signs)))
            have_tail = len(rows) >= 200
            last3 = motion_records[-3:]
            settled = len(last3) == 3 and all(r["actual_after_robot_ABCE"] == r["quantized_target_robot_ABCE"]
                and np.all(np.abs(r["actual_velocity_rad_rad_m_per_s"]) < 1e-12) for r in last3)
            gates = dict(position=bool(np.linalg.norm(xyz[-min(200, len(rows)):], axis=1).max() <= 12.5),
                         penetration=bool(penetration.max() <= 2), stopped_final3=bool(settled),
                         tail200_ABC_zero=bool(np.all(changes[-200:] == 0)) if have_tail else None,
                         tail200_XYZ_zero=bool(np.all(np.ptp(points[-200:].reshape(-1, 3), axis=0) == 0)) if have_tail else None,
                         C_reversals_le4=reversals(changes[:, 2]) <= 4,
                         inner_position=bool(np.linalg.norm((points[-200:].reshape(-1, 3) - world) * 1000, axis=1).max() <= 12.5) if have_tail else None)
            result = dict(id=task["id"], episode_index=index, target_id=target["id"], seed=seed,
                          target_robot_mm=target["reachable_target_robot_mm"] if not task.get("near_smoke") else None, target_world_mm=world,
                          target_task_si=goal, steps=len(rows), max_steps=steps, canonical_success=canonical_success,
                          status="completed", switched=self.policy.active, switch_receipt=self.policy.switch_receipt, route_counts=self.policy.route_counts,
                          far_model_sha256=self.card["far_model"]["sha256"], final_error_um=float(np.linalg.norm(xyz[-1])),
                          terminal_xyz_abs_um=np.abs(xyz[-1]), terminal_xyz_signed_um=xyz[-1],
                          terminal_ABC_abs_Adeg_Bdeg_Cum=np.abs(state[-1] - goal / UNIT) * [1, 1, 1000],
                          tail200_max_error_um=float(np.linalg.norm(xyz[-200:], axis=1).max()) if have_tail else None,
                          maximum_penetration_um=float(penetration.max()), outside_substeps=int((penetration > 0).sum()),
                          ABC_tail_moving_cycles=(changes[-200:] != 0).sum(0) if have_tail else None,
                          ABC_tail_reversals=[reversals(changes[-200:, i]) for i in range(3)] if have_tail else None,
                          surface_gates=gates, surface_success=all(v is True for v in gates.values()) if have_tail else None,
                          elapsed_s=time.monotonic() - started, model_sha256=self.card["model"]["sha256"],
                          ground_truth_used_for_control=False, target_manifest_sha256=sha(TARGETS),
                          default_model_adopted=False, mode=task.get("mode", "evaluation"))
            write(output / "cycles.json", rows)
            np.savez_compressed(output / "trace.npz", xyz_error_um=xyz, inner_tip_world_mm=points,
                                state_deg_deg_mm=state, time_s=np.arange(1, len(rows) + 1) * .05)
            write(output / "result.json", result)
            if task.get("mode") == "smoke":
                assert len(rows) == steps and all(r["input_OCT"][3] for r in rows)
                if task.get("near_smoke"):
                    assert self.policy.active and self.policy.switch_receipt["history_before"] >= 1
                    assert all(r["route"] == "near" and r["motor"]["execution_contract"] == "surface-zero-axis-preserve-pending/v1" for r in rows)
                else:
                    assert not self.policy.active and all(r["route"] == "far" for r in rows)
            record("case_completed", result)
            return json.loads(json.dumps(result, default=default))
        except BaseException as error:
            write(output / "failure.json", dict(status="failed", error=repr(error), traceback=traceback.format_exc(), completed_cycles=len(rows)))
            write(output / "cycles_partial.json", rows)
            record("case_failed", dict(case=task["id"], error=repr(error), completed_cycles=len(rows)))
            raise
        finally:
            if sensor is not None: sensor.close()
            scene.close()

    def close(self):
        self.policy = None


def run():
    card = preflight()
    claim = OUT / "launch_claim.json"
    with claim.open("x") as stream: json.dump(dict(pid=os.getpid(), time=datetime.now().astimezone().isoformat()), stream)
    started = time.monotonic()
    write(OUT / "workflow_status.json", dict(status="running", stage="smoke", completed_targets=0, pid=os.getpid()))
    from scripts.research.gpu_episode_pool import run_pool
    def stage(name, tasks, workers):
        remaining = 10800 - (time.monotonic() - started)
        if remaining <= 0: raise TimeoutError("Overall3hour budget exhausted")
        write(OUT / "workflow_status.json", dict(status="running", stage=name, pid=os.getpid()))
        return run_pool({"surface": dict(factory="evaluate_dev20:Worker", spec={}, tasks=tasks)}, OUT / name,
                        workers=workers, max_workers=workers, timeout_s=2400,
                        stage_timeout_s=min(7200, remaining), initializer_timeout_s=300,
                        snapshot_every=5, admission_min_ram_mib=8192)
    try:
        record("launch", dict(model=card["model"], far_model=card["far_model"], targets="E00-E19", workers=4, training_updates=0))
        stage("smoke", [dict(id="smoke_E00_far", episode_index=0, steps=12, mode="smoke"),
                        dict(id="smoke_E41_switch", episode_index=0, steps=12, mode="smoke", near_smoke=True)], 1)
        record("smoke_passed", dict(cycles=24, targets=["E00 far", "E41 switch"], inference_sensor_execution_checked=True))
        results = {}
        for name, indices in (("screen10", range(10)), ("remaining10", range(10, 20))):
            results.update(stage(name, [dict(id=f"E{i:02d}", episode_index=i, steps=1600) for i in indices], 4))
        rows = sorted(results.values(), key=lambda r: r["episode_index"])
        assert [r["episode_index"] for r in rows] == list(range(20))
        import numpy as np
        summary = dict(status="completed", completed_targets=20, canonical_success_count=sum(r["canonical_success"] for r in rows),
                       surface_success_count=sum(r["surface_success"] is True for r in rows),
                       surface_unassessed_short_tail=sum(r["surface_success"] is None for r in rows),
                       final_mean_um=float(np.mean([r["final_error_um"] for r in rows])),
                       final_median_um=float(np.median([r["final_error_um"] for r in rows])),
                       final_max_um=max(r["final_error_um"] for r in rows), episodes=rows,
                       switched_target_count=sum(r["switched"] for r in rows), far_model_sha256=card["far_model"]["sha256"],
                       model_sha256=card["model"]["sha256"], elapsed_s=time.monotonic() - started,
                       metric_improvement="Not asserted: historical reference has different model/execution",
                       default_model_unchanged=sha(ROOT / "configs/research/terminal_precision_active.json") == card["identities"][str(ROOT / "configs/research/terminal_precision_active.json")])
        assert summary["default_model_unchanged"]
        write(OUT / "summary.json", summary)
        lines = ["# 原远距离模型+12月4日表面模型：固定20目标验证", "", f"完成20/20；原0.35µm且连续3帧停稳：{summary['canonical_success_count']}/20；表面联合条件：{summary['surface_success_count']}/20。",
                 f"终点平均/中位/最大误差：{summary['final_mean_um']:.4f}/{summary['final_median_um']:.4f}/{summary['final_max_um']:.4f}µm。", "",
                 "|目标|种子|步数|终点误差µm|原严格成功|表面联合成功|最大几何穿入µm|", "|---|---:|---:|---:|---|---|---:|"]
        for r in rows: lines.append(f"|{r['id']}|{r['seed']}|{r['steps']}|{r['final_error_um']:.4f}|{r['canonical_success']}|{r['surface_success']}|{r['maximum_penetration_um']:.4f}|")
        lines += ["", "原远距离模型观测OCT距离≤100µm后单向切换12月4日表面模型，保留观测历史和电机状态。相同历史目标/种子/默认初态。历史模型和控制语义不同，不声称公平配对改善。E00/E02参与本模型训练，开发集不等于盲测；未切换默认模型。"]
        (OUT / "RESULTS.md").write_text("\n".join(lines) + "\n")
        write(OUT / "workflow_status.json", dict(status="completed", stage="dev20", completed_targets=20, summary=str(OUT / "summary.json")))
        record("completed", {k: v for k, v in summary.items() if k != "episodes"})
        print("RESULTS " + str(OUT / "RESULTS.md"), flush=True)
    except BaseException as error:
        write(OUT / "workflow_status.json", dict(status="interrupted" if isinstance(error, KeyboardInterrupt) else "failed",
              error=repr(error), traceback=traceback.format_exc(), elapsed_s=time.monotonic() - started))
        record("stopped", dict(error=repr(error), retry=False, results_are_partial=True))
        raise


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--preflight-only", action="store_true")
    args = parser.parse_args()
    assert args.output_dir.resolve() == OUT
    if args.preflight_only:
        card = preflight()
        print(json.dumps(dict(status="passed", targets=20, model=card["model"]["sha256"], output=str(OUT))))
    else:
        run()
