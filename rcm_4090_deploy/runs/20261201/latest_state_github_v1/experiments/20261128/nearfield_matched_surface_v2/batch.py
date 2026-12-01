"""GNOME-launched supervisor, minimal parity gate, full run, and read-only summary."""
from __future__ import annotations

import argparse
import csv
import fcntl
import json
import os
import selectors
import signal
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np

from common import (
    CYCLES,
    DESKTOP,
    DP_CHECKPOINT,
    FLOW_CHECKPOINT,
    JOB_COUNT,
    METHODS,
    NEAR_CHECKPOINT,
    PAPER,
    ROOT,
    RUNTIME,
    V3,
    append,
    now,
    proc_start_ticks,
    read,
    record,
    save,
    sha,
)

OUT = Path(__file__).resolve().parent
PYTHON = str(ROOT / ".venv/bin/python")


def verify():
    card = read(OUT / "experiment_card.json")
    assert sha(OUT / "frozen_plan.json") == card["plan_sha256"]
    plan = read(OUT / "frozen_plan.json")
    for name, expected in plan["checkpoints"].items():
        if not name.endswith("_sha256") or name == "near_dit_sha256":
            continue
        path_key = name.removesuffix("_sha256")
        if path_key in ("far_dit",):
            continue
        assert sha(plan["checkpoints"][path_key]) == expected
    assert sha(plan["checkpoints"]["far_dit"]) == plan["checkpoints"]["far_dit_sha256"]
    return plan, card


def process_receipt(process, command, kind, job, method):
    return dict(
        time=now(),
        pid=process.pid,
        start_ticks=proc_start_ticks(process.pid),
        boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        command=command,
        kind=kind,
        method=method,
        job=job,
    )


def run_queue(entries, capacity, phase):
    env = {**os.environ, **RUNTIME}
    active = []
    exits = []
    queue = list(entries)
    while queue or active:
        while queue and len(active) < capacity:
            method, job, probe = queue.pop(0)
            output_root = OUT / method / ("minimal_validation" if probe else "tasks") / job
            if (output_root / "summary.json").exists():
                summary = read(output_root / "summary.json")
                if summary.get("status") == "completed":
                    continue
            log = OUT / "logs" / phase / method
            log.mkdir(parents=True, exist_ok=True)
            log_path = log / f"{job}_{time.time_ns()}.log"
            stream = log_path.open("x")
            command = [PYTHON, "-E", "-B", "-u", str(OUT / "evaluate.py"), "--method", method, "--job", job]
            if probe:
                command.append("--probe")
            process = subprocess.Popen(
                command,
                cwd=ROOT,
                env=env,
                stdout=stream,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            receipt = process_receipt(process, command, phase, job, method)
            append(OUT / "processes.jsonl", receipt)
            active.append((method, job, probe, process, stream, time.monotonic(), log_path))
            record("worker_process_started", receipt)
        for item in list(active):
            method, job, probe, process, stream, started, log_path = item
            code = process.poll()
            if code is None and time.monotonic() - started > 14400:
                os.killpg(process.pid, signal.SIGTERM)
                code = process.wait(60)
            if code is None:
                continue
            stream.close()
            active.remove(item)
            exit_row = dict(
                phase=phase,
                method=method,
                job=job,
                probe=probe,
                pid=process.pid,
                returncode=code,
                log=str(log_path),
            )
            exits.append(exit_row)
            append(OUT / "processes.jsonl", exit_row)
            record("worker_process_exit", exit_row)
        save(
            OUT / "task_status.json",
            dict(
                time=now(),
                phase=phase,
                pid=os.getpid(),
                pending=len(queue),
                active=[dict(method=m, job=j, probe=p, pid=proc.pid) for m, j, p, proc, s, t, l in active],
                exited=len(exits),
            ),
        )
        time.sleep(1.0)
    return exits


def minimal_gate():
    plan, card = verify()
    test_job = "G00_s1926112701"
    parity_path = OUT / "minimal_validation" / "parity.json"
    if parity_path.exists() and read(parity_path).get("result") == "PASS":
        record("minimal_parity_already_passed", read(parity_path))
        return read(parity_path)
    exits = run_queue([(method, test_job, True) for method in METHODS], 3, "minimal")
    assert all(row["returncode"] == 0 for row in exits), exits
    receipts = {}
    first = {}
    for method in METHODS:
        folder = OUT / method / "minimal_validation" / test_job
        receipts[method] = read(folder / "fork_receipt.json")
        first[method] = read(folder / "first_tick.json")
        summary = read(folder / "summary.json")
        assert summary["status"] == "completed"
        assert summary["metrics"]["completed_cycles"] == 1
        assert summary["metrics"]["inner_2ms_samples"] == 25
    signatures = {method: receipts[method]["input_signature_sha256"] for method in METHODS}
    state_hashes = {method: receipts[method]["frozen_state_sha256"] for method in METHODS}
    backend_states = {method: receipts[method]["frozen_backend"] for method in METHODS}
    init_errors = {
        method: dict(
            true_error_um=receipts[method]["initial_true_error_um"],
            **receipts[method]["initialization_error"],
        )
        for method in METHODS
    }
    initial_surface = {method: receipts[method]["initial_surface"] for method in METHODS}
    shared_pre_fields = (
        "state_deg_deg_mm",
        "actual_velocity_deg_deg_mm_s",
        "previous_accepted_deg_deg_mm",
        "signed_OCT_mm",
        "needle_site_world_mm",
        "encoder_ABCE",
    )
    first_pre = {method: first[method]["cycle"]["pre"] for method in METHODS}
    shared_pre = {
        field: all(
            first_pre[method][field] == first_pre["dit"][field]
            for method in METHODS
        )
        for field in shared_pre_fields
    }
    current_pre = {
        method: receipts[method]["input_signature"] for method in METHODS
    }
    shared_interface_inputs = {
        field: all(
            current_pre[method][field] == current_pre["dit"][field]
            for method in METHODS
        )
        for field in current_pre["dit"]
    }
    prefix_last_accepted = {
        method: receipts[method]["interface_history"][
            "prefix_last_accepted_deg_deg_mm"
        ]
        for method in METHODS
    }
    checks = dict(
        one_input_signature=len(set(signatures.values())) == 1,
        one_frozen_mujoco_state=len(set(state_hashes.values())) == 1,
        one_motor_backend_latent=all(value == backend_states["dit"] for value in backend_states.values()),
        one_initialization_error=all(value == init_errors["dit"] for value in init_errors.values()),
        one_initial_surface=all(value == initial_surface["dit"] for value in initial_surface.values()),
        one_current_pre_observation_state_velocity=all(shared_pre.values()),
        one_complete_interface_input=all(shared_interface_inputs.values()),
        previous_action_is_last_prefix_accepted=all(
            receipts[method]["interface_history"][
                "previous_action_equals_prefix_last_accepted"
            ]
            and first_pre[method]["previous_accepted_deg_deg_mm"]
            == prefix_last_accepted[method]
            for method in METHODS
        ),
        all_pre_and_post_encoders_match_motor_records=all(
            first[method]["cycle"]["motor_record_checks"]["pre_encoder_exact"]
            and first[method]["cycle"]["motor_record_checks"]["post_encoder_exact"]
            for method in METHODS
        ),
        all_recorded_states_exact=all(
            receipts[method]["exact_recorded_state_verified"] is True for method in METHODS
        ),
        all_first_tick_25_inner_samples=all(
            first[method]["cycle"]["substeps_n"] == 25 for method in METHODS
        ),
    )
    result = dict(
        time=now(),
        result="PASS" if all(checks.values()) else "FAIL",
        test_job=test_job,
        checks=checks,
        input_signatures=signatures,
        frozen_state_sha256=state_hashes,
        initialization_error=init_errors,
        first_tick_inputs={
            method: first[method]["prefix_input_signature"] for method in METHODS
        },
        shared_pre_fields=shared_pre,
        shared_interface_input_fields=shared_interface_inputs,
        prefix_last_accepted=prefix_last_accepted,
        native_interfaces={method: first[method]["method_interface"] for method in METHODS},
        first_actions={method: first[method]["cycle"]["action"] for method in METHODS},
        first_post={method: first[method]["cycle"]["post"] for method in METHODS},
        scope="minimum parity only; policy actions are expected to differ because pretraining, architecture, and stochastic sampling differ",
    )
    save(parity_path, result)
    record("minimal_three_method_parity", result)
    if result["result"] != "PASS":
        raise AssertionError("minimal parity failed; full run blocked")
    return result


def independent_interface_gates():
    commands = (
        (
            "static_forks",
            OUT / "audit_interface.py",
            OUT / "interface_validation" / "static_forks.json",
        ),
        (
            "dit_reference_parity",
            OUT / "verify_reference_parity.py",
            OUT / "interface_validation" / "reference_parity.json",
        ),
    )
    results = {}
    for name, command, record_path in commands:
        cached = read(record_path) if record_path.exists() else None
        if cached is None or cached.get("result") != "PASS":
            completed = subprocess.run(
                [PYTHON, "-B", str(command)],
                cwd=ROOT,
                env={**os.environ, **RUNTIME},
                capture_output=True,
                text=True,
                timeout=600,
            )
            if completed.returncode != 0:
                raise AssertionError(
                    f"{name} failed:\n{completed.stdout[-4000:]}\n"
                    f"{completed.stderr[-4000:]}"
                )
        result = read(record_path)
        results[name] = dict(
            result=result["result"],
            checks=result["checks"],
            path=str(record_path),
            sha256=sha(record_path),
        )
    combined = dict(
        time=now(),
        result=(
            "PASS"
            if all(row["result"] == "PASS" for row in results.values())
            else "FAIL"
        ),
        results=results,
        qualification="interface compatibility only; no model outcome selection",
    )
    save(OUT / "interface_validation" / "combined.json", combined)
    record("independent_interface_gates", combined)
    if combined["result"] != "PASS":
        raise AssertionError("independent interface gates failed")
    return combined


def summarize():
    plan = read(OUT / "frozen_plan.json")
    card = read(OUT / "experiment_card.json")
    episodes = []
    for method in METHODS:
        for job in plan["jobs"]:
            folder = OUT / method / "tasks" / job["id"]
            summary_path = folder / "summary.json"
            if summary_path.exists():
                summary = read(summary_path)
                status = summary.get("status", "failed_or_incomplete")
                metrics = summary.get("metrics", {})
                failure_paths = []
            else:
                status = "failed_or_incomplete"
                metrics = dict(
                    completed_cycles=0,
                    target_success=False,
                    surface_success=False,
                    joint_success=False,
                    initial_was_outside_posterior_proxy=None,
                    post_outside_posterior_proxy_cycles=None,
                )
                failure_paths = [str(path.relative_to(ROOT)) for path in folder.glob("failure_*.json")]
            episodes.append(
                dict(
                    target_id=job["target_id"],
                    seed=job["seed"],
                    job_id=job["id"],
                    method=method,
                    status=status,
                    target_success=bool(metrics.get("target_success")),
                    surface_success=bool(metrics.get("surface_success")),
                    joint_success=bool(metrics.get("joint_success")),
                    completed_cycles=metrics.get("completed_cycles", 0),
                    endpoint_um=metrics.get("endpoint_um"),
                    last200_max_post_error_um=metrics.get("last200_max_post_error_um"),
                    initial_was_outside_posterior_proxy=metrics.get("initial_was_outside_posterior_proxy"),
                    post_outside_posterior_proxy_cycles=metrics.get("post_outside_posterior_proxy_cycles"),
                    post_outside_posterior_proxy_max_depth_um=metrics.get("post_outside_posterior_proxy_max_depth_um"),
                    inner_2ms_outside_posterior_proxy_samples=metrics.get("inner_2ms_outside_posterior_proxy_samples"),
                    inner_2ms_outside_posterior_proxy_max_depth_um=metrics.get("inner_2ms_outside_posterior_proxy_max_depth_um"),
                    inference_wall_ms_median=metrics.get("inference_wall_ms_median"),
                    inference_wall_ms_p95=metrics.get("inference_wall_ms_p95"),
                    inference_wall_ms_max=metrics.get("inference_wall_ms_max"),
                    elapsed_s=metrics.get("elapsed_s"),
                    path=str(folder),
                    source_fork=job["fork"],
                    failure_paths=failure_paths,
                )
            )

    def aggregate(rows):
        expected = len(rows)
        completed = [row for row in rows if row["status"] == "completed"]

        def mean_metric(key):
            values = [row[key] for row in completed if row[key] is not None]
            return float(np.mean(values)) if values else None

        return dict(
            denominator=expected,
            completed=len(completed),
            failed_or_incomplete=expected - len(completed),
            target_success_count=sum(row["status"] == "completed" and row["target_success"] for row in rows),
            target_success_denominator_rate=sum(row["status"] == "completed" and row["target_success"] for row in rows) / expected,
            surface_success_count=sum(row["status"] == "completed" and row["surface_success"] for row in rows),
            surface_success_denominator_rate=sum(row["status"] == "completed" and row["surface_success"] for row in rows) / expected,
            joint_success_count=sum(row["status"] == "completed" and row["joint_success"] for row in rows),
            joint_success_denominator_rate=sum(row["status"] == "completed" and row["joint_success"] for row in rows) / expected,
            initial_outside_posterior_proxy_count=sum(row["initial_was_outside_posterior_proxy"] is True for row in rows),
            initial_outside_jobs=[
                f"{row['target_id']}_s{row['seed']}"
                for row in rows
                if row["initial_was_outside_posterior_proxy"] is True
            ],
            endpoint_mean_um_completed=mean_metric("endpoint_um"),
            last200_max_mean_um_completed=mean_metric("last200_max_post_error_um"),
            inference_wall_ms_median_mean_completed=mean_metric("inference_wall_ms_median"),
            inference_wall_ms_p95_max_completed=max(
                (row["inference_wall_ms_p95"] for row in completed if row["inference_wall_ms_p95"] is not None),
                default=None,
            ),
            elapsed_s_total_completed=float(
                sum(row["elapsed_s"] for row in completed if row["elapsed_s"] is not None)
            ),
        )

    method_summary = {
        method: aggregate([row for row in episodes if row["method"] == method])
        for method in METHODS
    }
    per_target = {}
    for target in plan["targets"]:
        per_target[target["id"]] = {
            method: aggregate(
                [
                    row
                    for row in episodes
                    if row["method"] == method and row["target_id"] == target["id"]
                ]
            )
            for method in METHODS
        }
    per_seed = {}
    for seed in plan["source_plan_sha256"] and [job["seed"] for job in plan["jobs"][::2]]:
        per_seed[str(seed)] = {
            method: aggregate(
                [
                    row
                    for row in episodes
                    if row["method"] == method and row["seed"] == seed
                ]
            )
            for method in METHODS
        }
    paired = {}
    for job in plan["jobs"]:
        paired[job["id"]] = {
            method: next(
                row
                for row in episodes
                if row["method"] == method and row["job_id"] == job["id"]
            )
            for method in METHODS
        }
    training_receipts = {}
    for label, relative in (
        ("dp_model_data", "diffusion_policy/model_data_receipt.json"),
        ("flow_model_data", "flow_policy/model_data_receipt.json"),
        ("shared_data_ready", "data/data_ready.json"),
        ("methods_limitations", "METHODS_AND_LIMITATIONS.md"),
        ("training_config", "training_config.json"),
    ):
        path = PAPER / relative
        training_receipts[label] = dict(path=str(path), sha256=sha(path))
    summary = dict(
        time=now(),
        experiment=OUT.name,
        result_scope="development test; these targets were already used for scheme analysis and this is not a blind test",
        denominators=dict(
            jobs_per_method=JOB_COUNT,
            methods=len(METHODS),
            total=JOB_COUNT * len(METHODS),
            cycles_per_episode=CYCLES,
            missing_or_failed_are_never_dropped=True,
        ),
        method_summary=method_summary,
        per_target=per_target,
        per_seed=per_seed,
        paired_target_seed=paired,
        episodes=episodes,
        initialization_source={
            job["id"]: job["fork"] for job in plan["jobs"]
        },
        checkpoints=plan["checkpoints"],
        training_data_and_pretraining=dict(
            training_receipts=training_receipts,
            statement=(
                "All methods use the task's shared data preparation/evaluation context, "
                "but their pretraining histories are not identical. The near DiT has an "
                "existing warm-start initialization, whereas DP and Flow were trained "
                "from scratch with paper/official cores. This is a fairness limitation, "
                "not evidence that the three models have identical pretraining."
            ),
            no_training_or_weight_update=True,
        ),
        surface=dict(
            model="MuJoCo eye_reference ellipsoid",
            meaning="illustrative posterior fundus proxy, not actual retina",
            scoring="offline only; never fed to any policy or used to correct actions",
            saved_50ms_sampling_primary=True,
            inner_g10_2ms_sampling_collected=all(
                row["status"] != "completed" or row["inner_2ms_outside_posterior_proxy_samples"] is not None
                for row in episodes
            ),
            initial_outside_stratum_definition="initial pre-control tip outside posterior proxy is retained and separately counted",
            joint_definition="last-200 post-action XYZ <=20 um including final cycle AND all 240 post-action tip samples not outside the posterior proxy",
            no_clinical_safety_claim=True,
            no_shaft_or_tissue_collision_claim=True,
        ),
        randomization=dict(
            paired_target_seed_across_methods=True,
            repeated_seed_controls=True,
            near_dit_fixed_noise_seed=434341,
            dp_flow_seed_reset_at_episode_start=True,
            qualification="same target/seed controls environment pairing; internal stochastic draws differ by architecture",
        ),
        interface_validation={
            name: dict(path=str(path), sha256=sha(path))
            for name, path in (
                (
                    "combined",
                    OUT / "interface_validation" / "combined.json",
                ),
                (
                    "static_forks",
                    OUT / "interface_validation" / "static_forks.json",
                ),
                (
                    "dit_reference_parity",
                    OUT / "interface_validation" / "reference_parity.json",
                ),
                (
                    "pre_fix_v1_evidence",
                    OUT / "interface_error_evidence_before_fix.json",
                ),
            )
            if path.exists()
        },
        frozen_plan_sha256=card["plan_sha256"],
        code_hashes={
            name: sha(OUT / name)
            for name in (
                "common.py",
                "paper_adapter.py",
                "surface.py",
                "prepare.py",
                "evaluate.py",
                "batch.py",
                "audit_interface.py",
                "verify_reference_parity.py",
                "launch.sh",
            )
            if (OUT / name).exists()
        },
    )
    save(OUT / "summary.json", summary)
    keys = list(episodes[0]) if episodes else []
    with (OUT / "per_episode.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for row in episodes:
            writer.writerow(row)
    lines = [
        "# Near-field matched surface evaluation",
        "",
        "Development test, not blind: G00-G09 were already used for scheme analysis.",
        "",
        "| Method | Complete / 20 | Target success | Surface pass | Joint success | Initial outside |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for method in METHODS:
        row = method_summary[method]
        lines.append(
            f"| {method} | {row['completed']}/{row['denominator']} | "
            f"{row['target_success_count']}/{row['denominator']} | "
            f"{row['surface_success_count']}/{row['denominator']} | "
            f"{row['joint_success_count']}/{row['denominator']} | "
            f"{row['initial_outside_posterior_proxy_count']} |"
        )
    lines += [
        "",
        "Target success requires all final 200 post-action XYZ errors <=20 um, including the final cycle. "
        "Joint success additionally requires all 240 50 ms post-action tip points to remain inside the "
        "eye_reference posterior ellipsoid proxy. The 25 G10 inner 2 ms samples are reported separately.",
        "",
        "| Target | Seed | Method | Cycles | Last200 max um | Surface outside | Inner 2ms outside | Joint | Path |",
        "|---|---:|---|---:|---:|---:|---:|---|---|",
    ]
    for job in plan["jobs"]:
        for method in METHODS:
            row = paired[job["id"]][method]
            lines.append(
                f"| {job['target_id']} | {job['seed']} | {method} | {row['completed_cycles']} | "
                f"{row['last200_max_post_error_um']} | {row['post_outside_posterior_proxy_cycles']} | "
                f"{row['inner_2ms_outside_posterior_proxy_samples']} | {row['joint_success']} | "
                f"{row['path']} |"
            )
    lines += [
        "",
        "The surface is an illustrative `eye_reference` ellipsoid posterior proxy, not measured retina. "
        "It does not model shaft/tissue collision and is not a clinical-safety result.",
        "",
        "All three methods share task data preparation but do not share identical pretraining: near DiT "
        "has an existing warm-start dependency; DP/Flow are scratch-trained with official paper cores. "
        "This is an explicit fairness limitation.",
        "",
        "G02 seed2 never reached the near field in its recorded far trajectory. It remains in the denominator; "
        "its <=50 um observation was constructed from the same real G10 two-action prefix used by the "
        "existing E41 near-state set, with construction details in the frozen plan and fork receipt.",
    ]
    (OUT / "report.md").write_text("\n".join(lines) + "\n")
    record(
        "evaluation_summary",
        dict(
            method_summary=method_summary,
            plan_sha256=card["plan_sha256"],
            all_complete=all(row["completed"] == JOB_COUNT for row in method_summary.values()),
            original_denominators_preserved=True,
        ),
    )
    return summary


def run():
    with (OUT / ".batch.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        plan, card = verify()
        start = dict(
            time=now(),
            pid=os.getpid(),
            ppid=os.getppid(),
            output=str(OUT),
            concurrency=9,
            plan_sha256=card["plan_sha256"],
        )
        save(OUT / "actual_start_receipt.json", start)
        fifo = os.environ.get("NEARFIELD_STARTUP_FIFO")
        if fifo:
            descriptor = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
            os.write(descriptor, (json.dumps(start) + "\n").encode())
            os.close(descriptor)
        record("actual_started", start)
        try:
            interface_gates = independent_interface_gates()
            parity = minimal_gate()
            if parity["result"] != "PASS":
                raise RuntimeError("minimal parity failed")
            queue = []
            for method in METHODS:
                for job in plan["jobs"]:
                    target = OUT / method / "tasks" / job["id"] / "summary.json"
                    if target.exists() and read(target).get("status") == "completed":
                        continue
                    queue.append((method, job["id"], False))
            exits = run_queue(queue, 9, "full")
            summary = summarize()
            save(
                OUT / "run_status.json",
                dict(
                    time=now(),
                    status="ended",
                    interface_gates=interface_gates,
                    worker_exits=exits,
                    method_summary=summary["method_summary"],
                ),
            )
        except BaseException as error:
            save(
                OUT / "failure.json",
                dict(time=now(), error=repr(error), traceback=traceback.format_exc()),
            )
            record("supervisor_failed", dict(error=repr(error), traceback=traceback.format_exc()))
            try:
                summarize()
            finally:
                raise


def launch():
    verify()
    request_path = OUT / "gnome_launch_request.json"
    if request_path.exists():
        raise RuntimeError("GNOME launch already requested; no duplicate launch")
    fifo = OUT / f"startup_{time.time_ns()}.fifo"
    os.mkfifo(fifo, 0o600)
    descriptor = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
    command = [
        "gnome-terminal",
        "--window",
        "--title=Nearfield matched surface v2 60 episodes",
        f"--working-directory={ROOT}",
        "--",
        "bash",
        str(OUT / "launch.sh"),
        str(fifo),
    ]
    save(
        request_path,
        dict(time=now(), command=command, output=str(OUT), single_launch=True),
    )
    try:
        completed = subprocess.run(
            command,
            env={**os.environ, **DESKTOP},
            capture_output=True,
            text=True,
            timeout=20,
        )
        receipt = dict(
            time=now(),
            returncode=completed.returncode,
            stdout=completed.stdout,
            stderr=completed.stderr,
            command=command,
        )
        save(OUT / "gnome_launch_receipt.json", receipt)
        assert completed.returncode == 0, completed.stderr
        selector = selectors.DefaultSelector()
        selector.register(descriptor, selectors.EVENT_READ)
        ready = selector.select(30)
        message = os.read(descriptor, 65536).decode() if ready else ""
        selector.close()
        acknowledgement = dict(
            time=now(),
            actual_start=json.loads(message.splitlines()[0]) if message else None,
            one_startup_ack_only=True,
        )
        save(OUT / "launch_startup_acknowledgement.json", acknowledgement)
        record("GNOME_actual_start_acknowledged", acknowledgement)
        assert message, "GNOME terminal did not report actual start"
        print("ACTUAL_START_RECEIPT " + json.dumps(acknowledgement), flush=True)
    finally:
        os.close(descriptor)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("launch", "run", "summary"))
    arguments = parser.parse_args()
    if arguments.mode == "launch":
        launch()
    elif arguments.mode == "run":
        os.environ.update(RUNTIME)
        run()
    else:
        summarize()

