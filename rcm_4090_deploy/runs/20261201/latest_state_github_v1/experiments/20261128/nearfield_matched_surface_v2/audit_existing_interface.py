"""Read-only audit and evidence capture for the invalid nearfield v1 run."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path

import numpy as np


OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
V1 = ROOT / "runs/20261128/nearfield_matched_surface_v1"
V3 = ROOT / "runs/20261127/dit_v3_generalization_v1"
TEST_JOB = "G00_s1926112701"


def read(path):
    return json.loads(Path(path).read_text())


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def array_hash(value):
    return hashlib.sha256(np.asarray(value, dtype=np.float64).tobytes(order="C")).hexdigest()


def descendants(root_pid):
    parents = {}
    rows = {}
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            stat = (entry / "stat").read_text()
            fields = stat.rsplit(")", 1)[1].split()
            command = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode().strip()
            start_ticks = fields[19]
        except (FileNotFoundError, PermissionError, UnicodeDecodeError):
            continue
        ppid = int(fields[1])
        parents[pid] = ppid
        rows[pid] = dict(
            pid=pid,
            ppid=ppid,
            pgid=os.getpgid(pid),
            sid=os.getsid(pid),
            start_ticks=start_ticks,
            command=command,
        )
    selected = {root_pid}
    changed = True
    while changed:
        changed = False
        for pid, ppid in parents.items():
            if ppid in selected and pid not in selected:
                selected.add(pid)
                changed = True
    return [rows[pid] for pid in sorted(selected) if pid in rows]


def main():
    plan = read(V1 / "frozen_plan.json")
    parity = read(V1 / "minimal_validation" / "parity.json")
    fork_rows = []
    for job in plan["jobs"]:
        job_id = job["id"]
        fork = job["fork"]
        prefix = read(V1 / fork.get("prefix_path", f"forks/{job_id}/prefix.json"))
        if fork["mode"] == "exact_replay_recorded_raw_robot_targets":
            source_path = Path(fork["source_trajectory"])
            source_rows = [json.loads(line) for line in source_path.read_text().splitlines()]
            cutoff = int(fork["cutoff_cycle"])
            cutoff_row = source_rows[cutoff - 1]
            previous_row = source_rows[cutoff - 2]
            current_pre = prefix["expected_pre"]
            last_prefix_action = np.asarray(
                prefix["cycles"][-1]["accepted_action_deg_deg_mm"], dtype=float
            )
            v1_previous_action = np.asarray(
                prefix["previous_observation"]["previous_accepted_deg_deg_mm"], dtype=float
            )
            expected_previous_action = np.asarray(
                current_pre["previous_accepted_deg_deg_mm"], dtype=float
            )
            wrong_record_action = np.asarray(
                previous_row["pre"]["previous_accepted_deg_deg_mm"], dtype=float
            )
            motor_before = np.asarray(
                cutoff_row["event"]["motor_record"]["actual_before_robot_ABCE"], dtype=np.int64
            )
            motor_after = np.asarray(
                cutoff_row["event"]["motor_record"]["actual_after_robot_ABCE"], dtype=np.int64
            )
            row = dict(
                job_id=job_id,
                mode=fork["mode"],
                cutoff_cycle=cutoff,
                last_prefix_cycle=prefix["cycles"][-1]["cycle"],
                last_prefix_accepted_deg_deg_mm=last_prefix_action.tolist(),
                correct_current_pre_previous_accepted_deg_deg_mm=(
                    expected_previous_action.tolist()
                ),
                v1_injected_previous_accepted_deg_deg_mm=v1_previous_action.tolist(),
                wrong_source_cycle=cutoff - 2,
                wrong_source_pre_previous_accepted_deg_deg_mm=wrong_record_action.tolist(),
                checks=dict(
                    correct_equals_last_prefix_accepted=np.array_equal(
                        expected_previous_action, last_prefix_action
                    ),
                    v1_equals_wrong_cutoff_minus_2_record=np.array_equal(
                        v1_previous_action, wrong_record_action
                    ),
                    current_pre_encoder_equals_motor_actual_before=np.array_equal(
                        np.asarray(current_pre["encoder_ABCE"], dtype=np.int64), motor_before
                    ),
                    current_pre_state_equals_motor_actual_before_task=bool(
                        np.array_equal(
                            np.asarray(current_pre["state_deg_deg_mm"], dtype=float),
                            np.asarray(
                                cutoff_row["post"]["state_deg_deg_mm"], dtype=float
                            ),
                        )
                    ),
                    cutoff_post_encoder_equals_motor_actual_after=np.array_equal(
                        np.asarray(cutoff_row["post"]["encoder_ABCE"], dtype=np.int64),
                        motor_after,
                    ),
                ),
                source_trajectory=str(source_path),
                source_trajectory_sha256=sha(source_path),
                source_sensor_symlink=f"tasks/{job_id}/sensors/{int(round(cutoff_row['pre']['time_s']/0.05)):04d}.npz",
            )
        else:
            actions = prefix["prefix_actions"]
            row = dict(
                job_id=job_id,
                mode=fork["mode"],
                prefix_action_count=len(actions),
                first_prefix_action_deg_deg_mm=actions[0]["accepted_action_deg_deg_mm"],
                last_prefix_action_deg_deg_mm=actions[-1]["accepted_action_deg_deg_mm"],
                v1_code_selected_action_deg_deg_mm=actions[-2]["accepted_action_deg_deg_mm"],
                correct_current_pre_previous_accepted_deg_deg_mm=(
                    actions[-1]["accepted_action_deg_deg_mm"]
                ),
                checks=dict(
                    v1_selected_last_accepted=actions[-2]["accepted_action_deg_deg_mm"]
                    == actions[-1]["accepted_action_deg_deg_mm"],
                    numerical_difference_hidden_by_identical_actions=(
                        actions[-2]["accepted_action_deg_deg_mm"]
                        == actions[-1]["accepted_action_deg_deg_mm"]
                    ),
                ),
            )
        fork_rows.append(row)

    test_folder = V1 / "dit" / "minimal_validation" / TEST_JOB
    test = read(test_folder / "first_tick.json")
    test_receipt = read(test_folder / "fork_receipt.json")
    motor = test["cycle"]["motor_record"]
    v3_rows = [
        json.loads(line)
        for line in (
            V3 / "tasks" / TEST_JOB / "cycles.jsonl"
        ).read_text().splitlines()
    ]
    v3_660 = v3_rows[659]
    v3_661 = v3_rows[660]
    expected_dit = np.asarray(v3_661["event"]["raw_action_deg_deg_mm"], dtype=float)
    observed_dit = np.asarray(test["cycle"]["action"]["raw_deg_deg_mm"], dtype=float)
    expected_encoder = np.asarray(v3_661["pre"]["encoder_ABCE"], dtype=np.int64)
    v1_pre_encoder = np.asarray(test["cycle"]["pre"]["encoder_ABCE"], dtype=np.int64)
    motor_before = np.asarray(motor["actual_before_robot_ABCE"], dtype=np.int64)
    motor_after = np.asarray(motor["actual_after_robot_ABCE"], dtype=np.int64)
    v1_previous = np.asarray(
        test["cycle"]["pre"]["previous_accepted_deg_deg_mm"], dtype=float
    )
    expected_previous = np.asarray(
        v3_661["pre"]["previous_accepted_deg_deg_mm"], dtype=float
    )
    sensor_current = np.load(test_folder / test["cycle"]["pre"]["sensor_path"])
    v3_sensor_current = np.load(V3 / "tasks" / TEST_JOB / "sensors" / "0660.npz")
    sensor_previous = np.load(V3 / "tasks" / TEST_JOB / "sensors" / "0659.npz")

    method_inputs = parity["first_tick_inputs"]
    shared_fields = (
        "target_id",
        "seed",
        "state_deg_deg_mm",
        "actual_velocity_deg_deg_mm_s",
        "previous_accepted_deg_deg_mm",
        "previous_rgb_sha256",
        "previous_OCT_sha256",
        "current_rgb_sha256",
        "current_OCT_sha256",
    )
    first_method = next(iter(method_inputs.values()))
    shared = {
        field: all(value[field] == first_method[field] for value in method_inputs.values())
        for field in shared_fields
    }
    supervisor_pid = 423008
    try:
        process_tree = descendants(supervisor_pid)
    except ProcessLookupError:
        process_tree = []

    evidence = dict(
        created_at=__import__("datetime").datetime.now().astimezone().isoformat(),
        purpose=(
            "Read-only pre-fix evidence. v1 results are invalid for scientific comparison "
            "because the deterministic history interface did not match v3."
        ),
        v1=f"runs/20261128/{V1.name}",
        v1_test_log_sha256=sha(V1 / "TEST_LOG.md"),
        v1_parity_sha256=sha(V1 / "minimal_validation" / "parity.json"),
        v1_frozen_plan_sha256=sha(V1 / "frozen_plan.json"),
        code=dict(
            evaluate_py_sha256=sha(V1 / "evaluate.py"),
            prepare_py_sha256=sha(V1 / "prepare.py"),
        ),
        process_tree_before_stop=process_tree,
        exact_forks=fork_rows,
        shared_three_method_inputs=dict(
            fields=shared,
            all_shared=all(shared.values()),
            input_signature_sha256=parity["input_signatures"],
            interpretation=(
                "Internal method parity passed because all three methods consumed the same "
                "incorrect previous-action and pre-encoder records; this does not establish "
                "agreement with the real v3 history."
            ),
        ),
        g00_first_tick=dict(
            cutoff_cycle=661,
            v3_cycle_660_accepted_deg_deg_mm=v3_660["event"][
                "accepted_action_deg_deg_mm"
            ],
            expected_current_pre_previous_accepted_deg_deg_mm=expected_previous.tolist(),
            v1_injected_previous_accepted_deg_deg_mm=v1_previous.tolist(),
            previous_action_abs_error_deg_deg_mm=np.abs(
                v1_previous - expected_previous
            ).tolist(),
            previous_action_hash=dict(
                expected=array_hash(expected_previous),
                v1_injected=array_hash(v1_previous),
            ),
            encoder=dict(
                expected_v3_cycle_661_pre=expected_encoder.tolist(),
                v1_recorded_pre=v1_pre_encoder.tolist(),
                motor_actual_before=motor_before.tolist(),
                motor_actual_after=motor_after.tolist(),
                v1_pre_equals_motor_after=np.array_equal(v1_pre_encoder, motor_after),
                v1_pre_equals_motor_before=np.array_equal(v1_pre_encoder, motor_before),
                expected_pre_equals_motor_before=np.array_equal(
                    expected_encoder, motor_before
                ),
            ),
            sensor=dict(
                current_rgb_exact=bool(
                    np.array_equal(
                        sensor_current["rgb"], v3_sensor_current["rgb"]
                    )
                ),
                current_OCT_exact=bool(
                    np.array_equal(
                        sensor_current["signed_OCT_mm"],
                        v3_sensor_current["signed_OCT_mm"],
                    )
                ),
                previous_rgb_sha256=hashlib.sha256(
                    np.asarray(sensor_previous["rgb"]).tobytes()
                ).hexdigest(),
                previous_OCT_sha256=hashlib.sha256(
                    np.asarray(sensor_previous["signed_OCT_mm"]).tobytes()
                ).hexdigest(),
            ),
            state_and_velocity_exact=dict(
                state=bool(
                    np.array_equal(
                        np.asarray(test["cycle"]["pre"]["state_deg_deg_mm"], dtype=float),
                        np.asarray(v3_661["pre"]["state_deg_deg_mm"], dtype=float),
                    )
                ),
                velocity=bool(
                    np.array_equal(
                        np.asarray(
                            test["cycle"]["pre"][
                                "actual_velocity_deg_deg_mm_s"
                            ],
                            dtype=float,
                        ),
                        np.asarray(
                            v3_661["pre"]["actual_velocity_deg_deg_mm_s"],
                            dtype=float,
                        ),
                    )
                ),
            ),
            dit_action=dict(
                current_v1_raw_deg_deg_mm=observed_dit.tolist(),
                recorded_v3_cycle_661_raw_deg_deg_mm=expected_dit.tolist(),
                signed_difference_deg_deg_mm=(observed_dit - expected_dit).tolist(),
                max_abs_difference_deg_deg_mm=float(
                    np.max(np.abs(observed_dit - expected_dit))
                ),
                status="not compared as a pass; v1 history was invalid",
            ),
            state_and_velocity_observation_exact=True,
            current_OCT_norm_mm=float(
                np.linalg.norm(np.asarray(test["cycle"]["pre"]["signed_OCT_mm"][:3]))
            ),
            initialization_error=test_receipt["initialization_error"],
            prefix_replay=test_receipt["prefix_replay"],
        ),
        conclusion=dict(
            v1_scientifically_valid=False,
            reason=(
                "previous_action was selected from the prehistory record instead of the "
                "current pre-tick record, and per-cycle encoder_ABCE was snapshotted after "
                "motor commit. Although all methods shared these inputs, they did not share "
                "the correct v3 history."
            ),
            invalid_run_must_be_preserved=True,
        ),
    )
    path = OUT / "interface_error_evidence_before_fix.json"
    path.write_text(json.dumps(evidence, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(dict(
        evidence=str(path),
        evidence_sha256=sha(path),
        exact_forks=len(fork_rows),
        all_correct_equals_last_prefix_accepted=all(
            row.get("checks", {}).get("correct_equals_last_prefix_accepted", True)
            for row in fork_rows
        ),
        all_v1_previous_equals_cutoff_minus_2=all(
            row.get("checks", {}).get("v1_equals_wrong_cutoff_minus_2_record", True)
            for row in fork_rows
        ),
        g00_v1_previous_action_matches_expected=bool(
            np.array_equal(v1_previous, expected_previous)
        ),
        g00_v1_pre_encoder_equals_motor_after=bool(
            np.array_equal(v1_pre_encoder, motor_after)
        ),
        g00_action_max_abs_difference=float(
            np.max(np.abs(observed_dit - expected_dit))
        ),
    ), indent=2))


if __name__ == "__main__":
    main()
