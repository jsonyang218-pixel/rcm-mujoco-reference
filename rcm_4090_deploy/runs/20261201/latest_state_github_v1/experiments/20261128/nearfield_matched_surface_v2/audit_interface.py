"""Independent static audit of every frozen v2 history fork."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

from common import OUT, V3, now, read, record, save, sha


def load_rows(path):
    return [json.loads(line) for line in Path(path).read_text().splitlines()]


def exact_encoder_checks(rows):
    before_errors = 0
    after_errors = 0
    previous_action_errors = 0
    for row in rows:
        motor = row["event"]["motor_record"]
        if row["pre"]["encoder_ABCE"] != motor["actual_before_robot_ABCE"]:
            before_errors += 1
        if row["post"]["encoder_ABCE"] != motor["actual_after_robot_ABCE"]:
            after_errors += 1
        if row["post"]["previous_accepted_deg_deg_mm"] != row["event"][
            "accepted_action_deg_deg_mm"
        ]:
            previous_action_errors += 1
    return dict(
        rows=len(rows),
        pre_encoder_vs_motor_before_errors=before_errors,
        post_encoder_vs_motor_after_errors=after_errors,
        post_previous_action_vs_accepted_errors=previous_action_errors,
    )


def audit_exact(job, fork):
    job_id = job["id"]
    prefix_path = OUT / fork["prefix_path"]
    prefix = read(prefix_path)
    source_path = Path(fork["source_trajectory"])
    rows = load_rows(source_path)
    cutoff = int(fork["cutoff_cycle"])
    cutoff_row = rows[cutoff - 1]
    replay_row = rows[cutoff - 2]
    last_prefix = prefix["cycles"][-1]
    expected_pre = prefix["expected_pre"]
    previous = prefix["previous_observation"]
    last_accepted = np.asarray(
        last_prefix["accepted_action_deg_deg_mm"], dtype=float
    )
    expected_previous = np.asarray(
        expected_pre["previous_accepted_deg_deg_mm"], dtype=float
    )
    checks = dict(
        plan_prefix_sha_matches=sha(prefix_path) == fork["prefix_sha256"],
        source_trajectory_sha_matches=(
            sha(source_path) == fork["source_trajectory_sha256"]
        ),
        prefix_has_cutoff_minus_one_cycles=len(prefix["cycles"]) == cutoff - 1,
        last_prefix_cycle_is_cutoff_minus_one=(
            int(last_prefix["cycle"]) == cutoff - 1
        ),
        last_prefix_after_equals_current_pre=(
            last_prefix["after"] == expected_pre
        ),
        previous_observation_is_cutoff_minus_one_before=(
            previous == last_prefix["before"]
        ),
        current_pre_previous_action_is_last_prefix_accepted=(
            np.array_equal(expected_previous, last_accepted)
        ),
        current_pre_previous_action_is_source_cutoff_minus_one_accepted=(
            np.array_equal(
                expected_previous,
                np.asarray(
                    replay_row["event"]["accepted_action_deg_deg_mm"], dtype=float
                ),
            )
        ),
        current_pre_encoder_is_source_cutoff_actual_before=(
            expected_pre["encoder_ABCE"]
            == cutoff_row["event"]["motor_record"][
                "actual_before_robot_ABCE"
            ]
        ),
        last_prefix_post_encoder_is_source_cutoff_actual_before=(
            last_prefix["after"]["encoder_ABCE"]
            == cutoff_row["event"]["motor_record"][
                "actual_before_robot_ABCE"
            ]
        ),
        current_history_source_matches=(
            Path(fork["history_source"])
            == source_path.parent
            / cutoff_row["pre"]["sensor_path"].split("/sensors/")[-1].join(
                ["sensors/", ""]
            )
        ),
        previous_history_source_matches=(
            Path(fork["previous_history_source"])
            == source_path.parent
            / replay_row["pre"]["sensor_path"].split("/sensors/")[-1].join(
                ["sensors/", ""]
            )
        ),
    )
    encoder = exact_encoder_checks(rows)
    checks.update(
        all_source_pre_encoders_match_motor_before=(
            encoder["pre_encoder_vs_motor_before_errors"] == 0
        ),
        all_source_post_encoders_match_motor_after=(
            encoder["post_encoder_vs_motor_after_errors"] == 0
        ),
        all_source_post_previous_actions_match_accepted=(
            encoder["post_previous_action_vs_accepted_errors"] == 0
        ),
    )
    return dict(
        job_id=job_id,
        mode=fork["mode"],
        cutoff_cycle=cutoff,
        prefix_cycles=len(prefix["cycles"]),
        source_trajectory=str(source_path),
        source_encoder_checks=encoder,
        checks=checks,
        pass_=all(checks.values()),
    )


def audit_constructed(job, fork):
    job_id = job["id"]
    prefix_path = OUT / f"forks/{job_id}/prefix.json"
    prefix = read(prefix_path)
    actions = prefix["prefix_actions"]
    last_action = actions[-1]["accepted_action_deg_deg_mm"]
    checks = dict(
        has_prefix_actions=len(actions) >= 2,
        last_action_is_well_defined=(
            isinstance(last_action, list) and len(last_action) == 3
        ),
        fixed_selection_rule_present=bool(fork["selection_rule"]),
        target_relative_start_defined=len(fork["start_task_si"]) == 3,
        construction_does_not_select_by_outcome=(
            "not chosen using method outcome" in fork["selection_rule"]
        ),
    )
    return dict(
        job_id=job_id,
        mode=fork["mode"],
        prefix_cycles=len(actions),
        first_prefix_action=actions[0]["accepted_action_deg_deg_mm"],
        last_prefix_action=last_action,
        checks=checks,
        pass_=all(checks.values()),
    )


def main():
    plan = read(OUT / "frozen_plan.json")
    card = read(OUT / "experiment_card.json")
    rows = []
    for job in plan["jobs"]:
        fork = job["fork"]
        if fork["mode"] == "exact_replay_recorded_raw_robot_targets":
            rows.append(audit_exact(job, fork))
        else:
            rows.append(audit_constructed(job, fork))
    checks = dict(
        frozen_plan_hash=sha(OUT / "frozen_plan.json") == card["plan_sha256"],
        expected_job_count=len(rows) == 20,
        ten_spatial_targets=len({row["job_id"].split("_")[0] for row in rows}) == 10,
        two_forks_per_target=all(
            sum(row["job_id"].startswith(f"G{target:02d}_") for row in rows) == 2
            for target in range(10)
        ),
        all_forks_pass=all(row["pass_"] for row in rows),
        one_constructed_fork=sum(
            row["mode"] == "constructed_existing_four_state_prefix" for row in rows
        )
        == 1,
        nineteen_exact_replay_forks=sum(
            row["mode"] == "exact_replay_recorded_raw_robot_targets" for row in rows
        )
        == 19,
    )
    result = dict(
        time=now(),
        result="PASS" if all(checks.values()) else "FAIL",
        checks=checks,
        forks=rows,
        definitions=dict(
            current_pre_previous_action=(
                "cutoff current pre previous_accepted equals final prefix accepted, "
                "which was accepted at cutoff-1"
            ),
            encoder_pre=(
                "source pre encoder equals motor_record actual_before; source post "
                "encoder equals actual_after"
            ),
            constructed_previous_action=(
                "current pre consumes the final constructed prefix accepted action"
            ),
        ),
    )
    path = save(OUT / "interface_validation" / "static_forks.json", result)
    record(
        "independent_interface_audit",
        dict(
            result=result["result"],
            checks=checks,
            record=str(path),
            record_sha256=sha(path),
        ),
    )
    if result["result"] != "PASS":
        raise AssertionError("static fork interface audit failed")
    print(json.dumps(dict(result=result["result"], record=str(path)), indent=2))


if __name__ == "__main__":
    main()
