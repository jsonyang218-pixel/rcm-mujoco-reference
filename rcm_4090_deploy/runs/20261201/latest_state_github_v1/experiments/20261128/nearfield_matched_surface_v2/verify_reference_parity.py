"""Compare the repaired v2 DiT rollout against the original v3 nearfield rollout."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

import evaluate
from common import OUT, V3, now, read, record, save, sha


JOB_ID = "G00_s1926112701"
COMPARE_CYCLES = 8
ACTION_ATOL = 5e-7
STATE_ATOL = 1e-8


def max_error(left, right):
    return float(
        np.max(
            np.abs(
                np.asarray(left, dtype=np.float64)
                - np.asarray(right, dtype=np.float64)
            )
        )
    )


def main():
    folder = OUT / "interface_validation" / "dit_reference_parity"
    summary = evaluate.run_episode(
        "dit",
        JOB_ID,
        reference_parity_cycles=COMPARE_CYCLES,
    )
    assert summary["status"] == "completed"
    assert summary["metrics"]["completed_cycles"] == COMPARE_CYCLES
    new_rows = [
        json.loads(line)
        for line in (folder / "cycles.jsonl").read_text().splitlines()
    ]
    source_rows = [
        json.loads(line)
        for line in (
            V3 / "tasks" / JOB_ID / "cycles.jsonl"
        ).read_text().splitlines()
    ]
    start = evaluate.read(folder / "fork_receipt.json")["source"]["cutoff_cycle"]
    v3_rows = source_rows[start - 1 : start - 1 + COMPARE_CYCLES]
    comparisons = []
    for new, old in zip(new_rows, v3_rows):
        assert new["cycle"] == old["cycle"] - (start - 1)
        row = dict(
            v3_cycle=old["cycle"],
            local_cycle=new["cycle"],
            values=dict(
                raw_action_max_abs_error=max_error(
                    new["action"]["raw_deg_deg_mm"],
                    old["event"]["raw_action_deg_deg_mm"],
                ),
                accepted_action_max_abs_error=max_error(
                    new["action"]["accepted_deg_deg_mm"],
                    old["event"]["accepted_action_deg_deg_mm"],
                ),
                pre_state_max_abs_error=max_error(
                    new["pre"]["state_deg_deg_mm"],
                    old["pre"]["state_deg_deg_mm"],
                ),
                pre_velocity_max_abs_error=max_error(
                    new["pre"]["actual_velocity_deg_deg_mm_s"],
                    old["pre"]["actual_velocity_deg_deg_mm_s"],
                ),
                pre_OCT_max_abs_error=max_error(
                    new["pre"]["signed_OCT_mm"],
                    old["pre"]["signed_OCT_mm"],
                ),
                post_state_max_abs_error=max_error(
                    new["post"]["state_deg_deg_mm"],
                    old["post"]["state_deg_deg_mm"],
                ),
                post_needle_xyz_max_abs_error_mm=max_error(
                    new["post"]["needle_site_world_mm"],
                    old["post"]["needle_site_world_mm"],
                ),
            ),
            pre_encoder_exact=(
                new["pre"]["encoder_ABCE"] == old["pre"]["encoder_ABCE"]
            ),
            post_encoder_exact=(
                new["post"]["encoder_ABCE"] == old["post"]["encoder_ABCE"]
            ),
            previous_action_input_exact=(
                new["pre"]["previous_accepted_deg_deg_mm"]
                == old["previous_action_input"]
            ),
            previous_action_input=new["pre"]["previous_accepted_deg_deg_mm"],
            expected_previous_action_input=old["previous_action_input"],
        )
        row["checks"] = dict(
            raw_action_within_fp32_tolerance=(
                row["values"]["raw_action_max_abs_error"] <= ACTION_ATOL
            ),
            accepted_action_within_fp32_tolerance=(
                row["values"]["accepted_action_max_abs_error"] <= ACTION_ATOL
            ),
            pre_state_within_tolerance=(
                row["values"]["pre_state_max_abs_error"] <= STATE_ATOL
            ),
            pre_velocity_within_tolerance=(
                row["values"]["pre_velocity_max_abs_error"] <= STATE_ATOL
            ),
            pre_OCT_within_fp32_tolerance=(
                row["values"]["pre_OCT_max_abs_error"] <= ACTION_ATOL
            ),
            post_state_within_tolerance=(
                row["values"]["post_state_max_abs_error"] <= STATE_ATOL
            ),
            post_needle_within_tolerance=(
                row["values"]["post_needle_xyz_max_abs_error_mm"] <= STATE_ATOL
            ),
            pre_encoder_exact=row["pre_encoder_exact"],
            post_encoder_exact=row["post_encoder_exact"],
            previous_action_input_exact=row["previous_action_input_exact"],
        )
        row["pass"] = all(row["checks"].values())
        comparisons.append(row)
    checks = dict(
        compared_row_count=len(comparisons) == COMPARE_CYCLES,
        first_v3_cycle_is_cutoff=int(comparisons[0]["v3_cycle"]) == int(start),
        first_action_and_subsequent_actions_pass=all(
            row["pass"] for row in comparisons
        ),
        all_previous_action_inputs_are_the_preceding_accepted=all(
            row["previous_action_input_exact"] for row in comparisons
        ),
        all_pre_and_post_encoders_exact=all(
            row["pre_encoder_exact"] and row["post_encoder_exact"]
            for row in comparisons
        ),
        fork_receipt_previous_action_equals_last_prefix=(
            read(folder / "fork_receipt.json")["interface_history"][
                "previous_action_equals_prefix_last_accepted"
            ]
        ),
        prefix_replay_exact=(
            read(folder / "fork_receipt.json")["prefix_replay"]["exact_zero"]
        ),
        all_25_g10_inner_samples_per_tick=all(
            new["substeps_n"] == 25 for new in new_rows
        ),
    )
    result = dict(
        time=now(),
        result="PASS" if all(checks.values()) else "FAIL",
        scope=(
            "G00 repaired-history DiT parity against existing v3 cycles 661-668; "
            "interface validation only, not model selection"
        ),
        tolerances=dict(
            action_deg_deg_mm=ACTION_ATOL,
            state_and_world_mm=STATE_ATOL,
            encoder="exact integer equality",
            previous_action="exact serialized value",
        ),
        checks=checks,
        comparisons=comparisons,
        repaired_cycles=str(folder / "cycles.jsonl"),
        repaired_cycles_sha256=sha(folder / "cycles.jsonl"),
        prior_failed_attempt=(
            str(
                OUT
                / "interface_validation"
                / "dit_reference_parity_attempt1_stale_evaluator.json"
            )
        ),
    )
    path = save(OUT / "interface_validation" / "reference_parity.json", result)
    record(
        "dit_reference_parity",
        dict(
            result=result["result"],
            checks=checks,
            compared_cycles=COMPARE_CYCLES,
            record=str(path),
            record_sha256=sha(path),
        ),
    )
    if result["result"] != "PASS":
        failed = [row for row in comparisons if not row["pass"]]
        raise AssertionError(
            "DiT reference parity failed; inspect recorded comparisons: "
            + json.dumps(failed, ensure_ascii=False)
        )
    print(
        json.dumps(
            dict(
                result=result["result"],
                compared_cycles=COMPARE_CYCLES,
                record=str(path),
                record_sha256=sha(path),
            ),
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
