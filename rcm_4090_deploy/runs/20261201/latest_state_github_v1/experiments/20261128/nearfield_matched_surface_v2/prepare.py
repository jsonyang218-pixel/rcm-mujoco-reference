"""Freeze paired jobs, exact action prefixes, and checkpoint provenance."""
from __future__ import annotations

import copy
import json
import math
import os
import sys
from pathlib import Path

from common import (
    CONTROL_PERIOD_S,
    CYCLES,
    DP_CHECKPOINT,
    FLOW_CHECKPOINT,
    METHODS,
    NEAR_CHECKPOINT,
    PAPER,
    RECOVERY,
    ROOT,
    V3,
    dump_compact,
    now,
    read,
    record,
    save,
    sha,
)

OUT = Path(__file__).resolve().parent
TASK_SCALE = [180.0 / math.pi, 180.0 / math.pi, 1000.0]


def sensor_path(cycles_path, row):
    relative = row["pre"]["sensor_path"]
    return V3 / relative


def public_row(row):
    return dict(
        cycle=row["cycle"],
        time_s=row["pre"]["time_s"],
        before=dict(
            state_deg_deg_mm=row["pre"]["state_deg_deg_mm"],
            actual_velocity_deg_deg_mm_s=row["pre"]["actual_velocity_deg_deg_mm_s"],
            previous_accepted_deg_deg_mm=row["pre"]["previous_accepted_deg_deg_mm"],
            encoder_ABCE=row["pre"]["encoder_ABCE"],
            needle_site_world_mm=row["pre"]["needle_site_world_mm"],
            signed_OCT_mm=row["pre"]["signed_OCT_mm"],
            true_error_um=row["pre"]["true_error_um"],
        ),
        requested_robot_ABCE=row["event"]["motor_record"]["requested_robot_ABCE"],
        quantized_target_robot_ABCE=row["event"]["motor_record"]["quantized_target_robot_ABCE"],
        accepted_action_deg_deg_mm=row["event"]["accepted_action_deg_deg_mm"],
        raw_action_deg_deg_mm=row["event"]["raw_action_deg_deg_mm"],
        after=dict(
            state_deg_deg_mm=row["post"]["state_deg_deg_mm"],
            actual_velocity_deg_deg_mm_s=row["post"]["actual_velocity_deg_deg_mm_s"],
            previous_accepted_deg_deg_mm=row["post"]["previous_accepted_deg_deg_mm"],
            encoder_ABCE=row["post"]["encoder_ABCE"],
            needle_site_world_mm=row["post"]["needle_site_world_mm"],
            signed_OCT_mm=row["post"]["signed_OCT_mm"],
            true_error_um=row["post"]["true_error_um"],
        ),
    )


def first_pre_at_or_below(rows, threshold_mm=0.050):
    for row in rows:
        oct4 = row["pre"]["signed_OCT_mm"]
        if oct4[3] > 0.5 and float((sum(value * value for value in oct4[:3])) ** 0.5) <= threshold_mm:
            return row
    return None


def main():
    if (OUT / "frozen_plan.json").exists():
        raise RuntimeError("Frozen plan already exists; do not refreeze or overwrite")
    plan = read(V3 / "frozen_plan.json")
    source_plan_sha = sha(V3 / "frozen_plan.json")
    v3_card = read(V3 / "experiment_card.json")
    far_checkpoint = Path(v3_card["checkpoints"]["far"])
    expected = read(PAPER / "flow_policy/model_data_receipt.json")
    near_recovery_card = read(RECOVERY / "experiment_card.json")
    near_init = Path(near_recovery_card["init_checkpoint"])
    four_root = RECOVERY / "candidate2/near"
    four_names = ["above_approaching", "above_receding", "below_approaching", "below_receding"]
    four = {}
    for name in four_names:
        folder = four_root / name
        lines = [json.loads(line) for line in (folder / "setup_prefix.jsonl").read_text().splitlines()]
        four[name] = dict(
            source=str(folder),
            initial_state=read(folder / "initial_state.json"),
            prefix_actions=[line["accepted_action"] for line in lines],
            setup_rows=lines,
            prefix_sha256=sha(folder / "setup_prefix.jsonl"),
        )
    source_near = "above_approaching"
    source = four[source_near]
    source_goal = source["initial_state"]["target_world_mm"]
    del source_goal
    e41_card = read(RECOVERY / "experiment_card.json")
    e41_goal = e41_card["near_task"]["goal_state_si"]
    first_setup_pre = source["setup_rows"][0]["pre"]["state_deg_deg_mm"]
    first_setup_si = [first_setup_pre[i] / TASK_SCALE[i] for i in range(3)]
    relative_start_si = [first_setup_si[i] - e41_goal[i] for i in range(3)]

    jobs = []
    fork_summaries = []
    for source_job in plan["jobs"]:
        job_id = source_job["id"]
        rows_path = V3 / "tasks" / job_id / "cycles.jsonl"
        rows = [json.loads(line) for line in rows_path.read_text().splitlines()]
        assert len(rows) == 1600
        target = next(target for target in plan["targets"] if target["id"] == source_job["target_id"])
        if job_id == "G02_s1926112702":
            start_si = [
                target["goal_state_si"][i] + relative_start_si[i]
                for i in range(3)
            ]
            prefix = []
            for index, action in enumerate(source["prefix_actions"]):
                prefix.append(
                    dict(
                        cycle=index + 1,
                        accepted_action_deg_deg_mm=action,
                        requested_robot_ABCE=None,
                        source="same real G10 action prefix as E41 above_approaching",
                    )
                )
            fork = dict(
                mode="constructed_existing_four_state_prefix",
                recorded_origin=f"runs/20261127/dit_quantization_recovery_v3/candidate2/near/{source_near}",
                construction=(
                    "G02 x seed2 never reached <=50 um in its recorded far trajectory; "
                    "set the G02 scene to the E41 above_approaching pre-prefix state offset "
                    "relative to E41's goal, initialize a fresh G10 session there, then "
                    "execute the exact two-action setup prefix from E41 above_approaching"
                ),
                start_task_si=start_si,
                source_e41_goal_state_si=e41_goal,
                source_pre_state_deg_deg_mm=first_setup_pre,
                target_relative_start_offset_state=[
                    relative_start_si[0] * TASK_SCALE[0],
                    relative_start_si[1] * TASK_SCALE[1],
                    relative_start_si[2] * TASK_SCALE[2],
                ],
                prefix_actions=prefix,
                prefix_sha256=source["prefix_sha256"],
                sensor_history_source="fresh real StrictRGBD observations after prefix actions",
                selection_rule="fixed before evaluation; not chosen using method outcome",
            )
            prefix_path = OUT / "forks" / job_id / "prefix.json"
            dump_compact(prefix_path, fork)
            prior = None
            cutoff = None
        else:
            cutoff_row = first_pre_at_or_below(rows)
            if cutoff_row is None:
                raise AssertionError(f"{job_id}: no valid recorded pre-state <=50 um")
            cutoff = int(cutoff_row["cycle"])
            replay_rows = rows[: cutoff - 1]
            prefix = [public_row(row) for row in replay_rows]
            before = rows[cutoff - 2]
            prefix_path = OUT / "forks" / job_id / "prefix.json"
            dump_compact(
                prefix_path,
                dict(
                    mode="exact_replay_recorded_raw_robot_targets",
                    cycles=prefix,
                    cutoff=cutoff,
                    expected_pre=public_row(cutoff_row)["before"],
                    previous_observation=public_row(before)["before"],
                    source_trajectory=str(rows_path),
                    source_trajectory_sha256=sha(rows_path),
                ),
            )
            fork = dict(
                mode="exact_replay_recorded_raw_robot_targets",
                source_trajectory=str(rows_path),
                source_trajectory_sha256=sha(rows_path),
                cutoff_cycle=cutoff,
                cutoff_time_s=cutoff_row["pre"]["time_s"],
                selection_rule="chronological first recorded pre-tick with valid measured OCT norm <= 0.050 mm",
                measured_OCT_norm_mm=float(
                    sum(value * value for value in cutoff_row["pre"]["signed_OCT_mm"][:3]) ** 0.5
                ),
                actual_XYZ_error_um=cutoff_row["pre"]["true_error_um"],
                prefix_cycles=len(prefix),
                prefix_path=str(prefix_path.relative_to(OUT)),
                prefix_sha256=sha(prefix_path),
                history_source=str(sensor_path(rows_path, cutoff_row)),
                previous_history_source=str(sensor_path(rows_path, before)),
            )
            prior = cutoff_row
            del prior
        target_world = [rows[0]["pre"]["target_world_mm"]] if rows else []
        target_world = target_world[0]
        jobs.append(
            dict(
                id=job_id,
                target_id=source_job["target_id"],
                seed=source_job["seed"],
                target_robot_mm=source_job["target_robot_mm"],
                target_world_mm=target_world,
                goal_state_si=target["goal_state_si"],
                fork=fork,
            )
        )
        fork_summaries.append(dict(id=job_id, **fork))

    dependency_paths = [
        V3 / "frozen_plan.json",
        V3 / "experiment_card.json",
        NEAR_CHECKPOINT,
        near_init,
        far_checkpoint,
        DP_CHECKPOINT,
        FLOW_CHECKPOINT,
        PAPER / "policy_adapter.py",
        PAPER / "flowpolicy_rgb.py",
        PAPER / "data/data_ready.json",
        PAPER / "diffusion_policy/model_data_receipt.json",
        PAPER / "flow_policy/model_data_receipt.json",
        ROOT / "config.json",
        ROOT / "v9_eye_scene.xml",
        ROOT / "mujoco_model/model_sync.py",
        ROOT / "mujoco_model/motor_backend.py",
        ROOT / "rcm/scene_v9.py",
        ROOT / "rcm/motor_execution.py",
        ROOT / "rcm/fundus.py",
        ROOT / "rcm/strict_rgbd.py",
        ROOT / "lerobot_training/eval_policy.py",
        RECOVERY / "model.py",
        RECOVERY / "campaign.py",
        OUT / "common.py",
        OUT / "paper_adapter.py",
        OUT / "surface.py",
        OUT / "prepare.py",
        OUT / "evaluate.py",
        OUT / "batch.py",
        OUT / "launch.sh",
    ]
    fingerprints = {str(path.relative_to(ROOT)): dict(path=str(path), sha256=sha(path)) for path in dependency_paths}
    plan_out = dict(
        created_at=now(),
        experiment=OUT.name,
        scope="development_test_not_blind",
        source_plan=str(V3 / "frozen_plan.json"),
        source_plan_sha256=source_plan_sha,
        targets=plan["targets"],
        jobs=jobs,
        methods=list(METHODS),
        episodes_per_method=len(jobs),
        total_episodes=len(jobs) * len(METHODS),
        cycles_per_episode=CYCLES,
        control_period_s=CONTROL_PERIOD_S,
        inner_integration_steps=25,
        fixed_before_policy_evaluation=True,
        no_replacement_after_freeze=True,
        g02_seed2_special=dict(
            used=True,
            source_state=f"runs/20261127/dit_quantization_recovery_v3/candidate2/near/{source_near}",
            existing_four_states={name: dict(initial_state=four[name]["initial_state"], prefix_sha256=four[name]["prefix_sha256"]) for name in four_names},
            explanation="recorded G02 seed2 minimum measured OCT was 0.11072978424766514 mm; target was retained",
        ),
        fork_summaries=fork_summaries,
        fingerprints=fingerprints,
        checkpoints=dict(
            near_dit=str(NEAR_CHECKPOINT),
            near_dit_sha256=sha(NEAR_CHECKPOINT),
            far_dit=str(far_checkpoint),
            far_dit_sha256=sha(far_checkpoint),
            diffusion_policy=str(DP_CHECKPOINT),
            diffusion_policy_sha256=sha(DP_CHECKPOINT),
            flow_policy=str(FLOW_CHECKPOINT),
            flow_policy_sha256=sha(FLOW_CHECKPOINT),
            near_dit_init=str(near_init),
            near_dit_warmstart_qualification="near DiT has an existing initialization/warm-start dependency; DP/Flow were scratch-trained",
        ),
    )
    save(OUT / "frozen_plan.json", plan_out)
    card = dict(
        name=OUT.name,
        created_at=now(),
        status="frozen_before_policy_actions",
        source_plan_sha256=source_plan_sha,
        plan_sha256=sha(OUT / "frozen_plan.json"),
        methods=list(METHODS),
        protocol=dict(
            shared_fork=True,
            three_methods_per_target_seed=True,
            cycles=240,
            control_period_s=0.05,
            driver="G10",
            integration_step_s=0.002,
            integration_steps_per_tick=25,
            replan_each_tick=True,
            action_execute_steps=1,
            same_action_limits=True,
            no_geometry_or_teacher_control=True,
            no_training=True,
            near_far_switch_during_method_episode=False,
            success="last 200 post-action XYZ errors <=20 um including final cycle",
            surface_joint_success="target success AND no recorded 50 ms post-action tip outside eye_reference posterior proxy across all 240 cycles",
            initial_surface_outside="reported separately as a mandatory stratum, never altered or dropped",
            failures="all planned episodes remain in original denominator",
        ),
        adaptations=dict(
            dit="task-local evaluator loads frozen candidate2; original v3 relative OCT/state/velocity/previous-action input and fixed sample path retained",
            diffusion_policy="official DiffusionUnetImagePolicy + DDPM; original paper_baselines_v1 RGB/OCT/motion adapter retained",
            flow_policy="official FlowPolicy + task-local RGB/OCT replacement from paper_baselines_v1; original adapter retained",
        ),
        limitations=[
            "10 targets with two paired sampling seeds are repeated controls, not 20 independent spatial targets",
            "targets were already examined in earlier development analysis; this is not a blind test",
            "the eye surface is an eye_reference ellipsoid proxy, not measured retina",
            "no shaft/tissue collision or clinical safety claim",
            "all three methods share training-data preparation but have different pretraining histories; near DiT uses an existing warm start while DP/Flow are scratch",
        ],
    )
    save(OUT / "experiment_card.json", card)
    record(
        "frozen_plan_ready",
        dict(
            jobs=len(jobs),
            missing_G02_seed2="constructed from existing four-state real prefix",
            near_checkpoint_sha256=sha(NEAR_CHECKPOINT),
            dp_checkpoint_sha256=sha(DP_CHECKPOINT),
            flow_checkpoint_sha256=sha(FLOW_CHECKPOINT),
            far_checkpoint_sha256=sha(far_checkpoint),
            plan_sha256=card["plan_sha256"],
        ),
    )
    print(json.dumps(dict(status="frozen", jobs=len(jobs), plan_sha256=card["plan_sha256"]), indent=2))


if __name__ == "__main__":
    main()

