from evidence import ROOT, OUT, sha, save, log
from pathlib import Path
import json


def main():
    from surface_contract import CONTRACT
    from lerobot_training.label_integrity import INPUT20
    from surface_admission import RECIPE, BASE_SHA
    t=ROOT/'runs/20261202/terminal_stability_repair/precision_oct20'
    def ref(path):return dict(path=str(path),sha256=sha(path))
    # Bind weight/data semantics, not reporting or process-control scripts: an
    # evaluator engineering repair must not masquerade as a new training run.
    semantic=['prepare_sources.py','generate_labels.py','pack_dataset.py','surface_contract.py',
        'surface_execution.py','surface_teacher.py','surface_admission.py','guarded_surface_entry.py',
        'surface_train.py','surface_runtime.py','build_plan.py']
    paths=[OUT/n for n in semantic]+list((OUT/'implementation').rglob('*.py'))
    paths.extend(ROOT/name for name in ['lerobot_training/dit_rectified_flow.py','lerobot_training/dit_state_attention.py',
        'lerobot_training/eval_policy.py','lerobot_training/label_integrity.py','rcm/motor_execution.py','rcm/scene_v9.py',
        'mujoco_model/motor_backend.py','mujoco_model/driver_loader.py','mujoco_model/source_manifest.json',
        'mujoco_model/vendor/simulation_driver/ros_msg/src/robot_control/kinematics.py',
        'runs/20261127/dit_quantization_recovery_v3/model.py','runs/20261127/dit_quantization_recovery_v3/campaign.py',
        'scripts/research/terminal_oct_contract.py','rcm/reference.py','rcm/recovered_model.py',
        'config.json','v9_alignment.json','v9_tool_mount.json','v9_side_profile.json',
        'runs/20261201/policy_terminal_braking_v7/cpu_scene_v7.py',
        'runs/20261201/policy_terminal_braking_v6/stage0_observability/observability_audit.json',
        'runs/20261201/policy_terminal_braking_v5/implementation/common_v5.py'])
    plan=dict(schema='surface-training-plan/v1',recipe=RECIPE,purpose='physical_training',input_contract=INPUT20,
        surface_contract=CONTRACT,implementation={str(p):sha(p) for p in paths},
        dataset_manifest=ref(OUT/'dataset_manifest.json'),initial_checkpoint=str(t/'guarded_training/training/checkpoint_1200.pth'),
        initial_sha256=BASE_SHA,normalization=ref(t/'oct20_config.json'),baseline_plan=ref(t/'adopted_baseline/plan.json'),
        finetune=dict(updates=1200,lr=1e-5,weight_decay=1e-4,batch_size=16,seed=2026120401,precision='FP32',max_grad_norm=1.,parameters='all-nonvision',sampling='8-new-move+8-new-zero'),
        selection=dict(step=1200,mode='fixed-final',fallback=False),loss=dict(first=1.,sequence=.02,rf=.002,old_auxiliary_sources=[]),
        evaluation=dict(plan=ref(t/'validation14_20261203/evaluation_plan.json'),cycles=240,world_limit_um=12.5,
                        maximum_penetration_um=2.,tail_zero_cycles=200,approach_speed='deferred',raw_margin='diagnostic-only'))
    save('training_plan.json',plan);log('surface_training_plan_pinned',dict(status='passed',recipe=RECIPE,updates=1200,code_files=len(paths)))


if __name__=='__main__':main()
