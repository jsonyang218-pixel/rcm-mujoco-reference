# 新近场策略标准起点开发集测试
{
  "planned": 2,
  "completed": 2,
  "strict20um_pass": 2,
  "strict20um_success_rate": 1.0,
  "endpoint_le20um_count": 2,
  "endpoint_le20um_rate": 1.0,
  "endpoint_mean_um_completed": 6.391443798291315,
  "endpoint_max_um_completed": 7.459476971325928,
  "last200_max_um_completed": 8.383529738461808,
  "scope": "All planned jobs stay in denominator; incomplete jobs are not success; means explicitly completed-only"
}

|目标|种子|状态|终点µm|末200最大µm|20µm保持通过|首次到达周期|末尾持续周期|
|---|---|---|---|---|---|---|---|
|G02|1926112701|completed|5.323410625256702|7.06267124278732|True|660|941|
|G02|1926112702|completed|7.459476971325928|8.383529738461808|True|1272|322|

Previously inspected development targets: 10 targets x 2 seeds; not independent blind testing. 50ms trajectory alone does not prove continuous retinal safety.

详见 existing_target_usage.json、target_provenance.json、frozen_plan.json、experiment_card.json、tasks/*/cycles.jsonl 及 sensors/*.npz。
