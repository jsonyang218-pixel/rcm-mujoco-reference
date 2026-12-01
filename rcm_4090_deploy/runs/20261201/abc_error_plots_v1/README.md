# ABC 目标状态误差图

沿用 XYZ 图的同一组6条近场对照轨迹和20条历史完整起点轨迹。误差是实际任务状态减冻结目标状态，A/B 单位为度，C 单位为微米。任务坐标与日志 state_deg_deg_mm 相同，目标来自 frozen_plan.json 的 goal_state_si，按 rad→deg、m→mm/μm 转换。不是每拍电机指令跟踪误差，不将ABC混合单位取范数，也不把角度直接当微米。

A/B恒定偏差不代表停稳失败，也不代表该轴误差为零。目标状态分支沿用冻结计划，未重做逆解。全部逐点无平滑，近场横轴从分叉起点归零。末200拍统计仅含post点；CSV另含初始点。

最新 terminal_braking_v3 未通过离线门，未生成其新模型闭环数据。此处没有启动训练、仿真或新评估；仅CPU处理既有轨迹。历史XYZ判定只作原有标签，未新增ABC成功阈值。所有图为仿真开发证据。

abc_error_overview.png 为总览；a_axis_error.png、b_axis_error.png、c_axis_error.png 含完整及末段放大；g04_abc_error_detail.png 为重点振荡图；full_start_20_abc_errors.png 为20回合历史图。均附SVG，原数据与指标见CSV和summary.json。
