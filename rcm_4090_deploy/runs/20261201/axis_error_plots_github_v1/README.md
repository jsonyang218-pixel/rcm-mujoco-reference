# XYZ / ABC 误差图发布记录

本次上传原始绘图产物，未重新执行训练、推理或仿真。

- XYZ：`../xyz_error_plots_v2/`，包含三轴各图、总览、G04末段和历史20回合图。
- ABC：`../abc_error_plots_v1/`，包含三轴各图、总览、G04末段和历史20回合图。
- 每组包含6张正式PNG、对应SVG、预览拼图、绘图脚本、33466行CSV、指标和校验记录。
- 近场对照为policy_braking_host_v2的G00/G04/G06、seed1926112701，两模型共6回合。另20回合来自历史full_start，两个协议分别呈现。
- XYZ误差为针尖世界坐标减目标，单位微米；ABC误差为实际任务状态减冻结目标，A/B度、C微米。不是每拍电机指令跟踪误差。
- 最新terminal_braking_v3离线门未通过，没有其新模型闭环轨迹。不得将旧候选曲线作为v3结果。
- 完整部署日志按字节截止冻结为TEST_LOG.md；来源、校验与模型身份见publication_verification.json及各组summary.json。frozen_target_plan.json保留原始目标计划字节；历史目标的早期命名不代表现在仍是盲测。
- 仅使用CPU做文件与数值校验；模型权重、原始传感器和大轨迹继续保留本地。图为仿真开发证据。
