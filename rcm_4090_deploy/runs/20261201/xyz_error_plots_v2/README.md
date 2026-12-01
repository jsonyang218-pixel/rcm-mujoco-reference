# XYZ 误差图

误差定义：e = (实际针尖世界坐标 − 目标世界坐标) × 1000，单位 μm。X/Y/Z 是世界坐标轴，不是 A/B/C 运动轴，也不是 OCT 观测误差。

`xyz_error_overview.png` 是最近已完成的 G00/G04/G06 两模型近场对照；`x_axis_error.png`、`y_axis_error.png`、`z_axis_error.png` 含完整过程和最后2秒逐点图；`g04_xyz_error_detail.png` 专门展示振荡。各图均有 SVG。

`full_start_20_xyz_errors.png` 单独展示历史 full_start 的20个回合，不与不同协议拼接。所有曲线保留原始采样点，无平滑/滤波；近场时间从分叉起点归零，原始步长50 ms。csv含每回合初始点及所有post点，统计末200拍仅取post点。

最新 terminal_braking_v3 因离线门禁失败未做闭环，故没有该模型的实际XYZ轨迹。教师轨迹没有冒充学习策略结果。此任务仅做既有数据可视化，不训练、不启动评估、不改原始实验。

来源、模型身份、种子、各轴末段RMSE/峰峰值和数值验收见 summary.json、verification.json。全部为仿真开发证据，坐标误差合格不代表物理接触或不穿膜。
