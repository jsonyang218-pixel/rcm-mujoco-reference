# 2026-12-08 最新状态：双模型20目标评估

本次使用原远距离模型与12月4日表面近目标模型。有效OCT观测距离≤100 µm时单向切换；20 µm指近目标模型的OCT归一化尺度。20个开发目标均完成1600周期（每周期50 ms），没有新增训练或默认模型替换。

| 指标 | 结果 |
|---|---:|
| 平均终点三维误差 | 3.170 µm |
| 中位数 | 2.969 µm |
| 最大终点三维误差 | 4.872 µm |
| 末200周期XYZ/ABC全部停止运动 | 20/20 |
| 全部表面门槛通过 | 14/20 |
| 原≤0.35 µm严格成功标准 | 0/20 |

6例仅全程C反转次数超过4，主要发生于远距离阶段，不能解释为末段仍在振荡。E00/E02曾用于训练，此次为开发验证，不能声称独立盲测或相对历史模型的配对提升。

## 误差图

![20目标误差总览](experiments/runs/20261208/dual_oct20_error_plots_v1/error_overview_20.png)

- [20目标收敛曲线](experiments/runs/20261208/dual_oct20_error_plots_v1/convergence_20.png)
- [XYZ分轴误差](experiments/runs/20261208/dual_oct20_error_plots_v1/xyz_error_timeseries_20.png)
- [ABC分轴误差](experiments/runs/20261208/dual_oct20_error_plots_v1/abc_error_timeseries_20.png)
- [最后200周期残余误差](experiments/runs/20261208/dual_oct20_error_plots_v1/terminal_xyz_abc_20.png)
- [32000个实际周期CSV](experiments/runs/20261208/dual_oct20_error_plots_v1/error_samples_20.csv)

各图提供同名PDF。XYZ、C为µm，A/B为°；ABC是相对固定目标状态的误差。轨迹未平滑或插值。

## 结果与追溯

- [当前状态](current_state.json)、[完整评估报告](experiments/runs/20261208/dual_oct20_dev20_v1/RESULTS.md)
- [评估配置](experiments/runs/20261208/dual_oct20_dev20_v1/experiment_card.json)、[汇总](experiments/runs/20261208/dual_oct20_dev20_v1/summary.json)、[独立完成审计](experiments/runs/20261208/dual_oct20_dev20_v1/completion_audit.json)
- [项目测试日志截止副本](TEST_LOG.md)、[当前源码快照](source_snapshot/)、[原始文件来源及SHA256](capture_inventory.json)
- [已中止并被双模型评估取代的单模型运行](experiments/runs/20261208/surface_dev20_v1/superseded_receipt.json)，不计入本次20目标结果。

完整源码及本次结果均保留原始字节。权重、NPY/NPZ、虚拟环境和缓存留在本地；权重身份和路径在评估配置中。源码绝对路径未改写，因此这是可追溯归档，并非脱离原环境即可直接运行的部署包。历史状态保留在同分支12月7日及之前的提交。本结果仅验证软件仿真行为。
