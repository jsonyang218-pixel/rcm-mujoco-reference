# 2026-12-07 最新状态归档

本次归档对应12月4日完成的表面目标模型训练及评测。保留源码、配置、报告、测试记录、误差图与轻量执行证据的原始字节；未重新运行实验。

| 评测 | 通过 | 平均三维误差 | 最大三维误差 |
|---|---:|---:|---:|
| E41固定14起点 | 14/14 | 2.549 µm | 3.225 µm |
| G00/G04/G06各3初态 | 8/9 | 3.060 µm | 4.947 µm |

训练固定1200次更新，12290个新监督窗口，OCT归一化20 µm。表面模型未替换当前默认20 µm模型。G06起点0仍在相邻C手柄目标11/12间切换，末200周期持续运动、反转159次；教师及零指令续跑仅是诊断，没有替代模型失败结果。

本轮表面任务允许几何穿入≤2 µm，实际最大1.312 µm；与旧零outside口径不同，不能直接比较成功率。G为已使用的开发位置，非独立盲测。速度门槛延期，未验证接触力或防穿刺。

## 阅读入口

- [当前状态及指标](current_state.json)
- [固定14点结果](experiments/runs/20261204/surface_training/RESULTS.md)
- [9例泛化及G06诊断](experiments/runs/20261204/surface_training/GENERALIZATION_RESULTS.md)
- [原始最终验证](experiments/runs/20261204/surface_training/FINAL_VERIFICATION.json)：独立重放138000子步，2014原文件未变。
- [本轮使用方法及判据](experiments/runs/20261204/surface_training/README.md)
- [当前默认模型的既有14点验证](experiments/runs/20261202/terminal_stability_repair/precision_oct20/validation14_20261203/RESULTS.md)
- [部署源码快照](source_snapshot/)及[项目测试日志截止副本](TEST_LOG.md)
- [权重标识](model_identities.json)、[来源清单](capture_inventory.json)、[文件校验清单](manifest.json)。

源码快照供审阅和追溯，原脚本中的绝对路径及runs路径保留；该归档不是可独立运行的完整环境。权重、原始数组、图像数据、视频和第三方依赖保留本地，图中仿真结果不能代表硬件或临床精度。归档中的旧pipeline_status可能早于泛化，最终进展应以current_state和GENERALIZATION_RESULTS为准。

校验命令：`python3 -B verify_snapshot.py --snapshot-dir .`。仅检查归档完整性、语法和JSON格式，不运行训练或评测。
