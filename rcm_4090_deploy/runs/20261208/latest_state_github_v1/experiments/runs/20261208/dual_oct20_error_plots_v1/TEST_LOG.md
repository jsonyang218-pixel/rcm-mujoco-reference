

### 2026-12-08T18:28:38+08:00 — dual_oct20_error_plots_v1：20目标误差图生成与验收通过

- 数据源：`runs/20261208/dual_oct20_dev20_v1`，固定E00–E19开发目标，各1600周期，共32000实际采样；复用已完成评估，无新训练、推理或仿真。
- 模型：远距离 `outputs/homog_label_fix_20261124_v5/homog_label_fix_20261124_v5_phase1_A/step_004000.pth`（SHA256 `6cc389df3786f1f34c43cf65d6dc17fe910ab342fae8d84c8e37cea6a7db6c11`）；近目标 `runs/20261204/surface_training/guarded_training/checkpoint_1200.pth`（SHA256 `97d2dff34f4baa2b6c5ef64eeb087084263f4546bba85883ef0e0ec4cc930394`）。
- 命令（部署目录执行）：`MPLBACKEND=Agg MPLCONFIGDIR=/home/him1/mujoco_bc/rcm_4090_deploy/runs/20261208/dual_oct20_error_plots_v1/cache .venv/bin/python -B runs/20261208/dual_oct20_error_plots_v1/generate_plots.py --source-dir runs/20261208/dual_oct20_dev20_v1 --output-dir runs/20261208/dual_oct20_error_plots_v1`。小规模NumPy/Matplotlib绘图使用CPU。
- 产物：总览、20目标收敛曲线、XYZ误差、ABC误差、末200周期误差，共5组PNG/PDF；原始周期CSV、生成脚本、说明、数值校验摘要及文件哈希清单。XYZ/C单位µm，A/B单位°；ABC为相对固定目标状态的误差。无平滑或插值。
- 验收：生成退出码0；全部源文件哈希保持一致，20×1600周期及CSV行数吻合，XYZ/ABC终点及逐周期数值、时间轴与切换记录校验通过；五张图已目视检查，单位/标题/图例/布局清晰。`artifact_manifest.json`记录产物SHA256。
- 结果语义：平均终点三维误差3.169764µm、最大4.872083µm；末200周期20/20停稳；表面全门槛14/20，6例仅全程C反转门槛失败；原≤0.35µm严格标准0/20。未作配对提升声明。仅软件仿真开发评估。
- 输出：`runs/20261208/dual_oct20_error_plots_v1/`；数值证据 `summary.json`，验收与产物证据 `artifact_manifest.json`。
