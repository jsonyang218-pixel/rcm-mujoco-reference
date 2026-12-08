# Codex 续跑执行规划（5 目标快筛 + 20 目标终审版）

基于分支 [`experiment/overnight-c-fix-symlog-20261119`](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/tree/experiment/overnight-c-fix-symlog-20261119) 最新进度（[SUMMARY.md](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/overnight-c-fix-symlog-20261119/rcm_4090_deploy/github_reports/overnight_c_fix_symlog_081234/SUMMARY.md)）更新。**Task 1 与 Task 2 已完成**，本规划直接从 **Task 3** 接力，并引入“**固定 5 目标快筛 → 胜出后 20 目标终审**”以将单轮评估耗时压缩 4–5 倍。

## 已完成基线（直接复用，无需重跑）

- **Task 1（已完成，`PASS`）**：全量审计 `11,400` 帧欠插负 `dC` 标签中，**`11,029 / 11,400`（96.75%）** 确认为负初速经加速度限幅拖负（[contamination_audit.json](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/overnight-c-fix-symlog-20261119/rcm_4090_deploy/github_reports/overnight_c_fix_symlog_081234/task1/contamination_audit.json)）。
- **Task 2（已完成，新基线锁定）**：`C-only overlay` 清洗标签 + 8% 低比例经验回放（4,000 batches）将 20 目标闭环终值均值从 Frozen R0 的 `247.936 µm` 降至 **`53.950 µm`**（降幅 **78.2%**，20/20 全部改善，[task2_step4000/summary.json](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/overnight-c-fix-symlog-20261119/rcm_4090_deploy/github_reports/overnight_c_fix_symlog_081234/task2_step4000/summary.json)）。
- **续跑起点检查点**：`BEST_BASE_CKPT = outputs/overnight_c_fix_symlog_081234/task2_train/step_004000.pth`。

## 分层评估护栏（提速核心规则）

- **快筛协议（用于 Task 3 与 Task 4 中间筛选）**：
  - 固定 5 个代表性开发目标：**`E00, E02, E06, E08, E10`**（对应 seeds `42, 44, 48, 50, 52`，覆盖核心诊断目标与当前最差终值 E10 `86 µm`）。
  - 单目标步数：**`1,000` 步**（50 s，足以覆盖 650–680 步触底及 900 步后的稳态/振荡带）。
  - 对比脚本**必须按 `target_id` 子集配对**，避免触发与 20 目标基线索引数不一致的 `RuntimeError`。
- **终审协议（仅用于最终胜出候选）**：
  - 全量 **20 个开发目标（`E00–E19`，seeds `42–61`）× `1,600` 步**，完整输出 `summary.json`、`episodes.csv`、`error_curves_all.png`、`best_and_final_error.png` 与 `c_min_aligned.png`。
- **通用硬约束**：不覆盖原始数据与 `step_004000.pth`；不修改注意力机制主体；严禁 `dagger_repeat > 1`；任一门禁（如零更新等价验收）失败即止损并写明 `STATUS.md`。

## 续跑任务流水线（预计总耗时 ~2.5–3.5 小时）

| 顺序 | 任务名称 | 评估规模 | 预计耗时 | 核心目标 | 推进门禁 |
| :--- | :--- | :--- | :---: | :--- | :--- |
| **Task 3** | 闭环推理快筛（`I1` vs `I3`） | 5 目标 × 1,000 步 | ~30 min | 在 `step_004000.pth` 上实测 8 步 / 5 样本中位数闭环收益与耗时 | 锁定最优推理臂 `BEST_ARM` |
| **Task 4a** | OCT `symlog` FP32 残差分支训练与快筛 | 5 目标 × 1,000 步 | ~1.5 h | 打破 `~30 µm` 输入分辨率下界，压低波谷与终值 | **step 0 零更新误差 `< 1e-6`** 后开训 |
| **Task 4b** | 胜出候选全量终审 | 20 目标 × 1,600 步 | ~1.0 h | 对 Task 4a 快筛胜出 checkpoint 做正式 20 目标验收 | 仅当快筛明显优于 5 目标基线时触发 |
| **Task 5** | 4 帧真实几何历史窗口审计（可选） | 仅数据审计 | ~15 min | 按 5 帧连续上下文核算 D1/D2/D3 窗口留存率 | 输出窗口损失统计表，暂不训练 |

### Task 3：闭环推理快筛（`I1` vs `I3`）

- **配置**：以 `BEST_BASE_CKPT`（`step_004000.pth`）为评估对象，在固定 5 目标（`E00, E02, E06, E08, E10`、`1,000` 步）上运行：
  - `I0_5`（可选快速对齐基线，或直接按 `target_id` 读取 `task2_step4000` 中对应 5 目标的前 1,000 步/终值作为参照）；
  - `I1`：`flow_integration_steps=8, num_action_samples=1`（与 `I0` 共享初始噪声种子）；
  - `I3`：`flow_integration_steps=8, num_action_samples=5`（奇数样本中位数聚合）。
- **决策输出**：记录 5 目标配对 Final Mean/Median、轨迹最低值均值、A/B 帧间抖动、`encoder_settled` 命中数及 RTX 4090 单步推理中位/P90 耗时（须 `< 50 ms`）。若 `I1` 或 `I3` 相比 `I0` 有明确闭环收益且实时性达标，记为 `BEST_ARM`；否则维持 `BEST_ARM = I0`。
- **产出目录**：`github_reports/overnight_20261120_t3_infer_fast5/`。

### Task 4：单模型 + OCT `symlog` 独立 FP32 残差分支

- **代码实现要求（严格单变量）**：
  - 保留 [dit_rectified_flow.py](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/experience-replay-20261118/rcm_4090_deploy/lerobot_training/dit_rectified_flow.py) 原有线性输入、2 帧路径与 Cross-Attention token 数量（不新增 token）。
  - 仅新增 `oct_navigation_mm` 三维向量的对称对数特征：
    $$\operatorname{symlog}(e_{\mathrm{OCT}}; s) = \operatorname{sign}(e_{\mathrm{OCT}}) \cdot \ln\left(1 + \frac{|e_{\mathrm{OCT}}|}{s}\right),\quad s = 0.001\text{ mm}$$
  - 使用 `torch.amp.autocast(device_type="cuda", enabled=False)` 全程在 FP32 中计算 `oct_mm -> symlog`、归一化及残差 MLP，并用 `oct_valid` 掩码将无效帧残差置零。
  - 采用末层投影 $W_{\text{out}}$ 零初始化的残差形式 $c_{\text{new}} = c_{\text{old}} + W_{\text{out}} f_{\text{extra}}(\text{oct\_symlog})$，原地加到既有 2 个 `geometry_tokens` 与叠加 `timestep_embedding` 前的 `global_condition`。
- **强制门禁（零更新等价验收）**：加载 `BEST_BASE_CKPT` 后，在 step 0 用相同输入和相同 `torch.Generator` 初始噪声对比新旧模型 `sample()` 输出，要求最大绝对差 `< 1e-6`；未通过则立刻中止并记录原因。
- **训练与快筛（Task 4a）**：
  - 沿用 Task 2 同一套 `C-only overlay` 清洗数据 + **8% 低比例经验回放**，`4 × 1,000` batches（在 `2,000` 和 `4,000` batch 保存 checkpoint）。
  - 先在 **5 目标 × 1,000 步** 上用 `I0` 和 `BEST_ARM` 快筛 `step_002000` 与 `step_004000`，选出 5 目标终值均值最优的 checkpoint。
- **全量终审（Task 4b）**：
  - 仅当 Task 4a 最佳 checkpoint 在 5 目标上的终值均值或轨迹最低值明显优于 `BEST_BASE_CKPT` 时，对其跑满 **20 目标 × 1,600 步** 正式验收，并生成完整对比图（`error_curves_all.png`、`best_and_final_error.png`、`c_min_aligned.png`、`needle_tip_near_target.png`）。
- **产出目录**：`github_reports/overnight_20261120_t4_oct_symlog_fp32/`。

### Task 5（可选）：4 帧真实几何历史窗口契约审计

- 仅跑数据审计，不改模型：按 5 帧连续上下文（`t-4` 到 `t`）重跑 [dataset_contract.py](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/experience-replay-20261118/rcm_4090_deploy/lerobot_training/dataset_contract.py)，输出原集与 Plan-2（D1/D2/D3/D4 各自）的有效窗口损失率报告至 `github_reports/overnight_20261120_t5_hist4_audit/`。

## 验收清单

- [ ] **Task 3（5 目标快筛）**：`I1`/`I3` 相比 `I0` 的 5 目标终值变化、A/B 抖动降幅与单步耗时（`< 50 ms`）。
- [ ] **Task 4a 门禁与快筛**：step 0 零更新最大误差 `< 1e-6`；5 目标 `Min Mean` 能否突破 `~30 µm` 下探至个位数微米，或出现 `encoder_settled > 0`。
- [ ] **Task 4b 全量终审**：若触发 20 目标验收，对比 `53.950 µm` 基线的配对改善数与终值均值。
- [ ] **Task 5 审计**：D1/D2/D3 在 5 帧上下文下的留存率是否支持下一步上 4 帧真实几何历史。