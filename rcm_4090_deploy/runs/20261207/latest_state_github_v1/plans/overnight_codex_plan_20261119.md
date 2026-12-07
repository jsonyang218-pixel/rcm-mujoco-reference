# 夜间 Codex 自主执行规划（问题确诊 + 闭环修复）

基于 [`26981e4`](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/commit/26981e4312503546b7e45915f15ccb1b8143afda)（[c_retraction/README.md](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/26981e4312503546b7e45915f15ccb1b8143afda/rcm_4090_deploy/github_reports/model_status_20261119_state_attention_plan2_natural/c_retraction/README.md)）的最新证据制定，适合在 RTX 4090 上由 Codex 夜间连续自主执行（预计总耗时 5–7 小时）。

## 现状与核心待验证假设

`26981e4` 已排除了 RGB-D 感知误差、A/B 耦合、Plan-2 引入以及采样随机噪声，锁定了两个待解瓶颈：
1. **C 轴确定性欠插回撤（首要排查）**：在 [teacher_acceleration.png](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/26981e4312503546b7e45915f15ccb1b8143afda/rcm_4090_deploy/github_reports/model_status_20261119_state_attention_plan2_natural/c_retraction/teacher_acceleration.png) 中，置零 `previous_velocity` 后教师负 `dC` 从 `150/240` 降至 `0/240`；而 [label_audit.json](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/26981e4312503546b7e45915f15ccb1b8143afda/rcm_4090_deploy/github_reports/model_status_20261119_state_attention_plan2_natural/c_retraction/labels/label_audit.json) 显示，近目标（`OCT < 200 µm`）且 C 欠插时，原集教师子集有 **`25.7%`（`2,058/8,022`）**、Plan-2 D1/D2/D4 有 **`13.4%–14.3%`** 的标签为 `dC < 0`，纯专家 `beta=1.0` 的 D3 为 **`0/1,028 (0%)`**。高度怀疑采集时的学生负速度通过教师加速度限幅污染了监督标签，形成“负速度 → 负标签 → 持续退针”正反馈环。
2. **近目标 `~20 µm` 精度底与 A/B 轴抖动**：即使切断 C 轴回撤，仍需验证闭环 `I1/I3` 推理降抖与 **OCT `symlog` + FP32 独立残差分支**能否将误差压向 `< 0.35 µm` 并触发连续 3 帧 `encoder_settled`。

## Codex 自主执行全局护栏（硬约束）

- **不覆盖原始资产**：所有清洗数据集、checkpoint、报告均写入带时间戳的新目录，绝不覆盖冻结的 `v1`、`R0` 或原始 `data/plan2_plus_original_train_224_20261119`。
- **单变量与禁止过采样**：不修改注意力机制主体；严禁使用 `dagger_repeat=10` 等高倍重复；Plan-2 + 纠偏样本总采样占比固定控制在 **`6.6%–10%`** 区间。
- **统一评估基准**：所有闭环评估一律跑满全部 **20 个开发目标（`E00–E19`，base seed `42`，1,600 步）**，自动生成 `summary.json`、`episodes.csv`、`error_curves_all.png`、`best_and_final_error.png` 及 E08/E00/E02/E06 的 `c_retraction` 诊断图。
- **失败即止损记录**：任一门禁（数据审计、零更新等价校验、NaN/越界检查）未通过时，立刻停止该子任务并把失败详情写入对应报告目录的 `STATUS.md`，不跳过门禁强训。

## 夜间任务流水线（按顺序执行）

| 顺序 | 任务名称 | 预计耗时 | 核心目的 | 进入下一阶段的门禁 |
| :--- | :--- | :---: | :--- | :--- |
| **Task 1** | 负速度标签污染全量审计 | ~25 min | 证实 `2,058 + 9,342` 帧欠插负 `dC` 标签是否由加速度限幅拖负 | 量化拖负占比并输出 `contamination_audit.json` |
| **Task 2** | 清洗标签 + 低比例经验回放微调 | ~1.5 h | 切断 C 轴负速度正反馈，验证能否消除欠插持续回撤 | 20 目标闭环评估 + E08/E00/E02 回撤对比 |
| **Task 3** | 闭环推理对照（`I0` vs `I1` vs `I3`） | ~45 min | 在闭环上实测 8 步 / 5 样本中位数对 A/B 抖动与终值的净收益 | 记录终值、抖动、`encoder_settled` 与单步耗时 |
| **Task 4** | OCT `symlog` + FP32 独立残差分支 | ~2.0 h | 打破 `< 200 µm` 输入分辨率下界，压低波谷最低点 | **强制通过 step 0 零更新等价验收**后开训 |
| **Task 5** | 4 帧真实几何历史窗口审计（可选） | ~20 min | 仅跑 5 帧上下文契约审计，为次日是否上 4 帧历史提供数据依据 | 输出 D1/D2/D3 窗口损失表（时间充裕再训） |

### Task 1：负速度标签污染全量审计（确诊根因）

- **目标**：对 `data/plan2_plus_original_train_224_20261119` 中全部 `OCT < 200 µm`、已知 C 欠插且 `dC < 0` 的样本（原集教师 `2,058` 帧 + Plan-2 `9,342` 帧），复算两项对照标签：
  1. 限加速度前的教师几何期望 C 指令（`pre_accel_dC`）；
  2. 将 `previous_velocity` 置零后的单步教师 C 指令（`zero_vel_dC`）。
- **产出**：`github_reports/overnight_20261119_t1_label_contamination/`（含 `contamination_audit.json`、`contamination_audit.md`、按数据集分桶统计表）。
- **分支决策规则**：
  - 若 `>= 60%` 的欠插负 `dC` 样本满足 `pre_accel_dC > 0` 且 `zero_vel_dC >= 0` → **确诊“负速度惯性污染”**，立即执行 Task 2；
  - 若 `< 60%` → 自动抽样 20 帧异常样本记录其 `state / target / oct / velocity / action` 写入报告，跳过 Task 2，直接以 `R0`（`step_004000.pth`）作为基线进入 Task 3 和 Task 4。

### Task 2：清洗污染标签 + 低比例经验回放训练（治 C 轴回撤）

- **数据清洗（最小侵入）**：基于 Task 1 确诊列表，仅对同时满足 `OCT < 200 µm`、`C < C_target`、`原标签 dC < 0` 且 `zero_vel_dC >= 0` 的教师/纠偏帧，将动作标签中的 `dC` 替换为 `zero_vel_dC`（或限幅后的正向期望增量），保留 `A/B` 标签与 `executed_action` 不变，写入独立索引/标签覆盖文件，并重跑 `valid_window_indices` 校验。
- **训练配置**：
  - 起点：`state_attention_v1` 冻结 checkpoint（保持架构、归一化统计量和 Flow-Matching 损失不变）；
  - 采样：使用 [EXPERIENCE_REPLAY_EXPERIMENT.md](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/experience-replay-20261118/rcm_4090_deploy/docs/EXPERIENCE_REPLAY_EXPERIMENT.md) 的受控经验回放管线，`dagger_repeat=1`，**显式将纠偏 + Plan-2 总采样占比控制在 `8%`**（原始完整轨迹占 `92%`），更新步数沿用 `4 × 1,000` 步（每 1,000 步存一次 checkpoint，避免只看最后 epoch）。
- **评估与验收**：对 `step_002000` 与 `step_004000` 分别跑满 20 目标闭环评估，并在 E08/E00/E02 上输出 `c_min_aligned.png`，重点对比最低点后 80 步 C 回撤量是否显著低于 `R0`（`119 / 71 µm`）与 `Plan 2 natural`（`414 / 475 µm`）。
- **产出**：`github_reports/overnight_20261119_t2_clean_replay/`；选出 20 目标终值均值最优的 checkpoint 记为 `BEST_BASE_CKPT`（若均不如 `R0`，则回退令 `BEST_BASE_CKPT = R0 step_004000.pth`）。

### Task 3：闭环推理消融（`I0` vs `I1` vs `I3`）

- **配置**：在 `BEST_BASE_CKPT` 上跑 3 组完整 20 目标闭环评估（沿用奇数样本原则，避免 PyTorch 偶数 `median` 偏置）：
  - `I0`：`flow_integration_steps=4, num_action_samples=1`（默认基线）；
  - `I1`：`flow_integration_steps=8, num_action_samples=1`（同 `I0` 初始噪声种子对齐）；
  - `I3`：`flow_integration_steps=8, num_action_samples=5`（5 样本中位数聚合）。
- **产出**：`github_reports/overnight_20261119_t3_closed_loop_infer/`（对比表含 20 目标 Final Mean/Median/Min、`< 200 µm` A/B 帧间抖动、`encoder_settled` 命中数及 RTX 4090 单步推理中位/P90 耗时）。

### Task 4：单模型 + OCT `symlog` 独立 FP32 残差分支（打穿 `~20 µm` 下界）

- **代码实现要求（严格单变量）**：
  - 保留 [dit_rectified_flow.py](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/experience-replay-20261118/rcm_4090_deploy/lerobot_training/dit_rectified_flow.py) 原有全部线性输入特征、2 帧路径与 Cross-Attention token 数量（不新增 token）。
  - 仅新增 `oct_navigation_mm` 三维向量的对称对数特征：
    $$\operatorname{symlog}(e_{\mathrm{OCT}}; s) = \operatorname{sign}(e_{\mathrm{OCT}}) \cdot \ln\left(1 + \frac{|e_{\mathrm{OCT}}|}{s}\right),\quad s = 0.001\text{ mm}$$
  - 使用 `torch.amp.autocast(device_type="cuda", enabled=False)` 全程在 FP32 中计算 `oct_mm -> symlog` 及其归一化与残差 MLP，并用 `oct_valid` 掩码清零无效帧输出。
  - 通过末层投影 $W_{\text{out}}$ 零初始化的残差形式 $c_{\text{new}} = c_{\text{old}} + W_{\text{out}} f_{\text{extra}}(\text{oct\_symlog})$，分别原地加到既有 2 个 `geometry_tokens` 与叠加 `timestep_embedding` 前的 `global_condition`。
- **强制门禁（零更新等价验收）**：加载 `BEST_BASE_CKPT` 后，在 step 0 用相同输入和相同 `torch.Generator` 初始噪声对比新旧模型 `sample()` 输出，要求最大绝对差 `< 1e-6`；未通过则停止训练并报错记录。
- **训练与评估**：通过门禁后，沿用 Task 2 的低比例经验回放配置（`8%` 清洗后新数据 + `92%` 原始数据，`4 × 1,000` 步）微调；跑满 20 目标闭环评估（同时用 `I0` 和 Task 3 最优推理配置评估）并生成 `c_min_aligned.png` 与 `best_and_final_error.png`。
- **产出**：`github_reports/overnight_20261119_t4_oct_symlog_fp32/`。

### Task 5（可选，若前四项提前完成）：4 帧真实几何历史窗口审计

- 仅执行数据审计脚本，不改模型：按 5 帧连续上下文（`t-4` 到 `t`）重跑 [dataset_contract.py](https://github.com/jsonyang218-pixel/rcm-mujoco-reference/blob/experiment/experience-replay-20261118/rcm_4090_deploy/lerobot_training/dataset_contract.py)，输出原集与 Plan-2（D1/D2/D3/D4 各自）的有效窗口损失率报告至 `github_reports/overnight_20261119_t5_hist4_audit/`，供次日决定是否启动 4 帧真实几何历史训练。

## 最终提交与明早验收清单

所有已完成的报告、JSON、CSV 与 PNG 图表统一汇总提交至新实验分支（例如 `experiment/overnight-c-fix-symlog-20261119`），并生成根目录汇总 `github_reports/overnight_20261119_SUMMARY.md`。明早直接核对以下 5 项即可定结论：

- [ ] **Task 1 拖负占比**：欠插负 `dC` 标签中由负 `previous_velocity` 拖负的比例是否 `>= 60%`（确认根因）。
- [ ] **Task 2 C 轴回撤量**：E08/E00 最低点后 80 步 C 回撤量是否从 `414/475 µm`（与 R0 的 `119/71 µm`）明显收敛。
- [ ] **Task 3 闭环推理收益**：`I1`/`I3` 相比 `I0` 的闭环终值均值变化与单步耗时（是否稳在 `< 20 ms`）。
- [ ] **Task 4 精度底突破**：零更新校验是否 `< 1e-6`；20 目标 `Min Mean` 能否首次突破 `~20 µm` 下探至个位数微米，以及 `encoder_settled` 是否出现 `> 0`。
- [ ] **Task 5 窗口损失率**：D1/D2/D3 在 5 帧连续上下文下的留存率是否支持次日直接上 4 帧真实历史。
