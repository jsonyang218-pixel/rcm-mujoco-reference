# `yanke_4090` Codex 执行指令：`policy_terminal_braking_v4`（阶段 0 + 阶段 1 最小化验证）

> **启动前确认**：在 `yanke_4090` 上启动 Codex 时，工作目录设为 `/home/him1/mujoco_bc/rcm_4090_deploy`，确保开启宿主 GPU 权限（可访问 `/dev/nvidia*`，支持 `MUJOCO_GL=egl`），不要在屏蔽 GPU 的纯 CPU 沙箱中运行。本地 `runs/20261201/policy_terminal_braking_v4/code/` 的旧草稿写于 P0 修正之前，**请勿直接复用或上传**。

请在 `/home/him1/mujoco_bc/rcm_4090_deploy` 下使用本机 RTX 4090 GPU（`.venv/bin/python`，`CUDA_VISIBLE_DEVICES=0`，`MUJOCO_GL=egl`，`RCM_DRIVER_VARIANT=g10`）端到端实现并执行 `runs/20261201/policy_terminal_braking_v4/`（仅执行**阶段 0：一维代理预筛**与**阶段 1：冻结接口纯 A 方案最小验证**），不要只输出计划或停留在预检阶段。

## 一、硬性红线与实验契约

1. **严禁改动任何既有冻结文件**：`runs/20261201/policy_terminal_braking_v3/experiment_card.json` 中登记的 178 个 `source_identities`（含 `scripts/research/terminal_braking_*.py`、冻结评测器与 `model.py`）及所有历史权重、日志必须保持 SHA256 完全不变。本轮全部代码、缓存、模型与结果写入新建隔离目录 `runs/20261201/policy_terminal_braking_v4/`。
2. **严格遵守冻结评测接口（本轮只做 A 方案）**：
   - 严禁修改网络结构（不得新增 `local_oct_mlp`、不得开启 `oct_symlog_enabled` 或 `use_local_oct_branch`），确保冻结评测器 `checkpoint_load(..., strict=True)` 无报错加载。
   - 严禁修改 `install()` 锁定的 `INPUT_SCALES`（`oct=0.05 mm`、`velocity=0.1`、`previous=0.005`），严禁在运行时对 `vel_C` 做平滑或修改 `previous_action` 的连续回灌契约（运行时回灌的 `previous_action` 为裁剪后、G10 取整前的连续 `accepted`，`vel` 来自量化后的 G10 状态）。
   - 严禁任何运行时作弊：推理期不得调用几何控制器或离线教师，不得对 C 轴置零/限幅/死区截断，不得外部 hold 或冻结仿真；任何 `safety_scale != 1.0` 直接判为门禁不通过。
3. **资源门禁与缓存复用**：
   - 每个 GPU 阶段前先只读检查 `/home/him1/ccfa_state_prior_rcm_20261128/reproctl status --json`（无 `running` 或 `pending+ready` 任务且磁盘余量充足）和 `nvidia-smi`（显存占用 `< 4096 MiB` 且无其他 compute app）；进程使用 `nice -n 10` 及 `OMP/OPENBLAS/MKL_NUM_THREADS=1`。若资源占用则记录 `resource_deferred` 并停止，绝不向其他进程发信号。
   - 初始化时将 `runs/20261201/policy_terminal_braking_v3/cache/torch/hub/checkpoints/resnet18-f37072fd.pth` 复制到本实验 `cache/torch/hub/checkpoints/`，并设置 `XDG_CACHE_HOME` 指向本实验 `cache`。
4. **目标隔离与证据边界**：
   - `G00..G19` 仅用于闭环评估，绝不用于 on-policy 采集、缩放统计或训练。
   - on-policy 采集与重标注仅使用 `E40`（训练）与 `E42`（整目标/整轨迹隔离诊断）；盲测必须使用从未在 `G00..G19` 与 `E40/E42` 中出现过的全新靶点。在实验卡中如实记录热启动权重此前见过 `E40/E42`，不宣称 `G` 集为独立盲测。
   - 报告中严格区分“2 ms 椭球表面代理零越界”与“真实物理眼底膜接触/不穿膜尚未证实”。
5. **双写日志与逐字节回读**：每个阶段完成或失败后立即原子追加到项目根 `TEST_LOG.md` 与本目录 `TEST_LOG.md`，记录偏移量与 SHA256 并独立重开逐字节读回校验；失败时保留失败 JSON 与堆栈，不盲目覆盖重跑。

## 二、阶段 0：一维 C 轴代理闭环预筛（先验证代理可信度）

在 `runs/20261201/policy_terminal_braking_v4/stage0_surrogate/` 下实现轻量级一维 C 轴代理环，仅更新 C 轴状态，固定终端图像帧与 A/B 状态：

1. **物理与双口径对齐**：
   - G10 手柄步长 $h = 1.17513\text{ μm}$，四舍五入归零死区 `< 0.5876 μm`；
   - 一阶滞后：控制周期 $T_s = 50\text{ ms}$，时间常数 $\tau = 40\text{ ms}$（$\alpha = 1 - e^{-50/40} \approx 0.7135$）；
   - 输入回灌严格对齐真实闭环：`prevC` 回灌策略原始连续输出（取整前 `accepted`），`velC` 由经 G10 量化与一阶滞后后的实际 C 状态做 50 ms 有限差分计算。
2. **基线复现检验**：
   - 加载热启动权重 `runs/20261128/xz_oscillation_v5/surface_train_surface_data/checkpoint.pth`（SHA256 `a4a4cab9396b48efef6760109703538583c40a1dff8e373ba3a3243b805b2852`）；
   - 分别从 `G04`、`G08`、`G09_s2` 的终端快照状态出发运行 200 拍，核验是否复现 10 Hz（周期 2 拍）`k=1..4` 手柄极限环（对应峰峰值约 `0.65 / 1.30 / 1.96 / 2.61 μm`）。
   - 记录复现结果至 `stage0_surrogate/surrogate_validation.json`。若代理无法复现极限环，先定位输入口径差异并修正后再进阶段 1。

## 三、阶段 1：纯 A 方案（冻结接口 + 目标锚定分层 + On-Policy DAgger）

### 1. 离线目标锚定三段教师 + 编码器死区规范化（仅训练期离线使用）

基于 `runs/20261128/xz_oscillation_v5/surface_teacher_offline.py`（安全锚点 `oct_z = +8.0 μm`，`oct_z = 0` 为椭球代理表面），封装新离线重标注教师，以相对于安全目标点的偏移 $d = \text{oct}_z - 8.0\text{ μm}$ 分三段打标：

| 区间定义 | 对应 `oct_z` 范围 | 离线重标注规则 |
| :--- | :--- | :--- |
| **死区止动带**（`\|d\| <= 2.5 μm`） | `5.5 ~ 10.5 μm` | 先用 G10 `motor.preview` 验证 `[0, 0, 0]` 的 25 子步轨迹及渐近位姿均无代理外侧采样、3D 误差 `<= 14.5 μm`、侧向残差 `<= 6.0 μm`；通过则无论微速度正负，整段 16 步动作块一律标为 `[0, 0, 0]` |
| **单向阻尼趋近带**（`2.5 < d <= 12.0 μm`） | `10.5 ~ 20.0 μm` | 严格单向趋近，保证 `act_C >= 0` 且随 $d$ 单调衰减；即使当前 `vel_C > 0` 也绝不反向回抽 |
| **近表面回撤带**（`d < -2.5 μm`） | `< 5.5 μm` | 允许安全回撤（`act_C < 0`），防止在 `G04` 类斜面靶上逼近 `oct_z <= 2 μm` 越过代理表面 |

**编码器死区规范化（消除亚量化 A/B 伪标签泄露）**：
- 对离线教师输出的动作（含首步与 16 步滚动序列中的后续 15 步，避免从 `0.02 * sequence` 项泄露），按轴子集优先级 `[(0,1,2), (0,1), (0,2), (1,2), (0,), (1,), (2,)]` 测试将对应轴置 `0.0`；
- 若置零后 G10 预览的 `handles_ABCE`、`quantized_target_robot_ABCE`、`actual_after_robot_ABCE` 及 25 子步轨迹与原动作完全一致，则强制规范化为 `0.0`。

### 2. On-Policy DAgger 采集与连续 `prevC` 覆盖（仅用 `E40` / `E42`）

- 用当前策略 `a4a4cab9` 在 `E40`（训练）和 `E42`（隔离诊断）上执行真实闭环 rollout（EGL `StrictRGBDSensor` + 连续 `prevC` 回灌 + 量化 `velC`），覆盖：
  - **四象限对称 AB 初始偏置**：可执行偏置 `[±0.018°, ±0.009°]` 与死区内偏置 `[±0.005°, ∓0.005°]`（杜绝单一 AB 偏置）；
  - **多组 C 轴初始偏置**：覆盖远/中距逼近（`-95 μm`、`-35 μm`）以及终端极限环高发区（`-16 μm` 至 `-6 μm`）。
- 显式核验采集到的 on-policy 窗口分布，确保同时包含：
  1. 策略自发产生的 10 Hz 极限环状态（连续 `prevC` + 量化反向 `velC`）；
  2. 真实停稳边缘态（`prevC ∈ (0.05, 0.588) μm` 且 `velC = 0`）；
  3. 正负 `oct_y` 象限对称覆盖。
- 用上述“目标锚定三段教师 + 死区规范化”对采集到的 on-policy 状态离线重标注 16 步动作块，保存统计报告（含 `prevC` 连续值占比、各区间样本数、死区规范化比例）。

### 3. 同初始化、同预算双臂微调（保持冻结接口）

- **共同初始化**：`runs/20261128/xz_oscillation_v5/surface_train_surface_data/checkpoint.pth`（`a4a4cab9...`）。
- **共同超参**：FP32，AdamW `lr=1e-5, weight_decay=1e-4, grad_clip=1.0`，`seed=2026120104`，`600` updates，`batch=12`，损失 `first + 0.02*sequence + 0.002*RF`，冻结 `vision.*` 与 `INPUT_SCALES`。
- **`original` 对照臂**：12 槽沿用 `OLD`（`runs/20261127/dit_quantization_recovery_v3/relative_windows.pt`）仅过滤 `E40` 的 `dp.draw(..., size=12, repair=True)`。
- **`targeted` 实验臂（6 槽无冲突旧恢复 + 6 槽 On-Policy 重标注）**：
  - 前 6 槽取自 `OLD` 的 `E40`：`2 × stalled_recovery` + `2 × recovery`（完整保留 8 象限侧向恢复）+ `2 × retention (仅保留 oct_z > 18.0 μm)`（彻底剔除 `<= 18 μm` 的 `0 μm` 表面目标冲突样本与 `new_hold`）；
  - 后 6 槽取自本轮 `E40` on-policy 重标注窗口：覆盖死区止动带（含连续 `prevC ∈ (0, 0.588) μm` 稳态与微速阻尼态）、单向趋近带（`2.5 < d <= 12 μm`）及近表面回撤带（`d < -2.5 μm`）。

### 4. 评测顺序与硬性验收线（以代理预筛 + 冻结评测器闭环为核心）

离线 E42 分轴 MSE 仅记录作诊断参考，不作为阻断训练后闭环评测的唯一判据。训练完成后按以下顺序评测：

1. **一维代理快速预筛**：将 `original` 与 `targeted` 权重放入阶段 0 一维代理环，检查 `G04 / G08 / G09_s2` 快照的 10 Hz 极限环是否被消除。
2. **冻结评测器闭环评测**（零修改加载 `strict=True`，`safety_scaled_cycles == 0`）：
   - **近场匹配 6 回合**：在 `G00 / G04 / G06`（seed `1926112701`，各 240 拍）上配对运行 `original` 与 `targeted`，同口径对比历史 `high_speed_candidate`；
   - **震荡 `full_start` 3 回合**：从 `[0, 0, 0]` 跑完整 1600 拍（远场 DiT → `OCT <= 100 μm` → 近场 DiT），选取历史存在 C 轴震荡的 3 个回合（例如 `G04_s1926112701`、`G08_s1926112701`、`G09_s1926112702`）做配对对照；
   - **全新盲测靶点**：新建 3 个未出现在 `G00..G19` 与 `E40/E42` 中的独立几何分离靶点，运行标准 `full_start` 闭环验收。
3. **硬性验收标准（须同时满足）**：
   - **A/B 轴零回退**：所有验收回合末 200 拍 A、B 轴峰峰值严格保持 **`0.000°`**；
   - **代理安全**：2 ms 椭球表面代理外侧采样数 **`== 0`**，且 `safety_scaled_cycles == 0`；
   - **定位精度**：末 200 拍最大 3D 真值误差 **`<= 20 μm`**；
   - **C 轴止震**：近场与 `full_start` 中 C 轴震荡回合数及反向次数相对基线（历史 `16/19` 震荡、`G04` `199` 次反向）显著下降，且 `G00/G06` 静态输出远离 `0.588 μm` 死区边缘。

## 四、产出交付与阶段 2 触发条件

完成后在 `runs/20261201/policy_terminal_braking_v4/result.md` 输出完整汇总，包含：
1. 阶段 0 一维代理对基线与微调权重的极限环对比表；
2. 阶段 1 on-policy 采集数据的 `prevC` 连续值占比与三段区间分布统计；
3. 闭环配对结果表（分列：回合、末 200 拍最大 3D 误差、A/B 轴峰峰值、C 轴反向次数与峰峰值、2 ms 代理外侧子步数、末端原始 `raw_C` 偏置）；
4. 178 个冻结文件 SHA256 与 `TEST_LOG.md` 逐字节回读校验结论，并明确注明椭球代理与真实物理眼底膜之间的证据边界。

**阶段 2 触发规则**：仅当阶段 1 在满足上述 A/B 零回退与代理安全的前提下，仍存在无法消除的 `k=1` 手柄（`0.642 μm`）残余微颤时，停止并在 `result.md` 中列出残余回合诊断，等待确认后再启动阶段 2（新建 hash 锁定评测 harness + parity 逐位复现验证 + `symlog` / `local_oct_branch` / 输入缩放消融）。
