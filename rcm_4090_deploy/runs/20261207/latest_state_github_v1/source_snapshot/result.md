# 终末制动/保持最小数据对照（2026-12-01）

最终状态：**实现完成，CPU 验收通过；GPU 训练和新策略闭环未执行，物理目标未证实。** 下列最终记录更新早期“正在实现”状态，早期记录保留。

## 实际执行与发现

- 已新增 5 个可导入实现模块 `scripts/research/terminal_braking_{common,data,train,eval,experiment}.py` 和 `scripts/verification/verify_terminal_braking.py`；完整结果在 `runs/20261201/policy_terminal_braking_v3/`。
- G04 执行链核查：末 200 周期 A/B 实际不动；C 原始动作等于接受动作，安全缩放均为 1，C 命令与实际移动同号；C→XYZ 投影残差小于 5.6e-11 μm。确定该段 C→XZ 机械传播链，但尚未证明网络为何反向的因果根因。见 `G04_chain_diagnosis.json`。
- 新增 6 条有效 E40/E42 离线教师轨迹，逐条从新场景独立 G10 回放，包含 2 拍入场及 240 拍标签。总计 36,300 个 2ms 尖端代理采样，外侧采样为 0；每条末200周期真值误差≤20μm、无C反向、无终末位移/XZ振荡。**这些是教师验收，不能称学习策略改进。**

|有效轨迹|末200周期最大真值误差 μm|代理外侧 / 采样|
|---|---:|---:|
|E40_approaching|10.014795|0 / 6050|
|E40_receding_brake|9.126506|0 / 6050|
|E40_stationary|9.391934|0 / 6050|
|E42_approaching|8.600190|0 / 6050|
|E42_receding_brake|8.813190|0 / 6050|
|E42_stationary|7.948135|0 / 6050|

- CPU 方向覆盖诊断：E40 接近/离开/保持=18/5/652，E42=17/6/652；这里只用回放真值半径查缺口，**不是真实 OCT 数据覆盖**。主机将真实 RGB/OCT 采集后重新分层，两个 split 每类至少2窗，否则不得训练。CPU 无渲染轨迹禁止充当传感器训练数据。
- CPU 网络真实初始化加载、[1,16,3] 前向、158 个有限梯度、原/可微采样器一致性、常量视觉 token 等价通过；0 optimizer steps。新评分器重算旧6个episode与历史真值误差、199次反向及代理外侧数一致；目标泄漏负例被拒绝。
- 最终采集版本另重跑一条 E40_receding_brake，实时日志与最终观察/动作精确读回一致。4种近场/标准评估适配器准备检查通过；6个源码语法、bash -n、178个来源哈希通过；7个历史模型哈希保持原值。未停止任何进程。

## 数据对照与模型身份

- 两臂共同初始化为既有 `runs/20261128/xz_oscillation_v5/surface_train_surface_data/checkpoint.pth`，SHA256=`a4a4cab9396b48efef6760109703538583c40a1dff8e373ba3a3243b805b2852`，不是本轮新模型。
- 同一原始6-block/384-dim DiT、2帧历史、带符号速度和上一实际接受动作、16步预测、4 RF步、每周期执行1步；网络、损失、固定归一化、FP32、AdamW、lr=1e-5、seed=2026120103、600 updates、batch=12完全相同。两臂原抽样序列/初始权重/预算哈希逐项核对。
- 本轮两臂原数据都完整过滤为E40；E42整目标保留验证，轨迹/目标/历史族不跨split。初始化曾见E40/E42，因此不称独立盲测。G仅评估，从不采集拟合。
- original全原数据；targeted每batch仅替换3槽为各1个真实接近/离开/保持窗口，保留另9槽。每窗连续16个未来动作，不插值、不拼造历史、不改速度符号。
- 离开轨迹先实际执行离线 -0.006/-0.003mm 两拍减速，再用离线特权教师；全部动作重放验收。实际推理不导入该教师。原模型已有的RGB/绝对ABC屏蔽方式两臂一致，并非新增几何控制器。
- 推理沿用原神经远场→可观测OCT≤100μm→新神经近场的单向路由，无中途历史/电机重置，无C置零、外部hold或几何/教师接管。候选有任何运行时安全缩放则不能晋级。

## 保留的失败与定位

1. 初版教师使E42仅1个离开窗口，不足门禁：旧轨迹保留；新增实际电机减速轨迹后得到6个离开窗口。
2. 初次CPU动作比较错误广播首动作到全16步，已定位并修正。修正后CPU对历史CUDA仍差0.00269953138原生单位，**跨设备一致性未建立**。RF模板使用设备相关torch.randn；未改原采样器。主机必须先完成5个全量历史输入、全部16步CUDA同设备≤1e-6硬门禁，才能采集训练。
3. 旧标准评估子清单仅G00：定位后从原冻结20-job开发清单选G00/G04/G06，适配器准备验收通过。旧卡/脚本在preparation_attempt1、preparation_attempt2保留。

## 未执行与实际启动命令

- 当前nvidia-smi无法通信驱动、torch.cuda.is_available()=False；论文复现登记只读核查无running/pending-ready项目、磁盘预留足够。**未进行GPU训练、真实EGL传感器采集、新策略近场/标准起点闭环。新训练模型数=0。**
- 已实跑最终命令，资源门禁以code=2 / resource_deferred退出，零训练/评测启动；未创建host_started.json。可访问4090的主机直接执行同一条无交互命令：

```bash
bash /home/him1/mujoco_bc/rcm_4090_deploy/runs/20261201/policy_terminal_braking_v3/host_run.sh
```

- 完整顺序：论文/GPU准入→CUDA历史输出一致性→E真实采集/独立回放→OCT覆盖/分组→两臂同预算训练/离线比较→条件近场3目标配对→条件标准零起点3目标配对。失败记录并停止依赖阶段，无自动重试/后台回退，不影响其他进程。
- C反向须下降≥25%（原本0则仍0），XZ/位移非劣、总体位移改善及真值误差200周期/零代理外侧共同门禁；不能仅凭loss晋级。
- 下一步权重预定为training/original/checkpoint.pth与training/targeted/checkpoint.pth，**目前不存在**。实际日志进入host_run.log、training/*/curve.jsonl、workflow_result_*.json和result.md。
- 不自动扩展screen10/dev20；三已看开发目标smoke不等于独立测试。8μm内侧标签不等于实际接触，当前无经校准眼底膜/接触力验收，实际接触与不穿物理膜仍未证实。
- 各次测试及失败均即时追加项目和对应实验TEST_LOG.md并逐字节读回；最终索引见delivery_log_verification.json。

状态：正在实现及 CPU 验收；尚无本轮训练权重或策略改进结论。

- 已读 `runs/20261201/policy_braking_host_v2/{result.md,nearfield_comparison.json,offline_result.json,fixed_observation_interventions.json}` 及既有教师、采集、分窗、训练、评估代码。
- G04 原数据/旧候选末 200 周期均为 199 次 C 反向；旧候选平均实际位移由 1.512628 增至 2.600955 μm，X/Z 峰峰值由 1.257543/1.676154 增至 1.534943/2.045894 μm。两者均有代理外侧采样。不能用位置误差合格代表安全接触。
- 历史离线精确输入回放通过；固定输入下速度/前一动作交换是 OOD，只支持敏感性，未证明网络根因。旧数据接近/离开样本很少（训练 28/5、保持 1317），高速度版本仅 7 接近、218 保持且无离开。
- 当前 Codex 环境 NVIDIA 驱动不可访问，PyTorch CUDA=False。未启动训练、未停止任何进程。论文复现状态已只读检查；完整资源快照将保存在新目录。
- 本轮实现保留原 6-block/384-dim DiT、2 帧历史、速度和上一实际接受动作、16 步预测、4 RF 步和每周期执行 1 步；仅更换部分离线训练数据。E40 训练、E42 整目标保留验证；初始化曾见两者，明确不称独立盲测。G 仅评估。
- 实验目录：`runs/20261201/policy_terminal_braking_v3/`。完成后在此补写实际验收结果、权重身份和主机命令。
- 2 ms 椭球尖端代理不能证明实际接触、不穿物理眼底膜；本轮不把 C 置零、运行时 hold 或几何/教师接管称为策略改进。

主机工作流记录：`/home/him1/mujoco_bc/rcm_4090_deploy/runs/20261201/policy_terminal_braking_v3`，状态 `resource_deferred`；GPU/reproduction admission denied; zero training/evaluation launched。物理接触/不穿膜未证实。

主机工作流记录：`/home/him1/mujoco_bc/rcm_4090_deploy/runs/20261201/policy_terminal_braking_v3`，状态 `resource_deferred`；GPU/reproduction admission denied; zero training/evaluation launched。物理接触/不穿膜未证实。

主机工作流记录：`/home/him1/mujoco_bc/rcm_4090_deploy/runs/20261201/policy_terminal_braking_v3`，状态 `offline_gate_failed`；Equal-budget training retained; skipped nearfield and standard tests。物理接触/不穿膜未证实。
