# 第一批运行与证据说明

本目录是实际运行的代码、数据、模型与逐周期证据目录。旧实验、旧权重和原始部署实现保持原样；部署 TEST_LOG 仅追加。以下是启动批次，不能当作已完成或成功结果。

## 匹配条件与基线

完整沿用旧 `dit_v3_generalization_v1/frozen_plan.json` 的 G00–G09、两个环境/采样 seed、目标顺序、1600×50 ms、标准零 ABC 起点、G10、反馈执行、安全预览缩放、原动作限幅、30 mm 发散停止、无成功早停。每条新轨迹在首个动作前，与对应旧 episode 的初始时间、ABC、速度、上一指令、编码器、针尖/目标 XYZ 和 OCT 数值逐项精确比较。旧完整双 DiT 的20条轨迹只读复用。

原始 v5 整段使用冻结 far checkpoint `6cc389df3786f1f34c43cf65d6dc17fe910ab342fae8d84c8e37cea6a7db6c11`，原生随机 RF 四步，K1/exec1，不加载或切换近场模型。所有新策略都是每 tick 单候选/执行一个动作。相同目标与种子不代表不同模型的内部随机数相同；`far_path_comparison.json` 在汇总时核对共同远场前缀并报告实际差异，不强求或声称完全相同的远场路径。

几何分支调用已有 `VisualServoController.geometry_action_from_observation`，使用与学习分支相同的 `StrictRGBDSensor`。该传感器从真实渲染 RGB 分割物理针体/彩色标记，使用可见、配准的模拟米制深度和固定相机/RCM/针体/标记半径与颜色标定。控制器以编码器 q 和标定名义机构求执行雅可比。没有增加额外标定，没有把针尖或目标真值传入动作计算。每 episode 的 `calibration.json` 保存实际信息；每 tick 保存几何拟合和失败原因。原有 S0a 当前帧观测能力保留；为统一1600周期接口，感知无效时输出零动作并在后续周期重新观测，不引入真值补偿、几何目标注入或 S3 重观测规划。独立日志器读取站点 XYZ 仅用于初态比对和离线评分。

## 官方方法适配

- Diffusion Policy：固定官方 commit `5ba07ac6661db573af695b419a7947ecb704690f`，直接使用官方 `DiffusionUnetImagePolicy`、U-Net、DDPM loss 和 sampler。100个训练/推理 DDPM 步、cosine beta、epsilon prediction、fixed_small variance、clip_sample、U-Net [512,1024,2048]、128维时间嵌入、horizon16。
- FlowPolicy：固定官方 commit `86d10c14972b4eab083abec9026749c340f8e5ed`，保留 Conditional Consistency Flow Matching 的官方 loss、分段一致性、时间参数与单步 sampler，U-Net [512,1024,2048]、128维时间嵌入、原生 horizon4。官方原生点云输入不能直接消费本任务 RGB/OCT，因此以 DP 同构的 ResNet18+低维条件观测编码器替换，移除未参与 loss 的点云 bookkeeping；差异保存在 `flowpolicy_rgb.patch`。这是论文方法的模态适配实现，不是原生点云复现。

两个适配器都从随机权重开始，ResNet18 `weights=None`，不使用任何 v3 near/far checkpoint。使用真实84×84 RGB、原生76×76 crop与GN，以及相对 OCT+valid、当前编码速度和上一接受指令；不向网络输入绝对目标或针尖 XYZ、目标编号/标签、绝对 ABC。当前运动向量作为两个真实传感帧的同一当前上下文。官方策略的缓冲区原本将 action index1视为当前动作，而本项目标签已经是同 tick 当前动作起始，故接口执行 `action_pred[0]`，不移位标签。

正式训练用固定最终3600更新的 EMA 权重，不读 G 结果进行选择，也未使用 E41 拟合统计量或选择 checkpoint。AdamW、1e-4、betas .95/.999、weight_decay1e-6、500 warmup+cosine、EMA power .75；有效batch12、microbatch4，与当前v3总3600更新×12窗口对齐。原生推荐 batch64/128 与长达数千 epoch 的训练并未完全执行。DP保持项目CUDA AMP默认；Flow原生loss的索引赋值在AMP下出现明确Half/Float不兼容，因此依据预检改回原生FP32，没有改变一致性目标。两者算力/精度和推理延迟不同，不能声称预算FLOPs或50ms实时性完全一致；50ms是仿真的控制 tick，真实推理耗时单独记录。

数据是 v3 **同一5941窗口**，来自130条 E40/E42 真实连续训练轨迹、6071张有哈希的真实 RGB 帧。原v3数据包的图像字段只是mask占位符；本轮从manifest回读真实PNG并验证。逐窗口的两帧、同 tick当前及未来16个真实接受指令、OCT、速度、上一指令和完整来源依赖都在 `data/data_dependency_manifest.json`。DP用16未来标签，Flow用原生4标签前缀，动作 token 暴露不同；采样器均匀取这5941窗口，v3原本的分层/保留池采样和专用loss也不同。实际更新、参数量、数据规模、时间和显存/主机峰值在各方法训练回执与曲线中。

同训练数据和近似更新数，不代表完全公平：既有v3有大量预训练与近场warm start，近场训练还mask了RGB并使用专用loss；新方法从零学习RGB并用原生目标。训练数据是近场恢复/保持，不能视作标准起点到目标的完整远场覆盖。所有失败仍按20计入。

## 审计与读取

- `experiment_card.json`、`frozen_inputs.json`、`training_config.json`：冻结配置、模型、官方commit/归档哈希和部署源文件指纹。
- `launch_handoff.json`、`gnome*receipt*.json`、`processes.jsonl`：GNOME真启动、首个优化更新、PID/start ticks与命令。
- `memory_stability_analysis.json`、`launch_resource_snapshot.json`、TEST_LOG：80周期内存预检、实际资源和并发准入。
- 各 `tasks/<job>/`：任务、初态精确比对、逐周期 `cycles.jsonl`、真实RGB/深度/OCT、进度、成功或失败回执。已完成任务跳过；显式resume从相同起点精确回放已存前缀后追加，前缀不一致则报告并保留。
- 各 `training_*`、`model_data_receipt.json`：实际训练与固定最终选择证据。训练成功会自动冻结checkpoint hash并启动各20次闭环，不等另一方法完成。
- `summary.json`、`report.md`：批次汇总后自动生成。逐episode与每目标两seed报告末200独立post XYZ最大3D误差、终点、首达、10秒/最长/末尾保持、实际速度、路径和净位移。

10个空间目标×两seed，两个seed不是两个独立空间样本。G当前仅为接口/开发对比，不能作未来最终盲测。仍需方法原生多步执行设置、严格消融和未来独立新目标。未来正式目标的选择规则已预先写入 `future_formal_selection_rule.json`，本批没有生成或测试它们。所有结论仅属MuJoCo软件仿真。
