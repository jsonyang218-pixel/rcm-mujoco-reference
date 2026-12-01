# 第一批论文方法适配对照

10 spatial targets, two paired seeds per target are not independent spatial samples; G is now interface/development comparison only, never checkpoint selection or future final blind test; all failures remain denominator20

|方法|已完成/20|异常/未完成|待执行|末200≤20µm通过/20|10秒保持/20|
|---|---:|---:|---:|---:|---:|
|dual_DiT_existing|20|0|0|19|19|
|raw_v5|20|0|0|0|0|
|geometry|20|0|0|0|0|
|diffusion_policy|20|0|0|2|2|
|flow_policy|20|0|0|0|0|

每episode、每目标×两种子指标详见 summary.json；逐周期独立post XYZ、实际速度、位移与动作在各tasks目录。

训练选择固定最终步，不读取此报告或G轨迹。两种子不是20个独立空间样本。

DP/Flow采用官方损失和采样核心，Flow点云接口替换为RGB/OCT/运动条件；从零初始化，不能将其短预算近场数据训练与既有预训练双DiT称为完全公平。方法原生多步执行、严格消融与未来独立目标尚需另轮验证。
