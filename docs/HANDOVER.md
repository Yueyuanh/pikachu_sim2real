# Pikachu Sim2Real 交接首页

最后更新时间 `2026-12-22 19:45 (+08:00)` · 训练状态来自 19:45 的记录；舵机文档核查采样于 18:11，目录整理于 18:19。报实时进度前先查队列。

## 当前进度

|阶段|状态与下一步|
|---|---|
|01 电机与传感器|联调中。整机慢速姿态待复测，实机前确认 udev 与总线映射。|
|02 PACE|四肢 18 关节已回灌。当前训练使用含头部的 20 关节 V2 / Body01 快照。|
|03 模型桥接|已就绪。仅导出 4 个 PACE V2 Body01 模型（ONNX、`scene.xml`、`policy_meta.yaml`），无非 PACE 扩展模型，`verify_contract.py` **17/17 PASS**。|
|04 Sim2Sim|已就绪（离线验收通过）。4 个 PACE V2 门控模型 + 默认头部背隙 `1.0°`；顶栏「仿真信息」+ 底部实时曲线 +「显示面板」视角跟踪；手柄新增一阶低通滤波（`α=0.30`）、折叠「高级选项」（死区/α 实时生效+本地 YAML 保存/恢复默认）及动态死区圈；`pytest` **47/47**。|
|05 实机部署|待前四阶段通过。实机使能与运动须由用户现场确认并手动执行。|

## 当前重点

- DSPower 角度比例待型号确认与小范围实测（BUG-077）；本地 DS-R003E 规格写 270°±10°，当前配置按 360°/4096 换算。候选模型见 [说明书推导](../01-motors/dspower/docs/dspower_ds_r003e_model.md)，控制配置保持原状。
- 双足 R04 已回传，2750 直行改善，低速首步慢、纯侧移超速。R05 已回传，全向速度改善，起步峰速超限且行走后仰，R06 已回传，后仰改善但低速首步慢，R07 已从 Pilot 999 启动，见 BUG-073、074、076、078。
- 四足 R04 已回传，推荐本轮 3250，独立复核和错时停车三档均通过，见 BUG-075。
- 双向转换 R02 分项仿真已通过，连续串联和实机待验。头部验证与舵机标定待实机复测，见 BUG-069、062。

## 按需查阅

|要查什么|入口|
|---|---|
|阶段详情、硬件基线快照|[pipeline.md](handover/pipeline.md)|
|实验起点、训练指标和日志位置|[training.md](handover/training.md)|
|测试数据和命令|[test_matrix.md](handover/test_matrix.md)|
|全部问题、处理过程和复测状态|[bug_tracker.md](handover/bug_tracker.md)|
|历史接手清单和 Git 基线|[history.md](handover/history.md)|
|最近变更|[2026 年 12 月](handover/changelog/2026-12.md) · [其他月份](handover/changelog/)|

按关键词查片段，例如 `rg -n 'BUG-075' docs/handover/bug_tracker.md`。硬件参数及维护规则见 [AGENTS.md](../AGENTS.md)。
