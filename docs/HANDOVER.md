# Pikachu Sim2Real 交接首页

最后更新时间 `2026-12-22 17:42 (+08:00)` · 训练状态来自 17:41 的记录。报实时进度前先查队列。

## 当前进度

|阶段|状态与下一步|
|---|---|
|01 电机与传感器|联调中。整机慢速姿态待复测，实机前确认 udev 与总线映射。|
|02 PACE|四肢 18 关节已回灌。当前训练使用含头部的 20 关节 V2 / Body01 快照。|
|03 模型桥接|待选定策略，整理 ONNX、元数据和场景。|
|04 Sim2Sim|待策略包和辨识参数就绪后验收。|
|05 实机部署|待前四阶段通过。实机使能与运动须由用户现场确认并手动执行。|

## 当前重点

- 双足 R04 已回传，2750 直行改善，低速首步慢、纯侧移超速。R05 已从 Pilot 999 独立启动，见 BUG-073、074、076。
- 四足 R03 已回传，4000 固定停车通过，高速错时停车名义 17/20。R04 等双足 R05 后从 Pilot 2250 补练，见 BUG-075。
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
