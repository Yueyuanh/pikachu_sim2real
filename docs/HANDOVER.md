# Pikachu Sim2Real 交接首页

最后更新时间 `2026-12-22 21:30 (+08:00)` · 训练状态来自 20:59 的记录；BAM 原理/流程/UI 修复与头部 0° 锁定复核于 21:30。报实时进度前先查队列。

## 当前进度

|阶段|状态与下一步|
|---|---|
|01 电机与传感器|联调中。整机慢速姿态待复测，实机前确认 udev 与总线映射。|
|02 PACE|[BAM 六模型自动选型](../02-real2sim-pace/README.md)仿真通过，实机驱动仅模拟总线验证，待现场复测。四肢 18 关节已回灌。当前训练使用含头部的 20 关节 V2 / Body01 快照。|
|03 模型桥接|已就绪。仅导出 4 个 PACE V2 Body01 模型（ONNX、`scene.xml`、`policy_meta.yaml`），无非 PACE 扩展模型，`verify_contract.py` **17/17 PASS**。|
|04 Sim2Sim|已就绪（离线验收通过）。4 个 PACE V2 门控模型 + 默认头部背隙 `1.0°`；顶栏「仿真信息」、底部实时曲线、视角跟踪；手柄支持低通滤波/高级选项/本地保存；新增鼠标拖拽弹簧施力 + `base_link` 水平系定向脉冲推力（`L1–L4`）；两仓已完成本地整理提交。|
|05 实机部署|待前四阶段通过。实机使能与运动须由用户现场确认并手动执行。|

## 当前重点

- DSPower 角度比例待型号确认与小范围实测（BUG-077）；本地 DS-R003E 规格写 270°±10°，当前配置按 360°/4096 换算。候选模型见 [说明书推导](../01-motors/dspower/docs/dspower_ds_r003e_model.md)，控制配置保持原状。
- 双足 R04 已回传，2750 直行改善，低速首步慢、纯侧移超速。R05 已回传，全向速度改善，起步峰速超限且行走后仰，R06 已回传，后仰改善但低速首步慢，R07 已回传，2500 默认通过，独立起步超速、左转不足。R08 从 Pilot 999 独立训练中，见 BUG-073、074、076、078。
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
