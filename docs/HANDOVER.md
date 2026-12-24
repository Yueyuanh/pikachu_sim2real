# Pikachu Sim2Real 交接首页

最后更新时间 `2026-12-24 14:30 (+08:00)` · PACE V3 纯本体感知可部署版（含 `head_yaw` 实机 BAM `m1`）4 模型已导出验收；20 颗达妙电机方向已在 `robot_topology.yaml` 与标定档案三源统一。

## 当前进度

|阶段|状态与下一步|
|---|---|
|01 电机与传感器|联调中。整机慢速姿态待复测，实机前确认 udev 与总线映射。|
|02 PACE|[BAM 六模型自动选型](../02-real2sim-pace/README.md)已实机辨识 `head_yaw`（`m1`, `0.871°`）并注入 PACE V3 快照。|
|03 模型桥接|已就绪。新增 **PACE V3 纯本体感知包** `v038_pace_v3`（`biped` 78 / `crawl` 80 / `down` 124 / `up` 124），`verify_contract.py` **19/19 PASS**；旧 V2 保持 **17/17 PASS**。|
|04 Sim2Sim|已就绪。`policy_core` 支持按 `obs_terms` 动态组装与 `term-major` 历史堆叠；`v038_pace_v3` 四模型连续门控串联（`biped→down→crawl→up→biped`，含头部 1° 背隙）零摔倒通过。|
|05 实机部署|策略包已可直接上机；下一步落地自检程序（L0–L3）与看门狗安全运行框架。实机使能须由用户现场确认并手动执行。|

## 当前重点

- **PACE V3 已就绪**：见 [训练与验收报告](pace_v3_training_report.md) 和 [模型输入输出与实机映射手册](pace_v3_model_io_contract.md)。`biped` 原地左转均值 `+0.136 rad/s`（5/20 命中诊断线），其余 8/8 平移方向与右转均 20/20；`crawl` 10/10 全向均 20/20 命中与回姿；`down`/`up` 名义与 DR 均 20/20。
- **方向真源已统一（20 颗达妙）**：`configs/robot_topology.yaml` 已同步实机手掰对齐方向（仅 `left_elbow=+1`，其余 19 颗 `-1`），与 `joint_calibration.yaml` / `real2twin_mapping.yaml` 三源一致；3 颗 DSPower 舵机仍待标定。
- DSPower 角度比例待型号确认与小范围实测（BUG-077）；本地 DS-R003E 规格写 270°±10°，当前配置按 360°/4096 换算。候选模型见 [说明书推导](../01-motors/dspower/docs/dspower_ds_r003e_model.md)，控制配置保持原状。
- 四足起姿 5 处超当前硬件 STL 软限位（BUG-055），首测建议锁定双足模式。头部验证与舵机标定待实机复测，见 BUG-069、062。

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
