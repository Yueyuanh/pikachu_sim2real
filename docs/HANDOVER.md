# Pikachu Sim2Real 交接首页

最后更新时间与状态采样 `2026-12-24 18:20 (+08:00)` · Stage 05 安全修复已定向验证；BUG-097 被动舵机风险使实机配置演练未通过，禁止实机放行。

## 当前进度

|阶段|状态与下一步|
|---|---|
|01 电机与传感器|联调中。整机慢速姿态待复测，实机前确认 udev 与总线映射。|
|02 PACE|[BAM 六模型自动选型](../02-real2sim-pace/README.md)已实机辨识 `head_yaw`（`m1`, `0.871°`）并注入 PACE V3 快照。|
|03 模型桥接|已就绪。新增 **PACE V3 纯本体感知包** `v038_pace_v3`（`biped` 78 / `crawl` 80 / `down` 124 / `up` 124），`verify_contract.py` **19/19 PASS**；旧 V2 保持 **17/17 PASS**。|
|04 Sim2Sim|已就绪。`policy_core` 支持按 `obs_terms` 动态组装与 `term-major` 历史堆叠；`v038_pace_v3` 四模型连续门控串联（`biped→down→crawl→up→biped`，含头部 1° 背隙）零摔倒通过。|
|05 实机部署|BUG-085–095 已加入软件修复与拒绝放行机制，58 项定向测试通过。[最终复测](reviews/2026-12-24-stage05-fixes.md)：23 轴保护在原地平衡 4.995 s 拦截被动尾俯仰，新增 BUG-097；先完成舵机标定及实际姿态约束，再重跑演练。|

## 当前重点

- **Stage 05 保持禁止有源放行**：BUG-097 被动舵机运动进入危险范围；固件 TIMEOUT 单位/停止时间、手柄周期链路证据均未填，管理员入口也受门禁约束。11 项原审查问题的软件处理、58 项定向验证和现场清单见[修复报告](reviews/2026-12-24-stage05-fixes.md)。未打开物理控制通道或使能电机。
- BUG-097　实机配置演练 4.995 s 时尾俯仰即将越过 +10° 软限。独立离线诊断观测到尾俯仰 +15.10°、头偏航 −45.03°；生产保护保持拦截。历史 24 s 通过记录仅作追溯，见[数据](reviews/2026-12-24-stage05-fixed-rehearsal.json)。
- BUG-083　后退指令上限 0.20 m/s，更快后退仍有膝部越界风险。髋膝支撑前馈只完成孪生验证，现场先吊装复核。详见[问题台账](handover/bug_tracker.md)。
- Stage 05 宿主机设备节点 4/4，udev 规则已同步。现场确认失能回读无 BUG-017 歧义，实测独立急停和机械停止时间。管理员入口跳过向导，不签发验收记录。
- **PACE V3 已就绪**：见 [训练与验收报告](pace_v3_training_report.md) 和 [模型输入输出与实机映射手册](pace_v3_model_io_contract.md)。`biped` 原地左转均值 `+0.136 rad/s`（5/20 命中诊断线），其余 8/8 平移方向与右转均 20/20；`crawl` 10/10 全向均 20/20 命中与回姿；`down`/`up` 名义与 DR 均 20/20。
- **方向真源已统一（20 颗达妙）**：`configs/robot_topology.yaml` 已同步实机手掰对齐方向（仅 `left_elbow=+1`，其余 19 颗 `-1`），与 `joint_calibration.yaml` / `real2twin_mapping.yaml` 三源一致；3 颗 DSPower 舵机仍待标定。
- DSPower 角度比例待型号确认与小范围实测（BUG-077）；本地 DS-R003E 规格写 270°±10°，当前配置按 360°/4096 换算。候选模型见 [说明书推导](../01-motors/dspower/docs/dspower_ds_r003e_model.md)，控制配置保持原状。
- 四足起姿 5 处超当前硬件 STL 软限位（BUG-055），实机锁定双足模式。头部验证与舵机标定待实机复测，见 BUG-069、062。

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
