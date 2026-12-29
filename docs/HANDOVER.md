# Pikachu Sim2Real 交接首页

最后更新时间 `2026-12-29 20:04 (+08:00)`

**Stage 05 协作交接**　慢速保持的接入与插值已完成离线验证。请负责限位与 RL 接管的协作者核对 `test_root_skips_wizard_but_starts_disabled` 对 `rl_policy_mode` 的断言与实机策略路径，见[测试记录](handover/test_matrix.md) 21:58 条目。

## 当前进度

| 阶段 | 状态 |
| :--- | :--- |
| 01 电机与传感器 | 20 达妙方向三源已统一（仅 `left_arm_yaw=+1`，其余 `-1`），HI13 IMU 实机四足姿态重力对齐误差 `1.4°~2.3°`；DSPower 舵机比例待核实（BUG-077）。 |
| 02 PACE | 20 DM + BAM `head_yaw`（`m1`, `0.871°`）已辨识并注入 PACE V5（`v0385` 实机称重质量/惯量，Body01 `11.833 kg`）。 |
| 03 模型桥接 | **PACE V5 纯本体感知包** `v0385_pace_v5` 已设为默认就绪（`biped` 78 / `crawl` 80 / `down` 124 / `up` 124），契约校验 19/19 PASS，详见 [training.md](handover/training.md)。 |
| 04 Sim2Sim | `v0385_pace_v5` 四模型连续门控串联（`biped→down→crawl→up→biped`，含头部 1° 背隙）零摔倒、零跳闸通过。 |
| 05 实机部署 | 联调中。已修复未装尾部屏蔽（BUG-098）、影子重力符号/抖动（BUG-099）及 BUG-017 状态码对齐；实机四足影子录包复演 0 触发、`2.3°` 重力对齐、`0.13°` 稳态抖动。 |

## 活跃问题（7 项，详见 [活跃台账](handover/bug_tracker.md)）

- **BUG-103**　两次双足实机右膝反馈超时，急停后右膝失能未确认，暂停实机试走。

- **BUG-055**：四足初始姿态 5 处超出当前 STL 软限位（左右肩 `±121.56°` vs 软限 `±120°`），`crawl_clamped` 与四足运动范围待实机评估。
- **BUG-077 / BUG-056**：DSPower 舵机角度比例（270° vs 360°）与 `0x3E` 电压倍率待确认型号与实测。
- **BUG-083**：双足后退指令暂限 `0.20 m/s`（更快后退存在膝部跟踪保护风险）。
- **BUG-097**：仿真演练高速前进时无力矩被动 `head_yaw` 可能越界，待完成舵机标定/限位约束。
- **BUG-102**：3 颗舵机顺序关扭矩固定等待累计 `24 ms`，超出 L3 的 `20 ms` 急停验收预算，待台架核实 ACK 时序。

> 硬件物理红线（禁自动上电、MIT 量程隔离、真故障 `err>=0x8` 与急停）与调试告警区分见 [AGENTS.md](../AGENTS.md)。历史已关闭/已修复的 96 条问题已归入 [历史归档](handover/archive/bug_archive.md)。

## 按需查阅

| 要查什么 | 入口 |
| :--- | :--- |
| 活跃问题（6 条） / 历史归档（96 条） | [bug_tracker.md](handover/bug_tracker.md) · [archive/bug_archive.md](handover/archive/bug_archive.md) |
| 阶段基线与硬件快照 | [pipeline.md](handover/pipeline.md) |
| 模型输入输出与实机映射 | [pace_v3_model_io_contract.md](pace_v3_model_io_contract.md) · [pace_v3_training_report.md](pace_v3_training_report.md) |
| 训练 / 测试 / 变更日志 | [training.md](handover/training.md) · [test_matrix.md](handover/test_matrix.md) · [2026-12.md](handover/changelog/2026-12.md) |
