# AGENTS.md — Pikachu Sim2Real 仓库 Agent 协作与持续记录规范

本文件为 `pikachu_sim2real` 仓库的常驻工作区规则，所有在本仓库内工作的 AI Agent 须自动遵守。

## 1. 会话启动与上下文同步

- 开发、调试、联调或汇报前，交接资料默认只读 [交接首页](docs/HANDOVER.md)。按任务选相关文件，用编号、日期、任务名或关键词定位，再读取命中片段。禁止例行全读归档。无变化的定时巡检无需重读历史或重复落盘。
- 例如查四足停车问题用 `rg -n 'BUG-075' docs/handover/bug_tracker.md`。实时状态查队列和实际日志，历史快照中的指令、配置和优先级仅供追溯。
- 涉及关节编号、CAN ID、舵机、IMU 或限幅参数时，一律以 [`configs/robot_topology.yaml`](configs/robot_topology.yaml) 和 [`configs/actuators/nominal_actuators.yaml`](configs/actuators/nominal_actuators.yaml) 为唯一真源（SSOT），禁止凭记忆硬编码。

## 2. 按需记录与归档

完成测试、仿真或工具验证，收到实机数据或硬件变更，发现或修复问题，推进里程碑、重大配置或目录调整，或用户要求记录时，本轮收尾前主动落盘。只写相关条目，详细数据保留一份，其他位置引用编号或路径。

- **首页** [docs/HANDOVER.md](docs/HANDOVER.md) 只放阶段状态、重点未解决问题、最新实验、下一步和索引。内容变化时刷新北京时间和状态采样时间。上限 150 行，避免用长行堆积历史。替换前先确保旧信息已入档。
- **阶段** [pipeline.md](docs/handover/pipeline.md) 按阶段记录里程碑、阻塞与下一步。保留原始快照。
- **测试** [test_matrix.md](docs/handover/test_matrix.md) 按日期记录命令、对象、环境、核心指标与结论。电机刷新率、延迟或 MIT 跟踪基准详细数据仍同步至 [bench_log.md](01-motors/bench_id/bench_log.md)。
- **问题** [bug_tracker.md](docs/handover/bug_tracker.md) 按已有最大编号顺延。保留现象、原因或待验证假设、修复方案、提交、验证状态和复测数据。关闭时保留完整记录，移出首页。后续训练评估加入相关回归指标。
- **训练** [training.md](docs/handover/training.md) 按实验编号记录起点、配置差异、指标、结论和日志位置。每轮详细评估放对应实验日志，按任务记录问题和基线对照。
- **变更** [月度日志](docs/handover/changelog/) 按北京时间写入 `YYYY-MM.md`，日期倒序，同日新记录在前。跨月新建文件并更新首页链接。简记变化、结论和相关编号。历史接手清单和 Git 基线保存在 [history.md](docs/handover/history.md)。

## 3. 硬件安全与工程红线

1. **严禁未经用户确认自动给物理电机上电或使能**：只读检查或离线模拟串口测试可直接运行；涉及真机使能/运动控制的脚本由用户在现场确认安全后手动执行。
2. **严禁混用 MIT 量程**：左右 `arm_yaw`（`0x33/0xC3`, `0x43/0xD3`）为 `DM3507`（`12.566 / 50 / 5`，减速比 `7:1`），其余 18 颗为 `DM4310 / DM4310P`（`12.5 / 30 / 10`，减速比 `10:1`）；全机 23 关节无外置减速比（`external_ratio = 1.0`）。
3. **严格遵守 Git 轻量化与分支规范**：遵循 [`docs/git_workflow.md`](docs/git_workflow.md) 的分支命名（`feat/`, `sysid/`, `deploy/`, `fix/`, `docs/`, `chore/`, `exp/`）与 Conventional Commits；禁止将大体积原始录包、PDF、第三方厂商大仓库提交入 Git。
4. **文档与配图保持同步**：若硬件总线拓扑或阶段流程发生变化，同步更新 `configs/`、`README.md` 及 [`scripts/generate_docs_images.py`](scripts/generate_docs_images.py) 重新生成 `docs/images/` 配图。
