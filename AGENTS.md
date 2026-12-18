# AGENTS.md — Pikachu Sim2Real 仓库 Agent 协作与持续记录规范

本文件为 `pikachu_sim2real` 仓库的常驻工作区规则，所有在本仓库内工作的 AI Agent 须自动遵守。

## 1. 会话启动与上下文同步

- 在开始任何开发、调试、硬件联调或进度汇报前，先查阅 [`docs/HANDOVER.md`](docs/HANDOVER.md) 了解当前 Pipeline 进度、已知 Bug 与最近实机测试状态。
- 涉及关节编号、CAN ID、舵机、IMU 或限幅参数时，一律以 [`configs/robot_topology.yaml`](configs/robot_topology.yaml) 和 [`configs/actuators/nominal_actuators.yaml`](configs/actuators/nominal_actuators.yaml) 为唯一真源（SSOT），禁止凭记忆硬编码。

## 2. 强制持续记录规则（测试、进度与 Bug 必须落盘）

**触发条件**：以下任一情况发生时，Agent 必须在同一次回复/任务收尾前自动更新 [`docs/HANDOVER.md`](docs/HANDOVER.md)（无需等待用户重复提醒）：
1. Agent 运行完了单元测试、仿真验收或工具脚本；
2. 用户粘贴了新的真机测试输出、硬件变更信息或排查结果；
3. 发现、定位或修复了任何代码/协议/硬件 Bug；
4. 完成了某个 Pipeline 阶段（Stage 01 ~ Stage 05）的里程碑或目录/配置重大变更；
5. 用户主动要求“记录一下 / 更新交接文档 / 同步状态”。

**每次更新必须同步维护以下 4 个区块**：
- **一、Pipeline 5 阶段总进度看板**：更新对应阶段状态、已完成项与阻塞/下一步。
- **三、当前测试整体情况汇总（Test Matrix）**：追加或更新测试日期、命令、硬件对象、核心指标（频率、延迟、RMSE、收帧率、温度等）与结论。
- **四、Bug 与工程隐患台账（Bug Tracker）**：新 Bug 顺延编号（`BUG-007`, `BUG-008`...），写明现象、根因、修复方案/提交与验证状态（`待修复` / `已修复，待实机复测` / `已关闭`）。
- **七、迭代变更日志**：按日期倒序简明追加本轮改动与结论，并刷新文档顶部的「最后更新时间」。
- **附加联动**：如涉及电机刷新率、延迟或 MIT 跟踪基准测试，同时将详细数据追加至 [`01-motors/bench_id/bench_log.md`](01-motors/bench_id/bench_log.md)。

## 3. 硬件安全与工程红线

1. **严禁未经用户确认自动给物理电机上电或使能**：只读检查或离线模拟串口测试可直接运行；涉及真机使能/运动控制的脚本由用户在现场确认安全后手动执行。
2. **严禁混用 MIT 量程**：左右 `arm_yaw`（`0x33/0xC3`, `0x43/0xD3`）为 `DM3507`（`12.566 / 50 / 5`，减速比 `7:1`），其余 18 颗为 `DM4310 / DM4310P`（`12.5 / 30 / 10`，减速比 `10:1`）；全机 23 关节无外置减速比（`external_ratio = 1.0`）。
3. **严格遵守 Git 轻量化与分支规范**：遵循 [`docs/git_workflow.md`](docs/git_workflow.md) 的分支命名（`feat/`, `sysid/`, `deploy/`, `fix/`, `docs/`, `chore/`, `exp/`）与 Conventional Commits；禁止将大体积原始录包、PDF、第三方厂商大仓库提交入 Git。
4. **文档与配图保持同步**：若硬件总线拓扑或阶段流程发生变化，同步更新 `configs/`、`README.md` 及 [`scripts/generate_docs_images.py`](scripts/generate_docs_images.py) 重新生成 `docs/images/` 配图。
