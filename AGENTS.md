# AGENTS.md — Pikachu Sim2Real 仓库 Agent 协作规范

本文件为 `pikachu_sim2real` 仓库的常驻工作区规则，所有在本仓库内工作的 AI Agent 须自动遵守。

## 1. 上下文同步（按需最小读取）

- 启动时默认**只读 [交接首页](docs/HANDOVER.md)**；需要细节时按关键词/编号定点检索，禁止例行通读历史归档（`docs/handover/archive/`、`changelog/`、`reviews/`）。
- 涉及关节编号、CAN ID、减速比（如 `head_pitch` `external_ratio: 1.5`）、舵机、IMU 或限幅参数时，一律以 [`configs/robot_topology.yaml`](configs/robot_topology.yaml) 和 [`configs/actuators/nominal_actuators.yaml`](configs/actuators/nominal_actuators.yaml) 为唯一真源（SSOT），禁止凭记忆硬编码。

## 2. 轻量记录规则（避免多处重复落盘）

- **日常排查、小修或单次调试**：不需要每轮同步修改多个交接文档，直接答复即可。
- **仅在推进里程碑、硬件/拓扑/核心配置变更、发现长期阻塞问题或用户要求记录时**，才更新对应文档，且**只改最直接的 1~2 处**，不在多处重复抄写：
  - **首页** [docs/HANDOVER.md](docs/HANDOVER.md)：精简展示当前阶段、活跃问题与索引（上限 80 行）。
  - **活跃问题** [docs/handover/bug_tracker.md](docs/handover/bug_tracker.md)：**只留当前未解决且影响实机/部署的问题**；修复/关闭后移入 [历史归档](docs/handover/archive/bug_archive.md)（编号顺延不复用，当前从 `BUG-103` 起）。
  - **里程碑/实验/测试**：按需写入 [test_matrix.md](docs/handover/test_matrix.md)、[training.md](docs/handover/training.md) 或 [月度日志](docs/handover/changelog/)。

## 3. 硬件红线 vs 调试告警（避免过度拦截）

### 4 条不可逾越的物理红线
1. **严禁未经用户确认自动给物理电机上电或使能**：只读检查与离线仿真可直接执行；实机使能/运动由用户在现场确认安全后操作。
2. **严禁混用 MIT 量程**：`DM3507`（左右 `arm_yaw`：`12.566 / 50 / 5`）与 `DM4310/P`（`12.5 / 30 / 10`）严格隔离，外置减速比以 `robot_topology.yaml` 为准。
3. **真实硬件故障与急停始终生效**：达妙 `err >= 0x8`、过温、断联超时或急停指令必须立即失能。
4. **Git 轻量化规范**：遵循 [`docs/git_workflow.md`](docs/git_workflow.md)，禁止提交大体积原始录包、PDF 或第三方大仓库。

### 调试告警项（提示而不盲目锁死现场调试）
- 尚未完善的兼容/标定项（如达妙 BUG-017 奇数高半字节状态位重叠、未安装尾部舵机、舵机标定比例待确认、离线仿真审查建议）应按**明确告警**处理，并与 `digital_twin` 保持一致；除非用户明确要求，不要将其机械做成阻断只读连接或现场调试的硬门禁。
