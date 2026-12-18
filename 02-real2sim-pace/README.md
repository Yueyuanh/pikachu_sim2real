# Stage 02 · PACE Real2Sim

本目录已接入 `reference/pace-sim2real-mjlab` 的 PACE 搜索与回放流程，新增与实机同接口的 MuJoCo 数字孪生后端。默认使用数字孪生，仿真冒烟只检查采集和轨迹，不执行拟合；头部和舵机暂不参与采集。

**从[孪生优先操作流程](docs/TWIN_FIRST_WORKFLOW.md)开始**：环境、仿真验收、现场固定/标定/停机条件、分级采集、拟合、跨增益验证与导出步骤均在其中。

```bash
python3 digital_twin/pace.py smoke --geometry
python3 digital_twin/pace.py collect --backend twin --stage L2_single --joints left_knee --duration 5
python3 digital_twin/pace.py fit --data <采集目录> --max-iterations 120
```

核心目录：

- `common/`：SSOT、坐标换算、轨迹、控制契约、硬件接口、现场门禁与保护。
- `calibration/`：方向/零点标定、只读巡检、已验证标定同步。
- `excitation/`：仿真/实机共用采集、重采样与离线验收。
- `pace_fit/`：本地 MuJoCo CPU CMA-ES 与独立数据验证。
- `evaluation/`、`export_to_mjlab/`：跨增益验收和来源受限的导出。
- `third_party/pace/`：参考迁移说明、原始 NOTICE 与 Apache 许可。
- `tests/`：接口、故障退出、数据完整性与既有流水线定向测试。

当前数据格式为 v2：冻结 Kp/Kd、零速度目标约定、关节顺序、工装条件和模型快照。旧调参 CSV 用于响应分析；正式辨识使用新入口录制的 Chirp 数据。仿真与实机数据分开标记，演练产物不会覆盖实机参数。

[早期图文手册](docs/OPERATION_MANUAL.md)保留机械结构与标定原理说明；当前命令和验收门禁以新流程为准。参考源记录见[迁移说明](third_party/pace/MIGRATION.md)。
