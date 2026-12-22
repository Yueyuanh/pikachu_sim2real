# Stage 02 · Pikachu V038 Real2Sim-PACE 系统辨识

L3/L4 训练默认用 1.0× Kp、1.0× Kd，扫频 20 秒（可选 20–60 秒）。头部从 0.2 扫至 1.5 Hz。步骤 5 可选一至两份未参与拟合的历史录包，按各自实际 PD 独立回放，逐关节取较大 RMSE 判定。详见 [工作台手册](docs/TWIN_FIRST_WORKFLOW.md)。

本目录将参考工程 `pace-sim2real-mjlab` 的 CMA-ES 动力学参数辨识完整落地为 **零命令行可视化 Web 平台（端口 `8088`）**，支持 **先连 `8082` 数字孪生仿真跑通全流程，再一键无缝切换至实机硬件**（底层 100% 共用同一套电机控制接口与安全护栏）。

## 快速启动（仅需两条启动命令，其余全在浏览器点按钮）

```bash
# 终端 1：启动 3D 数字孪生（默认端口 8082，伴生 PACE 仿真电机接口桥 8083）
python3 digital_twin/launch.py

# 终端 2：启动独立 PACE 可视化辨识平台（默认端口 8088）
python3 02-real2sim-pace/launch_web.py
```

打开浏览器访问 **<http://127.0.0.1:8088>**，详细图文操作请阅读 **[Real2Sim PACE 可视化操作指南](docs/TWIN_FIRST_WORKFLOW.md)**。

## 核心目录说明

- `web/` & `launch_web.py`：独立端口（`8088`）可视化 Web 工作台（模式切换、连接核对、仿真真值注入、STL 预检、现场安全勾选、一键训练/跨增益采集、实时曲线、CMA-ES 拟合、独立验证与安全导出）。
- `common/`：配置 SSOT、Motor↔URDF 双向换算、安全轨迹生成、8 重实时护栏、统一电机控制契约 `BaseRigInterface`（`TwinRemotePaceRig` 连 `8082` 数字孪生 / `DMCanFDRig` 连实机双路 `USB2CANFD_D`）。
- `excitation/`：仿真与实机 100% 共用的安全采集与 200 Hz 重采样质检。
- `pace_fit/`：原生 MuJoCo CMA-ES 辨识拟合与跨增益独立验证。
- `evaluation/` & `export_to_mjlab/`：跨增益验收门禁（RMSE ≤ 0.035 rad ≈ 2.0°）与防污染导出（仿真标记 `SIMULATED` 禁止覆盖实机真源）。
- `docs/`：可视化操作指南 [TWIN_FIRST_WORKFLOW.md](docs/TWIN_FIRST_WORKFLOW.md)、机械零点标定手册 [OPERATION_MANUAL.md](docs/OPERATION_MANUAL.md) 与高清架构配图。
- `tests/`：契约测试、流水线测试与「8082 数字孪生 ↔ 8088 PACE Web」全 6 步端到端联调测试。
