# Stage 01 · `01-motors`（电机底层通信、标定与总线摸底）

## 本阶段目标

1. 打通 **双路单通道 USB2CANFD（`can_lower` 腿部 10 电机 + `can_upper` 臂 8/头 2 电机）** 与 **3 颗舵机** 的 Python 底层收发。
2. 校验三款达妙电机的 MIT 编解码量程（特别注意 `DM3507` 与 `DM4310/P` 不同）与 23 个关节的零点/正方向。
3. 实测双路总线的稳定控制频率、往返通信延迟与 PMSM 转矩-转速包络，写入 [`configs/`](../configs/) 供后续阶段消费。

## 目录说明

| 子目录 | Git 追踪方式 | 说明 |
| :--- | :--- | :--- |
| `calibration/` | **直接追踪** | 三款达妙电机固定/无固定空载上位机标定截图（已整理为英文目录） |
| `bench_id/` | **直接追踪** | 存放总线延迟测试、20 电机在线扫描、MIT 量程核验、PMSM 包络提取脚本 |
| `dm-motor-sdk/` | `.gitignore` + 链接 | 上游 [dmBots/dm-motor-sdk](https://github.com/dmBots/dm-motor-sdk)（推荐提交 `bbcb903`），通过 `bash scripts/fetch_external_deps.sh` 获取 |
| `motor-debugging-tool/` | `.gitignore` + 链接 | 上游 [dmBots/motor-debugging-tool](https://github.com/dmBots/motor-debugging-tool)（~738 MB），加 `--all` 可选下载 |
| `specs/` | `.gitignore` + 链接 | 三款电机手册/2D/3D 模型仓（~525 MB），见 [`specs/README.md`](specs/README.md) |

## 下一步待实现脚本（建议在 `feat/01-can-bench` 分支推进）

- `bench_id/scan_dual_can.py`：按 `configs/robot_topology.yaml` 扫描 `can_lower`（10 颗）与 `can_upper`（10 颗）并打印序列号、固件版本与错误码。
- `bench_id/measure_can_latency.py`：实测单路 10 电机满载通信帧率、往返延迟均值与 P99 抖动。
- `bench_id/extract_pmsm_envelope.py`：读取 `configs/actuators/nominal_actuators.yaml` 计算三款电机在当前电池电压下的转矩-转速饱和包络。
