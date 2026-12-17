# Stage 05 · `05-real-deploy`（23-DoF 真机 ONNX 实时部署）

本目录优先以 **Python（`dmc` + `onnxruntime` + 舵机驱动）** 快速打通 23-DoF 全身实机闭环，同时保持清晰接口边界以便后续按需迁移 C++（`libdmc` + ONNX Runtime C++）。

## 子目录职责

- `runtime/`：实时控制主循环——直接导入 [`04-sim2sim-onnx/policy_core`](../04-sim2sim-onnx/README.md) 进行 50 Hz ONNX 推理，并发驱动：
  - `can_lower`（普通 USB2CAN #1 `/dev/can_lower` · 腿部 10 达妙电机 · 150~200 Hz MIT 控制）
  - `can_upper`（普通 USB2CAN #2 `/dev/can_upper` · 手臂 8 + 头部 2 达妙电机 · 150~200 Hz MIT 控制）
  - `servo_bus`（德晟 DSPower `/dev/ds_ttl` · 3 颗舵机 · 50 Hz `SYNC WRITE 0x83` 位置同步）
  - `imu`（HiPNUC HI13 `/dev/usb_imu` · 机身四元数 `wxyz` 与角速度后台线程采样）
- `fsm/`：6 态安全状态机（`IDLE → ZERO_CHECK → DAMPING → STAND_UP → RL_POLICY → E_STOP`）与多维度安全看门狗（阈值定义见 [`configs/deploy/deploy_safety.yaml`](../configs/deploy/deploy_safety.yaml)）。
- `telemetry/`：实机黑匣子录包（原始大文件 `.npz/.h5/.mcap` 已 `.gitignore`）与真机-仿真回放分析脚本，用于向 Stage 02 回流复盘。
- `launch/`：udev 固定串口规则 [`99-pikachu-usb.rules`](launch/99-pikachu-usb.rules) 与一键启动脚本。

## 上机必读

通电前必须逐项完成 [`docs/checklists/real_deploy_safety.md`](../docs/checklists/real_deploy_safety.md)。
