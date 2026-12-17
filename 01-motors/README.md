# Stage 01 · `01-motors`（电机底层通信、标定与总线摸底）

## 本阶段目标

1. 按 [`docs/hardware/udev.md`](../docs/hardware/udev.md) 固定 4 个 USB 串口：`/dev/can_lower`（腿 10 电机）、`/dev/can_upper`（臂 8 + 头 2 电机）、`/dev/ds_ttl`（3 颗德晟 DSPower 舵机）、`/dev/usb_imu`（HiPNUC HI13）。
2. 基于普通达妙 **USB2CAN 串口帧协议（`921600`，30B 发 / 16B 收）** 构建线程安全、带故障码与温度解析的双总线 Python 驱动，并校验 `DM3507 (12.566/50/5)` 与 `DM4310/P (12.5/30/10)` MIT 量程。
3. 实测单路 10 颗电机稳定刷新频率（目标 **150~200 Hz**）、往返延迟与丢包率，确认全部 23 关节零点与正方向，并提取 PMSM 转矩-转速包络。

## 目录说明

| 子目录 | Git 追踪方式 | 说明 |
| :--- | :--- | :--- |
| `dm_control_python/` | **直接追踪（已修复维护）** | 基于 `cmjang/DM_Control_Python` 深度修复后的达妙普通 USB2CAN 串口驱动（见下方已修复列表） |
| `test/` | **直接追踪** | 针对 `0x11/0xA1`、`0x12/0xA2` 的 4 步渐进式 MIT 联调与帧率压测脚本 |
| `calibration/` | **直接追踪** | 三款达妙电机固定/无固定空载上位机标定截图 |
| `bench_id/` | **直接追踪** | 存放 20 电机在线扫描、全总线延迟压测与 PMSM 包络提取脚本 |
| `dm-motor-sdk/` | `.gitignore` + 链接 | 上游 [dmBots/dm-motor-sdk](https://github.com/dmBots/dm-motor-sdk)（**仅支持 USB2CANFD V2 / SocketCAN**，不兼容普通 USB2CAN，保留作协议与未来升级参考） |
| `motor-debugging-tool/` | `.gitignore` + 链接 | 上游 [dmBots/motor-debugging-tool](https://github.com/dmBots/motor-debugging-tool)（~738 MB），加 `--all` 可选下载 |
| `specs/` | `.gitignore` + 链接 | 三款电机手册/2D/3D 模型仓（~525 MB），见 [`specs/README.md`](specs/README.md) |

## ✅ `dm_control_python/DM_CAN.py` 已修复的 5 处隐患（相对上游原版）

1. **`LIMIT_MIN_MAX` 失效回绕**：已修复为带返回值安全 clamp，杜绝越界指令 `uint16` 回绕。
2. **缺失 `DM4310P` / `DM3507` 型号**：已补齐 `DM4310P = 12 ([12.5, 30, 10])` 与 `DM3507 = 13 ([12.566, 50, 5])`。
3. **类变量 `send_data_frame` 多线程踩踏**：改为每实例独立缓冲区 + `_io_lock` 线程锁，支持双总线并发。
4. **故障码/温度反馈与 ID 混查**：独立维护 `tx_motors_map / rx_motors_map`，完整解析 `ERR`、`T_mos`、`T_rotor`、`rx_count` 与 `age_ms`。
5. **多电机参数包与状态包交错丢帧**：`recv_set_param_data()` 收到非参数状态帧时自动转交 `__process_packet()` 解析，不再静默丢弃。
