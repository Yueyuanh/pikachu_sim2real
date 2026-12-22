# Stage 01 · `01-motors`（电机底层通信、标定与总线摸底）

## 本阶段目标

1. 按 [`docs/hardware/udev.md`](../docs/hardware/udev.md) 固定 4 个 USB 串口：`/dev/can_lower`、`/dev/can_upper`、`/dev/ds_ttl`（3 颗德晟 DSPower 舵机）、`/dev/usb_imu`（HiPNUC HI13）。
2. 基于已修复的 [`dm_control_python_v1/DM_CAN.py`](dm_control_python_v1/DM_CAN.py)（普通 USB2CAN 串口驱动）或新购双路 CAN 模块对应驱动，稳定跑通多电机 MIT 控制与状态监控。
3. 实测不同挂载数量下的刷新率、延迟与收帧率，记入 [`bench_id/bench_log.md`](bench_id/bench_log.md)，确认全部 23 关节零点与正方向并提取 PMSM 包络。

---

## 目录说明

| 子目录 | Git 追踪方式 | 说明 |
| :--- | :--- | :--- |
| `dspower/` | **追踪维护代码、文档与小型记录，厂商资料本地忽略** | [DSPower 舵机入口](dspower/README.md)：串口诊断、辨识方案、DS-R003E 候选模型与实机记录 |
| `dm_control_python_v1/` | **直接追踪（已修复维护）** | 基于 `cmjang/DM_Control_Python` 深度修复后的达妙普通 USB2CAN 串口驱动（见下方已修复列表） |
| `test/` | **直接追踪** | 4 步渐进式 MIT 联调与帧率压测脚本，详细用法见 [`test/README.md`](test/README.md) |
| `sysid_free/` | **直接追踪代码与文档，忽略本地录包** | [网页空载辨识台](sysid_free/README.md) · 查串口、预览完整实验计划、单次采集、急停与拟合报告 |
| `calibration/` | **直接追踪** | 三款达妙电机固定/无固定空载上位机标定截图 |
| `bench_id/` | **直接追踪** | 存放实测基准日志 [`bench_log.md`](bench_id/bench_log.md)、20 电机在线扫描、延迟压测与 PMSM 包络脚本 |
| `dm-motor-sdk/` | `.gitignore` + 链接 | 上游 [dmBots/dm-motor-sdk](https://github.com/dmBots/dm-motor-sdk)（**仅支持 USB2CANFD V2 / SocketCAN**，不兼容普通 USB2CAN，保留作协议与新双路 CANFD 适配参考） |
| `motor-debugging-tool/` | `.gitignore` + 链接 | 上游 [dmBots/motor-debugging-tool](https://github.com/dmBots/motor-debugging-tool)（~738 MB），加 `--all` 可选下载 |
| `specs/` | `.gitignore` + 链接 | 三款电机手册/2D/3D 模型仓（~525 MB），见 [`specs/README.md`](specs/README.md) |

---

## 已接入测试电机参数总表（累计维护，新增只追加不删旧项）

> 唯一真源见 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml) 与 [`configs/actuators/nominal_actuators.yaml`](../configs/actuators/nominal_actuators.yaml)。

| 参数键 (`--motor`) | TX / RX ID | 关节名 | 电机型号 | 减速比 | MIT 量程 (`P/V/T`) | 标定电参数 (`R / L / λ`) | 推荐阻尼 `Kd` | 推荐正弦 (`Kp / Kd / amp / freq`) | 安全保护阈值 (`err / MOS / 线圈`) |
| :---: | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`11`** | `0x11 / 0xA1` | `left_hip_pitch` | `DM4310P` | `10:1` | `12.5 / 30 / 10` | `584.6 mΩ / 155 uH / 4.48 mWb` | `0.50` | `Kp=8.0, Kd=0.8, 0.3 rad, 0.5 Hz` | `0.8 rad / 70°C / 80°C` |
| **`12`** | `0x12 / 0xA2` | `left_hip_roll` | `DM4310` | `10:1` | `12.5 / 30 / 10` | `639.8 mΩ / 161 uH / 4.52 mWb` | `0.50` | `Kp=8.0, Kd=0.8, 0.3 rad, 0.5 Hz` | `0.8 rad / 70°C / 80°C` |
| **`33`** | `0x33 / 0xC3` | `left_arm_yaw` | **`DM3507`** | **`7:1`** | **`12.566 / 50 / 5`** | `1059 mΩ / 241 uH / 2.84 mWb` | **`0.20`** | **`Kp=4.0, Kd=0.3, 0.3 rad, 0.5 Hz`** | `0.8 rad / 70°C / 80°C` |

> **组合快捷参数**：`--motor both` = `11 + 12`；`--motor all` = `11 + 12 + 33`（默认）。后续接入新电机时继续在上方表格追加新行，同时保留所有历史行与对应测试命令。

### 常用联调入口速查

```bash
# 1. 只读寄存器与状态（不使能，绝对安全）
python3 01-motors/test/test_01_read_status.py --motor all

# 2. 单电机正弦测试（每颗独立命令均保留）
python3 01-motors/test/test_03_mit_sine.py --motor 11 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
python3 01-motors/test/test_03_mit_sine.py --motor 12 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
python3 01-motors/test/test_03_mit_sine.py --motor 33 --amp 0.3 --freq 0.5 --kp-3507 4.0 --kd-3507 0.3

# 3. 多电机联合正弦测试与刷新率压测
python3 01-motors/test/test_03_mit_sine.py --motor both --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
python3 01-motors/test/test_03_mit_sine.py --motor all  --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
python3 01-motors/test/test_04_rate_benchmark.py --motor all --mit-zero --cycles 500
```

---

## ✅ `dm_control_python_v1/DM_CAN.py` 已修复的 5 处隐患（相对上游原版）

1. **`LIMIT_MIN_MAX` 失效回绕**：已修复为带返回值安全 clamp，杜绝越界指令 `uint16` 回绕。
2. **缺失 `DM4310P` / `DM3507` 型号**：已补齐 `DM4310P = 12 ([12.5, 30, 10])` 与 `DM3507 = 13 ([12.566, 50, 5])`。
3. **类变量 `send_data_frame` 多线程踩踏**：改为每实例独立缓冲区 + `_io_lock` 线程锁，支持双总线并发。
4. **故障码/温度反馈与 ID 混查**：独立维护 `tx_motors_map / rx_motors_map`，完整解析 `ERR`、`T_mos`、`T_rotor`、`rx_count` 与 `age_ms`。
5. **多电机参数包与状态包交错丢帧**：`recv_set_param_data()` 收到非参数状态帧时自动转交 `__process_packet()` 解析，不再静默丢弃。
