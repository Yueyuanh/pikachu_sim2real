# Pikachu 23-DoF 执行器编号与总线分配表

> 本文件为人类可读硬件接线参考；程序加载的**单一真源**请以 [`configs/robot_topology.yaml`](../../configs/robot_topology.yaml) 为准，修改 ID 或接线后须同步更新两处。

## 总线架构总览

- **总自由度**：**23 DoF**（20 颗达妙 PMSM 电机 + 3 颗舵机，全身统一由策略联合控制）
- **CAN Bus 0（`can_lower` / 单路 USB2CANFD #1）**：腿部 **10 颗**达妙电机（`0x11~0x15`、`0x21~0x25`）
- **CAN Bus 1（`can_upper` / 单路 USB2CANFD #2）**：手臂 **8 颗** + 头部 **2 颗**，共 **10 颗**达妙电机（`0x31~0x34`、`0x41~0x44`、`0x51~0x52`）
- **Servo Bus（`servo_bus`）**：**3 颗**舵机（串口/总线接口，具体型号与 ID 见下方待填表）

---

## 1. 腿部 · 10 颗电机（`can_lower` · USB2CANFD #1）

| 关节 | 电机型号 | 左侧 L TX | 左侧 L RX | 右侧 R TX | 右侧 R RX | MIT 量程 (`P/V/T`) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `hip_pitch` | `DM4310P` | `0x11` | `0xA1` | `0x21` | `0xB1` | `12.5 / 30 / 10` |
| `hip_roll` | `DM4310` | `0x12` | `0xA2` | `0x22` | `0xB2` | `12.5 / 30 / 10` |
| `hip_yaw` | `DM4310` | `0x13` | `0xA3` | `0x23` | `0xB3` | `12.5 / 30 / 10` |
| `knee` | `DM4310` | `0x14` | `0xA4` | `0x24` | `0xB4` | `12.5 / 30 / 10` |
| `ankle_pitch` | `DM4310` | `0x15` | `0xA5` | `0x25` | `0xB5` | `12.5 / 30 / 10` |

## 2. 手臂 · 8 颗电机（`can_upper` · USB2CANFD #2）

| 关节 | 电机型号 | 左侧 L TX | 左侧 L RX | 右侧 R TX | 右侧 R RX | MIT 量程 (`P/V/T`) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `arm_pitch` | `DM4310P` | `0x31` | `0xC1` | `0x41` | `0xD1` | `12.5 / 30 / 10` |
| `arm_roll` | `DM4310` | `0x32` | `0xC2` | `0x42` | `0xD2` | `12.5 / 30 / 10` |
| `arm_yaw` | **`DM3507`** | `0x33` | `0xC3` | `0x43` | `0xD3` | **`12.566 / 50 / 5`** |
| `elbow` | `DM4310` | `0x34` | `0xC4` | `0x44` | `0xD4` | `12.5 / 30 / 10` |

> **注意**：左右 `arm_yaw` 采用 `DM3507`，其 MIT 编解码幅值（`PMAX=12.566, VMAX=50, TMAX=5`）及减速比（`7:1`）均不同于 `DM4310 / DM4310P`（`12.5 / 30 / 10`，`10:1`）。

## 3. 头部 · 2 颗电机（`can_upper` · USB2CANFD #2）

| 关节 | 电机型号 | TX | RX | MIT 量程 (`P/V/T`) |
| :--- | :--- | :--- | :--- | :--- |
| `head_pitch` | `DM4310` | `0x51` | `0xE1` | `12.5 / 30 / 10` |
| `head_roll` | `DM4310` | `0x52` | `0xE2` | `12.5 / 30 / 10` |

## 4. 舵机关节 · 3 颗舵机（`servo_bus`）

> 以下 3 颗舵机的具体关节名（如耳部/尾部/颈偏航等）、舵机型号、通信协议与 ID 请按实际装机信息补全，并同步填入 [`configs/robot_topology.yaml`](../../configs/robot_topology.yaml)。

| 序号 | 关节名称（占位，待按 MJCF 替换） | 执行器类型 | 舵机 ID（待填） | 协议 / 接口（待填） | 角度范围（待填） |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | `servo_joint_1` *(TODO)* | `SERVO` | `TBD` | `UART/Bus Servo (TBD)` | `TBD` |
| 2 | `servo_joint_2` *(TODO)* | `SERVO` | `TBD` | `UART/Bus Servo (TBD)` | `TBD` |
| 3 | `servo_joint_3` *(TODO)* | `SERVO` | `TBD` | `UART/Bus Servo (TBD)` | `TBD` |
