# `01-motors/test` — 达妙电机 MIT 安全联调测试脚本（双路 USB2CANFD_D 版）

本目录包含从只读核验到 MIT 正弦跟踪与通信压测的 **4 步渐进式测试脚本**（均采用「一电机一行、按参数类别分栏对齐」的终端表格输出），默认通过共享 Python 驱动 [`01-motors/dmcan_fd/dmcan_bus.py`](../dmcan_fd/dmcan_bus.py)（`ctypes` 绑定 `libdmcan.so`）驱动 **达妙双路 `USB2CANFD_D` (`34b7:6632`，需 V2.0.0+ 固件)**，同时保留 `--backend serial` 兼容老款单路串口 USB2CAN。

## 0. 硬件映射与首次 udev 权限配置

| 总线角色 | 模块型号 | 序列号 (`--sn`) | 4 通道整机接线分配 | udev 节点 |
| :--- | :---: | :--- | :--- | :--- |
| **`can_lower`**（Leg 下半身） | `USB2CANFD_D` | **`B0CA927B448C54187977A7A4D8AA1E98`** | **`ch0` = 左腿 5 颗** (`0x11~0x15`)；**`ch1` = 右腿 5 颗** (`0x21~0x25`) | `/dev/dmcan_lower` |
| **`can_upper`**（Arm+Head 上半身） | `USB2CANFD_D` | **`987313FA003F94271B301410CE4E9CE7`** | **`ch0` = 左臂 4 颗** (`0x31~0x34`)；**`ch1` = 右臂 4 颗 (`0x41~0x44`) + 头部 2 颗 (`0x51~0x52`)** | `/dev/dmcan_upper` |

> **首次使用或调整序列号后（仅需一次）**：安装免 sudo udev 权限并立即生效：
> ```bash
> sudo cp 05-real-deploy/launch/99-pikachu-usb.rules /etc/udev/rules.d/
> sudo udevadm control --reload-rules && sudo udevadm trigger
> python3 01-motors/test/test_01_read_status.py --list-devices
> ```

---

## 0.5 Step 0：整机 20 颗电机在线与失能检测（上电首测推荐，绝不使能！）

整机连线完成后，先运行 [`test_00_scan_robot.py`](test_00_scan_robot.py) 一键检测 **2 台 `USB2CANFD_D` × 4 路 CAN 共 20 颗达妙电机** 是否全部在线、无故障、温度正常，并同步核对 udev 序列号映射。**全程绝不使能电机**（默认先发 `0xFD` 确保失能再发 `0xCC` 探测，加 `--readonly` 连 `0xFD` 也不发）：

```bash
# 1) 整机 20 颗电机失能 + 在线一键扫描（按 左腿/右腿/左臂/右臂+头 4 通道汇总）
python3 01-motors/test/test_00_scan_robot.py

# 2) 纯只读在线扫描（仅发 0xCC 状态查询，不发 0xFD）
python3 01-motors/test/test_00_scan_robot.py --readonly

# 3) 整机扫描 + 自动校验每颗电机固件 MIT 量程 (PMAX/VMAX/TMAX，防 DM3507 混配)
python3 01-motors/test/test_00_scan_robot.py --check-regs

# 4) 仅检测下半身双腿 10 颗 / 仅检测上半身臂+头 10 颗
python3 01-motors/test/test_00_scan_robot.py --bus lower
python3 01-motors/test/test_00_scan_robot.py --bus upper

# 5) 持续监控模式（无力矩状态，手掰任意关节即可实时核对接线与 CAN ID）
python3 01-motors/test/test_00_scan_robot.py --watch
```

---

## 1. 各电机测试参数明细（新增只追加，不删旧项）

| `--motor` | 所属总线 (`robot_topology.yaml`) | TX / RX | 关节名 | 型号 | 减速比 | MIT 量程 (`P/V/T`) | 默认阻尼 `Kd` | 默认正弦 `Kp / Kd` | 默认正弦轨 (`amp / freq / rate`) |
| :---: | :---: | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `11` | `can_lower` (`ch0`) | `0x11 / 0xA1` | `left_hip_pitch` | `DM4310P` | `10:1` | `12.5 / 30 / 10` | `0.50` | `8.0 / 0.80` | `0.30 rad / 0.50 Hz / 200 Hz` |
| `12` | `can_lower` (`ch0`) | `0x12 / 0xA2` | `left_hip_roll` | `DM4310` | `10:1` | `12.5 / 30 / 10` | `0.50` | `8.0 / 0.80` | `0.30 rad / 0.50 Hz / 200 Hz` |
| `33` | `can_upper` (`ch0`) | `0x33 / 0xC3` | `left_arm_yaw` | **`DM3507`** | **`7:1`** | **`12.566 / 50 / 5`** | **`0.20`** | **`4.0 / 0.30`** | `0.30 rad / 0.50 Hz / 200 Hz` |

- **组合选项**：`both` = `11 + 12`；`all` = `11 + 12 + 33`（默认）；支持全机 SSOT 分组 `leg_l / leg_r / legs`（下半身 10 颗）、`arm_l / arm_r / head / upper`（上半身 10 颗）、`full`（全机 20 颗）及逗号列表（如 `--motor 11,12,33`）。
- **通道与设备选择**：
  - `CAN1` 对应 `--channel 0`，`CAN2` 对应 `--channel 1`；若当前 3 颗电机全接在同一口（例如 `CAN1`），统一加 `--channel 0`；
  - 只插 1 台设备时无需传 `--sn`；同时插 2 台设备时可用 `--sn 987313FA003F94271B301410CE4E9CE7` 或 `--sn B0CA927B448C54187977A7A4D8AA1E98` 指定目标设备。
- **波特率模式**：默认经典 CAN `1 Mbps` + 软件 120Ω 终端电阻；若电机已切 1M/5M CANFD，加 `--canfd` 即可。老单路串口可加 `--backend serial --port /dev/ttyACM0` 回退。
- **安全保护**：正弦测试以当前位置 `q0` 为中心防跳变，含 0.5 s 刚度平滑建立，以及误差（`0.8 rad`）、温度（MOS `70°C` / 线圈 `80°C`）、通信超时（`100 ms`）自动急停失能。

---

## 2. 推荐 4 步测试命令（当前 3 颗均接 CAN1 / `--channel 0`，单电机 + 多电机完整保留）

### Step 1：设备枚举 + 只读寄存器与实时状态自检（不使能，绝对安全）

```bash
# 枚举在线双路 USB2CANFD 与权限状态
python3 01-motors/test/test_01_read_status.py --list-devices

# 单颗自检（CAN1 = --channel 0）
python3 01-motors/test/test_01_read_status.py --motor 11 --channel 0
python3 01-motors/test/test_01_read_status.py --motor 12 --channel 0
python3 01-motors/test/test_01_read_status.py --motor 33 --channel 0

# 多颗联合自检
python3 01-motors/test/test_01_read_status.py --motor both --channel 0
python3 01-motors/test/test_01_read_status.py --motor all  --channel 0
python3 01-motors/test/test_01_read_status.py --motor legs --channel 0
```

### Step 2：MIT 零力 + 柔和阻尼首测（架空安全后执行）

```bash
# 单颗阻尼
python3 01-motors/test/test_02_mit_damping.py --motor 11 --channel 0 --kd 0.5
python3 01-motors/test/test_02_mit_damping.py --motor 12 --channel 0 --kd 0.5
python3 01-motors/test/test_02_mit_damping.py --motor 33 --channel 0 --kd-3507 0.2

# 多颗联合阻尼
python3 01-motors/test/test_02_mit_damping.py --motor both --channel 0 --kd 0.5
python3 01-motors/test/test_02_mit_damping.py --motor all  --channel 0 --kd 0.5 --kd-3507 0.2
```

### Step 3：MIT 小幅低频正弦跟踪测试

```bash
# 单颗正弦
python3 01-motors/test/test_03_mit_sine.py --motor 11 --channel 0 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
python3 01-motors/test/test_03_mit_sine.py --motor 12 --channel 0 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
python3 01-motors/test/test_03_mit_sine.py --motor 33 --channel 0 --amp 0.3 --freq 0.5 --kp-3507 4.0 --kd-3507 0.3

# 多颗联合正弦（200 Hz）
python3 01-motors/test/test_03_mit_sine.py --motor both --channel 0 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
python3 01-motors/test/test_03_mit_sine.py --motor all  --channel 0 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8 --kp-3507 4.0 --kd-3507 0.3
```

### Step 4：刷新率与延迟压测（支持硬件批量提交 `send_can_batch`）

```bash
# 2 颗 / 3 颗不使能压测
python3 01-motors/test/test_04_rate_benchmark.py --motor both --channel 0 --cycles 500
python3 01-motors/test/test_04_rate_benchmark.py --motor all  --channel 0 --cycles 500

# 2 颗 / 3 颗 / 10 颗零力 MIT 压测
python3 01-motors/test/test_04_rate_benchmark.py --motor both --channel 0 --mit-zero --cycles 1000
python3 01-motors/test/test_04_rate_benchmark.py --motor all  --channel 0 --mit-zero --cycles 1000
python3 01-motors/test/test_04_rate_benchmark.py --motor legs --channel 0 --mit-zero --cycles 1000

# 同一台设备双路（ch0 + ch1）同时压测示例（如左腿 CAN1 + 右腿 CAN2）
python3 01-motors/test/test_04_rate_benchmark.py --sn B0CA927B448C54187977A7A4D8AA1E98 \
  --mit-zero --cycles 1000 --ids ch0:11:A1,ch0:12:A2,ch1:21:B1,ch1:22:B2
```

### 离线单元测试（无硬件依赖）

```bash
python3 -m unittest 01-motors/test/test_offline_dmcan_fd.py -v
```
