# `01-motors/test` — 达妙电机 MIT 安全联调测试脚本

本目录针对当前已接线的两颗下肢电机编写了**从只读到闭环跟踪的 4 步渐进式安全测试脚本**（全部基于已修复 Bug 的 [`01-motors/dm_control_python/DM_CAN.py`](../dm_control_python/DM_CAN.py)）：

- **`0x11 / 0xA1`**：`left_hip_pitch`（`DM4310P`，MIT 量程 `12.5 / 30 / 10`）
- **`0x12 / 0xA2`**：`left_hip_roll`（`DM4310`，MIT 量程 `12.5 / 30 / 10`）

> 所有脚本默认自动探测 `/dev/can_lower`（若尚未配置 udev，自动回退 `/dev/ttyACM0`，也可用 `--port /dev/ttyACM0` 手动指定）。测试前请确保电机已可靠固定或输出轴悬空无干涉。

---

## 推荐按顺序执行

### Step 1：只读寄存器与实时状态自检（不使能，绝对安全）

```bash
python3 01-motors/test/test_01_read_status.py --motor both
```

- 检查 `CTRL_MODE`、`PMAX/VMAX/TMAX`、`MST_ID/ESC_ID` 是否与标定一致；
- 手掰两颗电机，确认 `0x11` 与 `0x12` 角度各自独立变化、不串 ID，且 `T_mos / T_rotor` 与 `err` 显示正常。

### Step 2：MIT 零力 + 柔和阻尼首测

```bash
python3 01-motors/test/test_02_mit_damping.py --motor both --kd 0.5
```

- 先跑 3 s 零力（`kp=0, kd=0`），再跑 8 s 柔和阻尼（`kp=0, kd=0.5`）；
- 手掰有平滑阻尼感、无异常抖动或报错即通过；随时可 `Ctrl+C` 自动失能退出。

### Step 3：MIT 小幅低频正弦跟踪测试（以当前上电位置 `q0` 为基准，防跳变）

```bash
# 先单颗测试 0x11 (DM4310P)
python3 01-motors/test/test_03_mit_sine.py --motor 11 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8

# 再单颗测试 0x12 (DM4310)
python3 01-motors/test/test_03_mit_sine.py --motor 12 --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8

# 最后两颗同步测试
python3 01-motors/test/test_03_mit_sine.py --motor both --amp 0.3 --freq 0.5 --kp 8.0 --kd 0.8
```

- 含 0.5 s 刚度平滑抬升、跟踪误差超限（`0.8 rad`）、温度超限（MOS `70°C` / 线圈 `80°C`）、通信超时（`100 ms`）自动急停失能。

### Step 4：单路普通 USB2CAN 刷新率与延迟压测

```bash
# 当前 2 颗电机压测（不使能安全模式）
python3 01-motors/test/test_04_rate_benchmark.py --motor both --cycles 500

# 当前 2 颗电机零力 MIT 压测
python3 01-motors/test/test_04_rate_benchmark.py --motor both --mit-zero --cycles 500

# 后续接满腿部 10 颗电机一键压测
python3 01-motors/test/test_04_rate_benchmark.py --mit-zero --cycles 500 \
  --ids 11:A1,12:A2,13:A3,14:A4,15:A5,21:B1,22:B2,23:B3,24:B4,25:B5
```
