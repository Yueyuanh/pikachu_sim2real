# `digital_twin/` — Pikachu V038 统一数字孪生 & 软硬件标准中枢

> **工程定位**：不仅是实时 3D 可视化映射工具，更是整个 `pikachu_sim2real` 仓库贯穿 Stage 01 ~ Stage 05 的**软硬件统一标准平台**——所有硬件映射（20 颗达妙电机 4 路 CAN + 3 舵机 + HiPNUC IMU）、零点与方向验证、悬空 PACE 扫频预演、地面物理落地仿真及后续 ONNX 策略实验，均统一基于同一套 `mjlab` V038 骨架与状态契约，**先在数字孪生验证通过，再上真机！**

## 核心特性

1. **后端基于 `mjlab` (Pikachu V038 MJCF)**：
   - 严格沿用 `mjlab_pikachu` 的 `POLICY_ACTION_JOINT_NAMES`（23-DoF 唯一顺序）、`BIPED_JOINT_POS`、`CRAWL_JOINT_POS` 与 `MjlabViserScene` 3D 渲染；
   - 自动检测 `configs/actuators/identified_pace.yaml`：一旦 Stage 02 PACE 辨识完成（`status: IDENTIFIED`），地面物理模式自动注入实测电枢惯量、粘滞阻尼与库伦摩擦！
2. **四大模式实时热切换（无需重启 Viser）**：
   - **`sync_mirror`（同步映射 · Real Mirror）**：接入两台 `USB2CANFD_D` 4 通道（**全程 `0xCC`/`0xFD` 无力矩只读，绝不使能电机**）+ HiPNUC HI13 串口 IMU，实时 1:1 驱动 3D 模型，手掰真机即可肉眼验证方向与限位偏置零点，支持「热重载标定」。
   - **`in_air`（悬空固定 · In-Air）**：固定 `base_link` 在 `z = 0.65 m`（可选融合真实 IMU 旋转机身），提供 23 关节 STL 安全滑块、4 大标准姿态一键切换、`L2/L4/L5` 无干涉 PACE Chirp 扫频预演。
   - **`on_ground`（地面物理 · On-Ground）**：完整 6-DoF 浮动基座 + MuJoCo 地面碰撞接触 + 23-DoF PD 控制，支持水平推力扰动测试与后续 ONNX 策略落地验收。
   - **`replay`（轨迹回放 · Replay）**：一键载入 `02-real2sim-pace/datasets/` 下的 `raw_hardware_log.npz` 或 `chirp_data.pt` 进行倍速回放与误差复盘。
3. **HiPNUC IMU 零依赖原生接入**：
   - 直接复用 `sensors/hipnuc-imu/products/python/src/hipnuc/decoder.py` 官方解码器（支持 `HI91 / HI83 / NMEA`），搭配 Linux 标准库 `termios` 非阻塞读取，在 `mjlab_pikachu/.venv` 下无需安装 `pyserial` 即插即用；
   - 支持界面实时微调 IMU 安装偏置 `Roll / Pitch / Yaw (°)` 与一键「Yaw 归零」。
4. **1:1 复用 `mjlab/sim2sim` 场景配置 + 悬空移位机工装 + Apple Liquid Glass UI**：
   - **完整复用 `mjlab/sim2sim` 场景规范**：采用 `mjlab/scene/scene.xml` 与 `TerrainEntityCfg` 同源配置——无限延伸深蓝棋盘格地面（`size="0 0 0.05"`、`texrepeat="4 4"`、`rgb1=(0.2,0.3,0.4)` / `rgb2=(0.1,0.2,0.3)`）、`sun` 平行主光实时阴影、`headlight` 随动头灯、多色部位高亮 V038 机器人，并集成 `mjlab` 官方 **`SkyboxControls`**（支持 `纯黑` + 本地 7 套 360° 摄影天空盒及地面投影）；
   - **贴地移位机 + 手臂后方横轴 + 2 条竖直吊绳 + 后方双硬支撑杆**（[`ui/hanging_rig.py`](ui/hanging_rig.py) & [`assets/lifting_machine/`](assets/lifting_machine/)）：
     - 移位机四轮严格贴地（`z = 0`），机器人在悬空模式下离地（`base_link z = 0.65 m`）；
     - 手臂后方横轴（`local x=-0.005, z=+0.166`）两侧拉出 **2 条基本竖直的吊绳**（`|y|=0.178 m`，在头部宽边界 `±0.161 m` 之外，无任何头部干涉），`base_link` 后背通过 **2 根硬质支撑杆**直连移位机立柱横梁；纯视觉无碰撞，切至 **`ON_GROUND`** 时自动隐藏；
   - **左侧 Apple Liquid Glass 状态栏**：
     - 上方卡片为模式/FPS/IMU 姿态/4 通道 CAN 计数与安全状态；
     - 下方卡片为 **「20 电机实时状态」** 监看表（支持 `全部 / 左腿 / 右腿 / 左臂 / 右臂+头` 分栏筛选与折叠，纯 CSS 状态圆点，零 emoji，18 Hz 平滑更新）；
   - **右侧液态玻璃控制栏**：
     - 顶部常驻「快捷联调与紧急急停」：`紧急急停 (连发 3×0xFD 失能)` 红键、`电机在线检测`、`一键同步状态`、`同步断连`；
     - 「电机一键设零 (0xFE · 会话多重确认)」：启动默认锁定，完成 3 步确认后本会话其余电机均可一键设零，重启自动重锁；
   - **底部实时多参数叠加曲线（默认折叠）**：左下角点击「展开底部实时曲线」即可展开，支持多选勾选叠加 `q / dq / τ / 温度 / IMU` 与任意多颗电机，按 **`Z`** 一键显隐全部 UI。

---

## 快速启动命令

> `launch.py` 会自动检测并无缝切入 `mjlab_pikachu/.venv/bin/python`，直接用系统 `python3` 运行即可！

```bash
# 1) 真机整机 20 电机 + HiPNUC IMU 实时同步映射（全程无力矩，上电后手掰核对方向与零点）
python3 digital_twin/launch.py --mode sync_mirror --hw --imu

# 2) 纯离线体验：模拟 20 电机 + 模拟 IMU 演示同步映射与液态玻璃 HUD
python3 digital_twin/launch.py --mode sync_mirror --mock-hw --mock-imu

# 3) 悬空固定基座模式（手动 23 关节滑块 / 姿态切换 / L2~L5 安全 Chirp 预演）
python3 digital_twin/launch.py --mode in_air

# 4) 地面物理仿真模式（落地双足站立、前/侧推扰动抗干扰测试）
python3 digital_twin/launch.py --mode on_ground

# 5) 指定端口或 IMU 串口启动
python3 digital_twin/launch.py --mode sync_mirror --hw --imu --imu-port /dev/ttyUSB0 --port 8088
```

启动后在浏览器打开 **`http://127.0.0.1:8080`**（按键盘 **`Z`** 一键隐藏/显示全部液态玻璃界面，专注观看 3D 模型）。

---

## 目录结构与实验插件扩展规范

```text
digital_twin/
├── launch.py                        # 一键启动入口（自动路由至 mjlab venv）
├── configs/
│   ├── twin_config.yaml             # Viser 端口、IMU 串口/安装偏置、PD 增益与安全阈值配置
│   └── real2twin_mapping.yaml       # 真实机器人 <-> 数字孪生 23-DoF 方向/零偏映射参数表（支持热重载）
├── core/
│   ├── state_bus.py           # 软硬件统一标准契约 (RobotStateSnapshot / RobotCommand / TwinMode)
│   ├── imu_driver.py          # HiPNUC HI13/HI91/HI83 实时串口驱动 + MockImuDriver
│   ├── hardware_bridge.py     # 双路 USB2CANFD_D 4 通道只读镜像 + 标定热重载 + MockHardwareMirror
│   ├── mjlab_backend.py       # mjlab / MuJoCo 4 态统一引擎（自动注入 PACE 参数）
│   └── experiment_hooks.py    # 统一实验插件接口 (TwinExperiment) 与内置 Chirp/Sine/Replay 插件
├── ui/
│   ├── liquid_glass.{css,html,js}  # Apple Liquid Glass 液态玻璃主题与悬浮 Telemetry HUD
│   └── viser_app.py           # Viser 服务端主应用
└── tests/
    └── test_digital_twin.py   # 全模块离线自动化单元测试
```

### 接入自定义实验 / ONNX 策略示例

任何新算法只需继承 `digital_twin.core.experiment_hooks.TwinExperiment` 并实现 `compute_command(state: RobotStateSnapshot, dt: float) -> RobotCommand`，即可在 `IN_AIR` 和 `ON_GROUND` 两种模式下零改动完成可视化与物理验收：

```python
from digital_twin.core.experiment_hooks import TwinExperiment
from digital_twin.core.state_bus import RobotCommand, RobotStateSnapshot

class MyOnnxPolicyExperiment(TwinExperiment):
    name = "my_onnx_policy"
    def compute_command(self, state: RobotStateSnapshot, dt: float) -> RobotCommand:
        # state.joint_pos (23,), state.joint_vel (23,), state.imu.quat_wxyz (4,), state.imu.gyro_rad_s (3,)
        q_des = ...
        return RobotCommand(q_des=q_des)
```
