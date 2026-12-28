# 06 · Real2Sim Short-Horizon Rollout（实机日志反向短时推演与可视化诊断）

本模块将 `05-real-deploy/telemetry/recordings/*.npz` 中的 **200 Hz 实机黑匣子录包**反向注入 `v038_pace_v3`（及 `v2`/`v4`）纯 MuJoCo 物理仿真环境，完成 **L0 策略一致性核对、L1 开环动作短时推演、L2 闭环策略短时推演、滑窗批量评测与 Real2Sim 参数敏感度扫描**，并提供仿 `04-sim2sim-onnx` 风格的 **Viser 3D 双机器人可视化与交互式曲线控制界面**。

详细技术架构、数学公式与实机标定规范见 [DESIGN.md](DESIGN.md)。

---

## 1. 模块定位与核心功能

| 层级 | 名称 | 核心机制 | 回答什么工程问题 |
| :---: | :--- | :--- | :--- |
| **L0** | 策略单步核对（Parity） | 将实机 log 的 `(q, dq, quat, gyro, cmd_vel)` 喂入离线 ONNX，对比 `q_des_onnx` 与 `q_des_real` | 部署链路（观测、坐标系、增益、限幅）是否与离线模型一致？ |
| **L1** | 开环动作短时推演（Open-Loop） | 在 $t_0$ 用实机状态初始化 MuJoCo，未来 $H$ 秒严格回放实机记录的 `q_des / dq_des / kp / kd / tau_ff` | 剥离策略影响后，纯物理 / 执行器 / 接触的 Sim2Real Gap 有多大、出在哪个关节？ |
| **L2** | 闭环策略短时推演（Closed-Loop） | 在 $t_0$ 用实机真实高危状态初始化 MuJoCo，未来 $H$ 秒交由 ONNX 策略闭环接管 | 当机器人进入实机真实边缘姿态时，当前/新训练策略能否救回？ |
| **Batch** | 滑窗批量评估 & 参数敏感度扫描 | 沿整段实机轨迹滑动短窗统计分布，并扫描 CoM 偏移、摩擦 $\mu$、阻尼与延迟 | 哪些物理参数最显著缩小 Real-to-Sim 误差？最差工况窗口在哪？ |

---

## 2. 目录结构

```text
06-real2sim-rollout/
├── README.md                     # 本文件：使用指南与快速上手
├── DESIGN.md                     # 详细方案文档（数学公式、初始化、L0/L1/L2 协议、Real2Sim 闭环）
├── run_rollout_viewer.py         # 启动 Viser 3D 双机器人可视化 + 底部同步曲线工作台
├── run_batch_eval.py             # CLI 批量滑窗评测、参数敏感度扫描与报告导出
├── rollout_core/
│   ├── _paths.py                 # 路径引导（复用 04-sim2sim-onnx/policy_core，零 mjlab 依赖）
│   ├── log_loader.py             # 实机 .npz/.json 加载、连续段切分、增益/异常预检
│   ├── state_init.py             # 精确碰撞几何 FK 贴地高度 z0 + 支撑端无滑移初速度 v0 估计
│   ├── physics_rollout.py        # L0 / L1 / L2 核心推演引擎（200 Hz MuJoCo + 实机增益/延迟注入）
│   ├── metrics.py                # 误差指标计算、滑窗批量评估、Real2Sim 物理参数敏感度扫描
│   └── viewer/
│       ├── viser_rollout.py      # Viser 3D 双机器人渲染（实色仿真 + 半透明实机幽灵）与右侧控制栏
│       └── web_assets/           # 底部交互式实机 vs 仿真同步波形、误差柱状图与时间轴面板
└── tests/
    └── test_rollout_pipeline.py  # 自动化单测（不依赖硬件、覆盖真实录包端到端校验）
```

---

## 3. 快速上手

> 所有脚本均内置 `_auto_reexec()`，若系统默认 `python3` 缺少 `viser` / `onnxruntime`，会自动切换到 `02-real2sim-pace/configs/pace_v038.yaml` 中配置的 `.venv` 解释器（也可通过 `PIKACHU_SIM2REAL_PYTHON` 指定）。

### 3.1 启动 Viser 交互式可视化工作台

```bash
# 默认加载最新的实机 RL 录包并开启 Viser（默认 http://localhost:8086）
python3 06-real2sim-rollout/run_rollout_viewer.py

# 指定具体录包、模式（L1/L2）、起始时间与窗口长度
python3 06-real2sim-rollout/run_rollout_viewer.py \
  --npz 05-real-deploy/telemetry/recordings/20261225_203857_132653_l4_biped_hold.npz \
  --mode L1 \
  --t0 110.0 \
  --horizon 1.0 \
  --port 8086
```

启动后在浏览器打开 `http://localhost:8086`，你可以：
- **3D 视口双机器人对比**：实色 Pikachu 为 **MuJoCo 推演结果（Sim）**，半透明青色幽灵为 **实机录包姿态（Real）**；支持 **重叠对比（Overlay）** / **并排对比（Side-by-Side）** / **仅仿真** / **仅实机** 一键切换，并标出机身 CoM 投影点。
- **右侧 Viser 控制面板**：切换录包与 `RL_POLICY`/`STAND_UP` 连续段、调节 `t0` / 窗口 `H`、一键跳到「急停前 2s」或「最差误差窗口」、实时调节 **CoM 偏移 `(dx, dy, dz)`、地面摩擦 `μ`、阻尼/摩擦倍率、实机 `data_age_ms` 延迟注入**，并可触发滑窗批量扫描或 CoM/摩擦灵敏度扫描。
- **底部同步波形面板**：完整展示当前推演窗口内 **Real（实线） vs Sim（虚线） vs `q_des`（点线）**，支持切换 `q / dq / tau / IMU 姿态 / 重力投影 / 陀螺仪 / L0 策略核对 / 23 轴误差排行`，并带与 3D 动画实时联动的**时间轴游标（点击图表任意位置直接定位 3D 帧）**。

### 3.2 命令行批量滑窗评估 & 参数敏感度扫描

```bash
# 对单条录包的 RL 段跑滑窗批量 L1 评估（默认 H=0.8s, stride=0.4s）并保存报告
python3 06-real2sim-rollout/run_batch_eval.py \
  --npz 05-real-deploy/telemetry/recordings/20261225_203857_132653_l4_biped_hold.npz \
  --mode L1 \
  --horizon 0.8 \
  --stride 0.4 \
  --sweep

# 复盘 BUG-103 急停前最后 5 秒
python3 06-real2sim-rollout/run_batch_eval.py \
  --npz 05-real-deploy/telemetry/recordings/20261225_212453_989831_l4_biped_hold.npz \
  --last-seconds 5.0 \
  --horizon 0.5 \
  --stride 0.25
```

### 3.3 运行自动化测试

```bash
/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu/.venv/bin/pytest 06-real2sim-rollout/tests -v
```

---

## 4. 安全与数据约束

- 本模块 **100% 纯离线只读**，不访问任何 CAN / 串口 / 物理电机硬件，严格遵守仓库 `AGENTS.md` 物理红线。
- 实机存在吊绳拉扯或人手轻扶的片段会引入未建模外力，做 Real2Sim 参数辨识时请优先筛选确认自主着地的片段，并结合日志中 `kp/kd` 差异和 `servo_torque` 状态综合判读。
