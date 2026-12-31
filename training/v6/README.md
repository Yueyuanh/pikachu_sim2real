# Pikachu V0385 长训（V6 Long-Run）训练逻辑全量梳理与配置说明

> 适用硬件基线：`pikachu_v0385` Body01（实机称重 `11.833 kg`，20 颗达妙 PACE V5 + BAM `head_yaw` + `arm_yaw kp=7.0/kd=0.35` + 零编码器偏置）  
> 适用部署契约：**纯本体 15 帧历史栈 Actor**（`history_length=15`，`0.30 s @ 50 Hz`；`biped 78×15=1170→23`、`crawl 80×15=1200→23`，term-major 排列），零特权输入泄漏，**已验证 100% 原生兼容 `04-sim2sim-onnx/policy_core` 与 `05-real-deploy` C++ 实时后端**。

本目录文件：
- [README.md](README.md)：训练闭环总览、V5→V5.4 历史问题诊断、新增补齐项与长训执行 SOP。
- [v6_longrun_biped.yaml](v6_longrun_biped.yaml)：双足（Biped）5000-update 大长训完整配置（环境 / 观测 / 动作 / 指令采样 / 重构奖励 / DR / 课程 / PPO 超参 / 验收门禁）。
- [v6_longrun_crawl.yaml](v6_longrun_crawl.yaml)：四足（Crawl）4000-update 大长训完整配置（全身碰撞自恢复 + 全向爬行 + 接触刚度 DR）。
- [build_v6_env.py](build_v6_env.py)：将上述 YAML 配置绑定到 `mjlab`（含刚合入的 `dr.geom_contact_profiles`）的配置校验与训练启动桥接脚本。

---

## 一、从 V5 / V5.1 / V5.2 / V5.4 梳理出的 7 大结构性问题

| 编号 | 现象与实机/仿真证据 | 根因定位 | V6 长训对应解决方案 |
| :---: | :--- | :--- | :--- |
| **P1** | 双足策略在 `0.50 m/s` 仅走到 `0.18 m/s`，且靠 `16°~23°` 甩头代偿（V5.1）；V5.4 拉快了高速却把 `0.08 m/s` 低速打崩且后退出现 `60.6°` 膝部目标跳变 | **63 个奖励项叠罗汉+硬截断断崖**：`track_linear_velocity_fine` (`<=0.25`)、`omni_low_speed_deficit` (`<=0.30`)、`low_speed_smooth_start` (`<=0.24`) 在中高速阶跃归零；脚高/力矩/落地/进度存在多重重复计费 | **重构为 30 个正交核心奖励项**：取消速度硬截断改为全速域连续核（粗+细叠加），统一步幅/摆高/落地/力矩项，新增**全关节单步目标跳变惩罚**与**低摆幅头部硬约束** |
| **P2** | 实机走路低速轻推出现大跨步踉跄，且足底 TPU/地面弹性形变导致支点（COP）偏移与脚面俯仰变化（实测等效 `1.89°/(N·m)`） | **训练全程固定刚性接触**（`solref=(0.02,1.0), solimp=(0.9,0.95,0.001,0.5,2)`）且地面绝对水平，策略过度依赖刚性平地假设 | 接入 **`dr.geom_contact_profiles`**（对左右 10 根脚底胶囊耦合抽样 `solref+solimp`）+ **足底微倾角 DR（`dr.geom_quat` ±1.5°）** + 轻微地面坡度/高度扰动 |
| **P3** | 5 ms 步长下把接触调软会出现 60 ms 悬空和数值放大假象，细化到 1 ms 即消失 | `sim_dt = 0.005 s` 过于接近偏硬/偏软接触的时间常数下界（需满足 $\tau \ge 2 \cdot dt$） | **长训物理步长升级至 `sim_dt = 0.0025 s (400 Hz)`，`decimation = 8`**（保持 50 Hz 控制频率与部署 100% 一致；延迟 tick 同步 ×2） |
| **P4** | V5.2 短微调（120~600 轮）一动就破坏已有抗推与侧移能力（`control` 组 120 轮抗推从 56/64 跌至 36/64） | **重建 Critic 后未冻结预热** + `1024 envs` 小 batch + 短轮数固定小 LR，导致初期错误优势估计冲烂 Actor | 4090 上用 **`4096 envs × 5000 updates`** 做完整长训（默认 **From-Scratch** 摆脱旧局部最优；若选 Warm-Start，必须开启 **50 轮 Critic 预热冻结 Actor**） |
| **P5** | 驱动延迟 DR 实际覆盖率偏低 | `delay_hold_prob=0.99, delay_update_period=200` 导致单回合内极少重抽，多数短回合卡在初始延迟 | 新增 `mode="reset"` 的 **`reset_actuator_lag`** 事件，每个回合重置时显式均匀重抽全套关节延迟 |
| **P6** | 起步演练与实机遥控器脱节 | V5.1 演练表最高只到 `0.20 m/s`、`ramp=0.65 s`，而实机 `gamepad_velocity.yaml` 为 `0.50 m/s`、`ramp=0.80 s`，且包含 0.2 s 轻点短推 | 统一对齐 `configs/deploy/gamepad_velocity.yaml`：覆盖 `0.04~0.50 m/s` 全速域，混排 **0.8 s 手柄斜坡 / 0.2 s 轻点短推 / 阶跃起步 / 急停** 四类工况 |
| **P7** | Critic 无法区分“软垫/偏心/低摩擦”环境导致 Value Loss 偏高 | Critic 缺少接触刚度与隐式物理上下文 | **不改 Actor（严格 78D/80D）**，仅在 **Critic 侧补充特权物理上下文**（`foot_contact_compliance` 标量、摩擦系数、基座 CoM 偏移）以稳定 GAE 优势估计 |

---

## 二、完整训练逻辑架构（End-to-End）

```
[SSOT 物理真源: v0385 URDF + PACE V5 + BAM head_yaw + arm_yaw(7.0/0.35)]
          │
          ▼
[物理引擎: MuJoCo Warp, sim_dt=2.5ms (400Hz), decimation=8 -> 50Hz 控制]
          │
          ├── 观测双通道（非对称 Actor-Critic）
          │     ├─ Actor (纯本体 15 帧历史栈, 0.30s): biped 78×15=1170D / crawl 80×15=1200D (term-major)
          │     │        在线隐式辨识足底/地面弹性、打滑、延迟、质心偏移与步态相位
          │     └─ Critic (特权单帧全信息): 线速度 + 脚高/悬空/接触力 + stand_hold + 接触刚度/摩擦/CoM 上下文
          │
          ├── 自适应步频与步幅机制（无固定时钟、无强制大步）
          │     └─ 宽平台悬空带 [0.08~0.16s -> 0.12~0.22s] + 极低防颤底线 (0.05s) + 捕获点自动释放步幅包络 + 轻能耗正则
          │
          ├── 动作空间 (23D 相对默认姿态目标角)
          │     └─ q_des = q_default + action_scale * clip(action) -> 延迟环缓冲 (reset重抽) -> MIT PD + 限幅
          │
          ├── 域随机化 (DR)
          │     ├─ 动力学: base/head/limb/tail_root 伪惯量 + 关节摩擦/阻尼 + PD 增益
          │     ├─ 传感/通信: IMU ±2° 倾偏 + 观测噪声 + 每回合重抽电机延迟（含 head_pitch 10~60ms）
          │     ├─ 接触与地形(新增): dr.geom_contact_profiles (脚底10胶囊耦合 solref+solimp)
          │     │                    + 足底微倾角 ±1.5° + 摩擦 0.30~1.25 + 轻微地形坡度/不平
          │     └─ 外部扰动: 分阶段爬坡的速度冲击 + 躯干持续力/力矩扳手（四足另含后抬前栽）
          │
          ├── 4 阶段课程调度 (0% -> 15% -> 45% -> 80% -> 100%)
          │     ├─ Stage 0 建步态 -> Stage 1 扩全速域与温和接触DR -> Stage 2 全量宽DR与强扰动 -> Stage 3 低LR精修
          │
          └── 算法 (RSL-RL PPO + 对称性增强)
                └─ 4096 envs × 24 steps = 98,304 transitions/iter, MLP [512,256,128] ELU, 自适应 KL + 熵退火
```

---

## 三、足底与地面接触优先级双端防错机制（训练 vs Sim2Sim）

MuJoCo 接触合成规则（`npair == 0`）：**优先级严格更高的一方同时决定该接触点的全部 `friction`、`solref` 和 `solimp`**；若两边优先级相等，摩擦会取 `max(μ1, μ2)`（导致低摩擦 DR 失效），刚度会按 `solmix` 取平均（导致柔度减半）。因此两端必须分别固化且显式校验：

| 运行端 | 谁主导接触 | 优先级配置 | 已固化的自动防错 |
| :--- | :--- | :--- | :--- |
| **训练侧 (`mjlab`)** | **机器人脚底/机身碰撞体**（支持每环境独立 per-env DR） | `terrain prio = 0`，脚底胶囊 / 碰撞体 `prio = 1`；双足关闭 `ankle_link_collision` | `dr.geom_contact_profiles` / `dr.geom_solref` / `dr.geom_solimp` 默认开启 `verify_priority=True`（`dr.geom_friction` 同样传入 `verify_priority=True`），若检测到 `robot_prio <= terrain_prio` 或存在 `<pair>` 直接抛错阻断；`build_v6_env.py --verify-mjlab` 还会做真实触地回读检验 |
| **Sim2Sim (`04-sim2sim-onnx`)** | **地面 `terrain`**（支持全局实时调节地面摩擦与接触软硬） | `terrain prio = max(2, max_robot_prio + 1)`，机器人碰撞体 `prio = 1` | `StandaloneMuJoCoEnv` 在初始化与每次改摩擦/改刚度时自动维持地面最高优先级；`active_ground_contact_summary()` 与 Viser 面板实时回读 `data.contact`，同时校验 `friction[0]`、`solref`、`solimp` 与优先级 |

---

## 四、关键缺失项检查清单（本次已全部补齐）

对照标准高鲁棒双足/四足 Sim2Real 长训流程，除你提到的**环境、超参、奖励、DR、课程**外，本方案还补齐了容易遗漏的 **6 项关键配置**：

1. **物理求解器与步长一致性**：显式锁定 `sim_dt=0.0025 s`、`newton` 求解器、`iterations=12, ls_iterations=24`、`nconmax/njmax` 上限，避免软接触和多点碰撞截断。
2. **动作平滑与单步目标角跳变上限（防 V5.4 膝部 `60.6°` 跳变）**：在常规 `action_rate_l2` 和 `action_acc_l2` 外，增加针对**下肢关节单步 $\Delta q_{\text{des}}$ 超过阈值（如 `12°/20ms`）的铰链惩罚**，直接对应实机安全围栏。
3. **非对称特权 Critic 增强**：给 Critic 暴露当前环境的接触软硬档位与质量/CoM 偏移，显著降低宽 DR 下的价值估计方差，同时零改动 Actor 导出契约。
4. **Reset 时延迟强制重抽 + 头部齿隙近似**：解决 `delay_hold_prob=0.99` 导致的延迟覆盖不全，同时用 `head_pitch` 滞后+低阻尼扰动覆盖 Sim2Sim/实机 `1.0°` 头部齿隙。
5. **实测标定参数热替换接口**：`v6_longrun_*.yaml` 中的 `contact_profiles` 分为“实测前安全基线（3 档）”和“实测扩展（5 档）”，等填完 `logs/sim/tpu/pad_measurements.csv` 拟合完成后，只需替换 YAML 里的 `profiles` 列表即可无缝重训。
6. **强制出厂验收门禁（Evaluation Gates）**：明确写入 YAML 的量化通过阈值，避免只看 TensorBoard reward 上升却在 Sim2Sim/实机退步（包含 5 档接触刚度交叉测试、附加延迟测试、实机起步指令回放和 ONNX 精度比对）。

---

## 四、使用与离线校验方式

```bash
PY=../pikachu_playground/mjlab_pikachu/.venv/bin/python

# 1. 离线校验双足 / 四足 V6 长训配置（检查 YAML 结构、接触 DR 字段、时间常数 >= 2*dt 等）
"$PY" training/build_v6_env.py --config training/v6_longrun_biped.yaml --dry-run
"$PY" training/build_v6_env.py --config training/v6_longrun_crawl.yaml --dry-run

# 2. 在 4090 上导出可直接用于 mjlab 训练的编译态检查（需同时具备 local-v51 快照与最新 mjlab_pikachu）
"$PY" training/build_v6_env.py --config training/v6_longrun_biped.yaml --verify-mjlab
```

> **提示**：等你在 4090 正式开长训前，建议先用 `logs/sim/tpu/pad_measurements.csv` 测一组真实脚垫+地面数据替换 `contact_profiles` 的软硬边界；若想立刻先跑一版基线长训，当前 YAML 里的 3 档/5 档参数已全部满足 `timeconst >= 2 * sim_dt (5 ms)` 与 0 悬空数值稳定条件，可直接开训。
