# Stage 04 · `04-sim2sim-onnx`（PACE V2 / V3 / V4 四模型独立连续门控验收）

本目录是**完全脱离 `mjlab` 与 `torch`** 的部署同源仿真验收工程，支持在 **V4（R08 双足承重）**、**PACE V3（纯本体可部署 + BAM `head_yaw`，默认）** 与 **PACE V2（含特权观测旧版）** 之间自由选择和 Viser 在线热切换，**仅加载对应版本的 4 个 ONNX 模型并通过连续门控串联**（不加载 `recovery / getup / getdown / motion_*` 等非 PACE 扩展模型）：

- **`policy_core/`**（与 Stage 05 真机 100% 共用，纯 `numpy + onnxruntime + pyyaml`）：
  - `topology.py`：23-DoF `real ↔ policy` 关节置换与软限位
  - `bundle.py`：支持 `v2` / `v3` / `v4` 解析，读取 `03-model-bridge/imported/v038_pace_v{2,3,4}/policy_meta.yaml`
  - `math_utils.py`：`wxyz` 四元数与坐标变换
  - `onnx_runner.py`：单线程 CPU ONNX Runtime 推理封装
  - `observations.py`：按 `policy_meta.yaml` 的 `obs_terms` 动态组装（支持 `term-major` 历史堆叠），同时兼容：
    - **V3（纯本体可部署）**：`biped=78`, `crawl=80`, `transition_down=124`, `transition_up=124`
    - **V2（含特权观测）**：`biped=87`, `crawl=83`, `transition_down=130`, `transition_up=130`
  - `gating.py`：连续 4 模型门控、`up_playback_speed`、端点 S 曲线淡入、热更新 YAML 与 `tail_yaw_joint` 零缩放保护
  - `safety.py`：规则安全围栏、阻尼锁存与热更新 YAML
  - `gamepad.py`：Linux GameSir 手柄读取与映射
- **`mujoco_harness/`**：原生 `mujoco + viser` 仿真运行器，直接加载对应版本 `scene.xml`，包含玻璃侧栏 UI（**「仿真信息」内可在线下拉切换 V4 / V3 / V2**，右侧侧栏含手柄实时 SVG）、姿态切换、安全围栏、头部齿隙、地面摩擦、键盘控制与 CSV 遥测录制。
- **`reports/`**：保存 6 阶段验收 CSV / JSON 报告与 Viser 遥测记录。

## V4 双足对照 · 2026-12-28

V4 采用 R08-extend1 第 1800 号双足策略，单帧输入 78、动作 23。V3 继续作为默认版本。
V4 复用 V3 的物理辨识、场景、四足和上下切换模型，须保留 V3 目录。
`pace_version` 记录物理辨识版本，模型选择依据 `bundle_id`。未替换实机默认策略。

从仓库根目录运行以下命令。使用带 MuJoCo、ONNX Runtime 和 Pillow 的 mjlab 环境。
录制还需 FFmpeg、Noto Sans CJK 字体和可用的 EGL 环境。

```bash
# 仅在本地未安装 R08 ONNX 时执行，路径指向同时含 balance.json 和 biped.onnx 的评估目录
python 03-model-bridge/import_r08.py ~/.codex/worktrees/v038-balance/mjlab_pikachu/logs/balance-1228/continue/R08-extend1/model_1800
python 04-sim2sim-onnx/run_sim2sim_pace.py --version v4
# 无窗口切换测试。改为 --version v3 即可复跑基线
python 04-sim2sim-onnx/run_sim2sim_pace.py --version v4 --viewer none --max-steps 560 --script "20:quad,300:biped"
```

离线评估只调用本地仿真。replay 和 release 使用 12 月 25 日的三次双足接管，movies 使用当前站立和 RL 增益。

```bash
python 05-real-deploy/preflight/v4_balance.py replay
python 05-real-deploy/preflight/v4_balance.py release
python 05-real-deploy/preflight/v4_balance.py scan
python 05-real-deploy/preflight/v4_balance.py refine
python 05-real-deploy/preflight/v4_balance.py movies
python 05-real-deploy/preflight/render_v4_balance.py
python 05-real-deploy/preflight/render_v4_balance.py --release
```

本地证据保存在 `04-sim2sim-onnx/reports/v4_balance/`。模型、视频、录包和评估输出沿用仓库的本地保存规则。
[交互报告](reports/v4_balance/index.html) 可切换录包和关节，内含三段对比视频。

- `replay.csv` 和 `replay_ticks.csv` 覆盖接管后 300 ms。按同一帧的实测关节角和速度对新旧命令分别计算 PD 力矩并相减，反馈力矩仅在 recorded 列对应的行中提供。原录包三次首帧均将踝刚度从 27.87 切到 8.71。当前 FSM 在理想 0 时刻从站立目标与增益开始渐变。录包回放沿用历史 PD 增益，固定反馈轨迹，按录包时间戳重算 50 Hz 策略。首帧对齐和推理时刻是近似值。
- `release.csv` 在 MuJoCo 中恢复接管前的关节状态、IMU 倾角和角速度，忽略全局偏航，最低足底贴地，初始平移速度置零。实际左右脚受力、外部支撑、通讯延迟未知。站稳要求末 0.5 秒内倾角低于 3°、角速度低于 0.2 rad/s、水平速度低于 0.05 m/s。2 秒后下发 0.15 m/s，走 2 秒再停 1 秒。
- `scan.csv` 先进行 250 次单独扫描，`refine.csv` 再进行 378 次组合验证。7 个工况含无扰动及踝参考偏差 ±0.35°、±0.60°，配合前后或横向短推。1.6 秒接管，2.9 秒起步，5.9 秒停车。首步按踝连杆原点向前移动 2 cm 计。站立峰值取 PD 扰动至接管，接管峰值取后 0.6 秒，起步峰值取前 1 秒。
- 首选进一步仿真验证站立 55 / 1.8、RL 8.71 / 0.554、渐变 120 ms。7 工况最差站立、接管和起步倾角为 1.66°、1.75°、2.83°。11 / 0.35 的 RL 增益平地起步更快，在 21:24:53 录包姿态、80 ms 渐变下触发跟踪保护。当前实机配置未改变。BUG-103 右膝超时仍待处理。

### 单帧和 15 帧对照

`--version v4` 仍选 R08 单帧，`--version v4h15` 选 R07 第 1600 号，默认仍为 V3。
R07 的 1170 维输入按观测项分别存放 15 帧，接管时用第一帧填满，50 Hz 下 0.28 秒后才全部来自不同采样点。两者还存在恢复奖励、约束和训练时长差异。

```bash
# 仅在缺少 R07 ONNX 时导入
python 03-model-bridge/import_r08.py ~/.codex/worktrees/v038-balance/mjlab_pikachu/logs/balance-1228/continue/R07-extend15/model_1600
python 04-sim2sim-onnx/run_sim2sim_pace.py --version v4h15
python 05-real-deploy/preflight/v4_balance.py history
python 05-real-deploy/preflight/render_v4_balance.py --history
python 05-real-deploy/preflight/render_v4_balance.py --history --release
python 05-real-deploy/preflight/render_v4_balance.py --history --release --120
```

[单帧与 15 帧仿真对照](reports/v4_balance/history/index.html) 中的三组姿态均来自已有录包，动作结果为仿真输出。
`history/release.csv` 以全部仿真力矩做保护检查，`release_packed.csv` 仅把力矩反馈按 Stage 05 接口打包，保留相同保护规则。
40 ms 渐变下 R07 在 21:24:53 录包姿态触发一次仿真力矩保护，按接口打包后没有触发。120 ms 下两版均通过三组，R07 位移更小，接管后 300 ms 内最大单步目标变化更大。
`matched.csv` 对比同样 7 种工况与 40、120 ms 渐变，`replay.csv` 使用固定录包轨迹。

## 快速启动

```bash
# 默认启动 PACE V3（打开 Viser 8080，网页「仿真信息 → 模型版本」可随时切换 V4 / V3 / V2）
python3 04-sim2sim-onnx/run_sim2sim_pace.py

# 显式启动 PACE V2
python3 04-sim2sim-onnx/run_sim2sim_pace.py --version v2

# 显式启动 PACE V3（四足起步）
python3 04-sim2sim-onnx/run_sim2sim_pace.py --version v3 --start-posture quad

# 无窗口闭环切换测试（支持 --version v2、v3 或 v4）
python3 04-sim2sim-onnx/run_sim2sim_pace.py --version v3 --viewer none --max-steps 560 \
  --script "20:quad,300:biped"

# 6 阶段脚本化验收评估（输出到 04-sim2sim-onnx/reports/）
python3 04-sim2sim-onnx/mujoco_harness/evaluate.py --version v3 --trial v038_pace_v3_4model_clean
```
