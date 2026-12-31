# 训练实验与评估

- 2026-12-31 · **[V5.4 双足 R03 与四足 R05](../../03-model-bridge/imported/v0385_pace_v5_4/policy_meta.yaml)** 已接入 Sim2Sim 的版本菜单。运行 `python 04-sim2sim-onnx/run_sim2sim_pace.py --version v5_4`。两个策略均取 4090 本轮 `model_599.pt`，场景、切换与扩展模型引用 V5.1 包，保留原默认版本。
  - 每个 ONNX 各对比 257 组输入，最大绝对误差低于 0.000003。六阶段 990 步覆盖双足、趴下、四足、起立，零摔倒、零保护触发。
  - 本地相同场景，各档从静止用 0.8 秒加速，比较 V5.1 与 V5.4。双足给 0.40 m/s，稳态前进由 0.191 提至 0.340 m/s，头俯仰关节平均绝对角由 19.25° 降至 0.77°。四足给 −0.12 m/s，稳态由 −0.073 提至 −0.111 m/s。
  - 仿真候选仍有退步。双足给 0.08 m/s 时由 0.068 降至 0.040 m/s，给 −0.15 m/s 时右膝目标角在 20 ms 内最大跳变 60.61°。本次未改实机配置。

- 2026-12-31 00:35 · **PACE V5.1 四足自主恢复 + 双足低速平顺起步（`v0385_pace_v5_1`）**：针对 `docs/real_exp_20261230_report.html` 实机问题，在 4090（`192.168.0.30:~/RL/Pikachu/v0385-v5-1229`）保持 V5 纯本体契约（`biped` 78 / `crawl` 80）与宽 V5 DR 完成 V5.1 训练并导出至 [`03-model-bridge/imported/v0385_pace_v5_1/`](../../03-model-bridge/imported/v0385_pace_v5_1/policy_meta.yaml)（已接入 `04-sim2sim-onnx` `--version v5_1`，默认仍为 `v5` 待 Sim2Sim 人工验证），详见 [`docs/pace_v5_1_training_report.md`](../pace_v5_1_training_report.md)：
  - **四足 `crawl`**（`R02-v51-crawl` 2500 → `R03-v51-crawl` **`model_1000.pt`**）：全身碰撞+结构排除+四态随机初始化+强推倒/后抬扳手+6.5 s 摔倒宽限期+全向门控补强。名义与宽 V5 DR 下：Run 2 前倾死锁 **40/40 (100%，0.35–0.41 s)**（V5 为 0%）、`+68 N` 后抬前扑 **40/40 (100%，0.86–0.90 s)**（V5 为 0%）、360° 强推倒 **40/40 (100%)**（V5 为 40%）、100 组随机倒地姿态库 **99/100 (99%，含仰躺 20/20)**（V5 为 3–4%），同时全向爬行（前/后/侧/转向）零退化反超 V5。
  - **双足 `biped`**（`R01-v51-biped` **`model_1750.pt`**）：重构低速与 0.65 s 斜坡起步采样+多尺度低速跟踪+速度自适应步态先验与步幅/超速抑制。`balance-2` 名义 **320/320（回稳 320）**、宽 DR **320/320（回稳 320）**、`0.55 m/s` 猛推 **79/80**；25 档低速斜坡起步激活率 `42.8% → 76.5%`（侧移 `±0.08/±0.15/±0.20` 由 `0/16 → 16/16`，低速起步超速降 **56%–85%**，后退膝力矩饱和率 `0.23% → 0.00%`）。
  - **部署校验**：`verify_contract.py` **19/19 PASS**；`04-sim2sim-onnx` 连续门控串联（含 `1.0°` 头部齿隙）及独立 MuJoCo ONNX 自恢复/低速斜坡起步全通。

- 2026-12-29 23:50 · **PACE V5 扩展 5 模型全套（`v0385_pace_v5_ext`）**：沿用 `v0385` 实机称重 + 20 DM PACE + BAM `head_yaw` + `arm_yaw (7.0/0.35)` + V5 全套宽 DR + 外力扳手/速度冲击框架，在 4090（`192.168.0.30:~/RL/Pikachu/v0385-v5-1229`，分支 `exp/v0385-pace-v5-20261229` commit `0fd48f1`）完成 `sim2sim_gate` 其余全部 5 个扩展模型训练并同步至 [`03-model-bridge/imported/v0385_pace_v5/models_ext/`](../../03-model-bridge/imported/v0385_pace_v5/models_ext/manifest.json)，详细报告见 [`docs/pace_v5_ext_training_report.md`](../pace_v5_ext_training_report.md)：
  - ★ **双足 6 技能 `motion_biped`**（`R02-v5-motion-biped best`，88→23，RSL-RL 自适应 KL PPO + 站稳优先多尺度上肢跟踪）：名义 **6/6**（漂移 `0.96 cm`、抬脚 `1.50 mm`、上肢 RMSE `3.30°`、峰值力矩 `2.76 Nm`）、宽 V5 DR **60/60**（旧版 `39/60`）、强外力干扰 **60/60**（旧版 `16/60`）、实机失配极限（`+4 cm` CoM + 无尾 + `2×` 左膝阻尼 + `+2.5°` IMU + `1°` 齿隙 + `12 N` 侧推）**60/60**（旧版 `13/60`；倾角 `3.48°`、漂移 `2.15 cm`、上肢 `3.50°`，`stand_wave` 挥手幅度还原 `99.7%`），总计 **186/186 (100%)**。
  - **起身 `getup`**（`R01-v5-getup model_1000`，100→23）：名义 **1/1**（横滚 `0.02°`、抬脚 `0.00 mm`）、宽 DR **20/20**（横滚 `0.30°`、抬脚 `0.06 mm`）、干扰 **20/20**（横滚 `0.31°`、抬脚 `0.33 mm`）。
  - **开关机 `getup_getdown`**（`R02-v5-getup-getdown final`，84→23）：名义 **2/2**、宽 DR **20/20**、干扰 **20/20**（`getup/getdown` 干扰横滚降至 `0.31° / 0.10°`）。
  - **四足 6 技能 `motion_crawl`**（`R02-v5-motion-crawl best`，88→23）：名义 **6/6**、宽 DR **60/60**、干扰 **60/60**（`crawl_stretch` 抬手清零、抬脚 `-59%`）。
  - **倒地恢复 `recovery`**（`R02-v5-recovery model_300`，100→23）：名义 **49/50**、宽 DR **48/50**、干扰 **48/50**（145/150）。
  - **全 9 模型串联验证**（含 `1.0°` 头部齿隙）：`biped → wave → happy → biped → down → crawl → rhythm → getdown → Kp=0 → getup → up → biped` 与 `仰躺 → recovery → getup → up → biped` 两条链路均零摔倒零跳闸通过。

- 2026-12-29 20:03 · **PACE V5 `v0385` 实机称重全套 4 模型（`v0385_pace_v5`）**：基于结构工程师实机称重终版 [`pikachu_v0385.urdf`](file:///home/finnox/Pikachu/PikachuRobot/pikachu_urdf/pikachu_v0385/urdf/pikachu_v0385.urdf)（严格保留 `v038` 23/23 关节轴向与几何，Body01 质量 `12.140→11.833 kg`，修复 `v038` 4 处左右惯量非对称）及 `20261228_194408` 实机日志根因，在 4090（`192.168.0.30:~/RL/Pikachu/v0385-v5-1229`，分支 `exp/v0385-pace-v5-20261229`）完成全套纯本体单帧 Actor（`78/80/124/124→23`）训练并部署至 [`03-model-bridge/imported/v0385_pace_v5`](file:///home/finnox/Pikachu/PikachuRobot/pikachu_sim2real/03-model-bridge/imported/v0385_pace_v5)（默认版本已切为 `v5`）：
  - **双足 `biped`**（`R01-v5-biped` 2000 → `R02-v5-biped-polish` **`model_2100.pt`**）：`balance-2` 名义 **320/320**、强 DR **320/320**、`stress-1`（`0.55 m/s`）**80/80**（总计 **720/720**）；前进 `0.157 m/s`（偏航 `1.18°`、停漂 `0.29 mm`）、后退 `-0.078 m/s`（20/20 命中）；独立 MuJoCo 实机失配对抗全面优于 V4-Opt（`max_tilt 3.81° vs 6.23°`，`max_tau 7.26 vs 9.99 Nm`，`max|L_knee| 48.2° vs 59.7°`）。
  - **四足 `crawl`**（`R01-v5-crawl` **`model_1500.pt`**）：V2.3 名义/DR **PASS**（`loss=6.6542`），10/10 全向均 **20/20** 存活+速度命中+回姿达标（100% 四点支撑，18 关节 RMS `1.7°~1.9°`，左右转对称 `±0.162 rad/s`）。
  - **双转四 `transition_down`**（`R02-v5-down` **`model_1999.pt`**）：正指数稳态+落稳奖励叠加加速课程质心/质量/外力扳手；名义 **20/20**（`rollP95=0.51°`、`tauP95=5.77 Nm`、`0%` 越限）、宽 DR **20/20**（`rollP95=2.27°`）、强扰动（宽 DR + 3×18 N/15 N 扳手 + `0.22 m/s` 冲击）**20/20**（`rollP95=4.02°`、`holdH=0.2214 m`、`holdV=0.002 m/s`、`limBr=1.80%`）。
  - **四转双 `transition_up`**（`R01-v5-up` **`model_1500.pt`**）：官方推荐且验收 **PASS**；名义 **20/20**（`rollP95=0.56°`、`tauP95=7.69 Nm`、`0%` 越限、`holdH=0.2147 m`）、宽 DR **20/20**（`rollP95=1.19°`、`holdH=0.2146 m`）、强扰动 **20/20**（`rollP95=4.61°`、`holdV=0.006 m/s`、`limBr=2.36%`）。
  - **部署校验**：`verify_contract.py` **19/19 PASS**；4 模型串联 Sim2Sim（含 `1.0°` 头部齿隙）`biped→down→crawl→up→biped` 全程零摔倒零安全跳闸，最终稳定站立 `base_z=0.224 m`。

- 2026-12-28 19:20 · **V4-Opt 双足实机优化版（`v038_pace_v4opt` · `R10-v4opt-h1` → `R12-v4opt-polish model_2500.pt`）**：基于 `20261228_171110_295538_l4_biped_hold.npz` 实机根因，在 4090（`192.168.0.30:~/RL/Pikachu/biped-v4opt-1228`）从 V038 Pilot `model_999.pt` 从头训练 `R10`（2001 updates）并续训 `R12`（+500 updates，78 维纯本体单帧 Actor，`arm_yaw` 对齐实机 `kp=7.0/kd=0.35`）。新增 `base_link` CoM 大范围 DR（`X: -4..+5.5 cm`, `Y: ±2.5 cm`）、头部伪惯量与 `10~120 ms` 延迟 DR、腿部非对称摩擦/阻尼/PD/延迟 DR、IMU `±2°` 静态零偏 DR、死区重心自适应站立、头部/髋横滚高频动作率与软限约束，以及后退防高抬腿/防砸地奖励。Codex `balance-2` 名义 **320/320**（静立漂移 `0.36 mm`、240/240 抗推、60/60 走停）、强随机化 **320/320**（240/240 抗推、60/60 停稳）、`stress-1` `0.55 m/s` 猛推名义 **80/80**；组合实机失配压力测试（`100 ms` 滞后 + `+4 cm` CoM + `2×` 左膝阻尼 + `+2.5°` IMU）由 V4-R08 倾倒改善为 `Roll p2p 0.12°`、`head_roll q_des 0.14°`；后退 `-0.10/-0.15 m/s` 抬脚 `-21%`、落地砸地速 `-25%/-30%`、峰值冲击 `-18%/-11%`。已打包至 `03-model-bridge/imported/v038_pace_v4opt`（`19/19` 契约 PASS、4 模型连续门控 PASS、实机 25 窗 L2 零摔倒）。

- 2026-12-24 14:00 · **PACE V3 R01-deployable-bam（4 模型全通）**：在 4090（`192.168.0.30`）基于各自 V038 Pilot 权重进行纯本体感知 Actor 精确列切片热启动 + 非对称特权 Critic + `head_yaw` 实机 BAM `m1`（`armature=0.010984`, `friction=0.03633`, `kp=80`, `kd=0.4`, `eff=2.0`）。全部 4 项 R01 一次通过 V2.3 名义与 DR 验收：`down` `model_1250`（124 维，20/20）、`up` `model_1500`（124 维，20/20；`1999` 保持高 `0.2250 m`）、`crawl` `model_1750`（80 维，20/20，10/10 全向全 20/20 命中与回姿）、`biped` `model_1500`（78 维，`stand_drift=1.69 mm`，`start_15` 偏航 `2.26°` / 侧移 `1.00 cm` / 俯仰 `-2.14°` 摆幅 `0.55°`，8/8 平移 20/20、右转 20/20、左转 5/20 `+0.136 rad/s`）。报告见 [`docs/pace_v3_training_report.md`](../pace_v3_training_report.md)，I/O 映射见 [`docs/pace_v3_model_io_contract.md`](../pace_v3_model_io_contract.md)。

- 2026-12-22 20:59 · E10-R08-26-12-22（34c5502，pivot）从原始 Pilot 999 独立训练 2000 次，2048 环境，每 250 保存。沿用 R07 Body01 与随机化，增加高速起步首秒超速代价及双向转速跟踪，原地转向槽位 2/20→3/20。服务端 velocity/V2/biped/R08-pivot-start，待评估。

- 2026-12-22 20:54 · E10-R07 2a623d9 由原始 999 更新 2000 次，候选 2500。见 velocity/V2/biped/R07-stride-drift/diagnostics/E10-R07-final/report.md。

- 2026-12-22 19:45 · E10-R06 2250 后仰 7.64→4.25°，0.20 m/s 起步峰速 0.378→0.266 m/s，报告见 velocity/V2/biped/R06-level-travel/diagnostics/E10-R06-final/report.md。R07-stride-drift（2a623d9，stride）从原始 999 独立更新 2000 次，针对低速首步和持续侧滑，保留全向练习。

- 2026-12-22 18:53 · E11-R04-26-12-22（dad6c64，phase-stop）原始 Pilot 2250→4250，推荐 R04 3250。高速错时停车名义 17→20，随机 19→20。正式名义直行横移 1.02→0.28 cm，随机 1.25→1.72 cm。见 `velocity/V2/crawl/R04-phase-stop/diagnostics/E11-R04-final/report.md`。

- 2026-12-22 18:28 · E10-R06-26-12-22，0f6d6a2，level，原始 999 独立训练 2000 次，输出 velocity/V2/biped/R06-level-travel。保留 R05 全向练习，直行增加俯仰和角速度代价，首秒限制速度冲高。等四足 R04 成功结束，验收标准不变。

- 2026-12-22 18:22 · R05 2999 十方向各 20/20，0.20 m/s 起步峰速 0.378 超 0.370，独立名义/随机为 0.388/0.386。后仰见 `velocity/V2/biped/R05-precision-step/diagnostics/E10-R05-final/report.md`。四足 R04 在训。

[返回交接首页](../HANDOVER.md) · 新增实验按编号、起点、配置、指标、结论和报告位置登记。

## 2026-12-22 17:42 · 四足 R03 已回传

- E11-R03 4000 经固定与独立复核通过，末轮 5250 横移 4.04 cm 超标。独立名义 0.15 m/s 停车关节 RMS 从 3250 的 6.79° 降至 1.16°，2750 为 7.24°。复测报告见 `velocity/V2/crawl/R03-return-pose/diagnostics/E11-R03-final/report.md`。本轮未更新部署包。
- BUG-075 在 0.20 m/s 错时停车仍有残差。E11-R04-26-12-22（dad6c64，phase-stop）已排队等 E10-R05 完成。原始 Pilot 2250 独立更新 2000 次，输出 R04-phase-stop。保留 4000 并沿用相同错时复测。

## 2026-12-22 16:47 · 双足复核与四足回姿

- E10-R04-26-12-22（efa9696，balanced）已回传。原始 Stand-Hold 999 独立更新 2000 次，候选 2750。见 mjlab 日志 `velocity/V2/biped/R04-balanced-omni/diagnostics/E10-R04-final/report.md`。直行与转向改善，低速首步慢、侧移过快、倒退持续 10 s 偏航 12.29°，未通过。
- E11-R03 从 R02 3250 续训，16:46 到 4032，目标 5250。E10-R05-26-12-22（84b9d18，precision）已在 4090 的 `velocity/V2/biped/.jobs/` 等待四足成功结束和空闲显卡。从原始 999 训练 2000 次，输出 R05-precision-step。沿用原评估门槛和 Body01，复核首步、纯侧移、倒退偏航及转向。磁盘余约 18 GB，下轮前检查。

## 2026-12-22 · PACE V2 / Body01

- 训练仓为 `../pikachu_playground/mjlab_pikachu`，从该仓 `logs/pace/pikachu_v038/README.md` 查目录及播放命令。保留 V1，V2 按 velocity 或 tracking、任务、轮次归档。
- 冻结 12:48:30 导出，带头壳、无尾巴末端，零偏清零，随机质量、质心、接触及关节摩擦。R01 撤销。默认每轮由对应原始 V038 Pilot 独立开始。仅 E11-R03 按用户要求从四足 R02 的 3250 续训 2000 次。
- E10 双足 R03 2999 起停三档各 20/20，直行右偏 1.38°、右移 8.92 cm，左转 2/20、右转 0/20。R04 从 Stand-Hold 999 平衡直行和全向。跟进 BUG-073、074。
- E11 四足 R02 旧推荐 2750。3250 的停车姿态复测见 BUG-075，详细数值在 `velocity/V2/crawl/R02-mass-com-friction-dr/diagnostics/stop-3250/report.md`。R03 等待 R04 训练、评估和录像成功。
- E12 双转四 R02 1250、E13 四转双 R02 1750 已通过各自仿真复核。连续串联及实机待测。
- 每轮检查 `metrics/report.md` 和 `metrics/comparison.json`，对照原始 Pilot、实际起点及候选。双足检查偏航、侧移、起步、停稳及全向，四足增加回姿，转换分动作和保持。V2.3 判据、历史实验按编号检索 [12 月日志](changelog/2026-12.md) 和 [测试记录](test_matrix.md)。

## 历史回放

### 双足 PACE 续训 3000 次回放结果

固定指令各持续 10 s，目标速度为站立 0、前进 +0.15、后退 −0.10 m/s。RMSE 越小，速度越贴近指令。连续回放先站 2 s，再前进 5 s，最后给 0 速。起步后均速统计第 3–7 s，末段最大位移统计第 8–10 s。未起步的权重在末段只能评估静止漂移。

| 权重 | 固定站立位移（mm） | 固定前进均速 / RMSE（m/s） | 固定后退均速 / RMSE（m/s） | 连续起步后均速（m/s） | 连续末段位移（mm） |
| :--- | ---: | ---: | ---: | ---: | ---: |
| model_60（父模型） | 3.53 | 0.1235 / 0.1171 | -0.0003 / 0.0997 | 0.1414 | 0.96 |
| model_250 | 3.91 | 0.0003 / 0.1497 | -0.0004 / 0.0996 | 0.0006 | 1.77 |
| model_500 | 2.61 | 0.0003 / 0.1497 | -0.0004 / 0.0996 | 0.0006 | 2.78 |
| model_750 | 3.97 | 0.0002 / 0.1498 | -0.0004 / 0.0996 | 0.0004 | 0.66 |
| model_1000 | 2.68 | 0.0003 / 0.1497 | -0.0005 / 0.0995 | 0.0006 | 1.78 |
| model_1250 | 6.51 | 0.0005 / 0.1495 | -0.0665 / 0.0352 | 0.0007 | 1.60 |
| model_1500 | 5.26 | 0.0974 / 0.0843 | -0.1031 / 0.0104 | 0.0005 | 2.09 |
| model_1750 | 4.92 | 0.1258 / 0.0750 | -0.0923 / 0.0150 | 0.0007 | 2.00 |
| model_2000 | 3.37 | 0.1262 / 0.0780 | -0.0794 / 0.0215 | 0.0006 | 2.90 |
| model_2250 | 3.36 | 0.1461 / 0.0701 | -0.0829 / 0.0186 | 0.0005 | 1.34 |
| model_2500 | 2.05 | 0.1460 / 0.0700 | -0.0825 / 0.0190 | 0.0006 | 1.56 |
| model_2750 | 4.39 | 0.0001 / 0.1499 | -0.0946 / 0.0098 | 0.0002 | 0.67 |
| model_3000 | 4.16 | 0.1736 / 0.0290 | -0.1018 / 0.0120 | 0.0005 | 0.37 |
| model_3060 | 2.86 | 0.1681 / 0.0233 | -0.0854 / 0.0178 | 0.0005 | 0.76 |

末轮收到正确的 +0.15 m/s 指令。连续回放中左膝摆幅 9.43°，固定前进时为 41.85°。保留 model_60 作为站走停基线，并留 model_3060、model_3000 作固定速度跟踪对照。父模型固定后退接近原地。结果限于 seed 42 平地仿真。

运行目录为 mjlab 的 `logs/rsl_rl/pikachu_v038/velocity-flat/biped-pace-shell-off-progress/local-continuation/E02-R02-26-12-21/`。自动回放见 `metrics/`，补评见 `metrics/additional_checkpoints/`。录像在 `evaluation/video/`。交互回放执行 `bash evaluation/play_model_3060.sh`，零偏回放执行 `bash evaluation/play_model_3060_zero_encoder_bias.sh`。后续 V038 训练使用 mjlab 的 `exp/pikachu-v038-pace-biped-walk-20261221`，默认目录为 `logs/pace/pikachu_v038/velocity/` 和 `logs/pace/pikachu_v038/tracking/`。

---
