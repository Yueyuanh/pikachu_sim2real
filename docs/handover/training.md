# 训练实验与评估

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
