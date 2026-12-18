# Stage 02 · `02-real2sim-pace`（Pikachu V038 悬空安全激励与 Real2Sim PACE 闭环）

> 📖 **现场操作必读**：完整的摆放要求、23 关节限位总表、方向与机械硬限位偏置零点标定教程、6 级渐进安全测试 SOP 及全部 6 张高清示意图，请直接打开 [**`docs/OPERATION_MANUAL.md`**](docs/OPERATION_MANUAL.md)！

![Pikachu V038 Real2Sim PACE 端到端架构](docs/images/06_pace_real2sim_architecture.png)

## 目录结构

```text
02-real2sim-pace/
├── README.md                                 # 本总览与命令速查
├── docs/
│   ├── OPERATION_MANUAL.md                   # 详细现场安全操作手册（含 6 张高清示意图）
│   └── images/                               # 01~06 号 3D 渲染与工程原理图
├── configs/
│   ├── pace_v038.yaml                        # V038 23 关节 STL 安全限位、扫频框、增益与 L0~L5 分级配置
│   └── joint_calibration.yaml                # 23 关节方向(direction)与机械限位偏置零点档案（标定门禁）
├── common/
│   ├── config.py                             # 4 份 SSOT YAML 联合加载与交叉校验
│   ├── kinematics_map.py                     # Motor <-> Robot URDF 双向换算、双/单限位偏置解算、开机自检
│   ├── safety_guard.py                       # 200 Hz 实时 8 重安全护栏 & 达妙故障码精准解码
│   ├── trajectory.py                         # 五段式无冲击余弦缓启停 + V038 无干涉 Chirp 生成器
│   └── hardware_io.py                        # 双路 USB2CANFD_D 驱动封装 + 离线二阶物理 MockOfflineRig
├── calibration/
│   ├── verify_calibration.py                 # L1 上电无力矩只读巡检 & 零点健康检查（绝不使能）
│   └── calibrate_zero_and_dir.py             # L1 交互式安全方向 + 机械硬限位偏置零点标定工具
├── excitation/
│   ├── run_excitation.py                     # L0/L2/L3/L4/L5 分级安全悬空扫频采集主程序
│   └── resample_to_pace.py                   # 原始录包 -> 严格 200 Hz 均匀网格 PACE chirp_data.pt 转换与质检
├── pace_fit/
│   └── run_pace_fit.py                       # 桥接 mjlab_pikachu GPU CMA-ES 拟合（兼容 pace-sim2real-mjlab）
├── evaluation/
│   └── evaluate_run.py                       # 拟合残差 RMSE、延迟与参数贴界验收门禁
├── export_to_mjlab/
│   └── export_identified.py                  # 回写 configs/actuators/identified_pace.yaml 与 mjlab JSON
├── datasets/
│   └── index.yaml                            # 采集数据集索引表（原始录包在本地 runs/ 中 .gitignore）
├── scripts/
│   └── generate_pace_diagrams.py             # 一键重绘 docs/images/ 下全部 6 张高清示意图
└── tests/
    └── test_pace_pipeline.py                 # 全链路离线自动化单元测试
```

## 快速命令速查（严格按 L0 → L5 顺序执行）

```bash
# 0) L0 纯离线验证（零硬件，跑通单元测试与模拟采集）
python3 -m unittest discover -s 02-real2sim-pace/tests -v
python3 02-real2sim-pace/excitation/run_excitation.py --stage L0_offline --group legs_10 --mock-sim --duration 4.0

# 1) L1 上电无力矩只读巡检 + 方向与限位偏置零点标定
python3 02-real2sim-pace/calibration/verify_calibration.py --group leg_l
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --joints left_knee --jog-verify
python3 02-real2sim-pace/calibration/calibrate_zero_and_dir.py --group leg_l --sync-topology

# 2) L2 单关节 40% 幅值首动（严禁一上来就多关节！）
python3 02-real2sim-pace/excitation/run_excitation.py --stage L2_single --joints left_ankle_pitch --duration 4.0

# 3) L3 单肢体 70% 幅值分组扫频
python3 02-real2sim-pace/excitation/run_excitation.py --stage L3_limb --group leg_l --duration 5.0

# 4) L4 半身正式 100% Chirp Box 采集（推荐主力辨识粒度）
python3 02-real2sim-pace/excitation/run_excitation.py --stage L4_half --group legs_10 --duration 6.0

# 5) GPU CMA-ES 拟合 + 验收评估 + 回灌导出
python3 02-real2sim-pace/pace_fit/run_pace_fit.py \
  --data 02-real2sim-pace/datasets/runs/<run_dir> --num-envs 256 --max-iterations 150 --delay-mode command
python3 02-real2sim-pace/evaluation/evaluate_run.py --run-dir 02-real2sim-pace/pace_fit/runs/<fit_run>
python3 02-real2sim-pace/export_to_mjlab/export_identified.py --run-dirs 02-real2sim-pace/pace_fit/runs/<fit_run>
```
