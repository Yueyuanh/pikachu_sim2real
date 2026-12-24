# Stage 03 · `03-model-bridge`（上游策略接入与 ONNX 契约校验）

本目录是上游训练仓 `pikachu_playground/mjlab_pikachu` 与本仓 Sim2Real 流程（Stage 04 独立验收 & Stage 05 真机部署）的**唯一标准化交付口**。

## 当前交付包结构（`imported/v038_pace_v2/`，仅含 4 个 PACE V2 模型）

```text
03-model-bridge/imported/v038_pace_v2/
├── policy_meta.yaml             # 23 关节顺序、obs/action 维度、default_pos、action_scale、PD、SHA-256、init_states
├── scene.xml                    # 独立可编译 PACE V2 Body01 MJCF（12.13978 kg、20 辨识电机、地面与自碰撞排除）
├── pace_v2.json                 # 冻结的 20 达妙 + 3 舵机辨识快照（溯源）
├── v038_pace_transitions.yaml   # 4 模型连续门控与刹停热更新参数
├── v038_pace_safety_guard.yaml  # 安全围栏热更新参数
├── models/
│   ├── biped.onnx               # E10-R08 model_2750.pt (obs=87, act=23)
│   ├── crawl.onnx               # E11-R04 model_3250.pt (obs=83, act=23)
│   ├── transition_down.onnx     # E12-R02 model_1250.pt (obs=130, act=23)
│   └── transition_up.onnx       # E13-R02 model_1750.pt (obs=130, act=23)
├── motions/
│   ├── Pikachu-V038-Transition-Stand225-Down.npz
│   └── Pikachu-V038-Transition-Stand225-Up.npz
└── meshes/                      # 本地 STL 网格副本（默认 .gitignore，保证 scene.xml 零外部依赖）
```

## PACE V3 纯本体感知可部署包（`imported/v038_pace_v3/`）

与 `v038_pace_v2/` 并列存放，**100% 移除特权观测**并注入实机 BAM `m1` `head_yaw` 动力学辨识参数：

```text
03-model-bridge/imported/v038_pace_v3/
├── policy_meta.yaml             # schema_version=3、obs_terms、BAM head_yaw 来源与 SHA-256
├── scene.xml                    # 独立可编译 PACE V3 Body01 MJCF（含 BAM head_yaw）
├── pace_v3.json                 # 冻结的 20 达妙 + BAM head_yaw 辨识快照
├── v038_pace_transitions.yaml   # 4 模型连续门控与刹停参数
├── v038_pace_safety_guard.yaml  # 安全围栏参数
├── models/
│   ├── biped.onnx               # V3 R01 model_1500.pt (obs=78, act=23)
│   ├── crawl.onnx               # V3 R01 model_1750.pt (obs=80, act=23)
│   ├── transition_down.onnx     # V3 R01 model_1250.pt (obs=124, act=23)
│   └── transition_up.onnx       # V3 R01 model_1500.pt (obs=124, act=23)
├── motions/                     # Stand225 Down/Up 参考轨迹 .npz
└── meshes/                      # 本地 STL 网格副本（默认 .gitignore）
```

## 一键同步与契约校验

```bash
python3 03-model-bridge/import_bundle.py
python3 03-model-bridge/verify_contract.py --bundle 03-model-bridge/imported/v038_pace_v2   # 17/17 checks
python3 03-model-bridge/verify_contract.py --bundle 03-model-bridge/imported/v038_pace_v3   # 19/19 checks
```

`verify_contract.py` 自动校验：
1. `policy_meta.yaml` 契约（`50 Hz`、`sim_dt=0.005`、`decimation=4`、`wxyz`、`external_gear_ratio=1.0`、`zero_bias=true`）；
2. 23 关节名称与 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml) 完全一致并生成唯一 `real ↔ policy` 置换；
3. 严格仅含 4 个底座 ONNX（无非 PACE 扩展模型），校验 SHA-256、输入/输出 shape 与有限值推理；V3 额外断言 Actor 纯本体感知（无 `base_lin_vel` / `stand_hold` / `motion_anchor_pos_b` 等特权项）；
4. `scene.xml` 原生 MuJoCo 独立编译、Body01 总质量（`12.13978 kg`）、`tail_yaw_policy_stub` 以及全部 20 颗达妙电机（V3 另含 `head_yaw` BAM `m1`）与 [`configs/actuators/identified_pace.yaml`](../configs/actuators/identified_pace.yaml) & [`nominal_actuators.yaml`](../configs/actuators/nominal_actuators.yaml) 一致；
5. 过渡参考动作 `.npz` 文件存在、SHA-256 与维度匹配。
