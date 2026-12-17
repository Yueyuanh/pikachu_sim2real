# Stage 03 · `03-model-bridge`（上游策略接入与 ONNX 契约校验）

本目录是上游训练仓 `pikachu_playground/mjlab_pikachu` 与本仓 Sim2Real 流程的**唯一标准化交付口**。

## 目录结构与交付契约

每次从 `mjlab_pikachu` 导出新策略时，在 `imported/<version>/` 下放置以下三个文件（其中 `.onnx` 默认由 `.gitignore` 忽略，轻量基准版本可按需 `git add -f` 或通过 GitHub Release 管理）：

```text
03-model-bridge/imported/v0.1_baseline/
├── policy.onnx          # 23-DoF 全身策略 ONNX 模型
├── policy_meta.yaml     # 观测字段与维度、23 关节名称顺序、default_pos、action_scale、Kp/Kd、控制频率
└── scene.xml            # 与该策略严格对应的 MJCF 快照（供 Stage 02 与 Stage 04 使用）
```

## 准入校验

在进入 Stage 04 与 Stage 05 之前，必须运行 `verify_contract.py`（待实现于 `feat/03-contract-check` 分支），自动校验：
1. ONNX 输入/输出张量 shape 与 `policy_meta.yaml` 定义一致；
2. `policy_meta.yaml` 的 23 个关节名称与 [`configs/robot_topology.yaml`](../configs/robot_topology.yaml) 完全匹配并可生成无歧义置换索引；
3. 四元数约定（`wxyz`）、控制频率（50 Hz）与 PD 参数无冲突。
