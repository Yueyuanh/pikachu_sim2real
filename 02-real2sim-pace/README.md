# Stage 02 · `02-real2sim-pace`（PACE 悬空激励与 Real2Sim 仿真对齐）

本目录对照 [PACE (Bjelonic et al., IJRR 2026)](../docs/references/README.md) 实现自底向上的 Real2Sim 系统辨识闭环，目标是用**安全悬空 Chirp 激励 + CMA-ES 白盒拟合**将真实 Pikachu（20 达妙电机 + 3 舵机）与 `mjlab_pikachu` 仿真动力学对齐。

## 子目录职责

- `excitation/`：生成安全幅值的 `0.1–2.0 Hz` Chirp 扫频指令，通过双路普通 USB2CAN（`/dev/can_lower`、`/dev/can_upper`）与德晟 DSPower 舵机驱动在悬空工装上安全下发并高频同步录包。
- `datasets/`：本地存放原始采集数据（`.npz/.h5` 已加入 `.gitignore`），仓库中仅保留数据集索引表 `index.yaml`。
- `pace_fit/`：加载 `mjlab_pikachu` 的同源 MJCF（固定基座），在原生 MuJoCo 中复放同一 Chirp 激励，运行 CMA-ES 拟合每个关节的 $(J_a, d, f_c, \Delta t, q_{bias})$ 及 3 颗舵机等效带宽与延迟。
- `evaluation/`：自动生成 Sim vs Real 时域对比图、$\Delta q - \Delta \dot{q}$ 相图与跨增益验证 RMSE 报告。
- `export_to_mjlab/`：将通过验收的辨识参数写入 [`configs/actuators/identified_pace.yaml`](../configs/actuators/identified_pace.yaml)，并导出 `mjlab_pikachu` 可直接消费的校准配置包，完成 Real2Sim 回灌重训。
