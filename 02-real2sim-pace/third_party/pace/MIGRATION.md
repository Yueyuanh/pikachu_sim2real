# PACE 迁移来源与本地调整

源：本地 `reference/pace-sim2real-mjlab`，包版本 **0.1.2**；项目地址 <https://github.com/fan-ziqi/pace-sim2real-mjlab>，原始算法 <https://github.com/leggedrobotics/pace-sim2real>。

本次采用的源码路径及对应本地实现：

| 参考源码 | 本地落点 | 迁移内容 |
| --- | --- | --- |
| `optim/cma_es.py` | `pace_fit/mujoco_fit.py` | `[-1,1]` 归一化 CMA-ES、4J+1 参数排列、逐帧位置残差、搜索与回放 |
| `utils/model.py` | `digital_twin/core/pace_rig.py`、`pace_fit/mujoco_fit.py` | 惯量、阻尼、摩擦、编码器偏差与初始状态处理 |
| `utils/delay.py` | `MujocoPaceRig`、`unpack_parameters` | 非负连续延迟取整数截断 |
| `scripts/fit.py` | `pace_fit/run_pace_fit.py` | 采集数据驱动回放、每代重置、候选评估与结果保存 |
| `scripts/data_collection.py` | `excitation/run_excitation.py`、`twin_acceptance.py` | 采集—拟合—独立验证的数据流；实机采集沿用本仓护栏 |

本地修改：ANYmal 资产与训练任务未收编；使用现有 V038 资产和原生 MuJoCo CPU，避免更换当前训练仓的 mjlab 版本（参考包固定为 1.5.2）。保留全局最佳**已评估候选**及其匹配轨迹；从录包读取实际实验增益；MIT 默认零速度目标；使用命令延迟；增加独立跨增益验证、故障黑匣子、来源标签和实机导出门禁。参考的转矩延迟执行器留在原参考目录，本地当前开放 command delay 模型。

Apache-2.0 许可与双方原始版权声明随本目录保留：`LICENSE`、`NOTICE`、`UPSTREAM-PACE-NOTICE.txt`、`ZIQI-FAN-APACHE-2.0.txt`。本目录收录迁移所需的小型算法和许可材料；参考仓原始资产、训练器、Git 数据及大文件继续留在忽略目录。
