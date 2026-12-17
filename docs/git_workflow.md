# Git 分支管理与协作规范

为避免 Sim2Real 迭代过程中出现大量无序分支（如 `test1`、`final_v2`、`temp`），本仓库统一遵循以下分支命名、提交与大文件管理规范。

- **云端仓库**：<https://github.com/Yueyuanh/pikachu_sim2real.git>
- **默认主干**：`main`

---

## 1. 分支类型与命名规范

所有分支名统一采用 **全小写英文 + 数字 + 短横线（`kebab-case`）**，禁止使用中文、空格、下划线或模糊命名。

### 1.1 长期分支（永久保留）

| 分支名 | 用途 | 规则 |
| :--- | :--- | :--- |
| `main` | 稳定主干分支 | 仅合并经过验证的改动；严禁 `push --force`；每个重要实机节点打 Tag |
| `dev`（可选） | 多人/多模块联调集成分支 | 仅在多人并行开发时启用；单人推进时推荐直接基于 `main` 开短期分支并合回 `main` |

### 1.2 短期任务分支（用完即删）

统一格式：**`<type>/<stage-or-date>-<short-desc>`**

| 前缀 `<type>` | 适用场景 | 推荐示例 |
| :--- | :--- | :--- |
| `feat/` | 新模块、新脚本、新驱动开发 | `feat/01-can-latency-bench`<br>`feat/05-servo-bus-driver` |
| `sysid/` | 电机/整机悬空辨识与 PACE 拟合迭代 | `sysid/202612-lower10-chirp`<br>`sysid/202612-full23-pace-v1` |
| `deploy/` | ONNX 策略接入、Sim2Sim 验收与真机调试 | `deploy/v0.1-stand-23dof`<br>`deploy/v0.2-walk-23dof` |
| `fix/` | Bug 修复、方向/量程/通信异常处理 | `fix/01-dm3507-mit-scale`<br>`fix/04-quat-wxyz-order` |
| `docs/` | 文档、SOP 流程、架构配图更新 | `docs/sim2real-sop-update` |
| `chore/` | 配置整理、依赖链接、脚本与工具维护 | `chore/bump-dm-sdk-pin` |
| `exp/` | 临时性探索实验（**7 天内必须转正或删除**） | `exp/try-higher-can-rate` |

> **禁止出现的分支名示例**：`test`、`tmp`、`my-branch`、`sim2real_new`、`final2`、`fix-bug`。

---

## 2. 标准开发工作流

```bash
# 1. 从最新 main 拉出规范命名的短期分支
git checkout main
git pull origin main
git checkout -b feat/01-can-latency-bench

# 2. 开发并按规范提交
git add <files>
git commit -m "feat(01-motors): add dual USB2CANFD round-trip latency test"

# 3. 推送到远端并提 PR（或在本地自检通过后合并）
git push -u origin feat/01-can-latency-bench

# 4. 合并进 main 后，立刻清理已合并的本地与远端分支
git checkout main
git pull origin main
git branch -d feat/01-can-latency-bench
git push origin --delete feat/01-can-latency-bench
```

---

## 3. Commit Message 规范（Conventional Commits）

格式：`<type>(<scope>): <简明描述>`

- **`<type>`**：`feat` / `fix` / `sysid` / `deploy` / `docs` / `refactor` / `chore`
- **`<scope>`**：对应目录名或阶段，如 `01-motors`、`02-pace`、`03-bridge`、`04-sim2sim`、`05-deploy`、`configs`、`readme`

示例：
- `feat(02-pace): add 0.1-2.0Hz safe chirp excitation runner for 20 DM motors`
- `sysid(02-pace): update identified_pace.yaml after full-body in-air CMA-ES fit`
- `fix(04-sim2sim): align IMU gravity projection sign with mjlab_pikachu`
- `deploy(05-deploy): pass hanging test for 23-DoF policy v0.1`

---

## 4. 里程碑 Tag 命名规范

在关键对齐与真机节点打 Annotated Tag，便于随时回滚到可运行的辨识参数或部署版本：

| Tag 格式 | 含义 | 示例 |
| :--- | :--- | :--- |
| `sysid-v<major>.<minor>` | 完成一轮 PACE Real2Sim 辨识并回灌 `mjlab_pikachu` | `sysid-v1.0` |
| `deploy-v<major>.<minor>` | 完成 MuJoCo ONNX 验收并通过真机测试的可运行版本 | `deploy-v0.1` |

```bash
git tag -a deploy-v0.1 -m "First 23-DoF whole-body ONNX stand-up verified on hardware"
git push origin deploy-v0.1
```

---

## 5. 轻量化仓库原则（大文件与外部依赖）

1. **第三方大仓库一律不入库**：`dm-motor-sdk`、`motor-debugging-tool`、达妙三款电机手册/3D 模型仓库均已加入 `.gitignore`，统一通过 [scripts/fetch_external_deps.sh](../scripts/fetch_external_deps.sh) 与 Markdown 链接拉取。
2. **参考论文与原始录包不入库**：`PACE.pdf`（39 MB）以及真机高频采集的 `.npz/.h5/.mcap` 原始数据仅保留在本地，仓库中只追踪轻量的元信息索引、标定参数 YAML 和结果评估图。
3. **ONNX 策略权重按版本管理**：`03-model-bridge/imported/` 默认忽略 `.onnx` 二进制，仅追踪轻量的 `policy_meta.yaml`；若需共享经过验证的权重，推荐使用 GitHub Release 附件或针对单个小模型（< 10 MB）显式 `git add -f`。
