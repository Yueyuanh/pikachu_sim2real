#!/usr/bin/env bash
# Pikachu V038 Stage 05 真机部署启动门禁脚本
# 强校验 preflight_pass.json 签章（缺失或配置/模型被修改时拒绝启动）。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEPLOY_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
REPO_ROOT="$(cd "${DEPLOY_DIR}/.." && pwd)"
PY_BIN="/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu/.venv/bin/python"

if [[ ! -x "${PY_BIN}" ]]; then
  PY_BIN="python3"
fi

echo "[start_real] 正在校验 preflight_pass.json 签章..."
"${PY_BIN}" "${DEPLOY_DIR}/preflight/run_preflight.py" --stage verify-stamp

echo "[start_real] 签章校验通过，启动实机部署主程序（默认 biped-only / hold_zero / 策略全增益，仅 IDLE 监看）..."
exec "${PY_BIN}" "${DEPLOY_DIR}/runtime/main.py" \
  --target real \
  --mode biped-only \
  --servo-mode hold_zero \
  --record \
  "$@"
