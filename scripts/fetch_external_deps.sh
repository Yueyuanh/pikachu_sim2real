#!/usr/bin/env bash
set -euo pipefail

# ============================================================
# 拉取 pikachu_sim2real 所需的外部达妙依赖仓库
# 默认仅拉取运行必需的 dm-motor-sdk（并固定到已验证提交）；
# 传入 --all 时一并拉取上位机工具与三款电机手册/3D模型仓库（约 1.26 GB）。
# ============================================================

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FETCH_ALL=false

if [[ "${1:-}" == "--all" ]]; then
  FETCH_ALL=true
fi

clone_if_missing() {
  local url="$1"
  local target="$2"
  local ref="${3:-}"

  if [[ -d "${target}/.git" ]]; then
    echo "[SKIP] 已存在: ${target}"
    return
  fi

  echo "[CLONE] ${url} -> ${target}"
  mkdir -p "$(dirname "${target}")"
  git clone "${url}" "${target}"
  if [[ -n "${ref}" ]]; then
    git -C "${target}" checkout "${ref}"
  fi
}

# 1. 运行必需：达妙分层电机 SDK（C++ / Python）
clone_if_missing \
  "https://github.com/dmBots/dm-motor-sdk.git" \
  "${ROOT_DIR}/01-motors/dm-motor-sdk" \
  "bbcb903"

# 2. 可选资料：上位机软件与三款电机规格/3D模型（体积较大，按需拉取）
if [[ "${FETCH_ALL}" == "true" ]]; then
  clone_if_missing \
    "https://github.com/dmBots/motor-debugging-tool.git" \
    "${ROOT_DIR}/01-motors/motor-debugging-tool"

  clone_if_missing \
    "https://github.com/dmBots/DM-J3507-2EC.git" \
    "${ROOT_DIR}/01-motors/specs/DM-J3507-2EC"

  clone_if_missing \
    "https://github.com/dmBots/DM-J4310-2EC.git" \
    "${ROOT_DIR}/01-motors/specs/DM-J4310-2EC"

  clone_if_missing \
    "https://github.com/dmBots/DM-J4310P-2EC.git" \
    "${ROOT_DIR}/01-motors/specs/DM-J4310P-2EC"
else
  echo ""
  echo "提示：已跳过大型可选资料仓（motor-debugging-tool 与三款电机 3D/手册，合计 ~1.26 GB）。"
  echo "如需一并下载到本地，请执行：bash scripts/fetch_external_deps.sh --all"
fi
