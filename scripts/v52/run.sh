#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/../.."
P=$(realpath ../pikachu_playground/mjlab_pikachu)
S=$P/logs/pace/pikachu_v0385/local-v51-20261230
export PYTHONPATH="$S/src:$S/scripts/pipelines" OMP_NUM_THREADS=2 MKL_NUM_THREADS=2 MUJOCO_GL=egl
export MPLCONFIGDIR="$PWD/logs/sim/v52/mpl"
mkdir -p "$MPLCONFIGDIR"
exec "$P/.venv/bin/python" -u "scripts/v52/$@"
