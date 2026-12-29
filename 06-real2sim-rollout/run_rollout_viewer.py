#!/usr/bin/env python3
"""Launch interactive Viser 3D dual-robot viewer & Real-vs-Sim chart workbench."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent


def _auto_reexec() -> None:
    try:
        import mujoco  # noqa: F401
        import numpy  # noqa: F401
        import onnxruntime  # noqa: F401
        import viser  # noqa: F401
        import yaml  # noqa: F401
        return
    except ImportError:
        pass
    candidates: list[Path] = []
    if os.environ.get("PIKACHU_SIM2REAL_PYTHON"):
        candidates.append(Path(os.environ["PIKACHU_SIM2REAL_PYTHON"]))
    pace_cfg = REPO_ROOT / "02-real2sim-pace/configs/pace_v038.yaml"
    if pace_cfg.is_file():
        import yaml as _yaml

        py = (_yaml.safe_load(pace_cfg.read_text(encoding="utf-8")) or {}).get("mjlab", {}).get("python_bin")
        if py:
            candidates.append(Path(py))
    for c in candidates:
        if c.exists() and Path(sys.executable).resolve() != c.resolve():
            os.execv(str(c), [str(c), str(Path(__file__).resolve()), *sys.argv[1:]])


_auto_reexec()

if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from rollout_core._paths import RECORDINGS_DIR  # noqa: E402
from rollout_core.viewer.viser_rollout import Real2SimViserViewer  # noqa: E402


def main() -> int:
    p = argparse.ArgumentParser(description="Pikachu V038 Real2Sim Short-Horizon Rollout Viser Workbench")
    p.add_argument("--npz", default=None, help="Path to a Stage 05 blackbox .npz recording (default: latest real RL)")
    p.add_argument("--recordings-dir", default=str(RECORDINGS_DIR), help="Directory containing Stage 05 recordings")
    p.add_argument("--mode", default="L0+L1", choices=("REAL", "L1", "L2", "L0+L1"), help="Initial mode (REAL=pure log playback)")
    p.add_argument("--version", default="v4", choices=("v2", "v3", "v4"), help="PACE model bundle version")
    p.add_argument("--t0", type=float, default=None, help="Initial window start time in seconds (relative to log start)")
    p.add_argument("--horizon", type=float, default=1.0, help="Window length in seconds (0.2~3.0 for rollout, up to full segment for REAL)")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8086)
    args = p.parse_args()

    viewer = Real2SimViserViewer(
        recordings_dir=args.recordings_dir,
        initial_npz=args.npz,
        initial_mode=args.mode,
        initial_t0=args.t0,
        initial_horizon=args.horizon,
        bundle_version=args.version,
        host=args.host,
        port=args.port,
    )
    viewer.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
