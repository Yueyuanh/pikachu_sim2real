"""Bootstrap sys.path and optional Python venv re-exec for Stage 05 (`05-real-deploy`)."""

from __future__ import annotations

import os
from pathlib import Path
import sys

DEPLOY_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = DEPLOY_DIR.parent
SIM2SIM_DIR = REPO_ROOT / "04-sim2sim-onnx"
PACE_DIR = REPO_ROOT / "02-real2sim-pace"
MOTORS_DIR = REPO_ROOT / "01-motors"
DM_CTRL_DIR = MOTORS_DIR / "dm_control_python_v1"

DEFAULT_MJLAB_PYTHON = Path(
    "/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu/.venv/bin/python"
)


def bootstrap_paths() -> None:
    """Ensure repo modules are importable with `05-real-deploy` always taking precedence."""
    deploy_str = str(DEPLOY_DIR)
    while deploy_str in sys.path:
        sys.path.remove(deploy_str)
    sys.path.insert(0, deploy_str)

    for p in (REPO_ROOT, SIM2SIM_DIR, MOTORS_DIR, DM_CTRL_DIR, PACE_DIR):
        s = str(p)
        if s not in sys.path:
            sys.path.append(s)


def ensure_runtime_python() -> None:
    """Re-exec with mjlab_pikachu venv if current Python lacks mujoco/onnxruntime/yaml/numpy."""
    try:
        import onnxruntime  # noqa: F401
        import numpy  # noqa: F401
        import mujoco  # noqa: F401
        import yaml  # noqa: F401
        return
    except ImportError:
        pass

    candidates: list[Path] = []
    if os.environ.get("PIKACHU_SIM2REAL_PYTHON"):
        candidates.append(Path(os.environ["PIKACHU_SIM2REAL_PYTHON"]))
    pace_cfg = PACE_DIR / "configs" / "pace_v038.yaml"
    if pace_cfg.is_file():
        try:
            import yaml as _yaml

            raw = _yaml.safe_load(pace_cfg.read_text(encoding="utf-8")) or {}
            py = raw.get("mjlab", {}).get("python_bin")
            if py:
                candidates.append(Path(py))
        except Exception:
            pass
    candidates.append(DEFAULT_MJLAB_PYTHON)

    for cand in candidates:
        if cand.is_file() and Path(sys.executable).resolve() != cand.resolve():
            os.execv(str(cand), [str(cand), str(Path(sys.argv[0]).resolve()), *sys.argv[1:]])


bootstrap_paths()
