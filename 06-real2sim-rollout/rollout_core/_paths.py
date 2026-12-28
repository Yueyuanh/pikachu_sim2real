"""Path helpers and optional virtualenv auto-reexec for 06-real2sim-rollout."""

from __future__ import annotations

import os
from pathlib import Path
import sys

STAGE06_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = STAGE06_ROOT.parent
STAGE04_ROOT = REPO_ROOT / "04-sim2sim-onnx"
RECORDINGS_DIR = REPO_ROOT / "05-real-deploy/telemetry/recordings"
TOPOLOGY_YAML = REPO_ROOT / "configs/robot_topology.yaml"
PACE_CFG_YAML = REPO_ROOT / "02-real2sim-pace/configs/pace_v038.yaml"
REPORTS_DIR = STAGE06_ROOT / "reports"


def bootstrap_paths() -> None:
    """Expose 04-sim2sim-onnx (policy_core + mujoco_harness) without importing mjlab."""
    for p in (STAGE06_ROOT, STAGE04_ROOT):
        s = str(p)
        if s not in sys.path:
            sys.path.insert(0, s)


def auto_reexec(*, require_viser: bool = False) -> None:
    """Re-exec under the project's configured venv Python if dependencies are missing."""
    try:
        import mujoco  # noqa: F401
        import numpy  # noqa: F401
        import onnxruntime  # noqa: F401
        import yaml  # noqa: F401
        if require_viser:
            import viser  # noqa: F401
        return
    except ImportError:
        pass

    candidates: list[Path] = []
    if os.environ.get("PIKACHU_SIM2REAL_PYTHON"):
        candidates.append(Path(os.environ["PIKACHU_SIM2REAL_PYTHON"]))
    if PACE_CFG_YAML.is_file():
        try:
            import yaml as _yaml

            raw = _yaml.safe_load(PACE_CFG_YAML.read_text(encoding="utf-8")) or {}
            py = raw.get("mjlab", {}).get("python_bin")
            if py:
                candidates.append(Path(py))
        except Exception:
            pass
    for c in candidates:
        if c.exists() and Path(sys.executable).resolve() != c.resolve():
            os.execv(str(c), [str(c), str(Path(sys.argv[0]).resolve()), *sys.argv[1:]])
