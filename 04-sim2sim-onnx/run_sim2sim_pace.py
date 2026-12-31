#!/usr/bin/env python3
"""Standalone entrypoint for Pikachu V038 PACE V2 Sim2Sim ONNX (ZERO mjlab import)."""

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
        import yaml  # noqa: F401
        if "--viewer" in sys.argv:
            idx = sys.argv.index("--viewer")
            viewer = sys.argv[idx + 1] if idx + 1 < len(sys.argv) else "viser"
        else:
            viewer = "viser"
        if viewer == "viser":
            import viser  # noqa: F401
        return
    except ImportError:
        pass
    candidates = []
    if os.environ.get("PIKACHU_SIM2REAL_PYTHON"):
        candidates.append(Path(os.environ["PIKACHU_SIM2REAL_PYTHON"]))
    pace_cfg = REPO_ROOT / "02-real2sim-pace/configs/pace_v038.yaml"
    if pace_cfg.is_file():
        import yaml as _yaml

        py = _yaml.safe_load(pace_cfg.read_text(encoding="utf-8")).get("mjlab", {}).get("python_bin")
        if py:
            candidates.append(Path(py))
    for c in candidates:
        if c.exists() and Path(sys.executable).resolve() != c.resolve():
            os.execv(str(c), [str(c), str(Path(__file__).resolve()), *sys.argv[1:]])


_auto_reexec()

if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from mujoco_harness.runner import StandaloneRunConfig, run  # noqa: E402
from mujoco_harness.sim_env import CONTACT_PROFILES  # noqa: E402
from policy_core.bundle import BUNDLE_DIRS, DEFAULT_VERSION, resolve_bundle_dir  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description="Pikachu V038 PACE V2/V3/V4 Standalone Sim2Sim ONNX")
    parser.add_argument(
        "--version",
        default=DEFAULT_VERSION,
        choices=tuple(sorted(BUNDLE_DIRS.keys())),
        help=f"Select PACE model bundle version (default: {DEFAULT_VERSION}; overridden by --bundle)",
    )
    parser.add_argument(
        "--bundle",
        default=None,
        help="Optional explicit bundle path (overrides --version)",
    )
    parser.add_argument("--start-posture", default="biped", choices=("biped", "quad"))
    parser.add_argument("--viewer", default="viser", choices=("viser", "native", "none"))
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--max-steps", type=int, default=None)
    parser.add_argument("--script", default=None, help='e.g. "20:quad,300:biped"')
    parser.add_argument("--slew-rate", type=float, default=None)
    parser.add_argument("--endpoint-mix", type=float, default=None)
    parser.add_argument("--endpoint-sharpness", type=int, default=None)
    parser.add_argument("--up-playback-speed", type=float, default=None)
    parser.add_argument("--slew-profile", default="linear", choices=("linear", "ease"))
    parser.add_argument("--settle-steps", type=int, default=0)
    parser.add_argument(
        "--head-backlash",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Enable head_pitch backlash model (default: True; pass --no-head-backlash to disable)",
    )
    parser.add_argument("--head-backlash-deg", type=float, default=1.0)
    parser.add_argument(
        "--head-yaw-lock",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Lock head_yaw_joint target to 0 rad (default: False)",
    )
    parser.add_argument(
        "--sim-dt",
        type=float,
        default=None,
        help="Override MuJoCo physics timestep in seconds (e.g. 0.0025 or 0.001; must divide step_dt)",
    )
    parser.add_argument(
        "--ground-friction",
        type=float,
        default=None,
        help="Override ground tangential friction coefficient mu (e.g. 0.8)",
    )
    parser.add_argument(
        "--contact-profile",
        default=None,
        choices=tuple(CONTACT_PROFILES.keys()),
        help="Named foot-ground contact compliance profile (default/stiff/soft/stress_soft)",
    )
    parser.add_argument(
        "--ground-solref",
        type=float,
        nargs=2,
        metavar=("TIMECONST", "DAMPRATIO"),
        default=None,
        help="Override ground solref (e.g. 0.024 1.05)",
    )
    parser.add_argument(
        "--ground-solimp",
        type=float,
        nargs="+",
        metavar="VAL",
        default=None,
        help="Override ground solimp (2..5 values: d0 d_width [width midpoint power])",
    )
    parser.add_argument("--transitions-yaml", default=None)
    parser.add_argument("--safety-yaml", default=None)
    args = parser.parse_args()
    if args.ground_solimp is not None and not (2 <= len(args.ground_solimp) <= 5):
        parser.error("--ground-solimp expects 2 to 5 float values")

    bundle_path = resolve_bundle_dir(version=args.version, bundle=args.bundle)
    cfg = StandaloneRunConfig(
        bundle=str(bundle_path),
        start_posture=args.start_posture,
        viewer=args.viewer,
        host=args.host,
        port=args.port,
        max_steps=args.max_steps,
        script=args.script,
        slew_rate=args.slew_rate,
        endpoint_mix=args.endpoint_mix,
        endpoint_sharpness=args.endpoint_sharpness,
        up_playback_speed=args.up_playback_speed,
        slew_profile=args.slew_profile,
        settle_steps=args.settle_steps,
        head_backlash=args.head_backlash,
        head_backlash_deg=args.head_backlash_deg,
        head_yaw_lock=args.head_yaw_lock,
        sim_dt=args.sim_dt,
        ground_friction=args.ground_friction,
        contact_profile=args.contact_profile,
        ground_solref=None if args.ground_solref is None else (float(args.ground_solref[0]), float(args.ground_solref[1])),
        ground_solimp=None if args.ground_solimp is None else tuple(float(v) for v in args.ground_solimp),
        transitions_yaml=args.transitions_yaml,
        safety_yaml=args.safety_yaml,
    )
    rc = run(cfg)
    assert "mjlab" not in sys.modules, "Standalone 04-sim2sim-onnx must NEVER import mjlab!"
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
