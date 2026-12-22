#!/usr/bin/env python3
"""Reproducible helper to export a PACE V2 bundle from mjlab_pikachu and verify it."""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys

BRIDGE_DIR = Path(__file__).resolve().parent
REPO_ROOT = BRIDGE_DIR.parent
DEFAULT_MJLAB_DIR = Path("/home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu")


def main() -> int:
    parser = argparse.ArgumentParser(description="Export and verify Stage 03 PACE V2 bundle.")
    parser.add_argument("--mjlab-dir", default=str(DEFAULT_MJLAB_DIR))
    parser.add_argument("--bundle-name", default="v038_pace_v2")
    parser.add_argument("--skip-export", action="store_true", help="Only run contract verification.")
    args = parser.parse_args()

    bundle_dir = BRIDGE_DIR / "imported" / args.bundle_name
    if not args.skip_export:
        cmd = [
            "uv",
            "--directory",
            str(args.mjlab_dir),
            "run",
            "--no-sync",
            "python",
            "-m",
            "mjlab.sim2sim_pace.export_onnx",
            "--bridge-dir",
            str(bundle_dir),
        ]
        print("[import_bundle] running:", " ".join(cmd))
        rc = subprocess.call(cmd)
        if rc != 0:
            return rc

    verify_cmd = [sys.executable, str(BRIDGE_DIR / "verify_contract.py"), "--bundle", str(bundle_dir)]
    print("[import_bundle] running:", " ".join(verify_cmd))
    return subprocess.call(verify_cmd)


if __name__ == "__main__":
    raise SystemExit(main())
