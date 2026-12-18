#!/usr/bin/env python3
"""One entry point for twin-first acquisition and local PACE fitting."""
from pathlib import Path
import os
import sys
import yaml

ROOT = Path(__file__).resolve().parents[1]
PACE = ROOT / "02-real2sim-pace"
# Use the same environment as the established digital-twin application.
python_bin = Path(yaml.safe_load((PACE / "configs/pace_v038.yaml").read_text())["mjlab"]["python_bin"])
if Path(sys.executable).resolve() != python_bin.resolve() and python_bin.exists():
    os.execv(str(python_bin), [str(python_bin), str(Path(__file__).resolve()), *sys.argv[1:]])
sys.path[:0] = [str(ROOT), str(PACE)]


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ("collect", "fit", "smoke"):
        print("用法：python3 digital_twin/pace.py {collect|fit|smoke} --help")
        return 2
    if sys.argv[1] == "collect":
        from excitation.run_excitation import main as run
    elif sys.argv[1] == "fit":
        from pace_fit.run_pace_fit import main as run
    else:
        from excitation.twin_acceptance import main as run
    return run(sys.argv[2:])


if __name__ == "__main__":
    raise SystemExit(main())
