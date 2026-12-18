#!/usr/bin/env python3
"""Local PACE fit and held-out replay using the recorded controller contract."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import sys

PACE_DIR = Path(__file__).resolve().parents[1]
if str(PACE_DIR) not in sys.path:
    sys.path.insert(0, str(PACE_DIR))


def main(argv=None):
    p = argparse.ArgumentParser(description="V038 PACE：原生 MuJoCo CMA-ES 拟合 / 独立录包验证")
    p.add_argument("--data", type=Path, help="通过 QC 的 run 目录")
    p.add_argument("--num-envs", type=int, default=16, help="每代 CMA-ES 候选数（CPU 逐个回放）")
    p.add_argument("--max-iterations", type=int, default=30)
    p.add_argument("--max-delay", type=int, default=10)
    p.add_argument("--sigma", type=float, default=0.4)
    p.add_argument("--log-dir", type=Path, default=PACE_DIR / "pace_fit/runs")
    p.add_argument("--run-dir", type=Path, help="已有拟合结果目录，用于验证")
    p.add_argument("--validate-data", type=Path, help="另一轮独立采集的 run 目录")
    args = p.parse_args(argv)
    from pace_fit.mujoco_fit import fit_dataset, validate_fit
    if args.validate_data is not None:
        if args.run_dir is None:
            p.error("验证需同时传入 --run-dir")
        result = validate_fit(args.run_dir, args.validate_data)
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return 0 if result["passed"] else 1
    if args.data is None:
        p.error("请传入 --data，或 --run-dir 与 --validate-data")
    result = fit_dataset(args.data, log_dir=args.log_dir, population=args.num_envs,
                         iterations=args.max_iterations, max_delay=args.max_delay, sigma=args.sigma)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
