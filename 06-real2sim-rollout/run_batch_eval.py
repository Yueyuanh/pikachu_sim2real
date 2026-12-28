#!/usr/bin/env python3
"""CLI batch sliding-window evaluation & Real2Sim parameter sensitivity sweep."""

from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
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

from rollout_core._paths import RECORDINGS_DIR, REPORTS_DIR  # noqa: E402
from rollout_core import (  # noqa: E402
    RolloutConfig,
    ShortHorizonRolloutEngine,
    discover_recordings,
    load_recording,
    run_parameter_sensitivity_sweep,
    run_sliding_window_batch,
)


def main() -> int:
    p = argparse.ArgumentParser(description="Batch sliding-window Real2Sim rollout evaluation")
    p.add_argument("--npz", default=None, help="Path to Stage 05 blackbox .npz (default: latest real RL)")
    p.add_argument("--mode", default="L0+L1", choices=("L1", "L2", "L0+L1"))
    p.add_argument("--version", default="v3", choices=("v2", "v3", "v4"))
    p.add_argument("--horizon", type=float, default=0.8, help="Rollout horizon H in seconds")
    p.add_argument("--stride", type=float, default=0.4, help="Sliding window stride in seconds")
    p.add_argument("--max-windows", type=int, default=30, help="Max windows to evaluate")
    p.add_argument("--last-seconds", type=float, default=None, help="Only evaluate the last N seconds (e.g. before E-STOP)")
    p.add_argument("--gain-mode", default="log_gains", choices=("log_gains", "bundle_gains"))
    p.add_argument("--vel-init", default="kinematic_contact", choices=("kinematic_contact", "zero"))
    p.add_argument("--sweep", action="store_true", help="Also run 1D sensitivity sweep (CoM/friction/damping/delay)")
    p.add_argument("--out-dir", default=None, help="Optional output directory for JSON/CSV report")
    args = p.parse_args()

    if args.npz:
        npz_path = Path(args.npz).resolve()
    else:
        recs = discover_recordings(RECORDINGS_DIR, include_twin=False)
        if not recs:
            raise SystemExit(f"No real recordings found in {RECORDINGS_DIR}")
        npz_path = Path(recs[0]["path"])

    rec = load_recording(npz_path)
    engine = ShortHorizonRolloutEngine(args.version)

    if args.last_seconds is not None:
        end_idx = rec.num_frames
        start_idx = rec.index_at_time(max(0.0, rec.duration_s - float(args.last_seconds)))
    else:
        seg = rec.best_rl_segment()
        start_idx = seg.start_idx if seg else 0
        end_idx = seg.end_idx if seg else rec.num_frames

    base_cfg = RolloutConfig(
        mode=args.mode,
        start_idx=start_idx,
        horizon_s=args.horizon,
        bundle_version=args.version,
        gain_mode=args.gain_mode,
        vel_init_mode=args.vel_init,
        compute_ghost=False,
    )

    batch = run_sliding_window_batch(
        engine,
        rec,
        base_cfg,
        seg_start_idx=start_idx,
        seg_end_idx=end_idx,
        stride_s=args.stride,
        max_windows=args.max_windows,
    )

    print(f"=== Real2Sim Batch Evaluation: {rec.name} ({args.mode}, {args.version}) ===")
    print(f"Windows evaluated : {batch.num_windows} (H={batch.horizon_s:.2f}s, stride={batch.stride_s:.2f}s)")
    print(f"q RMSE DM20 (med / P90)    : {batch.median_q_rmse_deg:.2f}° / {batch.p90_q_rmse_deg:.2f}°")
    print(f"Grav tilt err (med / P90)  : {batch.median_grav_err_deg:.2f}° / {batch.p90_grav_err_deg:.2f}°")
    print(f"Gyro RMSE (med)            : {batch.median_gyro_rmse:.3f} rad/s")
    print(f"Torque RMSE DM20 (med)     : {batch.median_tau_rmse_nm:.3f} Nm")
    print(f"Sim fall rate              : {batch.fall_rate * 100:.1f}%")
    print(
        f"Worst window               : t0={batch.worst_window.t0_s:.2f}s "
        f"(q={batch.worst_window.q_rmse_dm20_deg:.2f}°, grav={batch.worst_window.grav_angle_rmse_deg:.2f}°, "
        f"top={batch.worst_window.top_worst_joints[0]['name']})"
    )

    sweep_dict = None
    if args.sweep:
        # Pick 3 representative windows (best, median-ish, worst)
        mid_w = batch.windows[len(batch.windows) // 2]
        starts = sorted({batch.best_window.start_idx, mid_w.start_idx, batch.worst_window.start_idx})
        sw = run_parameter_sensitivity_sweep(engine, rec, base_cfg, start_indices=starts)
        sweep_dict = sw.to_dict()
        print("\n=== Parameter Sensitivity Sweep (averaged over representative windows) ===")
        print(f"Baseline composite loss: {sw.baseline_loss:.4f}")
        print(f"Best single-param tweak: {sw.best_param} = {sw.best_value:g} ({sw.improvement_pct:+.2f}%)")
        for r in sw.rows:
            print(
                f"  {r['param']:18s} = {r['value']:6g} -> loss={r['composite_loss']:.4f} "
                f"({r['delta_pct']:+6.2f}%) | q={r['q_rmse_deg']:.2f}° grav={r['grav_err_deg']:.2f}° tau={r['tau_rmse_nm']:.2f}Nm"
            )

    if args.out_dir is not None:
        out_dir = Path(args.out_dir).resolve()
    else:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_dir = REPORTS_DIR / f"{ts}_{npz_path.stem}_{args.mode.lower().replace('+', '_')}"
    out_dir.mkdir(parents=True, exist_ok=True)

    report = {
        "recording": str(npz_path),
        "batch": batch.to_dict(),
        "sweep": sweep_dict,
    }
    (out_dir / "summary.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    with (out_dir / "windows.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["start_idx", "t0_s", "q_rmse_dm20_deg", "grav_angle_rmse_deg", "gyro_rmse_rad_s", "tau_rmse_dm20_nm", "l0_dm20_rmse_deg", "fell_in_sim", "composite_loss"])
        for row in batch.windows:
            w.writerow([
                row.start_idx,
                f"{row.t0_s:.3f}",
                f"{row.q_rmse_dm20_deg:.3f}",
                f"{row.grav_angle_rmse_deg:.3f}",
                f"{row.gyro_rmse_rad_s:.3f}",
                f"{row.tau_rmse_dm20_nm:.3f}",
                "" if row.l0_dm20_rmse_deg is None else f"{row.l0_dm20_rmse_deg:.3f}",
                int(row.fell_in_sim),
                f"{row.composite_loss:.4f}",
            ])
    print(f"\nReport saved to: {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
