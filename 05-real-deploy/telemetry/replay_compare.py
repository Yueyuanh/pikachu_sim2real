"""Load & summarize blackbox `.npz` recordings (and optionally push replay frames to Twin)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np


def summarize_recording(npz_path: str | Path) -> dict[str, Any]:
    path = Path(npz_path).resolve()
    data = np.load(path, allow_pickle=False)
    t = np.asarray(data["t"], dtype=np.float64)
    q = np.asarray(data["q"], dtype=np.float64)
    q_des = np.asarray(data["q_des"], dtype=np.float64)
    tau = np.asarray(data["tau"], dtype=np.float64)
    quat = np.asarray(data["quat_wxyz"], dtype=np.float64)
    t_mos = np.asarray(data["t_mos"], dtype=np.float64)
    estop = np.asarray(data["estop"], dtype=np.int8)
    jnames = [str(x) for x in data["joint_names"]]

    dur = float(t[-1] - t[0]) if len(t) > 1 else 0.0
    err = np.abs(q_des - q)
    per_joint_rmse = np.sqrt(np.mean(err ** 2, axis=0))
    r33 = np.clip(1.0 - 2.0 * (quat[:, 1] ** 2 + quat[:, 2] ** 2), -1.0, 1.0)
    tilt_deg = np.degrees(np.arccos(r33))
    worst_idx = int(np.argmax(per_joint_rmse))

    return {
        "file": path.name,
        "path": str(path),
        "num_frames": int(len(t)),
        "duration_s": round(dur, 3),
        "avg_hz": round(((len(t)-1) / dur) if dur > 1e-3 else 0.0, 1),
        "max_tilt_deg": round(float(np.max(tilt_deg)), 2),
        "mean_tilt_deg": round(float(np.mean(tilt_deg)), 2),
        "max_track_err_rad": round(float(np.max(err)), 4),
        "worst_joint": jnames[worst_idx],
        "worst_joint_rmse_rad": round(float(per_joint_rmse[worst_idx]), 4),
        "max_abs_tau_nm": round(float(np.max(np.abs(tau))), 3),
        "max_mos_temp_c": round(float(np.max(t_mos)), 1),
        "estop_frames": int(np.sum(estop)),
    }


def main() -> int:
    p = argparse.ArgumentParser(description="Summarize a Stage 05 blackbox recording")
    p.add_argument("npz", type=Path, help="Path to recording .npz file")
    args = p.parse_args()
    print(json.dumps(summarize_recording(args.npz), indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
