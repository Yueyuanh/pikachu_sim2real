#!/usr/bin/env python3
"""将原始硬件录包 (raw_hardware_log.npz) 重采样到严格均匀 200 Hz 并产出 PACE 标准 .pt 数据集。

输出格式 100% 兼容：
  - `mjlab_pikachu/src/mjlab/sysid/cli.py::validate_trajectory_data`
  - `reference/pace-sim2real-mjlab/src/pace_sim2real/scripts/fit.py`
  （tensor-only `.pt`，包含 keys: `time`, `dof_pos`, `des_dof_pos`，可用 `weights_only=True` 安全加载）

同时生成 `pace_meta.json` 与质检报告（采样率、最大间隙、有效摆幅、残差）。
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import load_pace_config  # noqa: E402


@dataclass(frozen=True)
class ResampleQualityReport:
    passed: bool
    reasons: list[str]
    joint_names: list[str]
    mjcf_names: list[str]
    dt_s: float
    num_raw_chirp_samples: int
    num_resampled_steps: int
    duration_s: float
    measured_rate_hz: float
    max_gap_ms: float
    p99_gap_ms: float
    min_joint_ptp_deg: float
    max_tracking_err_deg: float
    output_npz: str
    output_pt: str | None


def _save_pt_via_torch_or_mjlab(
    npz_path: Path,
    pt_path: Path,
    mjlab_python: str | None = None,
) -> Path | None:
    """Save tensor-only PACE `.pt` using local torch or mjlab_pikachu's venv python."""
    try:
        import torch

        arr = np.load(npz_path)
        payload = {
            "time": torch.from_numpy(arr["time"].astype(np.float32)),
            "dof_pos": torch.from_numpy(arr["dof_pos"].astype(np.float32)),
            "des_dof_pos": torch.from_numpy(arr["des_dof_pos"].astype(np.float32)),
        }
        pt_path.parent.mkdir(parents=True, exist_ok=True)
        torch.save(payload, pt_path)
        return pt_path
    except ImportError:
        pass

    if mjlab_python and Path(mjlab_python).exists():
        code = (
            "import sys, numpy as np, torch; "
            "arr = np.load(sys.argv[1]); "
            "torch.save({"
            "'time': torch.from_numpy(arr['time'].astype(np.float32)), "
            "'dof_pos': torch.from_numpy(arr['dof_pos'].astype(np.float32)), "
            "'des_dof_pos': torch.from_numpy(arr['des_dof_pos'].astype(np.float32))"
            "}, sys.argv[2])"
        )
        res = subprocess.run(
            [mjlab_python, "-c", code, str(npz_path), str(pt_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        if res.returncode == 0 and pt_path.exists():
            return pt_path
    return None


def resample_raw_log_to_pace(
    raw_npz_path: Path,
    *,
    output_dir: Path | None = None,
    dt_s: float = 0.005,
    min_rate_hz: float = 120.0,
    max_gap_ms_limit: float = 20.0,
    min_ptp_deg: float = 1.5,
    mjlab_python: str | None = None,
) -> ResampleQualityReport:
    """Extract the chirp segment from `raw_hardware_log.npz`, resample to uniform `dt_s`, and QC."""
    raw = np.load(raw_npz_path, allow_pickle=False)
    out_dir = output_dir or raw_npz_path.parent
    out_dir.mkdir(parents=True, exist_ok=True)

    joint_names = [str(x) for x in raw["joint_names"].tolist()]
    mjcf_names = [str(x) for x in raw["mjcf_names"].tolist()]
    chirp_start = int(raw["chirp_start_idx"])
    chirp_end = int(raw["chirp_end_idx"])

    t_host = np.asarray(raw["t_host_s"], dtype=np.float64)[chirp_start:chirp_end]
    q_robot = np.asarray(raw["q_robot"], dtype=np.float64)[chirp_start:chirp_end]
    q_des = np.asarray(raw["q_des_robot"], dtype=np.float64)[chirp_start:chirp_end]

    reasons: list[str] = []
    if len(t_host) < 10:
        raise ValueError(f"Chirp 有效采样点数不足 ({len(t_host)} < 10)，无法重采样。")

    t_rel = t_host - t_host[0]
    dts = np.diff(t_rel)
    if np.any(dts <= 0.0):
        # Strictly deduplicate / enforce monotonic timestamps
        keep = np.concatenate(([True], dts > 1e-9))
        t_rel = t_rel[keep]
        q_robot = q_robot[keep]
        q_des = q_des[keep]
        dts = np.diff(t_rel)

    duration = float(t_rel[-1])
    measured_rate_hz = (len(t_rel) - 1) / max(duration, 1e-6)
    max_gap_ms = float(np.max(dts) * 1000.0) if len(dts) else 0.0
    p99_gap_ms = float(np.percentile(dts, 99) * 1000.0) if len(dts) else 0.0

    if not (np.all(np.isfinite(q_robot)) and np.all(np.isfinite(q_des))):
        reasons.append("数据包含 NaN 或 Inf")
    if measured_rate_hz < min_rate_hz:
        reasons.append(f"实测采集频率 {measured_rate_hz:.1f} Hz < 最低要求 {min_rate_hz:.1f} Hz")
    if max_gap_ms > max_gap_ms_limit:
        reasons.append(f"最大帧间隔 {max_gap_ms:.2f} ms > 阈值 {max_gap_ms_limit:.1f} ms")

    num_steps = max(2, int(math.floor(duration / dt_s)) + 1)
    t_uniform = np.arange(num_steps, dtype=np.float64) * dt_s
    dof_pos = np.zeros((num_steps, q_robot.shape[1]), dtype=np.float64)
    des_dof_pos = np.zeros((num_steps, q_des.shape[1]), dtype=np.float64)
    for col in range(q_robot.shape[1]):
        dof_pos[:, col] = np.interp(t_uniform, t_rel, q_robot[:, col])
        des_dof_pos[:, col] = np.interp(t_uniform, t_rel, q_des[:, col])

    ptp_deg = np.degrees(np.ptp(dof_pos, axis=0))
    min_ptp = float(np.min(ptp_deg))
    max_track_err_deg = float(np.degrees(np.max(np.abs(des_dof_pos - dof_pos))))
    if min_ptp < min_ptp_deg:
        low_joints = [joint_names[i] for i, v in enumerate(ptp_deg) if v < min_ptp_deg]
        reasons.append(f"部分关节有效摆幅过小 (< {min_ptp_deg:.1f}°): {low_joints}")

    npz_out = out_dir / "chirp_data_200hz.npz"
    np.savez(
        npz_out,
        time=t_uniform.astype(np.float32),
        dof_pos=dof_pos.astype(np.float32),
        des_dof_pos=des_dof_pos.astype(np.float32),
        joint_names=np.asarray(joint_names),
        mjcf_names=np.asarray(mjcf_names),
        dt=np.float32(dt_s),
    )

    if mjlab_python is None:
        cfg = load_pace_config()
        mjlab_python = cfg.pace_cfg.get("mjlab", {}).get("python_bin")

    pt_out = _save_pt_via_torch_or_mjlab(npz_out, out_dir / "chirp_data.pt", mjlab_python=mjlab_python)
    report = ResampleQualityReport(
        passed=len(reasons) == 0,
        reasons=reasons,
        joint_names=joint_names,
        mjcf_names=mjcf_names,
        dt_s=dt_s,
        num_raw_chirp_samples=int(len(t_rel)),
        num_resampled_steps=int(num_steps),
        duration_s=round(float(t_uniform[-1]), 4),
        measured_rate_hz=round(measured_rate_hz, 2),
        max_gap_ms=round(max_gap_ms, 3),
        p99_gap_ms=round(p99_gap_ms, 3),
        min_joint_ptp_deg=round(min_ptp, 2),
        max_tracking_err_deg=round(max_track_err_deg, 2),
        output_npz=str(npz_out),
        output_pt=str(pt_out) if pt_out is not None else None,
    )
    (out_dir / "pace_meta.json").write_text(
        json.dumps(asdict(report), indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return report


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="将原始硬件录包重采样至 200 Hz 并生成 PACE 标准 chirp_data.pt")
    p.add_argument("--raw", type=Path, required=True, help="raw_hardware_log.npz 路径")
    p.add_argument("--out-dir", type=Path, default=None, help="输出目录（默认与 raw 同目录）")
    p.add_argument("--dt", type=float, default=0.005, help="目标均匀时间步长（默认 0.005s = 200 Hz）")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    rep = resample_raw_log_to_pace(args.raw, output_dir=args.out_dir, dt_s=args.dt)
    print(json.dumps(asdict(rep), indent=2, ensure_ascii=False))
    return 0 if rep.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
