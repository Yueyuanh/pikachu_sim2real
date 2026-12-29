"""Quantitative Sim2Real metrics, sliding-window batch evaluator, and parameter sensitivity sweep."""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Any

import numpy as np

from .log_loader import RealRecording
from .physics_rollout import RolloutConfig, RolloutResult, ShortHorizonRolloutEngine


@dataclass
class RolloutMetrics:
    start_idx: int
    t0_s: float
    duration_s: float
    warmup_s: float
    # Joint metrics (DM 20 motors focus + all 23)
    q_rmse_dm20_deg: float
    q_rmse_all23_deg: float
    q_max_err_dm20_deg: float
    dq_rmse_dm20_rad_s: float
    tau_rmse_dm20_nm: float
    tau_bias_dm20_nm: float
    per_joint_q_rmse_deg: list[float]
    per_joint_tau_rmse_nm: list[float]
    per_joint_q_bias_deg: list[float]
    top_worst_joints: list[dict[str, Any]]
    # Base / IMU metrics
    proj_grav_rmse: float
    grav_angle_rmse_deg: float
    grav_angle_max_deg: float
    gyro_rmse_rad_s: float
    sim_max_tilt_deg: float
    real_max_tilt_deg: float
    # L0 & safety
    l0_dm20_rmse_deg: float | None
    soft_limit_violations: int
    fell_in_sim: bool
    composite_loss: float
    # Real oscillation & tracking diagnostics (always populated, especially useful in REAL mode)
    real_roll_std_deg: float = 0.0
    real_roll_p2p_deg: float = 0.0
    real_roll_peak_hz: float = 0.0
    real_pitch_mean_deg: float = 0.0
    real_track_rmse_dm20_deg: float = 0.0
    real_peak_tau_nm: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "start_idx": self.start_idx,
            "t0_s": round(self.t0_s, 3),
            "duration_s": round(self.duration_s, 3),
            "q_rmse_dm20_deg": round(self.q_rmse_dm20_deg, 3),
            "q_rmse_all23_deg": round(self.q_rmse_all23_deg, 3),
            "q_max_err_dm20_deg": round(self.q_max_err_dm20_deg, 3),
            "dq_rmse_dm20_rad_s": round(self.dq_rmse_dm20_rad_s, 3),
            "tau_rmse_dm20_nm": round(self.tau_rmse_dm20_nm, 3),
            "tau_bias_dm20_nm": round(self.tau_bias_dm20_nm, 3),
            "proj_grav_rmse": round(self.proj_grav_rmse, 4),
            "grav_angle_rmse_deg": round(self.grav_angle_rmse_deg, 3),
            "grav_angle_max_deg": round(self.grav_angle_max_deg, 3),
            "gyro_rmse_rad_s": round(self.gyro_rmse_rad_s, 3),
            "sim_max_tilt_deg": round(self.sim_max_tilt_deg, 2),
            "real_max_tilt_deg": round(self.real_max_tilt_deg, 2),
            "l0_dm20_rmse_deg": None if self.l0_dm20_rmse_deg is None else round(self.l0_dm20_rmse_deg, 3),
            "soft_limit_violations": self.soft_limit_violations,
            "fell_in_sim": self.fell_in_sim,
            "composite_loss": round(self.composite_loss, 4),
            "real_roll_std_deg": round(self.real_roll_std_deg, 2),
            "real_roll_p2p_deg": round(self.real_roll_p2p_deg, 2),
            "real_roll_peak_hz": round(self.real_roll_peak_hz, 2),
            "real_pitch_mean_deg": round(self.real_pitch_mean_deg, 2),
            "real_track_rmse_dm20_deg": round(self.real_track_rmse_dm20_deg, 2),
            "real_peak_tau_nm": round(self.real_peak_tau_nm, 2),
            "top_worst_joints": self.top_worst_joints,
        }


def _gravity_angle_deg(pg_a: np.ndarray, pg_b: np.ndarray) -> np.ndarray:
    dot = np.sum(pg_a * pg_b, axis=-1)
    na = np.linalg.norm(pg_a, axis=-1)
    nb = np.linalg.norm(pg_b, axis=-1)
    cos_val = np.clip(dot / np.maximum(na * nb, 1e-8), -1.0, 1.0)
    return np.degrees(np.arccos(cos_val))


def compute_rollout_metrics(
    res: RolloutResult,
    *,
    soft_limits: np.ndarray | None = None,
    warmup_s: float = 0.05,
) -> RolloutMetrics:
    """Compute comprehensive Sim-vs-Real gap (or Real tracking/sway in REAL mode) metrics."""
    is_real_only = res.config.mode.upper() == "REAL"
    mask = np.ones(len(res.t_window), dtype=bool) if is_real_only else (res.t_window >= float(warmup_s))
    if int(np.sum(mask)) < 4:
        mask = np.ones(len(res.t_window), dtype=bool)
        eff_warmup = 0.0
    else:
        eff_warmup = 0.0 if is_real_only else float(warmup_s)

    # Real roll/pitch oscillation & tracking stats (always computed)
    qr_w = res.quat_real[mask].astype(np.float64)
    w, x, y, z = qr_w[:, 0], qr_w[:, 1], qr_w[:, 2], qr_w[:, 3]
    roll_deg = np.degrees(np.arctan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    pitch_deg = np.degrees(np.arcsin(np.clip(2.0 * (w * y - z * x), -1.0, 1.0)))
    real_roll_std = float(np.std(roll_deg))
    real_roll_p2p = float(np.max(roll_deg) - np.min(roll_deg))
    real_pitch_mean = float(np.mean(pitch_deg))
    real_roll_peak_hz = 0.0
    if len(roll_deg) >= 32:
        dt_est = float(np.median(np.diff(res.t_window[mask]))) if len(roll_deg) > 1 else 0.005
        if dt_est > 1e-5:
            freqs = np.fft.rfftfreq(len(roll_deg), d=dt_est)
            fmask = (freqs >= 0.3) & (freqs <= 10.0)
            if np.any(fmask):
                spec = np.abs(np.fft.rfft(roll_deg - np.mean(roll_deg)))[fmask]
                real_roll_peak_hz = float(freqs[fmask][int(np.argmax(spec))])

    track_err = res.q_des_real[mask] - res.q_real[mask]
    real_track_rmse_dm20 = float(np.degrees(np.sqrt(np.mean(track_err[:, :20] ** 2))))
    real_peak_tau = float(np.max(np.abs(res.tau_real[mask, :20])))

    dm_slice = slice(0, 20)
    if is_real_only:
        # In REAL playback mode, report real tracking error (q_des - q) in per-joint ranking!
        q_err = track_err
        dq_err = res.dq_real[mask]
        tau_err = res.tau_real[mask]
    else:
        q_err = res.q_sim[mask] - res.q_real[mask]
        dq_err = res.dq_sim[mask] - res.dq_real[mask]
        tau_err = res.tau_sim[mask] - res.tau_real[mask]

    per_j_q_rmse = np.degrees(np.sqrt(np.mean(q_err ** 2, axis=0)))
    per_j_q_bias = np.degrees(np.mean(q_err, axis=0))
    per_j_tau_rmse = np.sqrt(np.mean(tau_err ** 2, axis=0))

    q_rmse_dm20 = float(np.degrees(np.sqrt(np.mean(q_err[:, dm_slice] ** 2))))
    q_rmse_all23 = float(np.degrees(np.sqrt(np.mean(q_err ** 2))))
    q_max_dm20 = float(np.degrees(np.max(np.abs(q_err[:, dm_slice]))))
    dq_rmse_dm20 = float(np.sqrt(np.mean(dq_err[:, dm_slice] ** 2)))
    tau_rmse_dm20 = float(np.sqrt(np.mean(tau_err[:, dm_slice] ** 2)))
    tau_bias_dm20 = float(np.mean(np.abs(np.mean(tau_err[:, dm_slice], axis=0))))

    pg_sim = res.proj_grav_sim[mask]
    pg_real = res.proj_grav_real[mask]
    pg_rmse = float(np.sqrt(np.mean(np.sum((pg_sim - pg_real) ** 2, axis=-1))))
    grav_ang = _gravity_angle_deg(pg_sim, pg_real)
    grav_ang_rmse = float(np.sqrt(np.mean(grav_ang ** 2)))
    grav_ang_max = float(np.max(grav_ang))

    gyro_err = res.gyro_sim[mask] - res.gyro_real[mask]
    gyro_rmse = float(np.sqrt(np.mean(gyro_err ** 2)))

    # Nominal gravity vector for posture (biped vs crawl)
    ref_g = np.array([0.9854, 0.0, -0.1700], dtype=np.float32) if res.policy_name == "crawl" else np.array([0.0, 0.0, -1.0], dtype=np.float32)
    sim_tilt = _gravity_angle_deg(pg_sim, np.broadcast_to(ref_g, pg_sim.shape))
    real_tilt = _gravity_angle_deg(pg_real, np.broadcast_to(ref_g, pg_real.shape))
    sim_max_tilt = float(np.max(sim_tilt))
    real_max_tilt = float(np.max(real_tilt))
    fell = bool(sim_max_tilt > 55.0 or float(np.min(res.root_pos_sim[mask, 2])) < 0.08)

    soft_viol = 0
    if soft_limits is not None:
        lo = soft_limits[:20, 0] - 0.015
        hi = soft_limits[:20, 1] + 0.015
        viol_mask = (res.q_sim[mask, :20] < lo) | (res.q_sim[mask, :20] > hi)
        soft_viol = int(np.sum(np.any(viol_mask, axis=0)))

    # Rank worst DM20 joints by q RMSE
    order = np.argsort(-per_j_q_rmse[:20])[:5]
    top_worst = [
        {
            "idx": int(i),
            "name": res.joint_names[int(i)],
            "q_rmse_deg": round(float(per_j_q_rmse[int(i)]), 2),
            "q_bias_deg": round(float(per_j_q_bias[int(i)]), 2),
            "tau_rmse_nm": round(float(per_j_tau_rmse[int(i)]), 2),
        }
        for i in order
    ]

    # Normalized composite Real-to-Sim gap loss (lower is better)
    composite = (
        (q_rmse_dm20 / 5.0)
        + (grav_ang_rmse / 5.0)
        + (gyro_rmse / 0.5)
        + 0.5 * (tau_rmse_dm20 / 2.0)
    )

    return RolloutMetrics(
        start_idx=res.start_idx,
        t0_s=float(res.t_recording[0]),
        duration_s=float(res.t_window[-1]),
        warmup_s=eff_warmup,
        q_rmse_dm20_deg=q_rmse_dm20,
        q_rmse_all23_deg=q_rmse_all23,
        q_max_err_dm20_deg=q_max_dm20,
        dq_rmse_dm20_rad_s=dq_rmse_dm20,
        tau_rmse_dm20_nm=tau_rmse_dm20,
        tau_bias_dm20_nm=tau_bias_dm20,
        per_joint_q_rmse_deg=[float(x) for x in per_j_q_rmse],
        per_joint_tau_rmse_nm=[float(x) for x in per_j_tau_rmse],
        per_joint_q_bias_deg=[float(x) for x in per_j_q_bias],
        top_worst_joints=top_worst,
        proj_grav_rmse=pg_rmse,
        grav_angle_rmse_deg=grav_ang_rmse,
        grav_angle_max_deg=grav_ang_max,
        gyro_rmse_rad_s=gyro_rmse,
        sim_max_tilt_deg=sim_max_tilt,
        real_max_tilt_deg=real_max_tilt,
        l0_dm20_rmse_deg=None if res.l0_parity is None else float(res.l0_parity.dm20_rmse_deg),
        soft_limit_violations=soft_viol,
        fell_in_sim=fell,
        composite_loss=float(composite),
        real_roll_std_deg=real_roll_std,
        real_roll_p2p_deg=real_roll_p2p,
        real_roll_peak_hz=real_roll_peak_hz,
        real_pitch_mean_deg=real_pitch_mean,
        real_track_rmse_dm20_deg=real_track_rmse_dm20,
        real_peak_tau_nm=real_peak_tau,
    )


@dataclass
class BatchEvalSummary:
    recording_name: str
    mode: str
    horizon_s: float
    stride_s: float
    num_windows: int
    median_q_rmse_deg: float
    p90_q_rmse_deg: float
    median_grav_err_deg: float
    p90_grav_err_deg: float
    median_tau_rmse_nm: float
    median_gyro_rmse: float
    fall_rate: float
    worst_window: RolloutMetrics
    best_window: RolloutMetrics
    per_joint_mean_q_rmse_deg: list[float]
    windows: list[RolloutMetrics]

    def to_dict(self) -> dict[str, Any]:
        return {
            "recording_name": self.recording_name,
            "mode": self.mode,
            "horizon_s": self.horizon_s,
            "stride_s": self.stride_s,
            "num_windows": self.num_windows,
            "median_q_rmse_deg": round(self.median_q_rmse_deg, 3),
            "p90_q_rmse_deg": round(self.p90_q_rmse_deg, 3),
            "median_grav_err_deg": round(self.median_grav_err_deg, 3),
            "p90_grav_err_deg": round(self.p90_grav_err_deg, 3),
            "median_tau_rmse_nm": round(self.median_tau_rmse_nm, 3),
            "median_gyro_rmse": round(self.median_gyro_rmse, 3),
            "fall_rate": round(self.fall_rate, 4),
            "worst_window": self.worst_window.to_dict(),
            "best_window": self.best_window.to_dict(),
            "windows": [w.to_dict() for w in self.windows],
        }


def run_sliding_window_batch(
    engine: ShortHorizonRolloutEngine,
    rec: RealRecording,
    base_cfg: RolloutConfig,
    *,
    seg_start_idx: int,
    seg_end_idx: int,
    stride_s: float = 0.5,
    max_windows: int = 40,
) -> BatchEvalSummary:
    """Run sliding-window short-horizon rollouts across [seg_start_idx, seg_end_idx)."""
    sim_dt = float(engine.bundle.sim_dt)
    win_steps = max(4, int(round(base_cfg.horizon_s / sim_dt)))
    stride_steps = max(4, int(round(stride_s / sim_dt)))
    last_start = max(seg_start_idx, seg_end_idx - win_steps)

    starts = list(range(seg_start_idx, last_start + 1, stride_steps))
    if not starts:
        starts = [seg_start_idx]
    if len(starts) > max_windows:
        # Uniformly subsample across the segment so batch eval stays fast and representative
        picks = np.linspace(0, len(starts) - 1, max_windows, dtype=int)
        starts = [starts[i] for i in picks]

    metrics_list: list[RolloutMetrics] = []
    for s_idx in starts:
        w_cfg = replace(base_cfg, start_idx=s_idx, compute_ghost=False)
        res = engine.run_rollout(rec, w_cfg)
        m = compute_rollout_metrics(res, soft_limits=engine.soft_limits)
        metrics_list.append(m)

    q_arr = np.array([m.q_rmse_dm20_deg for m in metrics_list], dtype=np.float64)
    g_arr = np.array([m.grav_angle_rmse_deg for m in metrics_list], dtype=np.float64)
    t_arr = np.array([m.tau_rmse_dm20_nm for m in metrics_list], dtype=np.float64)
    w_arr = np.array([m.gyro_rmse_rad_s for m in metrics_list], dtype=np.float64)
    falls = np.array([1.0 if m.fell_in_sim else 0.0 for m in metrics_list], dtype=np.float64)
    per_j = np.mean([m.per_joint_q_rmse_deg for m in metrics_list], axis=0)

    worst = max(metrics_list, key=lambda m: m.composite_loss)
    best = min(metrics_list, key=lambda m: m.composite_loss)

    return BatchEvalSummary(
        recording_name=rec.name,
        mode=base_cfg.mode,
        horizon_s=base_cfg.horizon_s,
        stride_s=stride_s,
        num_windows=len(metrics_list),
        median_q_rmse_deg=float(np.median(q_arr)),
        p90_q_rmse_deg=float(np.percentile(q_arr, 90)),
        median_grav_err_deg=float(np.median(g_arr)),
        p90_grav_err_deg=float(np.percentile(g_arr, 90)),
        median_tau_rmse_nm=float(np.median(t_arr)),
        median_gyro_rmse=float(np.median(w_arr)),
        fall_rate=float(np.mean(falls)),
        worst_window=worst,
        best_window=best,
        per_joint_mean_q_rmse_deg=[float(x) for x in per_j],
        windows=metrics_list,
    )


@dataclass
class SweepResult:
    baseline_loss: float
    best_param: str
    best_value: float
    best_loss: float
    improvement_pct: float
    rows: list[dict[str, Any]]

    def to_dict(self) -> dict[str, Any]:
        return {
            "baseline_loss": round(self.baseline_loss, 4),
            "best_param": self.best_param,
            "best_value": self.best_value,
            "best_loss": round(self.best_loss, 4),
            "improvement_pct": round(self.improvement_pct, 2),
            "rows": self.rows,
        }


def run_parameter_sensitivity_sweep(
    engine: ShortHorizonRolloutEngine,
    rec: RealRecording,
    base_cfg: RolloutConfig,
    *,
    start_indices: list[int] | None = None,
) -> SweepResult:
    """1D sensitivity sweep over key Real2Sim parameters (CoM X/Y, friction, damping, delay)."""
    starts = start_indices or [base_cfg.start_idx]

    def _eval_cfg(c: RolloutConfig) -> tuple[float, float, float, float]:
        losses, qs, gs, taus = [], [], [], []
        for s_idx in starts:
            res = engine.run_rollout(rec, replace(c, start_idx=s_idx, compute_ghost=False))
            m = compute_rollout_metrics(res, soft_limits=engine.soft_limits)
            losses.append(m.composite_loss)
            qs.append(m.q_rmse_dm20_deg)
            gs.append(m.grav_angle_rmse_deg)
            taus.append(m.tau_rmse_dm20_nm)
        return float(np.mean(losses)), float(np.mean(qs)), float(np.mean(gs)), float(np.mean(taus))

    base_loss, base_q, base_g, base_tau = _eval_cfg(base_cfg)
    cx, cy, cz = base_cfg.com_offset_m
    sweep_plan: list[tuple[str, str, list[tuple[float, RolloutConfig]]]] = [
        (
            "com_x_cm",
            "质心 X 偏移 (cm)",
            [
                (v, replace(base_cfg, com_offset_m=(v / 100.0, cy, cz)))
                for v in (-3.0, -1.5, 0.0, 1.5, 3.0)
            ],
        ),
        (
            "com_y_cm",
            "质心 Y 偏移 (cm)",
            [
                (v, replace(base_cfg, com_offset_m=(cx, v / 100.0, cz)))
                for v in (-2.0, -1.0, 0.0, 1.0, 2.0)
            ],
        ),
        (
            "ground_friction",
            "地面摩擦 μ",
            [
                (v, replace(base_cfg, ground_friction=v))
                for v in (0.35, 0.6, 0.8, 1.1, 1.4)
            ],
        ),
        (
            "damping_scale",
            "关节阻尼倍率",
            [
                (v, replace(base_cfg, damping_scale=v))
                for v in (0.5, 0.8, 1.0, 1.4, 2.0)
            ],
        ),
        (
            "extra_delay_steps",
            "额外延迟 (步@200Hz)",
            [
                (float(v), replace(base_cfg, extra_delay_steps=v))
                for v in (0, 1, 2, 3)
            ],
        ),
    ]

    rows: list[dict[str, Any]] = []
    best_param = "baseline"
    best_value = 0.0
    best_loss = base_loss
    for key, label, trials in sweep_plan:
        for val, tcfg in trials:
            loss, q_r, g_r, tau_r = _eval_cfg(tcfg)
            delta_pct = (base_loss - loss) / max(base_loss, 1e-6) * 100.0
            rows.append(
                {
                    "param": key,
                    "label": label,
                    "value": val,
                    "composite_loss": round(loss, 4),
                    "delta_pct": round(delta_pct, 2),
                    "q_rmse_deg": round(q_r, 3),
                    "grav_err_deg": round(g_r, 3),
                    "tau_rmse_nm": round(tau_r, 3),
                }
            )
            if loss < best_loss:
                best_loss = loss
                best_param = key
                best_value = val

    imp = (base_loss - best_loss) / max(base_loss, 1e-6) * 100.0
    return SweepResult(
        baseline_loss=base_loss,
        best_param=best_param,
        best_value=best_value,
        best_loss=best_loss,
        improvement_pct=imp,
        rows=rows,
    )
