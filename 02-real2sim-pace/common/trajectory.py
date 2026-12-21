"""Collision-free hanging trajectory generator for Pikachu V038 PACE excitation.

Strictly aligned with `mjlab_pikachu/src/mjlab/sysid/pikachu_v038.py::generate_safe_chirp_trajectory`
while adding safe smooth ramp-to-neutral, hold, and return-to-neutral segments for real hardware.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

import numpy as np

from .config import JointRecord
from .kinematics_map import clamp_robot_position


@dataclass(frozen=True)
class ExcitationSchedule:
    """Full hardware-safe excitation timeline in Robot URDF coordinates [rad]."""

    joint_names: tuple[str, ...]
    mjcf_names: tuple[str, ...]
    dt: float
    time_s: np.ndarray            # (T,)
    q_des_robot: np.ndarray       # (T, J)
    dq_des_robot: np.ndarray      # (T, J)
    phase_labels: tuple[str, ...] # per-step label: goto_neutral / hold / chirp / return_neutral
    chirp_start_idx: int
    chirp_end_idx: int            # exclusive

    @property
    def num_steps(self) -> int:
        return int(self.time_s.shape[0])

    @property
    def total_duration_s(self) -> float:
        return float(self.time_s[-1]) if len(self.time_s) else 0.0

    @property
    def chirp_ranges_deg(self) -> dict[str, list[float]]:
        """Actual commanded extrema after phase, envelope, scaling and clipping."""
        q = np.degrees(self.q_des_robot[self.chirp_start_idx:self.chirp_end_idx])
        return {name: [float(col.min()), float(col.max())] for name, col in zip(self.joint_names, q.T)}


def build_cosine_ramp(
    q_start: np.ndarray,
    q_target: np.ndarray,
    *,
    dt: float,
    min_duration_s: float = 2.5,
    max_vel_rad_s: float = 0.6,
) -> np.ndarray:
    """Generate a C1-smooth cosine ramp from q_start to q_target respecting max_vel_rad_s."""
    q0 = np.asarray(q_start, dtype=np.float64).reshape(-1)
    q1 = np.asarray(q_target, dtype=np.float64).reshape(-1)
    max_delta = float(np.max(np.abs(q1 - q0))) if q0.size else 0.0
    # Peak velocity of cosine ramp 0.5*(1 - cos(pi*t/T)) is (pi / (2*T)) * delta
    needed_t = (math.pi * max_delta) / max(2.0 * max_vel_rad_s, 1e-6)
    duration = max(float(min_duration_s), needed_t)
    steps = max(2, int(math.ceil(duration / dt)) + 1)
    alpha = 0.5 * (1.0 - np.cos(np.linspace(0.0, math.pi, steps, dtype=np.float64)))
    return q0[None, :] + alpha[:, None] * (q1 - q0)[None, :]


def build_safe_chirp_segment(
    joints: Sequence[JointRecord],
    *,
    duration_s: float = 6.0,
    dt: float = 0.005,
    amp_scale: float = 1.0,
    min_frequency: float | None = None,
    max_frequency: float | None = None,
    ramp_duration_s: float = 0.5,
) -> tuple[np.ndarray, np.ndarray]:
    """Generate V038 collision-free chirp trajectory strictly inside STL safe_range_rad.

    Matches `mjlab.sysid.pikachu_v038.generate_safe_chirp_trajectory` mathematically so
    sim-only dry runs and real hardware runs use the exact same waveform convention.
    """
    if duration_s <= 0.0 or dt <= 0.0:
        raise ValueError("duration_s and dt must be positive")
    if not math.isfinite(amp_scale) or amp_scale <= 0.0 or amp_scale > 1.0 + 1e-9:
        raise ValueError(f"amp_scale 必须在 (0, 1.0] 范围内，收到 {amp_scale}")

    num_steps = max(2, int(round(duration_s / dt)))
    t = np.arange(num_steps, dtype=np.float64) * dt

    envelope = np.ones_like(t)
    ramp_steps = min(num_steps // 4, max(1, int(round(ramp_duration_s / dt))))
    if ramp_steps > 1:
        ramp = 0.5 * (1.0 - np.cos(np.linspace(0.0, math.pi, ramp_steps, dtype=np.float64)))
        envelope[:ramp_steps] = ramp
        envelope[-ramp_steps:] = ramp[::-1]

    traj = np.zeros((num_steps, len(joints)), dtype=np.float64)
    for idx, j in enumerate(joints):
        f_min = j.chirp_freq_hz[0] if min_frequency is None else float(min_frequency)
        f_max = j.chirp_freq_hz[1] if max_frequency is None else float(max_frequency)
        if f_min <= 0.0 or f_max < f_min:
            raise ValueError(f"无效扫频范围 ({f_min}, {f_max}) for {j.name}")
        # Never exceed the joint's own upper frequency bound unless explicitly lower
        f_max = min(f_max, j.chirp_freq_hz[1]) if max_frequency is not None else f_max
        if f_max < f_min:
            f_min = f_max

        phase = 2.0 * math.pi * (f_min * t + ((f_max - f_min) / (2.0 * duration_s)) * (t**2))
        center = j.chirp_center_rad
        safe_lo, safe_hi = j.safe_range_rad
        max_allowed_amp = max(0.0, min(center - safe_lo, safe_hi - center))
        amp = min(j.chirp_amp_rad * amp_scale, max_allowed_amp)

        sign = -1.0 if j.name.startswith("right_") else 1.0
        phase_offset = (idx % 5) * (0.25 * math.pi)
        wave = np.sin(phase + phase_offset) - math.sin(phase_offset)
        peak = float(np.max(np.abs(wave)))
        if peak > 1.0:
            wave = wave / peak
        q_col = center + sign * amp * envelope * wave
        traj[:, idx] = np.clip(q_col, safe_lo, safe_hi)

    return t, traj


def build_full_excitation_schedule(
    joints: Sequence[JointRecord],
    q_initial_robot: Sequence[float],
    *,
    dt: float = 0.005,
    chirp_duration_s: float = 6.0,
    amp_scale: float = 1.0,
    min_frequency: float | None = None,
    max_frequency: float | None = None,
    goto_duration_s: float = 3.0,
    goto_max_vel_rad_s: float = 0.6,
    hold_duration_s: float = 0.5,
    chirp_ramp_s: float = 0.5,
    return_duration_s: float = 1.5,
    active_mask: Sequence[bool] | None = None,
) -> ExcitationSchedule:
    """Build complete safe hardware schedule: Goto-Neutral -> Hold -> Chirp -> Return-Neutral.

    If `active_mask` is provided (e.g. L2 single-joint test while holding sibling joints at
    neutral), inactive joints smoothly hold their collision-free hanging neutral pose.
    """
    n = len(joints)
    if len(q_initial_robot) != n:
        raise ValueError(f"q_initial_robot length {len(q_initial_robot)} != {n}")

    q_start = np.asarray(q_initial_robot, dtype=np.float64)
    q_neutral = np.array([clamp_robot_position(j.chirp_center_rad, j)[0] for j in joints], dtype=np.float64)

    seg_goto = build_cosine_ramp(
        q_start, q_neutral, dt=dt, min_duration_s=goto_duration_s, max_vel_rad_s=goto_max_vel_rad_s
    )
    hold_steps = max(1, int(round(hold_duration_s / dt)))
    seg_hold = np.repeat(q_neutral[None, :], hold_steps, axis=0)

    _, seg_chirp = build_safe_chirp_segment(
        joints,
        duration_s=chirp_duration_s,
        dt=dt,
        amp_scale=amp_scale,
        min_frequency=min_frequency,
        max_frequency=max_frequency,
        ramp_duration_s=chirp_ramp_s,
    )
    if active_mask is not None:
        for i, is_active in enumerate(active_mask):
            if not is_active:
                seg_chirp[:, i] = q_neutral[i]

    seg_return = build_cosine_ramp(
        seg_chirp[-1], q_neutral, dt=dt, min_duration_s=return_duration_s, max_vel_rad_s=goto_max_vel_rad_s
    )

    q_all = np.vstack([seg_goto, seg_hold, seg_chirp, seg_return])
    # Final defensive hard clamp against STL safe_range_rad (except goto start if slightly outside)
    chirp_start = seg_goto.shape[0] + seg_hold.shape[0]
    chirp_end = chirp_start + seg_chirp.shape[0]
    for i, j in enumerate(joints):
        lo, hi = j.safe_range_rad
        q_all[seg_goto.shape[0] :, i] = np.clip(q_all[seg_goto.shape[0] :, i], lo, hi)

    dq_all = np.gradient(q_all, dt, axis=0)
    time_s = np.arange(q_all.shape[0], dtype=np.float64) * dt
    labels = (
        ["goto_neutral"] * seg_goto.shape[0]
        + ["hold_neutral"] * seg_hold.shape[0]
        + ["chirp"] * seg_chirp.shape[0]
        + ["return_neutral"] * seg_return.shape[0]
    )
    return ExcitationSchedule(
        joint_names=tuple(j.name for j in joints),
        mjcf_names=tuple(j.mjcf_name for j in joints),
        dt=dt,
        time_s=time_s,
        q_des_robot=q_all,
        dq_des_robot=dq_all,
        phase_labels=tuple(labels),
        chirp_start_idx=chirp_start,
        chirp_end_idx=chirp_end,
    )
