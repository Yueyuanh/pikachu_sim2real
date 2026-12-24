"""Safe Per-Joint PD Controller Tuning Manager (Simulation -> Real Hardware) for Pikachu V038.

Engineering & Safety Guarantees:
  1. Separate strict Kp/Kd/torque/velocity ceilings for DM4310/DM4310P vs DM3507 (never mixed!).
  2. Every commanded target (Hold / Step / Sine) is hard-clamped inside the V038 STL safe box
     minus a configurable safety margin (default 3.0 deg) so motors cannot jam hard stops or overheat.
  3. Serial kinematic chain holding: when tuning a distal joint (e.g. knee/ankle/elbow),
     all upstream joints in the same limb (plus any already-tuned locked joints) hold their
     configured `hold_target_deg` cleanly.
  4. Simulation-first workflow: tune step/sine ranges & mouse-drag disturbance response in
     `SIM_PD_TUNE`, click "Record Test Range" to persist into `digital_twin/configs/pd_tuning_profile.yaml`,
     then switch to `REAL_PD_TUNE` (starting from conservative real gains, never blindly copying sim Kp!).
  5. Hanging-safe pose presets only (`urdf_zero`, `biped_stand`, `hanging_neutral`; no `quad_crawl`).
"""

from __future__ import annotations

import csv
from dataclasses import asdict, dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
import yaml

from .state_bus import CANONICAL_MJCF_JOINTS, MJCF_TO_IDX, NUM_DOF

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
PD_PROFILE_PATH = REPO_ROOT / "digital_twin" / "configs" / "pd_tuning_profile.yaml"
PD_LOGS_DIR = REPO_ROOT / "digital_twin" / "logs" / "pd_runs"


def pose_command_bounds_rad(cfg: Any, jname: str, *, use_xml_limits: bool = False) -> tuple[float, float]:
    """Whole-pose command bounds from topology SSOT; when global XML limits are active, sync to XML range."""
    joint = cfg.by_name[jname]
    if use_xml_limits:
        base = joint.xml_range_rad
        margin = math.radians(1.5)
        return base[0] + margin, base[1] - margin
    entry = next(item for item in cfg.topology["joints"] if item["name"] == jname)
    override = entry.get("pd_pose_limit_rad")
    if override is not None:
        lo, hi = map(float, override)
        if not (math.isfinite(lo) and math.isfinite(hi) and joint.xml_range_rad[0] <= lo < hi <= joint.xml_range_rad[1]):
            raise ValueError(f"{jname} pd_pose_limit_rad 必须位于机械限位内")
        return lo, hi
    base = joint.safe_range_rad
    margin = math.radians(3.0)
    return base[0] + margin, base[1] - margin

# Exact serial parent chains for every Damiao motor (from V038 kinematic tree)
SERIAL_UPSTREAM_CHAINS: dict[str, tuple[str, ...]] = {
    # Left leg
    "left_hip_pitch": (),
    "left_hip_roll": ("left_hip_pitch",),
    "left_hip_yaw": ("left_hip_pitch", "left_hip_roll"),
    "left_knee": ("left_hip_pitch", "left_hip_roll", "left_hip_yaw"),
    "left_ankle_pitch": ("left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee"),
    # Right leg
    "right_hip_pitch": (),
    "right_hip_roll": ("right_hip_pitch",),
    "right_hip_yaw": ("right_hip_pitch", "right_hip_roll"),
    "right_knee": ("right_hip_pitch", "right_hip_roll", "right_hip_yaw"),
    "right_ankle_pitch": ("right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee"),
    # Left arm
    "left_arm_pitch": (),
    "left_arm_roll": ("left_arm_pitch",),
    "left_arm_yaw": ("left_arm_pitch", "left_arm_roll"),
    "left_elbow": ("left_arm_pitch", "left_arm_roll", "left_arm_yaw"),
    # Right arm
    "right_arm_pitch": (),
    "right_arm_roll": ("right_arm_pitch",),
    "right_arm_yaw": ("right_arm_pitch", "right_arm_roll"),
    "right_elbow": ("right_arm_pitch", "right_arm_roll", "right_arm_yaw"),
    # Head DM motors
    "head_pitch": (),
    "head_roll": ("head_pitch",),
}

# Actuator-specific hard safety ceilings (NEVER mix DM3507 and DM4310/P!)
ACTUATOR_PD_LIMITS: dict[str, dict[str, float]] = {
    "DM4310P": {
        "kp_max_sim": 60.0,
        "kd_max_sim": 4.0,
        "kp_max_real": 25.0,
        "kd_min_real": 0.15,
        "kd_max_real": 2.5,
        "default_sim_kp": 24.0,
        "default_sim_kd": 1.4,
        "default_real_kp": 6.0,
        "default_real_kd": 0.8,
        "tau_trip_nm": 5.0,
        "vel_trip_rad_s": 10.0,
    },
    "DM4310": {
        "kp_max_sim": 60.0,
        "kd_max_sim": 4.0,
        "kp_max_real": 25.0,
        "kd_min_real": 0.15,
        "kd_max_real": 2.5,
        "default_sim_kp": 20.0,
        "default_sim_kd": 1.2,
        "default_real_kp": 5.0,
        "default_real_kd": 0.7,
        "tau_trip_nm": 4.5,
        "vel_trip_rad_s": 10.0,
    },
    "DM3507": {
        "kp_max_sim": 20.0,
        "kd_max_sim": 1.5,
        "kp_max_real": 10.0,
        "kd_min_real": 0.10,
        "kd_max_real": 1.0,
        "default_sim_kp": 6.0,
        "default_sim_kd": 0.35,
        "default_real_kp": 1.5,
        "default_real_kd": 0.12,
        "tau_trip_nm": 2.2,
        "vel_trip_rad_s": 12.0,
    },
}

# Round-3 conservative retest candidates from 2026-12-18 23:27-23:33 limb Step + 0.5Hz Sine logs;
# Keep conservative head defaults for a missing profile. The 2026-12-22 real
# head retest candidates and reduced pitch step live in pd_tuning_profile.yaml.
SAFE_INITIAL_REAL_PD: dict[str, tuple[float, float]] = {
    "left_hip_pitch": (18.0, 1.15),
    "left_hip_roll": (16.5, 0.95),
    "left_hip_yaw": (10.5, 0.40),
    "left_knee": (13.0, 0.50),
    "left_ankle_pitch": (7.5, 0.32),
    "right_hip_pitch": (18.0, 1.15),
    "right_hip_roll": (16.5, 0.95),
    "right_hip_yaw": (10.5, 0.40),
    "right_knee": (13.0, 0.50),
    "right_ankle_pitch": (7.5, 0.32),
    "left_arm_pitch": (14.0, 0.60),
    "left_arm_roll": (17.0, 0.78),
    "left_arm_yaw": (3.0, 0.15),
    "left_elbow": (8.5, 0.30),
    "right_arm_pitch": (14.0, 0.60),
    "right_arm_roll": (17.0, 0.78),
    "right_arm_yaw": (3.0, 0.15),
    "right_elbow": (8.5, 0.30),
    "head_pitch": (10.0, 1.40),
    "head_roll": (10.0, 1.40),
}


@dataclass
class JointPDProfile:
    """Per-joint PD tuning parameters & recorded safe test ranges."""

    name: str
    mjcf_name: str
    actuator: str
    sim_kp: float
    sim_kd: float
    real_kp: float
    real_kd: float
    center_deg: float
    step_amp_deg: float
    sine_amp_deg: float
    sine_freq_hz: float
    hold_target_deg: float
    sim_recorded: bool = False
    real_tuned: bool = False
    locked_hold: bool = False

    def step_amplitude(self, *, is_real: bool) -> float:
        # A ±6° reversal at Kp=24 requests over 5 Nm before gravity.
        if self.name == "head_pitch" and not is_real:
            return min(self.step_amp_deg, 3.0)
        return self.step_amp_deg


@dataclass
class JointPDCommand:
    """Resolved safe command for a single joint in a PD tuning step."""

    name: str
    mjcf_name: str
    idx: int
    role: str  # "active" | "upstream" | "locked" | "pose"
    q_des_rad: float
    kp: float
    kd: float
    tau_trip_nm: float
    vel_trip_rad_s: float
    use_xml_limits: bool = False
    bypass_limits: bool = False


class PDTuningManager:
    """Manages 20-joint PD tuning state, safe range clamping, waveforms, and YAML persistence."""

    def __init__(
        self,
        pace_cfg: Any,
        *,
        profile_path: Path = PD_PROFILE_PATH,
        safety_margin_deg: float = 3.0,
        use_xml_limits: bool = False,
        pose_limit_protection: bool = True,
    ) -> None:
        self.pace_cfg = pace_cfg
        self.profile_path = Path(profile_path)
        self.safety_margin_deg = max(1.0, float(safety_margin_deg))

        self.dm_joints = [j for j in pace_cfg.joints if j.is_dm_motor]
        self.use_xml_limits: bool = bool(use_xml_limits)
        self.pose_limit_protection: bool = bool(pose_limit_protection)
        self.profiles: dict[str, JointPDProfile] = {}
        self._init_default_profiles()
        self.load_profile()

        # Live interactive tuning state
        self.active_joint: str = self.dm_joints[0].name if self.dm_joints else "left_hip_pitch"
        self.waveform: str = "hold"  # "hold" | "step" | "sine"
        self.step_period_s: float = 2.5
        self.auto_lock_upstream: bool = True
        self.waveform_t0: float = 0.0
        self._manual_step_sign: int = 0  # -1, 0, +1 manual step override
        self.pose_name: str | None = None
        self.pose_start_q: np.ndarray | None = None
        self.pose_goal_q: np.ndarray | None = None
        self.pose_duration_s: float = 0.0
        self._pose_elapsed_s: float = 0.0
        self._pose_settle_s: float = 0.0
        self._pose_last_s: float = 0.0

    def _init_default_profiles(self) -> None:
        self.profiles.clear()
        for j in self.dm_joints:
            lim = ACTUATOR_PD_LIMITS.get(j.actuator, ACTUATOR_PD_LIMITS["DM4310"])
            r_kp, r_kd = SAFE_INITIAL_REAL_PD.get(j.name, (lim["default_real_kp"], lim["default_real_kd"]))
            lo_deg, hi_deg = self.safe_bounds_deg(j.name)
            center = self._clamp(math.degrees(float(j.chirp_center_rad)), lo_deg, hi_deg)
            avail = max(0.0, min(center - lo_deg, hi_deg - center))
            step_amp = round(min(6.0, max(2.0, avail * 0.40)), 1) if avail >= 2.0 else round(avail, 1)
            sine_amp = round(min(8.0, max(2.0, avail * 0.50)), 1) if avail >= 2.0 else round(avail, 1)
            self.profiles[j.name] = JointPDProfile(
                name=j.name,
                mjcf_name=j.mjcf_name,
                actuator=j.actuator,
                sim_kp=lim["default_sim_kp"],
                sim_kd=lim["default_sim_kd"],
                real_kp=r_kp,
                real_kd=r_kd,
                center_deg=round(center, 1),
                step_amp_deg=step_amp,
                sine_amp_deg=sine_amp,
                sine_freq_hz=0.5,
                hold_target_deg=round(center, 1),
                sim_recorded=False,
                real_tuned=False,
                locked_hold=False,
            )

    @staticmethod
    def _clamp(val: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, float(val)))

    def safe_bounds_deg(self, jname: str) -> tuple[float, float]:
        """Active tuning bounds in degrees: STL safe_range (default) or real URDF/XML range."""
        j = self.pace_cfg.by_name[jname]
        base_rad = j.xml_range_rad if self.use_xml_limits else j.safe_range_rad
        margin = 1.5 if self.use_xml_limits else self.safety_margin_deg
        lo = math.degrees(float(base_rad[0])) + margin
        hi = math.degrees(float(base_rad[1])) - margin
        if lo >= hi:
            mid = 0.5 * math.degrees(float(base_rad[0] + base_rad[1]))
            return mid, mid
        return round(lo, 2), round(hi, 2)

    def safe_bounds_rad(self, jname: str) -> tuple[float, float]:
        lo_d, hi_d = self.safe_bounds_deg(jname)
        return math.radians(lo_d), math.radians(hi_d)

    def limits_for(self, jname: str) -> dict[str, float]:
        j = self.pace_cfg.by_name[jname]
        return ACTUATOR_PD_LIMITS.get(j.actuator, ACTUATOR_PD_LIMITS["DM4310"])

    def clamp_gains(self, jname: str, kp: float, kd: float, *, is_real: bool) -> tuple[float, float]:
        lim = self.limits_for(jname)
        if is_real:
            kp_c = self._clamp(kp, 0.0, lim["kp_max_real"])
            kd_min = lim["kd_min_real"] if kp_c > 0.0 else 0.0
            kd_c = self._clamp(kd, kd_min, lim["kd_max_real"])
        else:
            kp_c = self._clamp(kp, 0.0, lim["kp_max_sim"])
            kd_c = self._clamp(kd, 0.0, lim["kd_max_sim"])
        return round(kp_c, 3), round(kd_c, 3)

    def clamp_target_deg(self, jname: str, deg: float) -> float:
        lo, hi = self.safe_bounds_deg(jname)
        return round(self._clamp(deg, lo, hi), 2)

    def max_safe_amp_deg(self, jname: str, center_deg: float) -> float:
        lo, hi = self.safe_bounds_deg(jname)
        c = self._clamp(center_deg, lo, hi)
        return round(max(0.0, min(c - lo, hi - c)), 2)

    def set_active_joint(self, jname: str, *, now_s: float = 0.0) -> JointPDProfile:
        if jname not in self.profiles:
            raise KeyError(f"未知达妙关节: {jname}")
        self.cancel_pose()
        self.active_joint = jname
        self.waveform_t0 = float(now_s)
        self._manual_step_sign = 0
        return self.profiles[jname]

    def set_waveform(self, waveform: str, *, now_s: float = 0.0) -> None:
        if waveform not in ("hold", "step", "sine"):
            raise ValueError(f"未知测试波形: {waveform}")
        self.cancel_pose()
        self.waveform = waveform
        self.waveform_t0 = float(now_s)
        self._manual_step_sign = 0

    def trigger_manual_step(self, sign: int) -> None:
        """One-shot manual step offset (+1, -1, or 0 to return to center)."""
        self.cancel_pose()
        self._manual_step_sign = 1 if sign > 0 else (-1 if sign < 0 else 0)

    def update_active_params(
        self,
        *,
        is_real: bool,
        kp: float | None = None,
        kd: float | None = None,
        center_deg: float | None = None,
        step_amp_deg: float | None = None,
        sine_amp_deg: float | None = None,
        sine_freq_hz: float | None = None,
        hold_target_deg: float | None = None,
        locked_hold: bool | None = None,
    ) -> JointPDProfile:
        self.cancel_pose()
        p = self.profiles[self.active_joint]
        if kp is not None or kd is not None:
            cur_kp = p.real_kp if is_real else p.sim_kp
            cur_kd = p.real_kd if is_real else p.sim_kd
            ckp, ckd = self.clamp_gains(
                self.active_joint,
                cur_kp if kp is None else kp,
                cur_kd if kd is None else kd,
                is_real=is_real,
            )
            if is_real:
                p.real_kp, p.real_kd = ckp, ckd
            else:
                p.sim_kp, p.sim_kd = ckp, ckd
        if center_deg is not None:
            p.center_deg = self.clamp_target_deg(self.active_joint, center_deg)
        max_amp = self.max_safe_amp_deg(self.active_joint, p.center_deg)
        if step_amp_deg is not None:
            p.step_amp_deg = round(self._clamp(step_amp_deg, 0.0, min(25.0, max_amp)), 2)
        else:
            p.step_amp_deg = min(p.step_amp_deg, max_amp)
        if sine_amp_deg is not None:
            p.sine_amp_deg = round(self._clamp(sine_amp_deg, 0.0, min(30.0, max_amp)), 2)
        else:
            p.sine_amp_deg = min(p.sine_amp_deg, max_amp)
        if sine_freq_hz is not None:
            p.sine_freq_hz = round(self._clamp(sine_freq_hz, 0.1, 2.0), 2)
        if hold_target_deg is not None:
            p.hold_target_deg = self.clamp_target_deg(self.active_joint, hold_target_deg)
        if locked_hold is not None:
            p.locked_hold = bool(locked_hold)
        return p

    @property
    def real_tuned_count(self) -> int:
        return sum(1 for p in self.profiles.values() if p.real_tuned)

    @property
    def sim_recorded_count(self) -> int:
        return sum(1 for p in self.profiles.values() if p.sim_recorded)

    @property
    def all_real_tuned(self) -> bool:
        return len(self.profiles) > 0 and self.real_tuned_count == len(self.profiles)

    @property
    def all_sim_recorded(self) -> bool:
        return len(self.profiles) > 0 and self.sim_recorded_count == len(self.profiles)

    def cancel_pose(self) -> None:
        """Leave whole-body control; callers disarm hardware before returning to joint tuning."""
        self.pose_name = None
        self.pose_start_q = None
        self.pose_goal_q = None

    def adopt_pose(self, prepared: "PDTuningManager") -> None:
        """Publish a fully preflighted trajectory while retaining this manager and its profiles."""
        for name in (
            "pose_name", "pose_start_q", "pose_goal_q", "pose_duration_s",
            "_pose_elapsed_s", "_pose_settle_s", "_pose_last_s", "waveform", "_manual_step_sign",
            "pose_limit_protection",
        ):
            setattr(self, name, getattr(prepared, name))

    def pose_progress(self) -> float:
        if self.pose_name is None:
            return 0.0
        return self._clamp(
            (self._pose_elapsed_s - self._pose_settle_s) / self.pose_duration_s, 0.0, 1.0
        )

    def pose_path_point(self, fraction: float) -> np.ndarray:
        """Shared geometric path for preflight checks and quintic time interpolation."""
        if self.pose_start_q is None or self.pose_goal_q is None:
            raise RuntimeError("整机姿态尚未设置")
        return self.pose_start_q + float(fraction) * (self.pose_goal_q - self.pose_start_q)

    def apply_pose_preset(
        self,
        preset_name: str,
        preset_q_rad: np.ndarray,
        *,
        current_q_rad: np.ndarray,
        now_s: float,
        is_real: bool = False,
        require_all_tuned: bool = True,
        min_duration_s: float = 6.0,
        max_speed_deg_s: float = 8.0,
        settle_s: float = 0.0,
    ) -> tuple[bool, str]:
        """Prepare a smooth 20-motor pose move without changing saved tuning profiles."""
        if preset_name not in ("urdf_zero", "biped_stand", "quad_crawl"):
            raise ValueError("整机姿态仅支持归 0 位、直立姿态与四足姿态")
        if require_all_tuned:
            ready = self.all_real_tuned if is_real else (self.all_sim_recorded or self.all_real_tuned)
            if not ready:
                return False, "[已拦截] 请先完成全部 20 关节整定后再设整机姿态"
        start = np.asarray(current_q_rad, dtype=np.float64).reshape(NUM_DOF).copy()
        goal = np.asarray(preset_q_rad, dtype=np.float64).reshape(NUM_DOF).copy()
        if not np.all(np.isfinite(start)) or not np.all(np.isfinite(goal)):
            return False, "[已拦截] 整机姿态包含无效角度"
        if not (math.isfinite(min_duration_s) and math.isfinite(max_speed_deg_s)):
            return False, "[已拦截] 整机慢速参数无效"
        delta_deg = 0.0
        for j in self.dm_joints:
            idx = MJCF_TO_IDX[j.mjcf_name]
            if self.pose_limit_protection:
                lo, hi = pose_command_bounds_rad(self.pace_cfg, j.name, use_xml_limits=self.use_xml_limits)
                # Starting inside the command bounds avoids a clamp-induced first-frame jump.
                if start[idx] < lo or start[idx] > hi:
                    return False, (
                        f"[已拦截] {j.name} 当前角 {math.degrees(start[idx]):+.1f}° 超出慢速起点范围 "
                        f"[{math.degrees(lo):+.1f}°, {math.degrees(hi):+.1f}°]，请先调整关节位置或关闭限位保护"
                    )
                goal[idx] = np.clip(math.radians(self.clamp_target_deg(j.name, math.degrees(goal[idx]))), lo, hi)
            delta_deg = max(delta_deg, abs(math.degrees(goal[idx] - start[idx])))
        controlled = {MJCF_TO_IDX[j.mjcf_name] for j in self.dm_joints}
        for idx in range(NUM_DOF):
            if idx not in controlled:
                goal[idx] = start[idx]
        # quintic smoothstep peak derivative = 1.875; hard cap operator settings to slow motion.
        duration = max(6.0, float(min_duration_s), 1.875 * delta_deg / max(0.1, min(8.0, max_speed_deg_s)))
        self.pose_duration_s = math.ceil(duration * 10.0) / 10.0
        self.pose_name = preset_name
        self.pose_start_q = start
        self.pose_goal_q = goal
        self._pose_elapsed_s = 0.0
        self._pose_settle_s = max(0.0, float(settle_s))
        self._pose_last_s = float(now_s)
        self.waveform = "hold"
        self._manual_step_sign = 0
        lim_note = "限位保护:开" if self.pose_limit_protection else "限位保护:关"
        return True, f"整机慢速姿态：{preset_name}，过渡 {self.pose_duration_s:.1f}s，目标速度 ≤8°/s（{lim_note}）"

    def get_upstream_joints(self, jname: str) -> list[str]:
        return list(SERIAL_UPSTREAM_CHAINS.get(jname, ()))

    def build_control_plan(self, sim_time_s: float, *, is_real: bool, advance_pose: bool = True) -> dict[str, JointPDCommand]:
        """Compute strictly clamped PD commands for active + serial upstream + locked joints."""
        plan: dict[str, JointPDCommand] = {}
        if self.pose_name is not None:
            now = float(sim_time_s)
            dt = max(0.0, min(0.05, now - self._pose_last_s))
            self._pose_last_s = now
            if advance_pose:
                self._pose_elapsed_s += dt
            u = self.pose_progress()
            alpha = u**3 * (10.0 - 15.0 * u + 6.0 * u**2)
            targets = self.pose_path_point(alpha)
            for j in self.dm_joints:
                p = self.profiles[j.name]
                kp, kd = self.clamp_gains(
                    j.name, p.real_kp if is_real else p.sim_kp,
                    p.real_kd if is_real else p.sim_kd, is_real=is_real,
                )
                lim = self.limits_for(j.name)
                idx = MJCF_TO_IDX[j.mjcf_name]
                plan[j.name] = JointPDCommand(
                    name=j.name, mjcf_name=j.mjcf_name, idx=idx, role="pose",
                    q_des_rad=float(targets[idx]), kp=kp, kd=kd,
                    tau_trip_nm=lim["tau_trip_nm"], vel_trip_rad_s=lim["vel_trip_rad_s"],
                    use_xml_limits=self.use_xml_limits,
                    bypass_limits=not self.pose_limit_protection,
                )
            return plan
        active_p = self.profiles[self.active_joint]
        t_rel = max(0.0, float(sim_time_s) - self.waveform_t0)

        step_amp = active_p.step_amplitude(is_real=is_real)
        # 1. Active joint waveform setpoint (strictly inside safe bounds!)
        if self._manual_step_sign != 0:
            q_des_deg = active_p.center_deg + self._manual_step_sign * step_amp
        elif self.waveform == "hold":
            q_des_deg = active_p.center_deg
        elif self.waveform == "step":
            half = max(0.5, self.step_period_s * 0.5)
            phase = int(t_rel / half) % 2
            q_des_deg = active_p.center_deg + (step_amp if phase == 1 else -step_amp)
        elif self.waveform == "sine":
            q_des_deg = active_p.center_deg + active_p.sine_amp_deg * math.sin(
                2.0 * math.pi * active_p.sine_freq_hz * t_rel
            )
        else:
            q_des_deg = active_p.center_deg
        q_des_deg = self.clamp_target_deg(self.active_joint, q_des_deg)

        kp_a, kd_a = self.clamp_gains(
            self.active_joint,
            active_p.real_kp if is_real else active_p.sim_kp,
            active_p.real_kd if is_real else active_p.sim_kd,
            is_real=is_real,
        )
        lim_a = self.limits_for(self.active_joint)
        plan[self.active_joint] = JointPDCommand(
            name=active_p.name,
            mjcf_name=active_p.mjcf_name,
            idx=MJCF_TO_IDX[active_p.mjcf_name],
            role="active",
            q_des_rad=math.radians(q_des_deg),
            kp=kp_a,
            kd=kd_a,
            tau_trip_nm=lim_a["tau_trip_nm"],
            vel_trip_rad_s=lim_a["vel_trip_rad_s"],
            use_xml_limits=self.use_xml_limits,
        )

        # 2. Upstream serial joints (must hold fixed when tuning a downstream joint!)
        upstream = self.get_upstream_joints(self.active_joint) if self.auto_lock_upstream else []
        for uname in upstream:
            if uname in plan or uname not in self.profiles:
                continue
            up = self.profiles[uname]
            kp_u, kd_u = self.clamp_gains(
                uname,
                up.real_kp if is_real else up.sim_kp,
                up.real_kd if is_real else up.sim_kd,
                is_real=is_real,
            )
            lim_u = self.limits_for(uname)
            q_hold = self.clamp_target_deg(uname, up.hold_target_deg)
            plan[uname] = JointPDCommand(
                name=up.name,
                mjcf_name=up.mjcf_name,
                idx=MJCF_TO_IDX[up.mjcf_name],
                role="upstream",
                q_des_rad=math.radians(q_hold),
                kp=kp_u,
                kd=kd_u,
                tau_trip_nm=lim_u["tau_trip_nm"],
                vel_trip_rad_s=lim_u["vel_trip_rad_s"],
                use_xml_limits=self.use_xml_limits,
            )

        # 3. Any other explicitly tuned & locked joints hold their configured target
        for jname, jp in self.profiles.items():
            if jname in plan or not jp.locked_hold:
                continue
            kp_l, kd_l = self.clamp_gains(
                jname,
                jp.real_kp if is_real else jp.sim_kp,
                jp.real_kd if is_real else jp.sim_kd,
                is_real=is_real,
            )
            lim_l = self.limits_for(jname)
            q_hold = self.clamp_target_deg(jname, jp.hold_target_deg)
            plan[jname] = JointPDCommand(
                name=jp.name,
                mjcf_name=jp.mjcf_name,
                idx=MJCF_TO_IDX[jp.mjcf_name],
                role="locked",
                q_des_rad=math.radians(q_hold),
                kp=kp_l,
                kd=kd_l,
                tau_trip_nm=lim_l["tau_trip_nm"],
                vel_trip_rad_s=lim_l["vel_trip_rad_s"],
                use_xml_limits=self.use_xml_limits,
            )

        return plan

    def build_full_23dof_targets(self, plan: dict[str, JointPDCommand]) -> np.ndarray:
        """Full 23-DoF target vector for simulation display & dashed setpoint curve."""
        q_des = np.zeros(NUM_DOF, dtype=np.float64)
        for j in self.pace_cfg.joints:
            idx = MJCF_TO_IDX[j.mjcf_name]
            if j.name in plan:
                q_des[idx] = plan[j.name].q_des_rad
            elif self.pose_name is not None:
                q_des[idx] = self.pose_start_q[idx]
            elif j.name in self.profiles:
                q_des[idx] = math.radians(self.clamp_target_deg(j.name, self.profiles[j.name].hold_target_deg))
            else:
                q_des[idx] = float(j.chirp_center_rad)
        return q_des

    def record_sim_range(self, jname: str | None = None) -> JointPDProfile:
        """Record simulation-verified step/sine test ranges & hold target to YAML for real testing."""
        target = jname or self.active_joint
        p = self.profiles[target]
        p.center_deg = self.clamp_target_deg(target, p.center_deg)
        p.hold_target_deg = self.clamp_target_deg(target, p.hold_target_deg)
        max_amp = self.max_safe_amp_deg(target, p.center_deg)
        p.step_amp_deg = min(p.step_amp_deg, max_amp)
        p.sine_amp_deg = min(p.sine_amp_deg, max_amp)
        p.sim_recorded = True
        self.save_profile()
        return p

    def mark_real_tuned(self, jname: str | None = None, *, lock_hold: bool = True) -> JointPDProfile:
        """Mark joint as real-hardware tuned, lock its hold target, and persist to YAML."""
        target = jname or self.active_joint
        p = self.profiles[target]
        p.real_kp, p.real_kd = self.clamp_gains(target, p.real_kp, p.real_kd, is_real=True)
        p.hold_target_deg = self.clamp_target_deg(target, p.hold_target_deg)
        p.real_tuned = True
        p.locked_hold = bool(lock_hold)
        self.save_profile()
        return p

    def save_profile(self) -> Path:
        self.profile_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "metadata": {
                "robot_model": "pikachu_v038",
                "safety_margin_deg": self.safety_margin_deg,
                "notes": "PD 控制器调试参数与安全测试范围记录（仿真记录 -> 实机逐关节调试，串联上游保持）",
            },
            "joints": {name: asdict(prof) for name, prof in self.profiles.items()},
        }
        self.profile_path.write_text(
            yaml.safe_dump(payload, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
        return self.profile_path

    def load_profile(self) -> int:
        if not self.profile_path.is_file():
            return 0
        raw = yaml.safe_load(self.profile_path.read_text(encoding="utf-8")) or {}
        joints_d = raw.get("joints", {})
        if not isinstance(joints_d, dict):
            return 0
        loaded = 0
        for name, entry in joints_d.items():
            if name not in self.profiles or not isinstance(entry, dict):
                continue
            p = self.profiles[name]
            skp, skd = self.clamp_gains(
                name,
                float(entry.get("sim_kp", p.sim_kp)),
                float(entry.get("sim_kd", p.sim_kd)),
                is_real=False,
            )
            rkp, rkd = self.clamp_gains(
                name,
                float(entry.get("real_kp", p.real_kp)),
                float(entry.get("real_kd", p.real_kd)),
                is_real=True,
            )
            p.sim_kp, p.sim_kd = skp, skd
            p.real_kp, p.real_kd = rkp, rkd
            p.center_deg = self.clamp_target_deg(name, float(entry.get("center_deg", p.center_deg)))
            max_amp = self.max_safe_amp_deg(name, p.center_deg)
            p.step_amp_deg = round(self._clamp(float(entry.get("step_amp_deg", p.step_amp_deg)), 0.0, max_amp), 2)
            p.sine_amp_deg = round(self._clamp(float(entry.get("sine_amp_deg", p.sine_amp_deg)), 0.0, max_amp), 2)
            p.sine_freq_hz = round(self._clamp(float(entry.get("sine_freq_hz", p.sine_freq_hz)), 0.1, 2.0), 2)
            p.hold_target_deg = self.clamp_target_deg(name, float(entry.get("hold_target_deg", p.hold_target_deg)))
            p.sim_recorded = bool(entry.get("sim_recorded", False))
            p.real_tuned = bool(entry.get("real_tuned", False))
            p.locked_hold = bool(entry.get("locked_hold", False))
            loaded += 1
        return loaded


class PDTestRecorder:
    """High-rate CSV + JSON response recorder for real/sim PD tuning analysis & re-tuning."""

    def __init__(self, out_dir: Path = PD_LOGS_DIR) -> None:
        self.out_dir = Path(out_dir)
        self.recording: bool = False
        self.meta: dict[str, Any] = {}
        self._t0: float = 0.0
        self._rows: list[tuple[float, float, float, float, float, float, float, float, int]] = []

    @property
    def sample_count(self) -> int:
        return len(self._rows)

    def start(self, meta: dict[str, Any]) -> None:
        self.meta = dict(meta)
        self._t0 = time.monotonic()
        self._rows = []
        self.recording = True

    def append(
        self,
        *,
        q_des_deg: float,
        q_meas_deg: float,
        dq_rad_s: float,
        tau_nm: float,
        t_mos_c: float = 0.0,
        t_rotor_c: float = 0.0,
        err_code: int = 0,
    ) -> None:
        if not self.recording:
            return
        t_rel = time.monotonic() - self._t0
        err_deg = float(q_meas_deg) - float(q_des_deg)
        self._rows.append(
            (
                round(t_rel, 4),
                round(float(q_des_deg), 3),
                round(float(q_meas_deg), 3),
                round(err_deg, 3),
                round(float(dq_rad_s), 4),
                round(float(tau_nm), 4),
                round(float(t_mos_c), 1),
                round(float(t_rotor_c), 1),
                int(err_code),
            )
        )

    def stop_and_save(self) -> dict[str, Any]:
        self.recording = False
        if not self._rows:
            return {"ok": False, "message": "未采集到有效测试帧（请先点击开始录制并运行至少 0.5 秒）"}

        self.out_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        jname = str(self.meta.get("joint", "joint"))
        mode_tag = "real" if "real" in str(self.meta.get("mode", "")).lower() else "sim"
        stem = f"{stamp}_{jname}_{mode_tag}"
        csv_path = self.out_dir / f"{stem}.csv"
        json_path = self.out_dir / f"{stem}.json"

        with csv_path.open("w", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            w.writerow(["t_s", "q_des_deg", "q_meas_deg", "err_deg", "dq_rad_s", "tau_nm", "t_mos_c", "t_rotor_c", "err_code"])
            w.writerows(self._rows)

        arr = np.asarray(self._rows, dtype=np.float64)
        dur = float(arr[-1, 0] - arr[0, 0]) if len(arr) >= 2 else 0.0
        hz = (len(arr) - 1) / dur if dur > 1e-4 else 0.0
        errs = arr[:, 3]
        rmse_deg = float(np.sqrt(np.mean(errs ** 2)))
        max_abs_err = float(np.max(np.abs(errs)))
        final_err = float(errs[-1])
        peak_tau = float(np.max(np.abs(arr[:, 5])))
        peak_dq = float(np.max(np.abs(arr[:, 4])))
        max_mos = float(np.max(arr[:, 6]))

        summary = {
            **self.meta,
            "num_samples": len(self._rows),
            "duration_s": round(dur, 3),
            "sample_hz": round(hz, 1),
            "rmse_deg": round(rmse_deg, 3),
            "max_abs_err_deg": round(max_abs_err, 3),
            "final_err_deg": round(final_err, 3),
            "peak_abs_tau_nm": round(peak_tau, 3),
            "peak_abs_dq_rad_s": round(peak_dq, 3),
            "max_mos_c": round(max_mos, 1),
            "csv_path": str(csv_path),
        }
        json_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        return {
            "ok": True,
            "csv_path": str(csv_path),
            "json_path": str(json_path),
            "summary": summary,
            "message": (
                f"已保存测试数据 `{csv_path.name}`（{len(self._rows)} 帧 / {dur:.1f}s / {hz:.0f}Hz）· "
                f"RMSE={rmse_deg:.2f}° · 最大误差={max_abs_err:.2f}° · 峰值力矩={peak_tau:.2f}Nm"
            ),
        }


# Ordered root-to-distal limb groups for one-click sequential Step+Sine automated PD testing
LIMB_TEST_GROUPS: dict[str, tuple[str, tuple[str, ...]]] = {
    "leg_l": ("左腿 5 关节", ("left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee", "left_ankle_pitch")),
    "leg_r": ("右腿 5 关节", ("right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee", "right_ankle_pitch")),
    "arm_l": ("左臂 4 关节", ("left_arm_pitch", "left_arm_roll", "left_arm_yaw", "left_elbow")),
    "arm_r": ("右臂 4 关节", ("right_arm_pitch", "right_arm_roll", "right_arm_yaw", "right_elbow")),
    "head": ("头部 2 关节", ("head_pitch", "head_roll")),
}

# Per-joint automated Step + 0.5Hz Sine phase table: (phase_name, duration_s, waveform, step_sign, record_on)
DEFAULT_BATCH_PHASES: tuple[tuple[str, float, str, int, bool], ...] = (
    ("ramp", 1.8, "hold", 0, False),
    ("hold_pre", 0.7, "hold", 0, True),
    ("step_pos1", 1.3, "hold", +1, True),
    ("step_neg1", 1.3, "hold", -1, True),
    ("step_pos2", 1.3, "hold", +1, True),
    ("hold_mid", 0.9, "hold", 0, True),
    ("sine", 6.0, "sine", 0, True),
    ("hold_end", 0.7, "hold", 0, True),
)


class PDBatchRunner:
    """Deterministic main-loop state machine for one-click per-limb Step + Sine PD test suites.

    Saves all joint CSV/JSON captures plus a consolidated `batch_summary.{json,md}` into a single
    timestamped folder under `digital_twin/logs/pd_runs/YYYYMMDD_HHMMSS_<group>_<real|sim>/`.
    """

    def __init__(
        self,
        base_out_dir: Path = PD_LOGS_DIR,
        phases: tuple[tuple[str, float, str, int, bool], ...] = DEFAULT_BATCH_PHASES,
    ) -> None:
        self.base_out_dir = Path(base_out_dir)
        self.phases = phases
        self.active: bool = False
        self.group_key: str = ""
        self.group_label: str = ""
        self.is_real: bool = False
        self.joints: list[str] = []
        self.joint_idx: int = 0
        self.phase_idx: int = -1
        self.phase_started_s: float = 0.0
        self.run_dir: Path | None = None
        self.results: list[dict[str, Any]] = []
        self.stop_event: dict[str, Any] = {}
        self._last_progress_msg: str = ""

    @property
    def current_joint(self) -> str | None:
        if not self.active or self.joint_idx >= len(self.joints):
            return None
        return self.joints[self.joint_idx]

    @property
    def current_phase_name(self) -> str:
        if not self.active or self.phase_idx < 0 or self.phase_idx >= len(self.phases):
            return ""
        return self.phases[self.phase_idx][0]

    def start(self, group_key: str, *, is_real: bool, now_s: float | None = None) -> Path:
        if group_key not in LIMB_TEST_GROUPS:
            raise KeyError(f"未知自动测试分组: {group_key}")
        label, jtuple = LIMB_TEST_GROUPS[group_key]
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        mode_tag = "real" if is_real else "sim"
        run_dir = self.base_out_dir / f"{stamp}_{group_key}_{mode_tag}"
        run_dir.mkdir(parents=True, exist_ok=True)

        self.active = True
        self.group_key = group_key
        self.group_label = label
        self.is_real = bool(is_real)
        self.joints = list(jtuple)
        self.joint_idx = 0
        self.phase_idx = -1
        self.phase_started_s = float(time.monotonic() if now_s is None else now_s)
        self.run_dir = run_dir
        self.results = []
        self.stop_event = {}
        self._last_progress_msg = f"开始自动序列：{label}（共 {len(self.joints)} 关节）"
        return run_dir

    def write_summary(self, *, aborted: bool = False, reason: str = "") -> Path | None:
        if self.run_dir is None:
            return None
        self.run_dir.mkdir(parents=True, exist_ok=True)
        completed_cnt = sum(r.get("status") == "completed" for r in self.results)
        partial_cnt = sum(r.get("status") == "partial" for r in self.results)
        payload = {
            "group_key": self.group_key,
            "group_label": self.group_label,
            "mode": "real_pd_tune" if self.is_real else "sim_pd_tune",
            "aborted": bool(aborted),
            "abort_reason": reason,
            "completed_joints": completed_cnt,
            "partial_joints": partial_cnt,
            "stop_event": self.stop_event,
            "total_joints": len(self.joints),
            "run_dir": str(self.run_dir),
            "results": self.results,
        }
        js_path = self.run_dir / "batch_summary.json"
        js_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")

        lines = [
            f"# PD 自动录测汇总 — {self.group_label} ({'实机' if self.is_real else '仿真'})",
            "",
            f"- 保存目录: `{self.run_dir}`",
            f"- 完成进度: `{completed_cnt}/{len(self.joints)}`" + (f"（提前中止: {reason}）" if aborted else "（全部完成）"),
            "",
            "| 关节 | 型号 | Kp | Kd | 采样帧 | 采样率 | RMSE (°) | 最大误差 (°) | 峰值力矩 (Nm) | 峰值速度 (r/s) | MOS (°C) |",
            "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
        ]
        for r in self.results:
            s = r.get("summary", {})
            lines.append(
                f"| `{s.get('joint', '')}` | {s.get('actuator', '')} | {s.get('kp', 0):.1f} | {s.get('kd', 0):.2f} | "
                f"{s.get('num_samples', 0)} | {s.get('sample_hz', 0):.0f} Hz | {s.get('rmse_deg', 0):.2f} | "
                f"{s.get('max_abs_err_deg', 0):.2f} | {s.get('peak_abs_tau_nm', 0):.2f} | "
                f"{s.get('peak_abs_dq_rad_s', 0):.2f} | {s.get('max_mos_c', 0):.0f} |"
            )
        md_path = self.run_dir / "batch_summary.md"
        md_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        return md_path

    def finish(self, *, aborted: bool = False, reason: str = "") -> dict[str, Any]:
        completed = sum(r.get("status") == "completed" for r in self.results)
        if not aborted and completed != len(self.joints):
            aborted = True
            reason = f"完整录制 {completed}/{len(self.joints)}，请检查缺失记录"
        md_path = self.write_summary(aborted=aborted, reason=reason)
        out = {
            "ok": not aborted,
            "aborted": bool(aborted),
            "reason": reason,
            "group_key": self.group_key,
            "group_label": self.group_label,
            "completed": completed,
            "partial": sum(r.get("status") == "partial" for r in self.results),
            "total": len(self.joints),
            "run_dir": str(self.run_dir) if self.run_dir else "",
            "summary_md": str(md_path) if md_path else "",
            "results": list(self.results),
        }
        self.active = False
        self.phase_idx = -1
        return out
