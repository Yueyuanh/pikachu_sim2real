"""7-state safety FSM for Pikachu V038 deployment (`05-real-deploy`).

States:
  IDLE            -> Motors disabled (0xFD read-only)
  ZERO_CHECK      -> Preflight/zero posture gate (read-only)
  DAMPING         -> Safe pure-damping harbor (kp=0, kd=damping_kd)
  STAND_UP        -> Smooth quintic S-curve + Kp ramp-in to biped / crawl pose
  RL_POLICY       -> Active 50 Hz ONNX policy with 0.3 s smooth blend-in
  DAMPING_LATCHED -> Soft protection landing (kp=0, 1.5x kd for 1.5 s, then auto 0xFD)
  E_STOP          -> Immediate latched 3x 0xFD + servo torque OFF
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import time
from typing import Any

import numpy as np

from runtime.config import DeployConfig


class DeployState(str, Enum):
    IDLE = "IDLE"
    ZERO_CHECK = "ZERO_CHECK"
    DAMPING = "DAMPING"
    STAND_UP = "STAND_UP"
    RL_POLICY = "RL_POLICY"
    DAMPING_LATCHED = "DAMPING_LATCHED"
    E_STOP = "E_STOP"

    @property
    def is_armed(self) -> bool:
        return self in (
            DeployState.DAMPING,
            DeployState.STAND_UP,
            DeployState.RL_POLICY,
            DeployState.DAMPING_LATCHED,
        )


def _quintic(s: float) -> float:
    x = max(0.0, min(1.0, s))
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x))


@dataclass
class MicroStepTask:
    joint_name: str
    start_q_rad: float
    amp_rad: float
    duration_s: float
    kp: float
    kd: float
    max_torque_nm: float
    started_at: float
    done: bool = False
    pos_peak_delta_deg: float = 0.0
    neg_peak_delta_deg: float = 0.0
    passed: bool | None = None
    note: str = ""


class DeployStateMachine:
    """Deterministic low-level FSM emitting per-tick MIT & servo target commands."""

    def __init__(self, cfg: DeployConfig) -> None:
        self.cfg = cfg
        self.state: DeployState = DeployState.IDLE
        self.reason: str = ""
        self.state_entered_at: float = time.monotonic()

        # STAND_UP / static pose interpolation
        self.pose_name: str = "biped"
        self.allow_raw_crawl: bool = False
        self.auto_enter_rl: bool = False
        self.pose_tol_rad: float = math.radians(5.0)
        self.pose_max_err_rad: float = 0.0
        self.ready_for_auto_rl: bool = False
        self._stand_start_q: np.ndarray = cfg.default_biped_policy.copy()
        self._stand_target_q: np.ndarray = cfg.default_biped_policy.copy()
        self._stand_duration_s: float = cfg.safety.stand_up_transition_s
        self.stand_progress: float = 0.0
        self.static_kp_scale = 1.0

        # RL blend-in
        self._rl_start_q: np.ndarray = cfg.default_biped_policy.copy()
        self._rl_blend_dur_s: float = cfg.safety.rl_blend_in_s
        self.rl_blend_progress: float = 0.0

        # DAMPING_LATCHED release flag
        self._damping_released: bool = False

        # L3 single-axis micro-step override inside DAMPING
        self.micro_step: MicroStepTask | None = None

    def _enter(self, new_state: DeployState, reason: str = "", now: float | None = None) -> None:
        self.state = new_state
        self.reason = reason
        self.state_entered_at = time.monotonic() if now is None else now
        if new_state != DeployState.DAMPING:
            self.micro_step = None
        if new_state == DeployState.DAMPING_LATCHED:
            self._damping_released = False

    def request_zero_check(self, now: float | None = None) -> None:
        if self.state == DeployState.E_STOP:
            return
        self._enter(DeployState.ZERO_CHECK, "零位与起姿检查", now)

    def request_damping(self, reason: str = "进入纯阻尼安全港", now: float | None = None) -> None:
        if self.state == DeployState.E_STOP:
            return
        self.micro_step = None
        self._enter(DeployState.DAMPING, reason, now)

    def request_stand_up(
        self,
        q_meas_policy: np.ndarray,
        target_policy: np.ndarray | None = None,
        *,
        pose_name: str = "biped",
        static_test: bool = False,
        duration_s: float | None = None,
        max_speed_deg_s: float = 8.0,
        allow_raw_crawl: bool = False,
        auto_enter_rl: bool = False,
        pose_tol_rad: float | None = None,
        now: float | None = None,
    ) -> None:
        if self.state == DeployState.E_STOP:
            return
        self.static_kp_scale = self.cfg.safety.static_kp_scale if static_test else 1.0
        self.pose_name = pose_name
        self.allow_raw_crawl = bool(allow_raw_crawl)
        self.auto_enter_rl = bool(auto_enter_rl)
        self.pose_tol_rad = float(math.radians(5.0) if pose_tol_rad is None else pose_tol_rad)
        self.ready_for_auto_rl = False
        self._stand_start_q = np.asarray(q_meas_policy, dtype=np.float32).copy()
        self._stand_target_q = (
            self.cfg.default_biped_policy.copy()
            if target_policy is None
            else np.asarray(target_policy, dtype=np.float32).copy()
        )
        # Quintic smoothstep peak derivative = 1.875 -> enforce <= max_speed_deg_s across all DM joints (same as PD tuning)
        dm_deltas_deg = [
            abs(math.degrees(float(self._stand_target_q[j.policy_idx]) - float(self._stand_start_q[j.policy_idx])))
            for j in self.cfg.dm_joints
        ]
        max_delta_deg = max(dm_deltas_deg) if dm_deltas_deg else 0.0
        speed_dur = math.ceil((1.875 * max_delta_deg / max(0.5, float(max_speed_deg_s))) * 10.0) / 10.0
        base_dur = max(0.15, float(duration_s or self.cfg.safety.stand_up_transition_s))
        self._stand_duration_s = max(base_dur, speed_dur)
        self.stand_progress = 0.0
        suffix = " (到位后自动接入 RL)" if self.auto_enter_rl else ""
        self._enter(DeployState.STAND_UP, f"缓慢过渡({self._stand_duration_s:.1f}s) -> {pose_name}{suffix}", now)

    def request_rl_policy(
        self,
        q_meas_policy: np.ndarray,
        *,
        blend_in_s: float | None = None,
        now: float | None = None,
    ) -> None:
        if self.state == DeployState.E_STOP:
            return
        self.auto_enter_rl = False
        self.ready_for_auto_rl = False
        self.static_kp_scale = 1.0
        self._rl_start_q = np.asarray(q_meas_policy, dtype=np.float32).copy()
        self._rl_blend_dur_s = (
            self.cfg.safety.rl_blend_in_s if blend_in_s is None else max(0.0, float(blend_in_s))
        )
        self.rl_blend_progress = 0.0
        self._enter(DeployState.RL_POLICY, "RL 策略接管", now)

    def trigger_damping_latched(self, reason: str, now: float | None = None) -> None:
        if self.state == DeployState.E_STOP:
            return
        if self.state == DeployState.IDLE:
            return
        if self.state != DeployState.DAMPING_LATCHED:
            self._enter(DeployState.DAMPING_LATCHED, reason, now)

    def trigger_estop(self, reason: str, now: float | None = None) -> None:
        if self.state != DeployState.E_STOP:
            self._enter(DeployState.E_STOP, reason, now)
        elif not self.reason:
            self.reason = reason

    def clear_estop_to_idle(self, now: float | None = None) -> None:
        self._damping_released = False
        self.micro_step = None
        self.allow_raw_crawl = False
        self._enter(DeployState.IDLE, "已解除急停锁存，回到只读 IDLE", now)

    def start_micro_step(self, joint_name: str, q_meas_rad: float, now: float | None = None) -> MicroStepTask:
        if self.state != DeployState.IDLE:
            raise RuntimeError("微动请从 IDLE 开始")
        ts = time.monotonic() if now is None else now
        saf = self.cfg.safety
        task = MicroStepTask(
            joint_name=joint_name,
            start_q_rad=float(q_meas_rad),
            amp_rad=math.radians(saf.micro_step_amp_deg),
            duration_s=saf.micro_step_duration_s,
            kp=saf.micro_step_kp,
            kd=saf.micro_step_kd,
            max_torque_nm=saf.micro_step_max_torque_nm,
            started_at=ts,
        )
        self._enter(DeployState.DAMPING, f"L3 单轴微动: {joint_name}", ts)
        self.micro_step = task
        return task

    def finish_micro_step(self) -> None:
        task = self.micro_step
        if self.state == DeployState.DAMPING and task and task.done:
            self._enter(DeployState.IDLE, task.note)
            self.micro_step = task

    def compute_commands(
        self,
        q_meas_policy: np.ndarray,
        policy_target_q: np.ndarray,
        *,
        policy_kp_scale: float = 1.0,
        policy_kd_scale: float = 1.0,
        servo_mode: str = "hold_zero",
        now: float | None = None,
    ) -> tuple[dict[str, tuple[float, float, float, float, float]], dict[str, float], bool, bool]:
        """Compute `(dm_commands, servo_targets, should_disable_hw, disable_slew)`.

        `should_disable_hw=True` tells the runtime to send `0xFD` disable this tick.
        """
        ts = time.monotonic() if now is None else now
        elapsed = max(0.0, ts - self.state_entered_at)

        dm_cmds: dict[str, tuple[float, float, float, float, float]] = {}
        servo_tgts: dict[str, float] = {j.name: 0.0 for j in self.cfg.servo_joints}

        if self.state in (DeployState.IDLE, DeployState.ZERO_CHECK, DeployState.E_STOP):
            for j in self.cfg.dm_joints:
                dm_cmds[j.name] = (0.0, 0.0, float(q_meas_policy[j.policy_idx]), 0.0, 0.0)
            return dm_cmds, servo_tgts, True, True

        if self.state == DeployState.DAMPING:
            for j in self.cfg.dm_joints:
                dm_cmds[j.name] = (0.0, j.damping_kd, float(q_meas_policy[j.policy_idx]), 0.0, 0.0)
            if self.micro_step is not None and not self.micro_step.done:
                t = self.micro_step
                u = (ts - t.started_at) / max(t.duration_s, 0.2)
                if u >= 1.0:
                    t.done = True
                    t.passed = (t.pos_peak_delta_deg >= 1.0 and t.neg_peak_delta_deg <= -1.0)
                    t.note = (
                        f"正峰 {t.pos_peak_delta_deg:+.2f}° / 负峰 {t.neg_peak_delta_deg:+.2f}°"
                        + (" · PASS" if t.passed else " · 幅值不足或反向")
                    )
                else:
                    # Smooth +4° -> 0° -> -4° -> 0° sine trajectory
                    delta = t.amp_rad * math.sin(2.0 * math.pi * u)
                    q_cmd = t.start_q_rad + delta
                    j_spec = self.cfg.by_name[t.joint_name]
                    meas_deg = math.degrees(float(q_meas_policy[j_spec.policy_idx]) - t.start_q_rad)
                    if 0 < u < 0.5 and meas_deg > t.pos_peak_delta_deg:
                        t.pos_peak_delta_deg = meas_deg
                    if 0.5 < u < 1 and meas_deg < t.neg_peak_delta_deg:
                        t.neg_peak_delta_deg = meas_deg
                    dm_cmds[t.joint_name] = (t.kp, t.kd, q_cmd, 0.0, 0.0)
            return dm_cmds, servo_tgts, False, True

        if self.state == DeployState.DAMPING_LATCHED:
            if elapsed >= self.cfg.safety.damping_release_s:
                self._damping_released = True
                for j in self.cfg.dm_joints:
                    dm_cmds[j.name] = (0.0, 0.0, float(q_meas_policy[j.policy_idx]), 0.0, 0.0)
                return dm_cmds, servo_tgts, True, True
            scale = self.cfg.safety.damping_protection_scale
            for j in self.cfg.dm_joints:
                dm_cmds[j.name] = (0.0, j.damping_kd * scale, float(q_meas_policy[j.policy_idx]), 0.0, 0.0)
            return dm_cmds, servo_tgts, False, True

        if self.state == DeployState.STAND_UP:
            s = min(1.0, elapsed / max(self._stand_duration_s, 0.15))
            w = _quintic(s)
            self.stand_progress = s
            q_des = (1.0 - w) * self._stand_start_q + w * self._stand_target_q
            already_close = float(np.max(np.abs(self._stand_target_q - self._stand_start_q))) < 0.08
            kp_ramp = 1.0 if already_close else (0.35 + 0.65 * w)
            dm_errs: list[float] = []
            for j in self.cfg.dm_joints:
                p = j.policy_idx
                # Use stiffer standing PD in static STAND_UP so the 12 kg biped holds upright cleanly
                kp_cap = 18.0 if j.actuator == "DM3507" else 50.0
                kd_cap = 1.0 if j.actuator == "DM3507" else 2.2
                kp_st = min(j.kp_nom * 5.0, kp_cap) * kp_ramp * self.static_kp_scale
                kd_st = min(j.kd_nom * 3.0, kd_cap)
                dm_cmds[j.name] = (kp_st, kd_st, float(q_des[p]), 0.0, 0.0)
                dm_errs.append(abs(float(q_meas_policy[p]) - float(self._stand_target_q[p])))
            self.pose_max_err_rad = max(dm_errs) if dm_errs else 0.0
            if self.auto_enter_rl and (s >= 0.95 or already_close) and self.pose_max_err_rad <= self.pose_tol_rad:
                self.ready_for_auto_rl = True
            for j in self.cfg.servo_joints:
                servo_tgts[j.name] = 0.0 if servo_mode == "hold_zero" else float(q_des[j.policy_idx])
            return dm_cmds, servo_tgts, False, False

        # RL_POLICY
        b_dur = self._rl_blend_dur_s
        if b_dur <= 1e-4:
            b_s = 1.0
            b_w = 1.0
        else:
            b_s = min(1.0, elapsed / b_dur)
            b_w = _quintic(b_s)
        self.rl_blend_progress = b_s
        q_pol_des = (1.0 - b_w) * self._rl_start_q + b_w * np.asarray(policy_target_q, dtype=np.float32)

        for j in self.cfg.dm_joints:
            p = j.policy_idx
            dm_cmds[j.name] = (
                j.kp_nom * float(policy_kp_scale),
                j.kd_nom * float(policy_kd_scale),
                float(q_pol_des[p]),
                0.0,
                0.0,
            )
        for j in self.cfg.servo_joints:
            servo_tgts[j.name] = 0.0 if servo_mode == "hold_zero" else float(q_pol_des[j.policy_idx])
        return dm_cmds, servo_tgts, False, (policy_kp_scale == 0.0)

    def status_dict(self) -> dict[str, Any]:
        ms = None
        if self.micro_step is not None:
            t = self.micro_step
            ms = {
                "joint_name": t.joint_name,
                "amp_deg": round(math.degrees(t.amp_rad), 2),
                "done": t.done,
                "passed": t.passed,
                "pos_peak_delta_deg": round(t.pos_peak_delta_deg, 2),
                "neg_peak_delta_deg": round(t.neg_peak_delta_deg, 2),
                "note": t.note,
            }
        return {
            "state": self.state.value,
            "is_armed": self.state.is_armed,
            "reason": self.reason,
            "pose_name": self.pose_name,
            "stand_progress": round(self.stand_progress, 3),
            "auto_enter_rl": self.auto_enter_rl,
            "pose_max_err_deg": round(math.degrees(self.pose_max_err_rad), 2),
            "pose_tol_deg": round(math.degrees(self.pose_tol_rad), 1),
            "rl_blend_progress": round(self.rl_blend_progress, 3),
            "damping_released": self._damping_released,
            "allow_raw_crawl": self.allow_raw_crawl,
            "micro_step": ms,
        }
