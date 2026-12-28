"""7-state safety FSM for Pikachu V038 deployment (`05-real-deploy`).

States:
  IDLE            -> Motors disabled (0xFD read-only)
  ZERO_CHECK      -> Preflight/zero posture gate (read-only)
  DAMPING         -> Pure damping (kp=0, manual RT uses stronger damping in crawl)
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


_CRAWL_LIFT_JOINTS: frozenset[str] = frozenset({
    "left_arm_pitch",
    "right_arm_pitch",
    "left_hip_pitch",
    "right_hip_pitch",
    "left_knee",
    "right_knee",
    "head_pitch",
})
_HEAVY_STAND_JOINTS: frozenset[str] = _CRAWL_LIFT_JOINTS
_ANKLE_STAND_JOINTS: frozenset[str] = frozenset({
    "left_ankle_pitch",
    "right_ankle_pitch",
})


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
        self.auto_enter_rl: bool = False
        self.pose_tol_rad: float = math.radians(5.0)
        self.pose_max_err_rad: float = 0.0
        self.ready_for_auto_rl: bool = False
        self._stand_start_q: np.ndarray = cfg.default_biped_policy.copy()
        self._stand_target_q: np.ndarray = cfg.default_biped_policy.copy()
        self._stand_duration_s: float = cfg.safety.stand_up_transition_s
        self._stand_initial_gains: np.ndarray | None = None
        self._stand_settle_s = 0.0
        self._stand_elapsed_s = 0.0
        self._stand_last_s = 0.0
        self._crawl_stage1_frac: float = 0.0
        self.stand_progress: float = 0.0
        self.static_kp_scale = 1.0

        # RL blend-in (bumpless gain + target transfer from STAND_UP)
        self._rl_start_q: np.ndarray = cfg.default_biped_policy.copy()
        self._rl_start_kp: np.ndarray | None = None
        self._rl_start_kd: np.ndarray | None = None
        self._rl_blend_dur_s: float = cfg.safety.rl_blend_in_s
        self.rl_blend_progress: float = 0.0
        self._last_stand_q_des: np.ndarray | None = None
        self._last_stand_kp: np.ndarray | None = None
        self._last_stand_kd: np.ndarray | None = None

        # Manual RT damping stays active. Only a watchdog latch has a release timer.
        self.rt_damping_scale: float | None = None
        self._damping_released: bool = False

        # L3 single-axis micro-step override inside DAMPING
        self.micro_step: MicroStepTask | None = None

    def _enter(self, new_state: DeployState, reason: str = "", now: float | None = None) -> None:
        if new_state not in (DeployState.STAND_UP, DeployState.RL_POLICY):
            self._last_stand_q_des = None
            self._last_stand_kp = None
            self._last_stand_kd = None
        self.state = new_state
        self.rt_damping_scale = None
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
        if self.state in (DeployState.E_STOP, DeployState.DAMPING_LATCHED):
            return
        self.micro_step = None
        self._enter(DeployState.DAMPING, reason, now)

    def request_rt_damping(self, policy_mode: str, now: float) -> None:
        if self.state not in (DeployState.STAND_UP, DeployState.RL_POLICY, DeployState.DAMPING):
            return
        if self.micro_step is not None or self.rt_damping_scale is not None:
            return
        # The last stand pose can be stale after a policy transition or a reset.
        crawl = ((self.state == DeployState.STAND_UP and self.pose_name.startswith("crawl"))
                 or (self.state == DeployState.RL_POLICY and policy_mode == "crawl"))
        scale = self.cfg.safety.damping_protection_scale if crawl else 1.0
        self.request_damping(f"遥控器 RT 阻尼 ×{scale:g}，电机仍使能", now)
        self.rt_damping_scale = scale

    def request_stand_up(
        self,
        q_meas_policy: np.ndarray,
        target_policy: np.ndarray | None = None,
        *,
        pose_name: str = "biped",
        static_test: bool = False,
        duration_s: float | None = None,
        max_speed_deg_s: float = 8.0,
        initial_gains: np.ndarray | None = None,
        auto_enter_rl: bool = False,
        pose_tol_rad: float | None = None,
        now: float | None = None,
    ) -> None:
        if self.state == DeployState.E_STOP:
            return
        self.static_kp_scale = self.cfg.safety.static_kp_scale if static_test else 1.0
        self.pose_name = pose_name
        self.auto_enter_rl = bool(auto_enter_rl)
        self.pose_tol_rad = float(math.radians(5.0) if pose_tol_rad is None else pose_tol_rad)
        self.ready_for_auto_rl = False
        self._stand_start_q = np.asarray(q_meas_policy, dtype=np.float64).copy()
        self._stand_target_q = (
            self.cfg.default_biped_policy.copy()
            if target_policy is None
            else np.asarray(target_policy, dtype=np.float32).copy()
        )
        # Quintic smoothstep peak derivative = 1.875.
        # For crawl slow_hold, use a 2-stage trajectory:
        #   Stage 1 (orient hands/elbows/rolls/ankles + 25% pre-tuck) -> Stage 2 (synchronized 4-limb lift + head up)
        dm_deltas_deg = {
            j.name: abs(math.degrees(float(self._stand_target_q[j.policy_idx]) - float(self._stand_start_q[j.policy_idx])))
            for j in self.cfg.dm_joints
        }
        base_dur = max(0.15, float(duration_s or self.cfg.safety.stand_up_transition_s))
        if pose_name == "crawl" and initial_gains is not None:
            align_max = max((d for n, d in dm_deltas_deg.items() if n not in _CRAWL_LIFT_JOINTS), default=0.0)
            lift_max = max((d for n, d in dm_deltas_deg.items() if n in _CRAWL_LIFT_JOINTS), default=0.0)
            align_speed = max(float(max_speed_deg_s), 24.0)
            lift_speed = max(float(max_speed_deg_s), 14.0)
            t1 = max(2.2, 1.875 * align_max / align_speed, 1.875 * 0.25 * lift_max / lift_speed)
            t2 = max(3.8, 1.875 * 0.75 * lift_max / lift_speed)
            t1 = math.ceil(t1 * 10.0) / 10.0
            t2 = math.ceil(t2 * 10.0) / 10.0
            self._stand_duration_s = max(base_dur, round(t1 + t2, 1))
            self._crawl_stage1_frac = t1 / (t1 + t2)
        else:
            max_delta_deg = max(dm_deltas_deg.values()) if dm_deltas_deg else 0.0
            speed_dur = math.ceil((1.875 * max_delta_deg / max(0.5, float(max_speed_deg_s))) * 10.0) / 10.0
            self._stand_duration_s = max(base_dur, speed_dur)
            self._crawl_stage1_frac = 0.0
        self._stand_initial_gains = None if initial_gains is None else initial_gains.copy()
        # Mirror the twin's engagement phase only on initial takeover.
        self._stand_settle_s = 1.5 if initial_gains is not None and self.state != DeployState.STAND_UP else 0.0
        self._stand_elapsed_s = 0.0
        self.stand_progress = 0.0
        suffix = " (到位后自动接入 RL)" if self.auto_enter_rl else ""
        self._enter(DeployState.STAND_UP, f"缓慢过渡({self.stand_total_s:.1f}s) -> {pose_name}{suffix}", now)
        self._stand_last_s = self.state_entered_at

    @property
    def slow_hold(self) -> bool:
        return self.state == DeployState.STAND_UP and self._stand_initial_gains is not None

    @property
    def stand_total_s(self) -> float:
        return self._stand_duration_s + self._stand_settle_s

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
        if (
            self.state == DeployState.STAND_UP
            and self._last_stand_q_des is not None
            and self._last_stand_kp is not None
            and self._last_stand_kd is not None
        ):
            self._rl_start_q = self._last_stand_q_des.astype(np.float32).copy()
            self._rl_start_kp = self._last_stand_kp.copy()
            self._rl_start_kd = self._last_stand_kd.copy()
        else:
            self._rl_start_q = np.asarray(q_meas_policy, dtype=np.float32).copy()
            self._rl_start_kp = None
            self._rl_start_kd = None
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
            scale = self.rt_damping_scale if self.rt_damping_scale is not None else 1.0
            for j in self.cfg.dm_joints:
                dm_cmds[j.name] = (0.0, j.damping_kd * scale, float(q_meas_policy[j.policy_idx]), 0.0, 0.0)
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
            if self.slow_hold:
                # Like PDTuner, never catch up a scheduler stall in a single command.
                self._stand_elapsed_s += min(0.05, max(0.0, ts - self._stand_last_s))
                self._stand_last_s = max(self._stand_last_s, ts)
                elapsed = max(0.0, self._stand_elapsed_s - self._stand_settle_s)
            s = min(1.0, elapsed / self._stand_duration_s)
            w = _quintic(s)
            self.stand_progress = min(1.0, self._stand_elapsed_s / self.stand_total_s) if self.slow_hold else s
            if self._crawl_stage1_frac > 0.0:
                split = self._crawl_stage1_frac
                if s <= split:
                    u1 = _quintic(s / split)
                    w_align, w_lift = u1, 0.25 * u1
                else:
                    u2 = _quintic((s - split) / max(1e-6, 1.0 - split))
                    w_align, w_lift = 1.0, 0.25 + 0.75 * u2
                q_des = self._stand_start_q.copy()
                for j in self.cfg.policy_joints:
                    p = j.policy_idx
                    wj = w_lift if j.name in _CRAWL_LIFT_JOINTS else w_align
                    q_des[p] = self._stand_start_q[p] + wj * (self._stand_target_q[p] - self._stand_start_q[p])
            else:
                q_des = self._stand_start_q + w * (self._stand_target_q - self._stand_start_q)
            already_close = float(np.max(np.abs(self._stand_target_q - self._stand_start_q))) < 0.08
            if self.slow_hold:
                u = min(1.0, self._stand_elapsed_s / self._stand_settle_s) if self._stand_settle_s else s
                gain_blend = 0.5 * (1.0 - math.cos(math.pi * u))
            else:
                gain_blend = 1.0 if already_close else (0.35 + 0.65 * w)
            dm_errs: list[float] = []
            stand_kp_pol = np.zeros(len(self.cfg.policy_joints), dtype=np.float64)
            stand_kd_pol = np.zeros(len(self.cfg.policy_joints), dtype=np.float64)
            for j in self.cfg.dm_joints:
                p = j.policy_idx
                # Per-actuator anti-vibration standing PD gains:
                # - DM3507 (low inertia arm_yaw) oscillates at 39-42 Hz if kp=18/kd=1.0 -> keep gentle 7.0/0.35
                # - head_pitch (1.5:1 external gear) keeps 45.0/2.0 (motor-side 20.0/0.89) for <3.5° droop
                # - Ankles (DM4310) carry full-body pitch torque -> 45.0/1.80 (air zeta~2.05, zero oscillation)
                # - Heavy lifting DM4310/P keep 43.5/1.66; light secondary DM4310 use 28.0/1.20
                if j.actuator == "DM3507":
                    kp_st = 7.0 * self.static_kp_scale
                    kd_st = 0.35
                elif j.name == "head_pitch":
                    kp_st = 45.0 * self.static_kp_scale
                    kd_st = 2.0
                elif j.name in _ANKLE_STAND_JOINTS:
                    kp_st = 45.0 * self.static_kp_scale
                    kd_st = 1.8
                elif j.name in _HEAVY_STAND_JOINTS:
                    kp_st = min(j.kp_nom * 5.0, 45.0) * self.static_kp_scale
                    kd_st = min(j.kd_nom * 3.0, 1.8)
                else:
                    kp_st = min(j.kp_nom * 3.2, 28.0) * self.static_kp_scale
                    kd_st = min(j.kd_nom * 2.2, 1.2)
                if self.slow_hold:
                    kp0, kd0 = map(float, self._stand_initial_gains[p])
                    kp_st = kp0 + gain_blend * (kp_st - kp0)
                    kd_st = kd0 + gain_blend * (kd_st - kd0)
                else:
                    kp_st *= gain_blend
                stand_kp_pol[p] = kp_st
                stand_kd_pol[p] = kd_st
                dm_cmds[j.name] = (kp_st, kd_st, float(q_des[p]), 0.0, 0.0)
                dm_errs.append(abs(float(q_meas_policy[p]) - float(self._stand_target_q[p])))
            self._last_stand_q_des = q_des.copy()
            self._last_stand_kp = stand_kp_pol
            self._last_stand_kd = stand_kd_pol
            self.pose_max_err_rad = max(dm_errs) if dm_errs else 0.0
            ready = s >= 1.0 if self.slow_hold else (s >= 0.95 or already_close)
            if self.auto_enter_rl and ready and self.pose_max_err_rad <= self.pose_tol_rad:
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
        pol_q = np.asarray(policy_target_q, dtype=np.float64)
        q_pol_des = (1.0 - b_w) * self._rl_start_q + b_w * pol_q
        bumpless_gain = (
            b_w < 1.0
            and self._rl_start_kp is not None
            and self._rl_start_kd is not None
            and float(policy_kp_scale) > 0.0
        )

        for j in self.cfg.dm_joints:
            p = j.policy_idx
            # Cap low-inertia DM3507 (arm_yaw) in RL to prevent 42.3 Hz free-hanging self-oscillation.
            kp_rl = (min(j.kp_nom, self.cfg.safety.rl_dm3507_kp_max) if j.actuator == "DM3507" else j.kp_nom) * float(policy_kp_scale)
            kd_rl = (min(j.kd_nom, self.cfg.safety.rl_dm3507_kd_max) if j.actuator == "DM3507" else j.kd_nom) * float(policy_kd_scale)
            if bumpless_gain:
                kp_0 = float(self._rl_start_kp[p])
                kd_0 = float(self._rl_start_kd[p])
                q_0 = float(self._rl_start_q[p])
                kp_cmd = (1.0 - b_w) * kp_0 + b_w * kp_rl
                kd_cmd = (1.0 - b_w) * kd_0 + b_w * kd_rl
                # Gain-weighted target preserves exact convex spring torque:
                # kp(w)*(q_cmd - q) == (1-w)*kp_0*(q_0 - q) + w*kp_rl*(q_rl - q)
                if kp_cmd > 1e-6:
                    q_cmd = ((1.0 - b_w) * kp_0 * q_0 + b_w * kp_rl * float(pol_q[p])) / kp_cmd
                else:
                    q_cmd = float(q_pol_des[p])
            else:
                kp_cmd = kp_rl
                kd_cmd = kd_rl
                q_cmd = float(q_pol_des[p])
            dm_cmds[j.name] = (kp_cmd, kd_cmd, q_cmd, 0.0, 0.0)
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
            "stand_progress": self.stand_progress,
            "settle_remaining_s": round(max(0.0, self._stand_settle_s - self._stand_elapsed_s), 1) if self.slow_hold else 0.0,
            "auto_enter_rl": self.auto_enter_rl,
            "pose_max_err_deg": round(math.degrees(self.pose_max_err_rad), 2),
            "pose_tol_deg": round(math.degrees(self.pose_tol_rad), 1),
            "rl_blend_progress": round(self.rl_blend_progress, 3),
            "damping_released": self._damping_released,
            "rt_damping_scale": self.rt_damping_scale,
            "micro_step": ms,
        }
