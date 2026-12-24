"""Defense #2: Low-level hard safety arbiter (200~500 Hz, never trusts upper layers).

Runs immediately before every transmit to motors:
  1. NaN/Inf rejection -> E_STOP
  2. Hardware error codes (err >= threshold) & MOS/Rotor over-temp -> latched E_STOP
  3. Per-actuator MIT range validation (strictly separating DM3507 vs DM4310/P!) -> E_STOP
  4. Per-joint STL soft_limit_rad hard clamping (unless raw crawl explicitly allowed)
  5. Multi-joint coupling interference guard (head pitch/roll, hip roll/yaw corners)
  6. Per-tick target slew-rate clamping (|q_des - q_prev| <= max_target_step_rad)
  7. Preserve original gains and cap feedforward at nominal effort
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Mapping


from runtime.config import DeployConfig, JointDeploySpec


@dataclass
class ArbiterStats:
    clamp_count: int = 0
    slew_clamp_count: int = 0
    coupling_clamp_count: int = 0
    mit_reject_count: int = 0
    estop_triggered: bool = False
    last_trip_reason: str = ""
    worst_mos_temp_c: float = 0.0
    worst_rotor_temp_c: float = 0.0
    fault_joints: list[str] = field(default_factory=list)
    last_clamped_joints: list[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "clamp_count": self.clamp_count,
            "slew_clamp_count": self.slew_clamp_count,
            "coupling_clamp_count": self.coupling_clamp_count,
            "mit_reject_count": self.mit_reject_count,
            "estop_triggered": self.estop_triggered,
            "last_trip_reason": self.last_trip_reason,
            "worst_mos_temp_c": round(self.worst_mos_temp_c, 1),
            "worst_rotor_temp_c": round(self.worst_rotor_temp_c, 1),
            "fault_joints": list(self.fault_joints),
            "last_clamped_joints": list(self.last_clamped_joints),
        }


class SafetyArbiter:
    """Hard safety filter sitting right above the motor transport."""

    def __init__(self, cfg: DeployConfig) -> None:
        self.cfg = cfg
        self.stats = ArbiterStats()
        self._prev_q_cmd: dict[str, float] = {}

    def reset_history(self) -> None:
        self._prev_q_cmd.clear()

    def clear_trip(self) -> None:
        self.stats.estop_triggered = False
        self.stats.last_trip_reason = ""
        self.stats.fault_joints.clear()

    def _validate_mit_limits(self, j: JointDeploySpec, kp: float, kd: float, q: float, dq: float, tau: float) -> str | None:
        if not all(math.isfinite(v) for v in (kp, kd, q, dq, tau)):
            return f"{j.name} MIT 指令含 NaN/Inf"
        lim = j.mit_limits
        if lim is None:
            return None
        if not (lim.kp_min <= kp <= lim.kp_max):
            return f"{j.name} kp={kp:.2f} 超出 [{lim.kp_min}, {lim.kp_max}]"
        if not (lim.kd_min <= kd <= lim.kd_max):
            return f"{j.name} kd={kd:.2f} 超出 [{lim.kd_min}, {lim.kd_max}]"
        r = float(getattr(j, "external_ratio", 1.0))
        q_motor = j.motor_zero_rad + j.direction * q * r
        dq_motor = j.direction * dq * r
        tau_motor = j.direction * tau / r
        if abs(q_motor) > lim.p_max:
            return f"{j.name} q_motor={q_motor:.3f} 超出 {j.actuator} P_MAX=±{lim.p_max}"
        if abs(dq_motor) > lim.v_max:
            return f"{j.name} dq_motor={dq_motor:.3f} 超出 {j.actuator} V_MAX=±{lim.v_max}"
        if abs(tau_motor) > lim.t_max:
            return f"{j.name} tau_motor={tau_motor:.3f} 超出 {j.actuator} T_MAX=±{lim.t_max}"
        return None

    def check_hardware_health(self, snapshot) -> str | None:
        """Return fatal E-STOP reason string if any DM motor reports fault/over-temp, else None."""
        saf = self.cfg.safety
        worst_mos = 0.0
        worst_rot = 0.0
        faults: list[str] = []

        for j in self.cfg.dm_joints:
            ms = snapshot.dm_motors.get(j.name)
            if ms is None or not ms.online or not 0 <= ms.age_ms <= saf.can_timeout_ms:
                faults.append(f"{j.name}:离线或过期")
                continue
            worst_mos = max(worst_mos, float(ms.t_mos))
            worst_rot = max(worst_rot, float(ms.t_rotor))
            if not (math.isfinite(ms.q) and math.isfinite(ms.dq) and math.isfinite(ms.tau)
                    and math.isfinite(ms.t_mos) and math.isfinite(ms.t_rotor)):
                faults.append(f"{j.name}:NaN")
            elif ms.err >= saf.hw_error_estop_threshold:
                faults.append(f"{j.name}:ERR=0x{ms.err:02X}")
            elif ms.t_mos >= saf.max_mos_temp_c:
                faults.append(f"{j.name}:MOS={ms.t_mos:.1f}°C")
            elif ms.t_rotor >= saf.max_rotor_temp_c:
                faults.append(f"{j.name}:ROT={ms.t_rotor:.1f}°C")

        self.stats.worst_mos_temp_c = worst_mos
        self.stats.worst_rotor_temp_c = worst_rot
        self.stats.fault_joints = faults
        if faults:
            reason = f"硬件故障/过温保护触发: {', '.join(faults[:4])}"
            self.stats.estop_triggered = True
            self.stats.last_trip_reason = reason
            return reason
        return None

    def check_measured_limits(self, snapshot) -> str | None:
        """Reject actual mechanical overflow; never attempt an automatic recovery motion."""
        measured = {}
        for j in self.cfg.joints:
            motor = (snapshot.dm_motors if j.is_dm_motor else snapshot.servos).get(j.name)
            if motor is None:
                return f"{j.name} 缺少关节反馈"
            lo, hi = j.soft_limit_rad
            # Servo feedback has tick-quantization / finite-diff jitter near endpoints (e.g. tail_pitch @ +10°)
            tol = 0.001 if j.is_dm_motor else math.radians(2.0)
            if not lo - tol <= motor.q <= hi + tol:
                return f"{j.name} 实测位置越过软限位，停止并检查机构"
            # One control tick of outward travel: stop before the next target is sent.
            future = motor.q + motor.dq * self.cfg.low_level_dt
            if not lo - tol <= future <= hi + tol:
                return (f"{j.name} 实测速度将越过软限位：q={motor.q:.5f}, "
                        f"dq={motor.dq:.5f}, next={future:.5f}, range=[{lo:.5f}, {hi:.5f}]")
            measured[j.name] = motor.q
        original = dict(measured)
        self._apply_coupling_rules(measured)
        if any(abs(measured[k] - v) > 1e-6 for k, v in original.items()):
            return "实测头部/髋部姿态进入耦合干涉区域"
        return None

    def _apply_coupling_rules(self, targets: dict[str, float]) -> list[str]:
        clamped: list[str] = []
        for rule in self.cfg.safety.coupling_rules:
            rname = rule.get("name", "")
            if rname == "head_pitch_roll_corner":
                hp = targets.get("head_pitch")
                hr = targets.get("head_roll")
                if hp is not None and hr is not None and hp < float(rule["pitch_low_rad"]):
                    max_r = float(rule["max_abs_roll_rad"])
                    if abs(hr) > max_r:
                        targets["head_roll"] = max(-max_r, min(max_r, hr))
                        clamped.append("head_roll(coupling)")
                        self.stats.coupling_clamp_count += 1
            elif rname == "hip_roll_yaw_clearance":
                hr = targets.get("left_hip_roll")
                hy = targets.get("left_hip_yaw")
                if hr is not None and hy is not None and hr > float(rule["roll_high_rad"]):
                    max_y = float(rule["max_abs_yaw_rad"])
                    if abs(hy) > max_y:
                        targets["left_hip_yaw"] = max(-max_y, min(max_y, hy))
                        clamped.append("left_hip_yaw(coupling)")
                        self.stats.coupling_clamp_count += 1
            elif rname == "right_hip_roll_yaw_clearance":
                hr = targets.get("right_hip_roll")
                hy = targets.get("right_hip_yaw")
                if hr is not None and hy is not None and hr < float(rule["roll_low_rad"]):
                    max_y = float(rule["max_abs_yaw_rad"])
                    if abs(hy) > max_y:
                        targets["right_hip_yaw"] = max(-max_y, min(max_y, hy))
                        clamped.append("right_hip_yaw(coupling)")
                        self.stats.coupling_clamp_count += 1
        return clamped

    def _support_torque(self, j, motor, kp, kd, reference, sent):
        """Bound stance support by remaining travel over the next policy period.

        The policy encodes load as a spring displacement. Only the part lost at
        a hip-roll or knee position stop is eligible for support. Never recover
        anything removed by tracking, slew, coupling or head guards.
        """
        lo, hi = j.soft_limit_rad
        margin = 0.04 * (hi - lo)
        residual = reference - max(lo, min(hi, reference))
        # Limit the implied unloaded speed, including the ordinary PD term.
        low = min(0., lo + margin - motor.q) / self.cfg.policy_dt
        high = max(0., hi - margin - motor.q) / self.cfg.policy_dt
        speed = max(low, min(high, kp * (sent + residual - motor.q) / kd))
        base = kp * (sent - motor.q) - kd * motor.dq
        extra = kd * (speed - motor.dq) - base
        room = hi - motor.q if extra > 0 else motor.q - lo
        taper = max(0., min(1., (room - margin) / margin))
        return extra * taper

    def filter_commands(
        self,
        dm_commands: Mapping[str, tuple[float, float, float, float, float]],
        servo_targets: Mapping[str, float],
        *,
        snapshot,
        torque_scale: float = 1.0,
        allow_raw_crawl: bool = False,
        disable_slew_for_damping: bool = False,
        rl_policy_mode: bool = False,
        biped_reference_rad: float | None = None,
    ) -> tuple[bool, str, dict[str, tuple[float, float, float, float, float]], dict[str, float]]:
        """Validate & clamp all 20 DM MIT commands and 3 servo targets.

        In `rl_policy_mode=True`, leg/arm virtual PD setpoints are NOT choked to `soft_limit_rad`
        (matching Stage 04 `target_clip.enabled=false`, since low-kp RL uses setpoint offset for torque),
        while explicit `joint_target_clamp_rad` (head collision guard), coupling rules, MIT limits,
        and temp/fault checks remain strictly enforced.
        """
        saf = self.cfg.safety
        health_err = self.check_hardware_health(snapshot)
        if health_err is not None:
            return False, health_err, {}, {}

        if not rl_policy_mode and not allow_raw_crawl:
            limit_error = self.check_measured_limits(snapshot)
            if limit_error:
                self.stats.estop_triggered = True
                self.stats.last_trip_reason = limit_error
                return False, limit_error, {}, {}
        if torque_scale != 1.0:
            return False, "禁止全局缩放电机增益", {}, {}
        q_targets: dict[str, float] = {}
        clamped_names: list[str] = []

        # Collect joint target angles first for coupling checks
        for name, cmd in dm_commands.items():
            if len(cmd) != 5 or not all(math.isfinite(float(v)) for v in cmd):
                reason = f"{name} 控制指令含 NaN/Inf 或长度错误"
                self.stats.estop_triggered = True
                self.stats.last_trip_reason = reason
                self.stats.mit_reject_count += 1
                return False, reason, {}, {}
            q_targets[name] = float(cmd[2])
        for name, q_val in servo_targets.items():
            if not math.isfinite(float(q_val)):
                reason = f"{name} 舵机目标含 NaN/Inf"
                self.stats.estop_triggered = True
                self.stats.last_trip_reason = reason
                return False, reason, {}, {}
            q_targets[name] = float(q_val)

        # Plan a feasible biped reference before the independent hard checks below.
        # Stage 04 continues to monitor the original, unmodified model outputs.
        support = {}
        if biped_reference_rad is not None:
            if (rl_policy_mode or allow_raw_crawl or not saf.enable_position_saturation
                    or not 0 < biped_reference_rad <= saf.max_joint_pos_err_rad):
                return False, "双足参考与实机保护设置冲突", {}, {}
            for name, (kp, kd, q, dq, tau) in dm_commands.items():
                if kp <= 0:
                    continue
                m = snapshot.dm_motors[name]
                if not math.isfinite(m.q) or not math.isfinite(m.dq):
                    return False, f"{name} 反馈无效", {}, {}
                if abs(self._prev_q_cmd.get(name, m.q) - m.q) > saf.max_joint_pos_err_rad:
                    reason = f"{name} 上一帧实际下发目标跟踪误差超限"
                    self.stats.last_trip_reason = reason
                    self.stats.estop_triggered = True
                    return False, reason, {}, {}
                ref = m.q + max(-biped_reference_rad, min(biped_reference_rad, q - m.q))
                if name.endswith("_ankle_pitch"):
                    lo, hi = self.cfg.by_name[name].soft_limit_rad
                    # Leave travel for the loaded ankle during braking.
                    reserve = 0.09 * (hi - lo)
                    ref = max(lo + reserve, min(hi - reserve, ref))
                if name.endswith(("_hip_roll", "_knee")) and kd > 0 and dq == tau == 0:
                    support[name] = ref
                q_targets[name] = ref

        # Apply position clamping:
        # - Static poses (rl_policy_mode=False): clamp all joints to soft_limit_rad (unless allow_raw_crawl)
        # - RL policy (rl_policy_mode=True): clamp explicit head/collision joint_target_clamp_rad only
        if saf.enable_position_saturation and not allow_raw_crawl:
            for name, q_val in list(q_targets.items()):
                if rl_policy_mode:
                    if name not in saf.joint_target_clamp_rad:
                        continue
                    lo, hi = saf.joint_target_clamp_rad[name]
                else:
                    j = self.cfg.by_name.get(name)
                    if j is None:
                        continue
                    lo, hi = j.soft_limit_rad
                q_c = max(lo, min(hi, q_val))
                if abs(q_c - q_val) > 1e-6:
                    q_targets[name] = q_c
                    clamped_names.append(name)
                    self.stats.clamp_count += 1

        # Apply multi-joint coupling guard
        if not allow_raw_crawl:
            clamped_names.extend(self._apply_coupling_rules(q_targets))

        safe_dm: dict[str, tuple[float, float, float, float, float]] = {}
        for name, cmd in dm_commands.items():
            j = self.cfg.by_name.get(name)
            if j is None or not j.is_dm_motor:
                continue
            kp, kd, _q_raw, dq, tau_ff = (float(v) for v in cmd)
            q_des = q_targets[name]

            # Per-tick slew clamp (applied in static/manual modes; RL policy manages its own 50Hz smooth actions)
            if not disable_slew_for_damping and not rl_policy_mode and kp > 0.0:
                prev_q = self._prev_q_cmd.get(name)
                if prev_q is None:
                    ms = snapshot.dm_motors.get(name)
                    prev_q = float(ms.q) if ms is not None else q_des
                step = q_des - prev_q
                max_step = saf.max_target_step_rad
                if abs(step) > max_step:
                    q_des = prev_q + math.copysign(max_step, step)
                    clamped_names.append(f"{name}(slew)")
                    self.stats.slew_clamp_count += 1

            if not allow_raw_crawl and kp > 0:
                if not rl_policy_mode:
                    lo, hi = j.soft_limit_rad
                    if not lo - 1e-6 <= q_des <= hi + 1e-6:
                        return False, f"{name} 变率限制后仍越过软限位", {}, {}
                    measured = snapshot.dm_motors[name].q
                    error = abs(q_des - measured)
                    if error > saf.max_joint_pos_err_rad:
                        reason = (f"{name} 跟踪误差超限 {error:.3f} > {saf.max_joint_pos_err_rad:.3f} rad"
                                  f"（目标 {q_des:.3f}，反馈 {measured:.3f}）")
                        self.stats.estop_triggered = True
                        self.stats.last_trip_reason = reason
                        return False, reason, {}, {}
                elif name in saf.joint_target_clamp_rad:
                    lo, hi = saf.joint_target_clamp_rad[name]
                    if not lo - 1e-6 <= q_des <= hi + 1e-6:
                        return False, f"{name} 越过头部防撞硬钳位", {}, {}
            tau_s = tau_ff
            if j.mit_limits is not None:
                eff_cap = min(j.effort_limit_nm, j.mit_limits.t_max)
                if name in support:
                    tau_s = self._support_torque(j, snapshot.dm_motors[name], kp, kd, support[name], q_des)
                if biped_reference_rad is not None and kp > 0:
                    ms = snapshot.dm_motors[name]
                    pd = kp * (q_des - ms.q) + kd * (dq - ms.dq)
                    if abs(pd + tau_s) > eff_cap or abs(tau_s) > eff_cap:
                        return False, f"{name} 双足预测力矩超额定范围", {}, {}
                tau_s = max(-eff_cap, min(eff_cap, tau_s))

            # Validate strict MIT range after clamping
            err = self._validate_mit_limits(j, kp, kd, q_des, dq, tau_s)
            if err is not None:
                self.stats.mit_reject_count += 1
                self.stats.estop_triggered = True
                self.stats.last_trip_reason = err
                return False, err, {}, {}

            self._prev_q_cmd[name] = q_des
            safe_dm[name] = (kp, kd, q_des, dq, tau_s)

        safe_servo: dict[str, float] = {}
        for name in servo_targets:
            if name in q_targets:
                safe_servo[name] = q_targets[name]

        self.stats.last_clamped_joints = clamped_names[:8]
        return True, "", safe_dm, safe_servo
