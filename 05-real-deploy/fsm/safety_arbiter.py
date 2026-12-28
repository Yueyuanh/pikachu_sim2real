"""Defense #2: Low-level hard safety arbiter (200~500 Hz, never trusts upper layers).

Runs immediately before every transmit to motors:
  1. NaN/Inf rejection -> E_STOP
  2. Hardware error codes (err >= threshold) & MOS/Rotor over-temp -> latched E_STOP
  3. Per-actuator MIT range validation (strictly separating DM3507 vs DM4310/P!) -> E_STOP
  4. Per-tick target slew-rate clamping & tracking guard in non-RL static/manual modes
  5. Preserve original gains and cap feedforward at nominal effort
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Mapping


from runtime.config import DeployConfig, JointDeploySpec


@dataclass
class ArbiterStats:
    slew_clamp_count: int = 0
    mit_reject_count: int = 0
    estop_triggered: bool = False
    last_trip_reason: str = ""
    worst_mos_temp_c: float = 0.0
    worst_rotor_temp_c: float = 0.0
    fault_joints: list[str] = field(default_factory=list)

    def to_dict(self) -> dict:
        return {
            "slew_clamp_count": self.slew_clamp_count,
            "mit_reject_count": self.mit_reject_count,
            "estop_triggered": self.estop_triggered,
            "last_trip_reason": self.last_trip_reason,
            "worst_mos_temp_c": round(self.worst_mos_temp_c, 1),
            "worst_rotor_temp_c": round(self.worst_rotor_temp_c, 1),
            "fault_joints": list(self.fault_joints),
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
        r = float(getattr(j, "external_ratio", 1.0))
        r2 = r * r
        kp_motor = kp / r2
        kd_motor = kd / r2
        if not (lim.kp_min <= kp_motor <= lim.kp_max):
            return f"{j.name} kp_motor={kp_motor:.2f} 超出 [{lim.kp_min}, {lim.kp_max}]"
        if not (lim.kd_min <= kd_motor <= lim.kd_max):
            return f"{j.name} kd_motor={kd_motor:.2f} 超出 [{lim.kd_min}, {lim.kd_max}]"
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
        """Verify feedback presence and finiteness."""
        for j in self.cfg.joints:
            motor = (snapshot.dm_motors if j.is_dm_motor else snapshot.servos).get(j.name)
            if motor is None:
                return f"{j.name} 缺少关节反馈"
            if not (math.isfinite(motor.q) and math.isfinite(motor.dq)):
                return f"{j.name} 反馈含 NaN/Inf"
        return None

    def filter_commands(
        self,
        dm_commands: Mapping[str, tuple[float, float, float, float, float]],
        servo_targets: Mapping[str, float],
        *,
        snapshot,
        torque_scale: float = 1.0,
        disable_slew_for_damping: bool = False,
        rl_policy_mode: bool = False,
        ignore_tracking_err: bool = False,
    ) -> tuple[bool, str, dict[str, tuple[float, float, float, float, float]], dict[str, float]]:
        """Validate all 20 DM MIT commands and 3 servo targets without soft-limit target clamping."""
        saf = self.cfg.safety
        health_err = self.check_hardware_health(snapshot)
        if health_err is not None:
            return False, health_err, {}, {}

        if not rl_policy_mode:
            limit_error = self.check_measured_limits(snapshot)
            if limit_error:
                self.stats.estop_triggered = True
                self.stats.last_trip_reason = limit_error
                return False, limit_error, {}, {}
        if torque_scale != 1.0:
            return False, "禁止全局缩放电机增益", {}, {}

        q_targets: dict[str, float] = {}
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
                    self.stats.slew_clamp_count += 1

            if kp > 0 and not rl_policy_mode and not ignore_tracking_err:
                measured = snapshot.dm_motors[name].q
                error = abs(q_des - measured)
                if error > saf.max_joint_pos_err_rad:
                    reason = (f"{name} 跟踪误差超限 {error:.3f} > {saf.max_joint_pos_err_rad:.3f} rad"
                              f"（目标 {q_des:.3f}，反馈 {measured:.3f}）")
                    self.stats.estop_triggered = True
                    self.stats.last_trip_reason = reason
                    return False, reason, {}, {}

            tau_s = tau_ff
            if j.mit_limits is not None:
                eff_cap = min(j.effort_limit_nm, j.mit_limits.t_max)
                tau_s = max(-eff_cap, min(eff_cap, tau_s))

            # Validate strict MIT range (DM3507 vs DM4310/P)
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
            if name not in q_targets:
                continue
            j = self.cfg.by_name.get(name)
            q_s = q_targets[name]
            if j is not None:
                lo, hi = j.jnt_range_rad
                q_s = max(lo, min(hi, q_s))
            if not disable_slew_for_damping and not rl_policy_mode:
                prev_q = self._prev_q_cmd.get(name)
                if prev_q is None:
                    ss = snapshot.servos.get(name)
                    prev_q = float(ss.q) if ss is not None else q_s
                step = q_s - prev_q
                max_step = saf.max_target_step_rad
                if abs(step) > max_step:
                    q_s = prev_q + math.copysign(max_step, step)
                    self.stats.slew_clamp_count += 1
            self._prev_q_cmd[name] = q_s
            safe_servo[name] = q_s

        return True, "", safe_dm, safe_servo
