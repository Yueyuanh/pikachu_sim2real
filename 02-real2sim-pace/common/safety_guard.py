"""Real-time safety guardrails & Damiao fault decoding for Pikachu V038 PACE."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Sequence

from .config import JointRecord
from .kinematics_map import check_coupled_interference

FAULT_CODE_DESC = {
    0x8: "超压",
    0x9: "欠压",
    0xA: "过流",
    0xB: "MOS过温",
    0xC: "线圈过温",
    0xD: "通信丢失",
    0xE: "过载",
}


def is_hardware_fault(err: int) -> bool:
    """Damiao firmware overlays SlaveID high nibble onto D[0] (BUG-017); real faults are >= 0x8."""
    return (int(err) & 0x0F) >= 0x08


def describe_motor_err(err: int, tx_id: int = 0) -> str:
    e = int(err) & 0x0F
    id_hi = (int(tx_id) >> 4) & 0x0F
    if e >= 0x08:
        desc = FAULT_CODE_DESC.get(e) or FAULT_CODE_DESC.get(e & ~id_hi) or "硬件故障"
        return f"0x{e:X}({desc})"
    if e == 0:
        return "0x0(失能)"
    if id_hi and e == id_hi:
        return f"0x{e:X}(待机/ID叠加)"
    if e in (1, 1 | id_hi):
        return f"0x{e:X}(使能)"
    return f"0x{e:X}(正常状态)"


class SafetyTripError(RuntimeError):
    """Raised immediately when any real-time safety guardrail trips."""

    def __init__(self, reason: str, *, code: str = "SAFETY_TRIP") -> None:
        super().__init__(reason)
        self.code = code
        self.reason = reason


@dataclass
class MotorFeedback:
    joint_name: str
    q_motor: float
    dq_motor: float
    tau_motor: float
    q_robot: float
    dq_robot: float
    tau_robot: float
    err: int
    t_mos: float
    t_rotor: float
    age_ms: float
    fresh: bool


@dataclass
class GuardLimits:
    soft_limit_margin_deg: float = 2.0
    max_tracking_err_deg: float = 25.0
    max_mos_temp_c: float = 68.0
    max_rotor_temp_c: float = 78.0
    can_timeout_ms: float = 40.0
    max_consecutive_misses: int = 8
    coupled_head_check: bool = True
    check_tracking_err: bool = True


class SafetyGuard:
    """Stateful per-cycle safety monitor for hanging PACE excitation."""

    def __init__(self, joints: Sequence[JointRecord], limits: GuardLimits) -> None:
        self.joints = list(joints)
        self.by_name = {j.name: j for j in self.joints}
        self.limits = limits
        self._miss_streak: dict[str, int] = {j.name: 0 for j in self.joints}
        self.trip_history: list[str] = []

    def reset(self) -> None:
        for k in self._miss_streak:
            self._miss_streak[k] = 0
        self.trip_history.clear()

    def check_step(
        self,
        feedback: Mapping[str, MotorFeedback],
        targets_robot: Mapping[str, float] | None = None,
        *,
        active_names: set[str] | None = None,
    ) -> None:
        """Inspect one control cycle; raises SafetyTripError on first violation."""
        margin_rad = math.radians(self.limits.soft_limit_margin_deg)
        max_err_rad = math.radians(self.limits.max_tracking_err_deg)
        q_map: dict[str, float] = {}

        for j in self.joints:
            fb = feedback.get(j.name)
            if fb is None:
                self._miss_streak[j.name] += 1
                if self._miss_streak[j.name] > self.limits.max_consecutive_misses:
                    self._trip(
                        "CAN_TIMEOUT",
                        f"{j.name} [{j.id_label}] 连续 {self._miss_streak[j.name]} 周期无反馈",
                    )
                continue

            if not fb.fresh:
                self._miss_streak[j.name] += 1
            else:
                self._miss_streak[j.name] = 0

            if fb.age_ms > self.limits.can_timeout_ms:
                self._trip(
                    "CAN_TIMEOUT",
                    f"{j.name} [{j.id_label}] 通信超时 {fb.age_ms:.1f} ms > {self.limits.can_timeout_ms:.1f} ms",
                )
            if self._miss_streak[j.name] > self.limits.max_consecutive_misses:
                self._trip(
                    "CAN_DROP",
                    f"{j.name} [{j.id_label}] 连续丢帧 {self._miss_streak[j.name]} 次",
                )

            if is_hardware_fault(fb.err):
                self._trip(
                    "HW_FAULT",
                    f"{j.name} [{j.id_label}] 报硬件故障 {describe_motor_err(fb.err, j.tx_id or 0)}",
                )

            if fb.t_mos >= self.limits.max_mos_temp_c:
                self._trip(
                    "OVER_TEMP_MOS",
                    f"{j.name} [{j.id_label}] MOS 温度 {fb.t_mos:.1f}°C >= {self.limits.max_mos_temp_c:.1f}°C",
                )
            if fb.t_rotor >= self.limits.max_rotor_temp_c:
                self._trip(
                    "OVER_TEMP_ROTOR",
                    f"{j.name} [{j.id_label}] 线圈温度 {fb.t_rotor:.1f}°C >= {self.limits.max_rotor_temp_c:.1f}°C",
                )

            q_map[j.name] = fb.q_robot

            # Only enforce active motion envelope on active joints (passive joints may sit near stop)
            is_active = active_names is None or j.name in active_names
            if is_active:
                lo, hi = j.safe_range_rad
                if fb.q_robot < lo - margin_rad or fb.q_robot > hi + margin_rad:
                    self._trip(
                        "SOFT_LIMIT",
                        f"{j.name} [{j.id_label}] 实测角 {math.degrees(fb.q_robot):+.1f}° "
                        f"超出安全范围 [{math.degrees(lo):+.1f}°, {math.degrees(hi):+.1f}°]±{self.limits.soft_limit_margin_deg:.1f}°",
                    )

                if abs(fb.dq_robot) > j.test_vel_rad_s * 1.35:
                    self._trip(
                        "OVER_SPEED",
                        f"{j.name} [{j.id_label}] 角速度 {fb.dq_robot:+.2f} rad/s 超出保护上限 {j.test_vel_rad_s * 1.35:.2f} rad/s",
                    )

                if abs(fb.tau_robot) > j.test_torque_nm * 1.35:
                    self._trip(
                        "OVER_TORQUE",
                        f"{j.name} [{j.id_label}] 力矩 {fb.tau_robot:+.2f} N·m 超出保护上限 {j.test_torque_nm * 1.35:.2f} N·m",
                    )

                if (
                    self.limits.check_tracking_err
                    and targets_robot is not None
                    and j.name in targets_robot
                ):
                    err_rad = abs(float(targets_robot[j.name]) - fb.q_robot)
                    if err_rad > max_err_rad:
                        self._trip(
                            "TRACKING_DIVERGENCE",
                            f"{j.name} [{j.id_label}] 跟踪误差 {math.degrees(err_rad):.1f}° "
                            f"(目标 {math.degrees(targets_robot[j.name]):+.1f}°, 实测 {math.degrees(fb.q_robot):+.1f}°) "
                            f"> {self.limits.max_tracking_err_deg:.1f}°（疑似方向反号或卡阻！）",
                        )

        if self.limits.coupled_head_check and q_map:
            coupled = check_coupled_interference(q_map)
            if coupled:
                self._trip("COUPLED_INTERFERENCE", "; ".join(coupled))

    def _trip(self, code: str, reason: str) -> None:
        self.trip_history.append(f"[{code}] {reason}")
        raise SafetyTripError(reason, code=code)
