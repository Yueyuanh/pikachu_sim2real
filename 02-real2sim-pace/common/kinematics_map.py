"""Motor <-> Robot URDF coordinate mapping, stop-based zero offset math & safety clamps.

Coordinate convention (Single Source of Truth across Stage 02 ~ Stage 05):
  - q_motor: Raw Damiao motor encoder position [rad]
  - direction s in {+1, -1}: +1 if moving along URDF <axis> positive direction increases q_motor
  - ref_urdf_rad: Known URDF angle of a repeatable mechanical reference (e.g. hard stop or zero jig)
  - motor_at_ref_rad: Raw motor reading at that reference (0.0 if 0xFE zero was written at the stop)
  - motor_zero_rad = motor_at_ref_rad - s * ref_urdf_rad
      (i.e. raw motor reading corresponding to URDF q_robot == 0)

  Forward (Motor -> Robot URDF):
    q_robot   = s * (q_motor - motor_zero_rad)
    dq_robot  = s * dq_motor
    tau_robot = s * tau_motor

  Inverse (Robot URDF -> Motor MIT command):
    q_motor_des   = motor_zero_rad + s * q_robot_des
    dq_motor_des  = s * dq_robot_des
    tau_motor_ff  = s * tau_robot_ff
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Mapping, Sequence

from .config import JointCalibration, JointRecord


def compute_motor_zero_from_stop(
    motor_at_ref_rad: float,
    ref_urdf_rad: float,
    direction: int,
) -> float:
    """Compute motor_zero_rad (raw motor reading at q_robot = 0) from one reference stop."""
    if direction not in (-1, 1):
        raise ValueError(f"direction must be +1 or -1, got {direction}")
    return float(motor_at_ref_rad) - float(direction) * float(ref_urdf_rad)


@dataclass(frozen=True)
class DualStopCalibrationResult:
    direction: int
    motor_zero_rad: float
    measured_span_rad: float
    expected_span_rad: float
    span_error_rad: float
    motor_at_low_rad: float
    motor_at_high_rad: float


def compute_calibration_from_dual_stops(
    motor_at_low_rad: float,
    motor_at_high_rad: float,
    urdf_low_rad: float,
    urdf_high_rad: float,
) -> DualStopCalibrationResult:
    """Infer BOTH direction and motor_zero_rad from measuring both mechanical hard stops.

    Because the user touches the physical low-angle stop (urdf_low_rad) and high-angle stop
    (urdf_high_rad), the sign of (motor_high - motor_low) uniquely determines `direction`,
    and averaging the two endpoints cancels symmetric mechanical end-stop compliance.
    """
    if urdf_high_rad <= urdf_low_rad:
        raise ValueError("urdf_high_rad must be strictly greater than urdf_low_rad")
    delta_motor = float(motor_at_high_rad) - float(motor_at_low_rad)
    if abs(delta_motor) < math.radians(2.0):
        raise ValueError(
            f"双限位电机差值过小 ({math.degrees(delta_motor):.2f}°)，无法判断方向，请确认关节确实在转动！"
        )
    direction = 1 if delta_motor > 0.0 else -1
    measured_span = abs(delta_motor)
    expected_span = float(urdf_high_rad) - float(urdf_low_rad)
    span_err = measured_span - expected_span

    # Midpoint alignment: motor_zero such that midpoint of stops maps to midpoint of URDF range
    motor_mid = 0.5 * (float(motor_at_low_rad) + float(motor_at_high_rad))
    urdf_mid = 0.5 * (float(urdf_low_rad) + float(urdf_high_rad))
    motor_zero = motor_mid - direction * urdf_mid
    return DualStopCalibrationResult(
        direction=direction,
        motor_zero_rad=motor_zero,
        measured_span_rad=measured_span,
        expected_span_rad=expected_span,
        span_error_rad=span_err,
        motor_at_low_rad=float(motor_at_low_rad),
        motor_at_high_rad=float(motor_at_high_rad),
    )


def motor_to_robot(
    q_motor: float,
    dq_motor: float,
    tau_motor: float,
    cal: JointCalibration,
) -> tuple[float, float, float]:
    """Convert raw motor feedback (q, dq, tau) to Robot URDF coordinates.

    For external gear ratio N (e.g. head_pitch 1.5:1, motor:joint = 20:30):
      q_robot   = dir * (q_motor - motor_zero) / N
      dq_robot  = dir * dq_motor / N
      tau_robot = dir * tau_motor * N
    """
    s = float(cal.direction)
    r = float(getattr(cal, "external_ratio", 1.0))
    q_robot = s * (float(q_motor) - float(cal.motor_zero_rad)) / r
    dq_robot = s * float(dq_motor) / r
    tau_robot = s * float(tau_motor) * r
    return q_robot, dq_robot, tau_robot


def robot_to_motor(
    q_robot: float,
    dq_robot: float,
    tau_robot: float,
    cal: JointCalibration,
) -> tuple[float, float, float]:
    """Convert Robot URDF command (q, dq, tau) to raw motor MIT coordinates.

    For external gear ratio N (e.g. head_pitch 1.5:1, motor:joint = 20:30):
      q_motor   = motor_zero + dir * q_robot * N
      dq_motor  = dir * dq_robot * N
      tau_motor = dir * tau_robot / N
    """
    s = float(cal.direction)
    r = float(getattr(cal, "external_ratio", 1.0))
    q_motor = float(cal.motor_zero_rad) + s * float(q_robot) * r
    dq_motor = s * float(dq_robot) * r
    tau_motor = s * float(tau_robot) / r
    return q_motor, dq_motor, tau_motor


def joint_pd_to_motor_pd(
    kp_joint: float,
    kd_joint: float,
    cal: JointCalibration,
) -> tuple[float, float]:
    """Convert joint-space MIT PD gains to motor shaft across external gear ratio N.

    Since tau_joint = N * tau_motor and q_motor = N * q_joint:
      tau_joint = N^2 * Kp_m * (q_des_j - q_j) + N^2 * Kd_m * (dq_des_j - dq_j)
    so Kp_m = Kp_joint / N^2, Kd_m = Kd_joint / N^2.
    """
    r = float(getattr(cal, "external_ratio", 1.0))
    r2 = r * r
    return float(kp_joint) / r2, float(kd_joint) / r2


def clamp_robot_position(q_robot: float, joint: JointRecord) -> tuple[float, bool]:
    """Clamp target robot angle strictly inside V038 STL-verified safe_range_rad."""
    lo, hi = joint.safe_range_rad
    if q_robot < lo:
        return lo, True
    if q_robot > hi:
        return hi, True
    return float(q_robot), False


def check_boot_zero_sanity(
    q_robot_by_name: Mapping[str, float],
    joints: Sequence[JointRecord],
    *,
    margin_deg: float = 8.0,
) -> list[str]:
    """Check whether power-on converted URDF angles lie inside physical XML limits + margin.

    Detects lost zero, wrong stop offset, wrong direction sign, or multi-turn wrap errors
    BEFORE enabling motor torque.
    """
    issues: list[str] = []
    margin = math.radians(margin_deg)
    for j in joints:
        if j.name not in q_robot_by_name:
            issues.append(f"{j.name} [{j.id_label}]: 未读到初始角度反馈")
            continue
        q = float(q_robot_by_name[j.name])
        if not math.isfinite(q):
            issues.append(f"{j.name}: 读数非有限值 ({q})")
            continue
        lo, hi = j.xml_range_rad
        if q < lo - margin or q > hi + margin:
            issues.append(
                f"{j.name} [{j.id_label}]: 开机换算角 {math.degrees(q):+.1f}° 超出物理限位 "
                f"[{math.degrees(lo):+.1f}°, {math.degrees(hi):+.1f}°]±{margin_deg:.0f}° "
                "(疑似零点丢失/限位偏置错误/方向反号，禁止使能!)"
            )
    return issues


def check_coupled_interference(q_robot_by_name: Mapping[str, float]) -> list[str]:
    """Check known V038 multi-joint collision zones from concave STL scans.

    Zones (see docs/v038_rom_and_interference.md):
      1. Head Pitch vs Torso: head_pitch > +12° risks chin hitting base_link
      2. Head Roll vs Neck/Shoulder: head_roll < -11° or > +13° risks neck/shoulder hit
      3. Arm Roll vs Head: left_arm_roll > +32° or right_arm_roll < -32° risks arm hitting head
      4. Hip Roll adduction: left_hip_roll < -6.5° or right_hip_roll > +6.5° risks thigh hitting torso
    """
    warnings: list[str] = []
    hp = q_robot_by_name.get("head_pitch")
    hr = q_robot_by_name.get("head_roll")
    lar = q_robot_by_name.get("left_arm_roll")
    rar = q_robot_by_name.get("right_arm_roll")
    lhr = q_robot_by_name.get("left_hip_roll")
    rhr = q_robot_by_name.get("right_hip_roll")

    if hp is not None and math.degrees(hp) > 12.0:
        warnings.append(
            f"头部防撞触发: head_pitch={math.degrees(hp):+.1f}° > +12.0° (前倾低头将撞击躯干)"
        )
    if hr is not None and (math.degrees(hr) < -11.0 or math.degrees(hr) > 13.0):
        warnings.append(
            f"头部防撞触发: head_roll={math.degrees(hr):+.1f}° 越出 [-11°, +13°] (将撞击颈座/右肩)"
        )
    if lar is not None and math.degrees(lar) > 32.0:
        warnings.append(
            f"手臂防撞头触发: left_arm_roll={math.degrees(lar):+.1f}° > +32.0° (左臂上抬将撞击大头)"
        )
    if rar is not None and math.degrees(rar) < -32.0:
        warnings.append(
            f"手臂防撞头触发: right_arm_roll={math.degrees(rar):+.1f}° < -32.0° (右臂上抬将撞击大头)"
        )
    if lhr is not None and math.degrees(lhr) < -6.5:
        warnings.append(
            f"左髋内收防撞触发: left_hip_roll={math.degrees(lhr):+.1f}° < -6.5° (大腿贴近躯干)"
        )
    if rhr is not None and math.degrees(rhr) > 6.5:
        warnings.append(
            f"右髋内收防撞触发: right_hip_roll={math.degrees(rhr):+.1f}° > +6.5° (大腿贴近躯干)"
        )
    return warnings
