"""L1 Read-Only Power-On Health Inspection & 3-Axis 30° IMU Alignment Wizard.

Strictly torque-free (`0xFD` / servo torque OFF). Never enables physical motors.
"""

from __future__ import annotations

import math
import time
from typing import Any

import numpy as np

from runtime._paths import bootstrap_paths

bootstrap_paths()

from runtime.field_validation import firmware_timeout_error
from runtime.config import DeployConfig  # noqa: E402
from runtime.hardware_io import HardwareSnapshot, RobotHardwareInterface, motor_state_matches  # noqa: E402

IMU_STEPS = (
    dict(id="level", title="水平静止", axis="none", target_rpy_deg=[0, 0, 0],
         instruction="保持机身水平静止，记录初始朝向。"),
    *(
        dict(id=f"{axis}_{'pos' if sign > 0 else 'neg'}", axis=axis,
             title=f"{label} {sign * 30:+d}°", instruction=direction,
             target_rpy_deg=[sign * 30 if i == index else 0 for i in range(3)])
        for index, axis, label, directions in (
            (1, "pitch", "俯仰", ("机头向下倾。", "机头向上抬。")),
            (0, "roll", "横滚", ("右侧向下倾。", "左侧向下倾。")),
            (2, "yaw", "偏航", ("俯视时向左转。", "俯视时向右转。")),
        )
        for sign, direction in zip((1, -1), directions)
    ),
)


def _quat_to_rpy_deg(q: np.ndarray) -> list[float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    roll = math.degrees(math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))))
    yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
    return [roll, pitch, yaw]


def run_l1_health_scan(
    cfg: DeployConfig,
    transport: RobotHardwareInterface,
    *,
    read_registers: bool = True,
) -> dict[str, Any]:
    """Read-only scan of 20 DM motors, 3 DSPower servos, and HiPNUC HI13 IMU."""
    t0 = time.monotonic()
    snap: HardwareSnapshot = transport.read_snapshot()
    if transport.is_real_hardware:
        while time.monotonic() - t0 < 1.0 and (
            snap.dm_online_count != len(cfg.dm_joints) or snap.servo_online_count != len(cfg.servo_joints)
            or not snap.imu.online or snap.imu.rate_hz <= 0
        ):
            time.sleep(cfg.low_level_dt)
            snap = transport.read_snapshot()
    latency_ms = (time.monotonic() - t0) * 1000.0

    # A resting pose is not a zero calibration. Only live hardware faults and
    # failed torque-off feedback can interrupt the direct read-only connection.
    hardware_issues: list[str] = []
    dm_rows: list[dict[str, Any]] = []
    dm_issues: list[str] = []
    for j in cfg.dm_joints:
        ms = snap.dm_motors.get(j.name)
        online = bool(ms.online) if ms is not None else False
        q_rad = float(ms.q) if ms is not None else 0.0
        regs: dict[str, Any] = {}
        timeout_error = ""
        reg_ok = not read_registers and not transport.is_real_hardware
        if online and read_registers:
            try:
                regs = transport.read_motor_registers(j.name) or {}
                timeout_error = firmware_timeout_error(cfg, j.name, regs, real=transport.is_real_hardware)
                lim = j.mit_limits
                reg_ok = bool(
                    not timeout_error and lim and regs.get("CTRL_MODE") == 1
                    and all(math.isclose(float(regs[key]), want, rel_tol=1e-5)
                            for key, want in (("PMAX", lim.p_max), ("VMAX", lim.v_max), ("TMAX", lim.t_max)))
                )
            except Exception:
                reg_ok = False
            regs = {k: v if isinstance(v, (int, float)) and math.isfinite(v) else None for k, v in regs.items()}

        issue = ""
        if not online:
            issue = "离线"
        elif ms.enabled or not motor_state_matches(ms.err, j.tx_id, False):
            issue = f"未失能或故障 ERR=0x{ms.err:02X}"
        elif not 0 <= ms.age_ms <= cfg.safety.can_timeout_ms:
            issue = "反馈过期"
        elif not (ms.t_mos < cfg.safety.max_mos_temp_c and ms.t_rotor < cfg.safety.max_rotor_temp_c):
            issue = "温度超限或无效"
        elif not math.isfinite(q_rad):
            issue = "位置反馈无效"
        if issue:
            hardware_issues.append(f"{j.name} {issue}")
        elif not reg_ok:
            issue = timeout_error or "固件参数缺失、量程不符或 TIMEOUT 无效"
        if issue:
            dm_issues.append(f"{j.name} {issue}")

        dm_rows.append(
            {
                "name": j.name,
                "zh_name": j.zh_name,
                "actuator": j.actuator,
                "bus": f"{j.bus}/ch{j.channel}",
                "tx_id": f"0x{j.tx_id:02X}",
                "online": online,
                "q_deg": round(math.degrees(q_rad), 2) if math.isfinite(q_rad) else None,
                "t_mos": round(ms.t_mos, 1) if ms else 0.0,
                "t_rotor": round(ms.t_rotor, 1) if ms else 0.0,
                "err": int(ms.err) if ms else 0,
                "reg_ok": reg_ok,
                "ambiguous": False,
                "issue": issue,
                "ctrl_mode": regs.get("CTRL_MODE"),
                "p_max": regs.get("PMAX"),
                "v_max": regs.get("VMAX"),
                "t_max": regs.get("TMAX"),
                "timeout_reg": regs.get("TIMEOUT"),
                "ssot_mit": (
                    f"{j.mit_limits.p_max}/{j.mit_limits.v_max:.0f}/{j.mit_limits.t_max:.0f}"
                    if j.mit_limits
                    else ""
                ),
            }
        )

    servo_rows: list[dict[str, Any]] = []
    servo_issues: list[str] = []
    for j in cfg.servo_joints:
        ss = snap.servos.get(j.name)
        online = bool(ss.online) if ss is not None else False
        issue = ""
        if not online:
            issue = f"{j.name}(S{j.servo_id}) 离线"
        elif ss.torque_enabled or ss.status or not 0 <= ss.age_ms <= cfg.safety.servo_timeout_ms:
            issue = f"{j.name} 扭矩未关闭、反馈异常或过期"
        if issue:
            hardware_issues.append(issue)
            servo_issues.append(issue)
        elif not ss.calibrated:
            servo_issues.append(ss.error or f"{j.name} 缺少零位标定")
        servo_rows.append(
            {
                "name": j.name,
                "zh_name": j.zh_name,
                "servo_id": j.servo_id,
                "online": online,
                "raw_ticks": ss.raw_ticks if ss else None,
                "q_deg": round(math.degrees(ss.q), 2) if ss and ss.calibrated else None,
                "calibrated": bool(ss and ss.calibrated),
                "error": ss.error if ss else "",
                "voltage": round(ss.voltage, 1) if ss else 0.0,
                "temp": round(ss.temp, 1) if ss else 0.0,
                "torque_enabled": bool(ss and ss.torque_enabled),
                "status": int(ss.status) if ss else 0,
            }
        )

    q_norm = float(np.linalg.norm(snap.imu.quat_wxyz))
    acc_norm = float(np.linalg.norm(snap.imu.acc_m_s2))
    imu_fresh = snap.imu.online and 0 <= snap.imu.age_ms <= cfg.safety.imu_timeout_ms
    if not imu_fresh:
        hardware_issues.append("IMU 离线或反馈过期")
    imu_ok = bool(
        imu_fresh
        and snap.imu.rate_hz > 0 and np.isfinite(snap.imu.gyro_rad_s).all()
        and abs(q_norm - 1.0) <= cfg.safety.imu_quat_norm_tol
        and abs(acc_norm - 9.81) <= 1.5
    )

    return {
        "stage": "L1",
        "scanned_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "latency_ms": round(latency_ms, 2),
        "hardware_issues": hardware_issues,
        "dm_online": snap.dm_online_count,
        "dm_total": len(cfg.dm_joints),
        "dm_ok": len(dm_issues) == 0,
        "dm_issues": dm_issues,
        "dm_motors": dm_rows,
        "servo_online": snap.servo_online_count,
        "servo_total": len(cfg.servo_joints),
        "servo_ok": len(servo_issues) == 0,
        "servo_issues": servo_issues,
        "servos": servo_rows,
        "imu": {
            "online": snap.imu.online,
            "ok": imu_ok,
            "rate_hz": round(snap.imu.rate_hz, 1),
            "quat_norm": round(q_norm, 4),
            "acc_norm": round(acc_norm, 3),
            "rpy_deg": [round(v, 2) for v in _quat_to_rpy_deg(snap.imu.quat_wxyz)],
        },
    }


class ImuAlignmentSession:
    """Measure six signed rotations relative to a level, stationary first sample."""

    hold_s = 0.6
    tolerance_deg = 3.0

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.results = {}
        self.reference = None
        self.note = "请保持水平静止"
        self.restart_hold()

    def restart_hold(self) -> None:
        self._start = self._last = None
        self._count = 0
        self.progress = 0.0

    def current_step(self) -> dict[str, Any]:
        return IMU_STEPS[min(len(self.results), len(IMU_STEPS) - 1)]

    def relative_quat(self, quat) -> np.ndarray:
        import mujoco

        q = np.asarray(quat, dtype=np.float64)
        norm = np.linalg.norm(q)
        if not np.isfinite(norm) or norm < 1e-6:
            raise ValueError("IMU 姿态无效")
        q = q / norm
        ref = self.reference
        if ref is None:
            return q
        out = np.empty(4)
        mujoco.mju_mulQuat(out, ref * [1, -1, -1, -1], q)
        return out

    def observe(self, snap: HardwareSnapshot) -> None:
        if len(self.results) == len(IMU_STEPS):
            return
        step = self.current_step()
        imu = snap.imu
        ts = snap.timestamp_s - imu.age_ms / 1000
        if self._last is not None:
            if ts <= self._last:
                return
            if ts - self._last > 0.55:
                self.restart_hold()
        quat = self.relative_quat(imu.quat_wxyz)
        angles = _quat_to_rpy_deg(quat)
        target = step["target_rpy_deg"]
        delta = np.abs(np.asarray(angles) - target)
        if self.reference is None:
            delta[2] = 0  # Heading is arbitrary until the first level sample.
        if not (np.all(delta <= self.tolerance_deg) and np.linalg.norm(imu.gyro_rad_s) <= 0.15
                and abs(np.linalg.norm(imu.acc_m_s2) - 9.81) <= 1.5):
            self.restart_hold()
            self.note = "请对准图中角度并保持静止，其他轴回到水平基准"
            return
        if self._start is None:
            self._start = ts
        self._last = ts
        self._count += 1
        self.progress = min(1.0, (ts - self._start) / self.hold_s)
        self.note = "到位，请保持静止"
        if self.progress < 1.0 or self._count < 3:
            return
        if self.reference is None:
            self.reference = quat.copy()
        self.results[step["id"]] = dict(confirmed=True, measured_rpy_deg=[round(v, 2) for v in angles])
        self.restart_hold()
        self.note = "本步已完成，请按新图调整"

    def status_dict(self) -> dict[str, Any]:
        done = len(self.results) == len(IMU_STEPS)
        return dict(steps=IMU_STEPS, current_step_idx=min(len(self.results), len(IMU_STEPS)-1),
                    current_step=self.current_step(), results=dict(self.results), all_confirmed=done,
                    progress=1.0 if done else self.progress, hold_s=self.hold_s, tolerance_deg=self.tolerance_deg,
                    note="六个方向均已完成，请回到水平位置。可选 L2 或直接进入 L3。" if done else self.note)
