"""Convert Stage-05 blackbox ``.npz`` recordings to Viser ``metrics_*.csv`` format.

The output CSV follows the exact column taxonomy consumed by
``pikachu_playground/mjlab_pikachu/scripts/plot_logs/metrics_csv_dashboard.html``:
  - Meta columns: ``sample,sim_step,time_s,env_idx,network``
  - Per-joint groups: ``joint_position_rad/``, ``joint_target_rad/``,
    ``joint_velocity_rad_s/``, ``joint_torque_nm/``, ``joint_torque_rate_nm_s/``,
    ``joint_torque_ratio/``, ``joint_velocity_ratio/``, ``joint_accel_rad_s2/``,
    ``joint_power_w/``, ``joint_kp/``, ``joint_kd/``, ``joint_effort_limit_nm/``
  - IMU & Base & Command & Safety: ``root_quaternion/*``, ``imu/*``, ``vel/*``,
    ``base_roll_deg``, ``base_pitch_deg``, ``base_roll_rate_rad_s``,
    ``base_upright``, ``safety/latched``
  - Real-hardware diagnostics: ``motor_temp_mos_c/``, ``motor_temp_rotor_c/``,
    ``data_age_ms/``, ``joint_track_err_rad/``, ``imu/imu_age_ms``
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path
from typing import Iterable

import numpy as np


def _quat_wxyz_to_rpy(q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    sinp = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = np.arcsin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def _motor_limits(joint_name: str) -> tuple[float, float]:
    """Return (effort_limit_nm, vel_limit_rad_s) from V038 SSOT."""
    if joint_name in ("left_arm_yaw_joint", "right_arm_yaw_joint"):
        return 5.0, 50.0  # DM3507
    if joint_name in ("head_yaw_joint", "tail_pitch_joint", "tail_yaw_joint"):
        return 2.0, 5.0  # DSPower Servo
    return 10.0, 30.0  # DM4310 / DM4310P


_FSM_CODES = {
    "IDLE": 0,
    "DAMPING": 1,
    "STAND_UP": 2,
    "RL_POLICY": 3,
    "DAMPING_LATCHED": 4,
    "E_STOP": 5,
    "MICRO_STEP": 6,
}

_POLICY_CODES = {
    "inactive": 0,
    "biped": 1,
    "crawl": 2,
    "transition_down": 3,
    "transition_up": 4,
}


def _finite_diff(arr: np.ndarray, t: np.ndarray) -> np.ndarray:
    out = np.zeros_like(arr, dtype=np.float64)
    if len(t) < 2:
        return out
    dt = np.diff(t)
    dt = np.where(dt > 1e-6, dt, 1e-6)
    out[1:] = np.diff(arr, axis=0) / dt[:, None]
    out[0] = out[1]
    return out


def export_npz_to_metrics_csv(
    npz_path: Path,
    out_csv: Path,
    *,
    rl_only: bool = False,
    pre_roll_s: float = 1.0,
    stride: int = 1,
) -> dict[str, object]:
    d = np.load(npz_path, allow_pickle=True)
    t_raw = np.asarray(d["t"], dtype=np.float64)
    if len(t_raw) == 0:
        raise ValueError(f"Empty recording: {npz_path}")

    fsm = np.asarray([str(x) for x in d["fsm_state"]])
    pol = np.asarray([str(x) for x in d["active_policy"]])
    jnames = [str(x) for x in d["joint_names"]]

    start_idx = 0
    end_idx = len(t_raw)
    t_zero = float(t_raw[0])
    if rl_only:
        rl_idx = np.flatnonzero(fsm == "RL_POLICY")
        if len(rl_idx) == 0:
            raise ValueError("No RL_POLICY frames found in recording")
        t_rl_start = float(t_raw[rl_idx[0]])
        t_zero = t_rl_start
        pre_idx = np.flatnonzero(t_raw >= t_rl_start - pre_roll_s)
        start_idx = int(pre_idx[0]) if len(pre_idx) else int(rl_idx[0])

    idx = np.arange(start_idx, end_idx, max(1, int(stride)), dtype=np.int64)
    # Always include the final frame (e.g. E-STOP)
    if idx[-1] != end_idx - 1:
        idx = np.append(idx, end_idx - 1)

    t = t_raw[idx] - t_zero
    q = np.asarray(d["q"][idx], dtype=np.float64)
    q_des = np.asarray(d["q_des"][idx], dtype=np.float64)
    dq = np.asarray(d["dq"][idx], dtype=np.float64)
    dq_des = np.asarray(d["dq_des"][idx], dtype=np.float64) if "dq_des" in d.files else np.zeros_like(dq)
    tau = np.asarray(d["tau"][idx], dtype=np.float64)
    tau_ff = np.asarray(d["tau_ff"][idx], dtype=np.float64) if "tau_ff" in d.files else np.zeros_like(tau)
    kp = np.asarray(d["kp"][idx], dtype=np.float64)
    kd = np.asarray(d["kd"][idx], dtype=np.float64)
    err_code = np.asarray(d["err_code"][idx], dtype=np.int64) if "err_code" in d.files else np.zeros(q.shape, dtype=np.int64)
    quat = np.asarray(d["quat_wxyz"][idx], dtype=np.float64)
    gyro = np.asarray(d["gyro_b"][idx], dtype=np.float64)
    acc = np.asarray(d["acc_b"][idx], dtype=np.float64)
    cmd = np.asarray(d["cmd_vel"][idx], dtype=np.float64)
    estop = np.asarray(d["estop"][idx], dtype=np.int64)
    t_mos = np.asarray(d["t_mos"][idx], dtype=np.float64)
    t_rotor = np.asarray(d["t_rotor"][idx], dtype=np.float64)
    data_age = np.asarray(d["data_age_ms"][idx], dtype=np.float64)
    imu_age = np.asarray(d["imu_age_ms"][idx], dtype=np.float64)
    servo_ticks = np.asarray(d["servo_ticks"][idx], dtype=np.int64) if "servo_ticks" in d.files else np.zeros((len(idx), 3), dtype=np.int64)
    servo_torque = np.asarray(d["servo_torque"][idx], dtype=np.int64) if "servo_torque" in d.files else np.zeros((len(idx), 3), dtype=np.int64)
    servo_passive = np.asarray(d["servo_passive"][idx], dtype=np.int64) if "servo_passive" in d.files else np.zeros(len(idx), dtype=np.int64)
    fsm_s = fsm[idx]
    pol_s = pol[idx]

    roll, pitch, yaw = _quat_wxyz_to_rpy(quat)
    upright = 1.0 - 2.0 * (quat[:, 1] ** 2 + quat[:, 2] ** 2)
    ddq = _finite_diff(dq, t)
    dtau = _finite_diff(tau, t)
    power = tau * dq
    total_power = np.sum(power, axis=1)
    track_err = q_des - q

    effort_limits = np.array([_motor_limits(j)[0] for j in jnames], dtype=np.float64)
    vel_limits = np.array([_motor_limits(j)[1] for j in jnames], dtype=np.float64)

    header: list[str] = [
        "sample",
        "sim_step",
        "time_s",
        "env_idx",
        "network",
        "base_roll_deg",
        "base_pitch_deg",
        "base_yaw_deg",
        "base_roll_rate_rad_s",
        "base_upright",
        "root_quaternion/w",
        "root_quaternion/x",
        "root_quaternion/y",
        "root_quaternion/z",
        "vel/cmd_x",
        "vel/cmd_y",
        "vel/cmd_yaw",
        "vel/roll_w",
        "vel/pitch_w",
        "vel/yaw_w",
        "imu/imu_quat_0",
        "imu/imu_quat_1",
        "imu/imu_quat_2",
        "imu/imu_quat_3",
        "imu/imu_ang_vel_0",
        "imu/imu_ang_vel_1",
        "imu/imu_ang_vel_2",
        "imu/imu_acc_0",
        "imu/imu_acc_1",
        "imu/imu_acc_2",
        "imu/imu_age_ms",
        "safety/latched",
        "fsm/state_code",
        "fsm/policy_code",
        "servo/ticks_head_yaw",
        "servo/ticks_tail_pitch",
        "servo/ticks_tail_yaw",
        "servo/torque_head_yaw",
        "servo/torque_tail_pitch",
        "servo/torque_tail_yaw",
        "servo/passive",
        "joint_power_w/total",
    ]
    for jn in jnames:
        header.extend([
            f"joint_position_rad/{jn}",
            f"joint_target_rad/{jn}",
            f"joint_velocity_rad_s/{jn}",
            f"joint_target_vel_rad_s/{jn}",
            f"joint_torque_nm/{jn}",
            f"joint_tau_ff_nm/{jn}",
            f"joint_torque_rate_nm_s/{jn}",
            f"joint_torque_ratio/{jn}",
            f"joint_velocity_ratio/{jn}",
            f"joint_accel_rad_s2/{jn}",
            f"joint_power_w/{jn}",
            f"joint_kp/{jn}",
            f"joint_kd/{jn}",
            f"joint_effort_limit_nm/{jn}",
            f"joint_track_err_rad/{jn}",
            f"motor_temp_mos_c/{jn}",
            f"motor_temp_rotor_c/{jn}",
            f"data_age_ms/{jn}",
            f"motor_err_code/{jn}",
        ])

    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with out_csv.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for k in range(len(idx)):
            net = f"{fsm_s[k]}:{pol_s[k]}" if pol_s[k] and pol_s[k] != "inactive" else fsm_s[k]
            row: list[object] = [
                k,
                int(idx[k]),
                f"{t[k]:.6f}",
                0,
                net,
                f"{math.degrees(roll[k]):.4f}",
                f"{math.degrees(pitch[k]):.4f}",
                f"{math.degrees(yaw[k]):.4f}",
                f"{gyro[k, 0]:.5f}",
                f"{upright[k]:.6f}",
                f"{quat[k, 0]:.6f}",
                f"{quat[k, 1]:.6f}",
                f"{quat[k, 2]:.6f}",
                f"{quat[k, 3]:.6f}",
                f"{cmd[k, 0]:.5f}",
                f"{cmd[k, 1]:.5f}",
                f"{cmd[k, 2]:.5f}",
                f"{roll[k]:.6f}",
                f"{pitch[k]:.6f}",
                f"{yaw[k]:.6f}",
                f"{quat[k, 0]:.6f}",
                f"{quat[k, 1]:.6f}",
                f"{quat[k, 2]:.6f}",
                f"{quat[k, 3]:.6f}",
                f"{gyro[k, 0]:.5f}",
                f"{gyro[k, 1]:.5f}",
                f"{gyro[k, 2]:.5f}",
                f"{acc[k, 0]:.5f}",
                f"{acc[k, 1]:.5f}",
                f"{acc[k, 2]:.5f}",
                f"{imu_age[k]:.3f}",
                int(estop[k]),
                _FSM_CODES.get(str(fsm_s[k]), -1),
                _POLICY_CODES.get(str(pol_s[k]), -1),
                int(servo_ticks[k, 0]),
                int(servo_ticks[k, 1]),
                int(servo_ticks[k, 2]),
                int(servo_torque[k, 0]),
                int(servo_torque[k, 1]),
                int(servo_torque[k, 2]),
                int(servo_passive[k]),
                f"{total_power[k]:.4f}",
            ]
            for j in range(len(jnames)):
                row.extend([
                    f"{q[k, j]:.6f}",
                    f"{q_des[k, j]:.6f}",
                    f"{dq[k, j]:.5f}",
                    f"{dq_des[k, j]:.5f}",
                    f"{tau[k, j]:.5f}",
                    f"{tau_ff[k, j]:.5f}",
                    f"{dtau[k, j]:.3f}",
                    f"{abs(tau[k, j]) / effort_limits[j]:.5f}",
                    f"{abs(dq[k, j]) / vel_limits[j]:.5f}",
                    f"{ddq[k, j]:.3f}",
                    f"{power[k, j]:.4f}",
                    f"{kp[k, j]:.4f}",
                    f"{kd[k, j]:.4f}",
                    f"{effort_limits[j]:.2f}",
                    f"{track_err[k, j]:.6f}",
                    f"{t_mos[k, j]:.1f}",
                    f"{t_rotor[k, j]:.1f}",
                    f"{data_age[k, j]:.2f}",
                    int(err_code[k, j]),
                ])
            writer.writerow(row)

    return {
        "out_csv": str(out_csv),
        "rows": len(idx),
        "cols": len(header),
        "t_start_s": float(t[0]),
        "t_end_s": float(t[-1]),
        "size_mb": out_csv.stat().st_size / (1024 * 1024),
    }


def main(argv: Iterable[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("npz", type=Path, help="Input Stage-05 blackbox .npz file")
    ap.add_argument("-o", "--output", type=Path, required=True, help="Output metrics CSV path")
    ap.add_argument("--rl-only", action="store_true", help="Slice from RL_POLICY entry (with pre-roll) to end")
    ap.add_argument("--pre-roll-s", type=float, default=1.0, help="Seconds before RL_POLICY entry when --rl-only")
    ap.add_argument("--stride", type=int, default=1, help="Downsample stride (1=200Hz, 4=50Hz)")
    args = ap.parse_args(list(argv) if argv is not None else None)
    info = export_npz_to_metrics_csv(
        args.npz,
        args.output,
        rl_only=args.rl_only,
        pre_roll_s=args.pre_roll_s,
        stride=args.stride,
    )
    print(
        f"Exported {info['rows']} rows x {info['cols']} cols "
        f"({info['t_start_s']:.2f}s .. {info['t_end_s']:.2f}s, {info['size_mb']:.2f} MB) -> {info['out_csv']}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
