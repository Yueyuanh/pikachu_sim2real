"""Deterministic proprioceptive observation adapter (HardwareSnapshot -> policy_core RobotState).

PACE V3 actors are 100% proprioceptive (no base_lin_vel, no stand_hold, no motion_anchor_pos_b),
so NO state estimator is needed. Crucially, `root_ang_vel_w` is computed from `quat_apply(quat_w, gyro_b)`
so `crawl` heading_ang_vel and `GatedController._stopped_safely()` stay 1:1 with MuJoCo.
"""

from __future__ import annotations

from typing import Any

import numpy as np

from ._paths import bootstrap_paths

bootstrap_paths()

from policy_core.math_utils import quat_apply, quat_normalize  # noqa: E402
from policy_core.observations import RobotState  # noqa: E402

from .config import DeployConfig  # noqa: E402


class ObsAdapter:
    """Stateless converter from hardware feedback arrays to `policy_core.RobotState`."""

    UNMOUNTED_REAL_JOINTS: tuple[str, ...] = ("tail_pitch", "tail_yaw")

    def __init__(self, cfg: DeployConfig) -> None:
        self.cfg = cfg
        self._servo_policy_indices = tuple(j.policy_idx for j in cfg.servo_joints)
        self._unmounted_tail_policy_indices = tuple(
            j.policy_idx for j in cfg.servo_joints if j.name in self.UNMOUNTED_REAL_JOINTS
        )

    def build_robot_state(
        self,
        snapshot: Any,
        *,
        step_index: int = 0,
        sim_time_s: float | None = None,
        servo_mode: str = "full",
        active_default_pos: np.ndarray | None = None,
        mask_unmounted_tail: bool = False,
    ) -> RobotState:
        """Pack a `HardwareSnapshot` into policy-order `RobotState`.

        When `servo_mode == "hold_zero"`, all 3 disabled servo joints are masked to the active
        controller's neutral `default_joint_pos` (0.0 for biped, -2.007 rad for crawl tail_pitch)
        so `joint_pos_rel == 0.0` stays in-distribution instead of injecting a +2.0 rad OOD spike.
        On real hardware (`snapshot.source == "real_hardware"` or `mask_unmounted_tail=True`),
        unmounted `tail_pitch` / `tail_yaw` are always masked neutral even in `full` mode (BUG-098).
        """
        q_pol = np.asarray(snapshot.q_policy, dtype=np.float32).copy()
        dq_pol = np.asarray(snapshot.dq_policy, dtype=np.float32).copy()
        tau_pol = np.asarray(snapshot.tau_policy, dtype=np.float32).copy()

        if servo_mode == "hold_zero":
            neutral = self._servo_policy_indices
        elif mask_unmounted_tail:
            neutral = self._unmounted_tail_policy_indices
        else:
            neutral = ()
        if neutral:
            if active_default_pos is None:
                raise ValueError("neutral 关节屏蔽缺少当前策略的默认关节角")
            for idx in neutral:
                q_pol[idx] = active_default_pos[idx]
                dq_pol[idx] = 0.0
                tau_pol[idx] = 0.0

        imu_quat = quat_normalize(np.asarray(snapshot.imu.quat_wxyz, dtype=np.float64))
        imu_gyro_b = np.asarray(snapshot.imu.gyro_rad_s, dtype=np.float64)
        imu_acc_b = np.asarray(snapshot.imu.acc_m_s2, dtype=np.float64)
        root_ang_vel_w = quat_apply(imu_quat, imu_gyro_b)

        # In real hardware we have no direct world position/linear velocity (V3 actors never read them).
        root_pos_w = (
            np.asarray(snapshot.base_pos_w, dtype=np.float64)
            if snapshot.base_pos_w is not None
            else np.array([0.0, 0.0, 0.225], dtype=np.float64)
        )

        return RobotState(
            root_pos_w=root_pos_w,
            root_quat_w=imu_quat,
            root_lin_vel_w=np.zeros(3, dtype=np.float64),
            root_ang_vel_w=root_ang_vel_w,
            imu_lin_vel_b=np.zeros(3, dtype=np.float64),
            imu_ang_vel_b=imu_gyro_b,
            imu_acc_b=imu_acc_b,
            imu_quat_w=imu_quat,
            joint_pos=q_pol,
            joint_vel=dq_pol,
            joint_torque=tau_pol,
            joint_limits=self.cfg.jnt_limits_policy,
            neutral_joint_indices=neutral,
            step_index=int(step_index),
            sim_time=float(snapshot.sim_time_s if sim_time_s is None else sim_time_s),
        )
