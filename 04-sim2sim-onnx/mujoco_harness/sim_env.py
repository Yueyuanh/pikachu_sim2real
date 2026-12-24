"""Standalone MuJoCo physics harness loading Stage 03 scene.xml directly (NO mjlab)."""

from __future__ import annotations

from collections import deque
import math
from typing import Any

import mujoco
import numpy as np

from policy_core.bundle import BundleMeta
from policy_core.observations import RobotState


class HeadPitchBacklash:
    """Virtual motor rotor with elastic one-sided tooth contact on head_pitch_joint.

    Mirrors ``mjlab.sim2sim.head_backlash.HeadBacklashActuator`` 1:1 so Stage 04
    matches upstream physics without importing ``mjlab`` or ``torch``.
    """

    def __init__(
        self,
        enabled: bool = True,
        gap_deg: float = 1.0,
        *,
        physics_dt: float = 0.005,
        stiffness: float = 24.0,
        damping: float = 1.8,
        effort_limit: float = 10.0,
        rotor_inertia: float = 0.002206,
        mesh_stiffness: float = 30.0,
        mesh_damping: float = 0.08,
    ) -> None:
        self.enabled = bool(enabled)
        self.gap_deg = float(np.clip(gap_deg, 0.0, 5.0))
        self.physics_dt = float(physics_dt)
        self.stiffness = float(stiffness)
        self.damping = float(damping)
        self.effort_limit = float(effort_limit)
        self.rotor_inertia = float(rotor_inertia)
        self.mesh_stiffness = float(mesh_stiffness)
        self.mesh_damping = float(mesh_damping)
        self.motor_pos: float | None = None
        self.motor_vel: float | None = None

    def reset(self) -> None:
        self.motor_pos = None
        self.motor_vel = None

    def apply(self, target: float, q: float, qd: float) -> float:
        if not self.enabled:
            self.motor_pos = None
            self.motor_vel = None
            return float(target)
        if self.motor_pos is None or self.motor_vel is None:
            self.motor_pos = float(q)
            self.motor_vel = float(qd)

        dt = self.physics_dt / 10.0
        half_gap = math.radians(self.gap_deg) / 2.0
        q_f = float(q)
        qd_f = float(qd)
        target_f = float(target)
        motor_pos = self.motor_pos
        motor_vel = self.motor_vel
        torque_sum = 0.0
        for i in range(10):
            output_pos = q_f + qd_f * (i * dt)
            relative = motor_pos - output_pos
            rel_vel = motor_vel - qd_f
            positive = relative - half_gap
            negative = relative + half_gap
            if positive > 0.0:
                force = max(0.0, self.mesh_stiffness * positive + self.mesh_damping * rel_vel)
            elif negative < 0.0:
                force = min(0.0, self.mesh_stiffness * negative + self.mesh_damping * rel_vel)
            else:
                force = 0.0
            motor_torque = self.stiffness * (target_f - motor_pos) - self.damping * motor_vel
            if motor_torque > self.effort_limit:
                motor_torque = self.effort_limit
            elif motor_torque < -self.effort_limit:
                motor_torque = -self.effort_limit
            motor_vel = motor_vel + dt * (motor_torque - force) / self.rotor_inertia
            motor_pos = motor_pos + dt * motor_vel
            torque_sum += force

        self.motor_pos = motor_pos
        self.motor_vel = motor_vel
        tooth_torque = torque_sum / 10.0
        return float(q_f + (tooth_torque + self.damping * qd_f) / self.stiffness)


class StandaloneMuJoCoEnv:
    """Pure MuJoCo environment mirroring mjlab PACE V2 Body01 physics & sensors."""

    def __init__(
        self,
        bundle: BundleMeta,
        *,
        start_posture: str = "biped",
        head_backlash: bool = True,
        head_backlash_deg: float = 1.0,
    ) -> None:
        self.bundle = bundle
        self.start_posture = start_posture
        self.model = mujoco.MjModel.from_xml_path(str(bundle.scene_xml))
        self.data = mujoco.MjData(self.model)
        self.sim_dt = float(bundle.sim_dt)
        self.decimation = int(bundle.decimation)
        self.step_dt = float(bundle.step_dt)
        self.model.opt.timestep = self.sim_dt

        # Explicit joint/dof/actuator mappings by name (never assume raw order).
        self.joint_ids = np.array(
            [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in bundle.joint_names],
            dtype=np.int64,
        )
        self.qpos_adr = np.array([int(self.model.jnt_qposadr[j]) for j in self.joint_ids], dtype=np.int64)
        self.dof_adr = np.array([int(self.model.jnt_dofadr[j]) for j in self.joint_ids], dtype=np.int64)
        self.act_ids = np.array(
            [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in bundle.joint_names],
            dtype=np.int64,
        )
        if (self.joint_ids < 0).any() or (self.act_ids < 0).any():
            raise RuntimeError("Missing expected policy joint or actuator in scene.xml")

        self.joint_limits = self.model.jnt_range[self.joint_ids].astype(np.float32)
        self.orig_gainprm = self.model.actuator_gainprm.copy()
        self.orig_biasprm = self.model.actuator_biasprm.copy()
        self.effort_limits = np.min(np.abs(self.model.actuator_forcerange[self.act_ids]), axis=-1).astype(np.float32)
        self.root_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        if self.root_body_id < 0:
            self.root_body_id = 1

        # Sensor addresses
        self._sensor_adr: dict[str, tuple[int, int]] = {}
        for sname in ("imu_lin_vel", "imu_ang_vel", "imu_acc", "imu_quat"):
            sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, sname)
            if sid < 0:
                raise RuntimeError(f"Missing sensor {sname!r} in scene.xml")
            self._sensor_adr[sname] = (int(self.model.sensor_adr[sid]), int(self.model.sensor_dim[sid]))

        # Ground geom IDs for live friction override
        self.ground_ids = [
            i
            for i in range(self.model.ngeom)
            if int(self.model.geom_bodyid[i]) == 0
            and (self.model.geom_contype[i] or self.model.geom_conaffinity[i])
        ]
        self.ground_friction = float(self.model.geom_friction[self.ground_ids[0], 0]) if self.ground_ids else 0.8

        # Per-joint delay ring buffers (steps @ sim_dt)
        self._delay_steps = [
            int(bundle.actuators.get(n, {}).get("delay_steps", 0)) for n in bundle.joint_names
        ]
        self._delay_buffers: list[deque[float]] = [
            deque(maxlen=max(d, 0) + 1) for d in self._delay_steps
        ]
        self._head_pitch_idx = bundle.joint_names.index("head_pitch_joint")
        hp_act_id = int(self.act_ids[self._head_pitch_idx])
        self.head_backlash = HeadPitchBacklash(
            enabled=head_backlash,
            gap_deg=head_backlash_deg,
            physics_dt=self.sim_dt,
            stiffness=float(self.orig_gainprm[hp_act_id, 0]),
            damping=float(-self.orig_biasprm[hp_act_id, 2]),
            effort_limit=float(self.effort_limits[self._head_pitch_idx]),
        )
        self.step_index = 0
        self.last_target_q = np.zeros(len(bundle.joint_names), dtype=np.float32)

        self.verify_physics()
        self.reset(start_posture)

    def verify_physics(self) -> dict[str, Any]:
        total_mass = float(self.model.body_mass.sum())
        if not np.isclose(total_mass, self.bundle.total_mass_kg, rtol=1e-4, atol=1e-4):
            raise ValueError(
                f"scene.xml mass mismatch: {total_mass:.5f} != {self.bundle.total_mass_kg:.5f}"
            )
        checked = 0
        checked_bam = 0
        for i, jname in enumerate(self.bundle.joint_names):
            am = self.bundle.actuators.get(jname, {})
            is_bam = "bam_source" in am
            if am.get("model") == "DSPOWER_SERVO" and not is_bam:
                continue
            d = int(self.dof_adr[i])
            actual = [
                float(self.model.dof_armature[d]),
                float(self.model.dof_damping[d]),
                float(self.model.dof_frictionloss[d]),
            ]
            expected = [
                float(am["armature_kgm2"]),
                float(am["damping_nms"]),
                float(am["friction_nm"]),
            ]
            if not np.allclose(actual, expected, rtol=1e-4, atol=1e-6):
                raise ValueError(f"PACE drive mismatch on {jname}: {actual} != {expected}")
            if is_bam:
                checked_bam += 1
            else:
                checked += 1
        return {
            "pace_version": self.bundle.pace_version,
            "assembly": self.bundle.assembly_version,
            "total_mass_kg": total_mass,
            "verified_dm_motors": checked,
            "verified_bam_servos": checked_bam,
        }

    def set_ground_friction(self, mu: float) -> None:
        if not math.isfinite(mu) or mu < 0.0 or not self.ground_ids:
            return
        mu = float(min(max(mu, 0.0), 3.0))
        self.model.geom_friction[self.ground_ids, 0] = mu
        # Ensure ground priority wins contact mixing.
        self.model.geom_priority[self.ground_ids] = 2
        self.ground_friction = mu

    def set_gains_scale(self, kp_scale: float, kd_scale: float) -> None:
        ids = self.act_ids
        self.model.actuator_gainprm[ids, 0] = self.orig_gainprm[ids, 0] * float(kp_scale)
        self.model.actuator_biasprm[ids, 1] = self.orig_biasprm[ids, 1] * float(kp_scale)
        self.model.actuator_biasprm[ids, 2] = self.orig_biasprm[ids, 2] * float(kd_scale)

    def body_names(self) -> list[str]:
        names: list[str] = []
        for i in range(1, self.model.nbody):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, i)
            if name:
                names.append(name)
        return names

    def body_id_by_name(self, name: str) -> int:
        bid = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name))
        if bid <= 0:
            raise ValueError(f"Unknown body {name!r}")
        return bid

    def clear_external_wrench(self) -> None:
        self.data.xfrc_applied[:] = 0.0

    def add_external_wrench(
        self,
        body_id: int,
        force_w: np.ndarray,
        torque_w: np.ndarray | None = None,
    ) -> None:
        self.data.xfrc_applied[body_id, :3] += np.asarray(force_w, dtype=np.float64)
        if torque_w is not None:
            self.data.xfrc_applied[body_id, 3:] += np.asarray(torque_w, dtype=np.float64)

    def body_velocity_world(self, body_id: int) -> tuple[np.ndarray, np.ndarray]:
        vel6 = np.zeros(6, dtype=np.float64)
        mujoco.mj_objectVelocity(
            self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, body_id, vel6, 0
        )
        return vel6[3:6].copy(), vel6[0:3].copy()

    def apply_external_force(self, body_name: str, force_w: np.ndarray) -> None:
        bid = self.body_id_by_name(body_name)
        self.data.xfrc_applied[bid, :3] = np.asarray(force_w, dtype=np.float64)
        self.data.xfrc_applied[bid, 3:] = 0.0

    def reset(self, posture: str | None = None) -> RobotState:
        p = posture or self.start_posture
        key = "crawl" if p == "quad" else p
        init = self.bundle.init_states[key]
        mujoco.mj_resetData(self.model, self.data)
        self.clear_external_wrench()
        self.set_gains_scale(1.0, 1.0)
        self.data.qpos[0:3] = np.asarray(init["pos"], dtype=np.float64)
        self.data.qpos[3:7] = np.asarray(init["rot_wxyz"], dtype=np.float64)
        q_init = self.bundle.init_joint_pos_vec(key)
        self.data.qpos[self.qpos_adr] = q_init.astype(np.float64)
        self.data.qvel[:] = 0.0
        self.data.ctrl[self.act_ids] = q_init.astype(np.float64)
        for i, buf in enumerate(self._delay_buffers):
            buf.clear()
            for _ in range(buf.maxlen or 1):
                buf.append(float(q_init[i]))
        self.head_backlash.reset()
        self.last_target_q = q_init.copy()
        self.step_index = 0
        mujoco.mj_forward(self.model, self.data)
        return self.get_state()

    def _read_sensor(self, name: str) -> np.ndarray:
        adr, dim = self._sensor_adr[name]
        return self.data.sensordata[adr : adr + dim].copy()

    def get_state(self) -> RobotState:
        q = self.data.qpos[self.qpos_adr].astype(np.float32)
        qd = self.data.qvel[self.dof_adr].astype(np.float32)
        torque = self.data.actuator_force[self.act_ids].astype(np.float32)
        root_pos = self.data.qpos[0:3].astype(np.float64)
        root_quat = self.data.qpos[3:7].astype(np.float64)
        root_lin_w = self.data.qvel[0:3].astype(np.float64)
        # Convert body-frame angular velocity from freejoint qvel[3:6] to world frame via R.
        rot = self.data.xmat[self.root_body_id].reshape(3, 3)
        root_ang_w = rot @ self.data.qvel[3:6].astype(np.float64)
        return RobotState(
            root_pos_w=root_pos,
            root_quat_w=root_quat,
            root_lin_vel_w=root_lin_w,
            root_ang_vel_w=root_ang_w,
            imu_lin_vel_b=self._read_sensor("imu_lin_vel").astype(np.float64),
            imu_ang_vel_b=self._read_sensor("imu_ang_vel").astype(np.float64),
            imu_acc_b=self._read_sensor("imu_acc").astype(np.float64),
            imu_quat_w=self._read_sensor("imu_quat").astype(np.float64),
            joint_pos=q,
            joint_vel=qd,
            joint_torque=torque,
            joint_limits=self.joint_limits,
            step_index=self.step_index,
            sim_time=float(self.data.time),
        )

    def step(
        self,
        target_q: np.ndarray,
        *,
        kp_scale: float = 1.0,
        kd_scale: float = 1.0,
    ) -> RobotState:
        target = np.asarray(target_q, dtype=np.float32).reshape(-1)
        self.last_target_q = target.copy()
        self.set_gains_scale(kp_scale, kd_scale)
        for _ in range(self.decimation):
            cmd = np.empty_like(target, dtype=np.float64)
            q_now = self.data.qpos[self.qpos_adr]
            qd_now = self.data.qvel[self.dof_adr]
            for i in range(len(target)):
                buf = self._delay_buffers[i]
                buf.append(float(target[i]))
                delayed_val = buf[0]
                if i == self._head_pitch_idx:
                    delayed_val = self.head_backlash.apply(
                        delayed_val, float(q_now[i]), float(qd_now[i])
                    )
                cmd[i] = delayed_val
            self.data.ctrl[self.act_ids] = cmd
            mujoco.mj_step(self.model, self.data)
        self.step_index += 1
        return self.get_state()
