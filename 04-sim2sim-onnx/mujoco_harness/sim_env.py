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


DEFAULT_GROUND_SOLREF: tuple[float, float] = (0.02, 1.0)
DEFAULT_GROUND_SOLIMP: tuple[float, float, float, float, float] = (0.9, 0.95, 0.001, 0.5, 2.0)

# Named ground/foot contact compliance profiles (solref=(tau, zeta), solimp=(d0, dw, width, mid, pow)).
# Note: "stress_soft" is an extreme diagnostic preset, not a calibrated TPU material parameter.
CONTACT_PROFILES: dict[str, tuple[tuple[float, float], tuple[float, float, float, float, float]]] = {
    "default": (DEFAULT_GROUND_SOLREF, DEFAULT_GROUND_SOLIMP),
    "stiff": ((0.016, 0.95), (0.94, 0.98, 0.001, 0.5, 2.0)),
    "soft": ((0.024, 1.05), (0.85, 0.92, 0.001, 0.5, 2.0)),
    "stress_soft": ((0.024, 1.50), (0.03, 0.03, 0.003, 0.5, 2.0)),
}


class StandaloneMuJoCoEnv:
    """Pure MuJoCo environment mirroring mjlab PACE V2 Body01 physics & sensors."""

    def __init__(
        self,
        bundle: BundleMeta,
        *,
        start_posture: str = "biped",
        head_backlash: bool = True,
        head_backlash_deg: float = 1.0,
        sim_dt: float | None = None,
        ground_friction: float | None = None,
        contact_profile: str | None = None,
        ground_solref: tuple[float, float] | None = None,
        ground_solimp: tuple[float, ...] | None = None,
    ) -> None:
        self.bundle = bundle
        self.start_posture = start_posture
        self.model = mujoco.MjModel.from_xml_path(str(bundle.scene_xml))
        self.data = mujoco.MjData(self.model)
        self.step_dt = float(bundle.step_dt)
        if sim_dt is not None:
            sim_dt_f = float(sim_dt)
            if not math.isfinite(sim_dt_f) or sim_dt_f <= 0.0:
                raise ValueError(f"Invalid sim_dt={sim_dt!r}")
            decim_f = self.step_dt / sim_dt_f
            decim = int(round(decim_f))
            if decim < 1 or not math.isclose(decim * sim_dt_f, self.step_dt, rel_tol=1e-4, abs_tol=1e-6):
                raise ValueError(
                    f"sim_dt={sim_dt_f} must evenly divide step_dt={self.step_dt}"
                )
            self.sim_dt = sim_dt_f
            self.decimation = decim
        else:
            self.sim_dt = float(bundle.sim_dt)
            self.decimation = int(bundle.decimation)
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

        # Ground geom IDs for live friction & contact compliance overrides.
        # Enforce ground priority strictly greater than all robot collision geoms
        # so BOTH ground friction and ground solref/solimp govern every ground contact.
        self.ground_ids = [
            i
            for i in range(self.model.ngeom)
            if int(self.model.geom_bodyid[i]) == 0
            and (self.model.geom_contype[i] or self.model.geom_conaffinity[i])
        ]
        self.robot_collision_ids = [
            i
            for i in range(self.model.ngeom)
            if int(self.model.geom_bodyid[i]) > 0
            and (self.model.geom_contype[i] or self.model.geom_conaffinity[i])
        ]
        self._max_robot_priority = (
            max(int(self.model.geom_priority[i]) for i in self.robot_collision_ids)
            if self.robot_collision_ids
            else 0
        )
        self._required_ground_priority = max(2, self._max_robot_priority + 1)
        if self.ground_ids:
            self.model.geom_priority[self.ground_ids] = self._required_ground_priority
        self.ground_friction = float(self.model.geom_friction[self.ground_ids[0], 0]) if self.ground_ids else 0.8
        self.orig_ground_solref = (
            self.model.geom_solref[self.ground_ids[0]].copy()
            if self.ground_ids
            else np.asarray(DEFAULT_GROUND_SOLREF, dtype=np.float64)
        )
        self.orig_ground_solimp = (
            self.model.geom_solimp[self.ground_ids[0]].copy()
            if self.ground_ids
            else np.asarray(DEFAULT_GROUND_SOLIMP, dtype=np.float64)
        )
        self.ground_solref = self.orig_ground_solref.copy()
        self.ground_solimp = self.orig_ground_solimp.copy()
        self.contact_profile_name = "default"

        # Per-joint delay ring buffers (steps @ sim_dt; scale when sim_dt differs from bundle.sim_dt)
        dt_ratio = float(bundle.sim_dt) / self.sim_dt
        self._delay_steps = [
            int(round(int(bundle.actuators.get(n, {}).get("delay_steps", 0)) * dt_ratio))
            for n in bundle.joint_names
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

        if ground_friction is not None:
            self.set_ground_friction(ground_friction)
        if contact_profile is not None:
            self.set_contact_profile(contact_profile)
        if ground_solref is not None or ground_solimp is not None:
            self.set_ground_contact(solref=ground_solref, solimp=ground_solimp)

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

    def _ensure_ground_priority(self) -> None:
        """Keep ground geom priority strictly above all robot collision geoms."""
        if not self.ground_ids:
            return
        max_robot = (
            max(int(self.model.geom_priority[i]) for i in self.robot_collision_ids)
            if self.robot_collision_ids
            else 0
        )
        self._max_robot_priority = max_robot
        self._required_ground_priority = max(2, max_robot + 1)
        self.model.geom_priority[self.ground_ids] = self._required_ground_priority

    def set_ground_friction(self, mu: float) -> None:
        if not math.isfinite(mu) or mu < 0.0 or not self.ground_ids:
            return
        mu = float(min(max(mu, 0.0), 3.0))
        self.model.geom_friction[self.ground_ids, 0] = mu
        # Ensure ground priority strictly wins contact mixing for friction + solref/solimp.
        self._ensure_ground_priority()
        self.ground_friction = mu

    def set_ground_contact(
        self,
        *,
        solref: tuple[float, float] | np.ndarray | None = None,
        solimp: tuple[float, ...] | np.ndarray | None = None,
        timeconst: float | None = None,
        dampratio: float | None = None,
        d0: float | None = None,
        d_width: float | None = None,
        width: float | None = None,
        midpoint: float | None = None,
        power: float | None = None,
        profile_name: str | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Override ground contact solver parameters (solref/solimp) in memory.

        Ground geom priority is kept at 2 so these settings govern foot-ground contacts
        in exported Stage 03 scenes (where foot capsules have priority 1).
        """
        ref = self.ground_solref.copy()
        imp = self.ground_solimp.copy()
        if solref is not None:
            arr = np.asarray(solref, dtype=np.float64).reshape(-1)
            if arr.size != 2 or not np.all(np.isfinite(arr)):
                raise ValueError(f"solref must have 2 finite values, got {solref!r}")
            ref[:] = arr
        if solimp is not None:
            arr = np.asarray(solimp, dtype=np.float64).reshape(-1)
            if arr.size < 2 or arr.size > 5 or not np.all(np.isfinite(arr)):
                raise ValueError(f"solimp must have 2..5 finite values, got {solimp!r}")
            imp[: arr.size] = arr
        if timeconst is not None and math.isfinite(timeconst):
            ref[0] = float(timeconst)
        if dampratio is not None and math.isfinite(dampratio):
            ref[1] = float(dampratio)
        if d0 is not None and math.isfinite(d0):
            imp[0] = float(d0)
        if d_width is not None and math.isfinite(d_width):
            imp[1] = float(d_width)
        if width is not None and math.isfinite(width):
            imp[2] = float(width)
        if midpoint is not None and math.isfinite(midpoint):
            imp[3] = float(midpoint)
        if power is not None and math.isfinite(power):
            imp[4] = float(power)

        # Positive solref format: clamp to safe solver domain; negative format (-k, -b) kept as-is.
        if ref[0] > 0.0:
            ref[0] = float(np.clip(ref[0], 0.002, 0.25))
            ref[1] = float(np.clip(ref[1], 0.05, 5.0))
        imp[0] = float(np.clip(imp[0], 0.001, 0.9999))
        imp[1] = float(np.clip(imp[1], 0.001, 0.9999))
        imp[2] = float(np.clip(imp[2], 1e-5, 0.1))
        imp[3] = float(np.clip(imp[3], 0.01, 0.99))
        imp[4] = float(np.clip(imp[4], 1.0, 10.0))

        if self.ground_ids:
            self.model.geom_solref[self.ground_ids] = ref
            self.model.geom_solimp[self.ground_ids] = imp
            self._ensure_ground_priority()
        self.ground_solref = ref
        self.ground_solimp = imp
        self.contact_profile_name = profile_name or self._match_contact_profile(ref, imp)
        return self.ground_solref.copy(), self.ground_solimp.copy()

    def _match_contact_profile(self, ref: np.ndarray, imp: np.ndarray) -> str:
        for name, (p_ref, p_imp) in CONTACT_PROFILES.items():
            if np.allclose(ref, p_ref, atol=1e-5) and np.allclose(imp, p_imp, atol=1e-5):
                return name
        return "custom"

    def set_contact_profile(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        if name not in CONTACT_PROFILES:
            raise ValueError(
                f"Unknown contact profile {name!r}; expected one of {tuple(CONTACT_PROFILES)}"
            )
        ref, imp = CONTACT_PROFILES[name]
        return self.set_ground_contact(solref=ref, solimp=imp, profile_name=name)

    def reset_ground_contact(self) -> tuple[np.ndarray, np.ndarray]:
        return self.set_ground_contact(
            solref=self.orig_ground_solref,
            solimp=self.orig_ground_solimp,
            profile_name="default",
        )

    def active_ground_contact_summary(self) -> dict[str, Any]:
        """Inspect live MuJoCo ground contacts to verify friction, solref, and solimp took effect."""
        ground_set = set(self.ground_ids)
        ground_prio = (
            min(int(self.model.geom_priority[i]) for i in self.ground_ids)
            if self.ground_ids
            else -1
        )
        max_robot_prio = (
            max(int(self.model.geom_priority[i]) for i in self.robot_collision_ids)
            if self.robot_collision_ids
            else -1
        )
        priority_ok = bool(
            self.ground_ids and int(self.model.npair) == 0 and ground_prio > max_robot_prio
        )
        n_contacts = 0
        max_pen_mm = 0.0
        applied_friction: float | None = None
        applied_ref: np.ndarray | None = None
        applied_imp: np.ndarray | None = None
        friction_match = True
        solref_match = True
        solimp_match = True
        for i in range(int(self.data.ncon)):
            c = self.data.contact[i]
            if int(c.geom1) in ground_set or int(c.geom2) in ground_set:
                n_contacts += 1
                pen = float(-1000.0 * c.dist)
                if pen > max_pen_mm:
                    max_pen_mm = pen
                if applied_ref is None:
                    applied_friction = float(c.friction[0])
                    applied_ref = np.asarray(c.solref, dtype=np.float64).copy()
                    applied_imp = np.asarray(c.solimp, dtype=np.float64).copy()
                if not math.isclose(float(c.friction[0]), self.ground_friction, rel_tol=1e-5, abs_tol=1e-5):
                    friction_match = False
                if not np.allclose(c.solref, self.ground_solref, atol=1e-5):
                    solref_match = False
                if not np.allclose(c.solimp, self.ground_solimp, atol=1e-5):
                    solimp_match = False
        all_match = priority_ok and friction_match and solref_match and solimp_match
        timestep_warning = bool(
            self.ground_solref[0] > 0.0 and self.ground_solref[0] < 2.0 * self.sim_dt - 1e-9
        )
        return {
            "profile": self.contact_profile_name,
            "target_friction": float(self.ground_friction),
            "target_solref": self.ground_solref.tolist(),
            "target_solimp": self.ground_solimp.tolist(),
            "ground_priority": ground_prio,
            "max_robot_priority": max_robot_prio,
            "npair": int(self.model.npair),
            "priority_ok": priority_ok,
            "n_contacts": n_contacts,
            "max_penetration_mm": max_pen_mm,
            "applied_friction": applied_friction,
            "applied_solref": None if applied_ref is None else applied_ref.tolist(),
            "applied_solimp": None if applied_imp is None else applied_imp.tolist(),
            "friction_matches": (friction_match if n_contacts > 0 else None),
            "solref_matches": (solref_match if n_contacts > 0 else None),
            "solimp_matches": (solimp_match if n_contacts > 0 else None),
            "matches_target": (all_match if n_contacts > 0 else None),
            "timestep_warning": timestep_warning,
            "sim_dt_ms": self.sim_dt * 1000.0,
        }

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
