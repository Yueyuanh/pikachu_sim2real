"""Core L0 / L1 / L2 short-horizon rollout engine on standalone MuJoCo."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np

from ._paths import bootstrap_paths
from .log_loader import RealRecording, load_topology_meta
from .state_init import (
    build_collision_cache,
    build_real_ghost_qpos,
    compute_grounded_z0,
    estimate_initial_base_vel,
)

bootstrap_paths()

from mujoco_harness.sim_env import HeadPitchBacklash  # noqa: E402
from policy_core.bundle import BundleMeta, load_bundle, resolve_bundle_dir  # noqa: E402
from policy_core.math_utils import projected_gravity, quat_apply, quat_normalize  # noqa: E402
from policy_core.observations import ObservationBuilder, RobotState  # noqa: E402
from policy_core.onnx_runner import OnnxPolicySession  # noqa: E402


@dataclass
class RolloutConfig:
    """Configuration for one short-horizon rollout window."""

    mode: str = "L1"                             # "REAL" | "L1" | "L2" | "L0+L1"
    start_idx: int = 0
    horizon_s: float = 1.0                       # <= 0 in REAL mode means full segment/recording
    end_idx: int | None = None                   # optional explicit exclusive end index (used in REAL full-segment)
    bundle_version: str = "v3"                   # "v3" | "v4" | "v2"
    policy_override: str = "auto"                # "auto" | "biped" | "crawl"
    vel_init_mode: str = "kinematic_contact"     # "kinematic_contact" | "zero"
    gain_mode: str = "log_gains"                 # "log_gains" | "bundle_gains"
    servo_mode: str = "auto"                     # "auto" | "active" | "passive"
    mask_unmounted_tail: bool = True             # BUG-098 neutral mask for tail_pitch/tail_yaw in policy obs
    com_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    ground_friction: float | None = None         # None = scene.xml default
    damping_scale: float = 1.0
    friction_scale: float = 1.0
    kp_scale: float = 1.0
    kd_scale: float = 1.0
    extra_delay_steps: int = 0
    inject_real_data_age: bool = False
    head_backlash: bool = True
    head_backlash_deg: float = 1.0
    cmd_vel_override: tuple[float, float, float] | None = None
    compute_ghost: bool = True


@dataclass
class L0ParityResult:
    """Offline policy parity check (feeding recorded real obs to ONNX vs recorded q_des)."""

    controller: str
    frame_indices: np.ndarray        # (M,) indices into rollout window
    t_rel: np.ndarray                # (M,) seconds relative to window start
    q_des_real: np.ndarray           # (M, 23) rad
    q_des_onnx: np.ndarray           # (M, 23) rad
    err_rad: np.ndarray              # (M, 23) q_des_onnx - q_des_real
    per_joint_rmse_deg: np.ndarray   # (23,)
    overall_rmse_deg: float
    dm20_rmse_deg: float
    max_abs_err_deg: float
    worst_joint: str


@dataclass
class RolloutResult:
    """Complete trajectory & diagnostics for one short-horizon rollout window."""

    config: RolloutConfig
    recording_name: str
    bundle_version: str
    policy_name: str
    joint_names: tuple[str, ...]
    start_idx: int
    end_idx: int                     # exclusive in recording
    t_window: np.ndarray             # (K,) seconds from 0 within window
    t_recording: np.ndarray          # (K,) seconds relative to recording start
    init_z0: float
    init_base_vel: np.ndarray        # (3,)
    support_contacts: list[str]
    # Real trajectories (K, ...)
    q_real: np.ndarray               # (K, 23)
    dq_real: np.ndarray              # (K, 23)
    tau_real: np.ndarray             # (K, 23)
    q_des_real: np.ndarray           # (K, 23)
    kp_real: np.ndarray              # (K, 23)
    kd_real: np.ndarray              # (K, 23)
    quat_real: np.ndarray            # (K, 4) wxyz
    gyro_real: np.ndarray            # (K, 3)
    proj_grav_real: np.ndarray       # (K, 3)
    cmd_vel: np.ndarray              # (K, 3)
    data_age_ms: np.ndarray          # (K, 23)
    # Sim trajectories (K, ...)
    q_sim: np.ndarray                # (K, 23)
    dq_sim: np.ndarray               # (K, 23)
    tau_sim: np.ndarray              # (K, 23)
    q_des_sim: np.ndarray            # (K, 23)
    root_pos_sim: np.ndarray         # (K, 3)
    quat_sim: np.ndarray             # (K, 4) wxyz
    gyro_sim: np.ndarray             # (K, 3)
    proj_grav_sim: np.ndarray        # (K, 3)
    com_sim: np.ndarray              # (K, 3)
    sim_qpos: np.ndarray             # (K, nq) for exact 3D replay
    ghost_qpos: np.ndarray | None    # (K, nq) for exact 3D real ghost replay
    ghost_com: np.ndarray | None     # (K, 3)
    l0_parity: L0ParityResult | None = None
    gain_diffs: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


class ShortHorizonRolloutEngine:
    """Reusable standalone MuJoCo + ONNX engine for L0, L1, and L2 short-horizon rollouts."""

    def __init__(self, bundle_version: str = "v3") -> None:
        self._bundle_version = ""
        self.bundle: BundleMeta | None = None
        self.model: mujoco.MjModel | None = None
        self.data: mujoco.MjData | None = None
        self._ghost_data: mujoco.MjData | None = None
        self._sessions: dict[str, OnnxPolicySession] = {}
        self._obs_builder: ObservationBuilder | None = None
        self.load_bundle_version(bundle_version)

    def load_bundle_version(self, bundle_version: str) -> None:
        if bundle_version == self._bundle_version and self.model is not None:
            return
        bdir = resolve_bundle_dir(version=bundle_version)
        self.bundle = load_bundle(bdir)
        self._bundle_version = self.bundle.short_version
        self.model = mujoco.MjModel.from_xml_path(str(self.bundle.scene_xml))
        self.model.opt.timestep = float(self.bundle.sim_dt)
        self.data = mujoco.MjData(self.model)
        self._ghost_data = mujoco.MjData(self.model)
        self._collision_cache = build_collision_cache(self.model)

        # Explicit by-name mappings (never assume raw MJCF order)
        self.joint_ids = np.array(
            [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in self.bundle.joint_names],
            dtype=np.int64,
        )
        self.qpos_adr = np.array([int(self.model.jnt_qposadr[j]) for j in self.joint_ids], dtype=np.int64)
        self.dof_adr = np.array([int(self.model.jnt_dofadr[j]) for j in self.joint_ids], dtype=np.int64)
        self.act_ids = np.array(
            [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in self.bundle.joint_names],
            dtype=np.int64,
        )
        self.root_body_id = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"))
        if self.root_body_id < 0:
            self.root_body_id = 1
        self.ground_ids = [
            i
            for i in range(self.model.ngeom)
            if int(self.model.geom_bodyid[i]) == 0
            and (int(self.model.geom_contype[i]) or int(self.model.geom_conaffinity[i]))
        ]

        # Sensor addresses
        self._sensor_adr: dict[str, tuple[int, int]] = {}
        for sname in ("imu_lin_vel", "imu_ang_vel", "imu_acc", "imu_quat"):
            sid = int(mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, sname))
            self._sensor_adr[sname] = (int(self.model.sensor_adr[sid]), int(self.model.sensor_dim[sid]))

        # Immutable baseline physics snapshots (restored before every rollout!)
        self._orig_gainprm = self.model.actuator_gainprm.copy()
        self._orig_biasprm = self.model.actuator_biasprm.copy()
        self._orig_dof_damping = self.model.dof_damping.copy()
        self._orig_dof_frictionloss = self.model.dof_frictionloss.copy()
        self._orig_body_ipos = self.model.body_ipos.copy()
        self._orig_geom_friction = self.model.geom_friction.copy()
        self._orig_geom_priority = self.model.geom_priority.copy()
        self.default_ground_friction = (
            float(self._orig_geom_friction[self.ground_ids[0], 0]) if self.ground_ids else 0.8
        )
        self.effort_limits = np.min(np.abs(self.model.actuator_forcerange[self.act_ids]), axis=-1).astype(np.float32)
        self.joint_limits = self.model.jnt_range[self.joint_ids].astype(np.float32)

        # SSOT topology metadata & servo indices
        self.topology_meta = load_topology_meta(self.bundle.joint_names)
        self.soft_limits = np.array([m["soft_limit_rad"] for m in self.topology_meta], dtype=np.float32)
        self._servo_indices = tuple(m["idx"] for m in self.topology_meta if m["servo"])
        self._dm_indices = tuple(m["idx"] for m in self.topology_meta if not m["servo"])
        self._unmounted_tail_indices = tuple(
            i for i, n in enumerate(self.bundle.joint_names) if n in ("tail_pitch_joint", "tail_yaw_joint")
        )
        self._head_pitch_idx = self.bundle.joint_names.index("head_pitch_joint")
        self._pace_delay_steps = [
            int(self.bundle.actuators.get(n, {}).get("delay_steps", 0)) for n in self.bundle.joint_names
        ]

        # Lazy-loaded ONNX sessions & ObservationBuilder
        self._sessions = {}
        self._obs_builder = ObservationBuilder(self.bundle)

    def _get_session(self, controller: str) -> OnnxPolicySession:
        if controller not in self._sessions:
            cm = self.bundle.controllers[controller]
            self._sessions[controller] = OnnxPolicySession(cm.onnx_path, expected_action_dim=len(self.bundle.joint_names))
        return self._sessions[controller]

    def _restore_baseline_physics(self) -> None:
        m = self.model
        m.actuator_gainprm[:] = self._orig_gainprm
        m.actuator_biasprm[:] = self._orig_biasprm
        m.dof_damping[:] = self._orig_dof_damping
        m.dof_frictionloss[:] = self._orig_dof_frictionloss
        m.body_ipos[:] = self._orig_body_ipos
        m.geom_friction[:] = self._orig_geom_friction
        m.geom_priority[:] = self._orig_geom_priority

    def _apply_physics_overrides(self, cfg: RolloutConfig) -> None:
        self._restore_baseline_physics()
        m = self.model
        # CoM offset applied to base_link center of mass
        dx, dy, dz = (float(cfg.com_offset_m[0]), float(cfg.com_offset_m[1]), float(cfg.com_offset_m[2]))
        if dx != 0.0 or dy != 0.0 or dz != 0.0:
            m.body_ipos[self.root_body_id] = self._orig_body_ipos[self.root_body_id] + np.array([dx, dy, dz])
        # Ground friction
        if cfg.ground_friction is not None and self.ground_ids:
            mu = float(np.clip(cfg.ground_friction, 0.02, 3.0))
            m.geom_friction[self.ground_ids, 0] = mu
            m.geom_priority[self.ground_ids] = 2
        # Joint damping & friction scaling
        if cfg.damping_scale != 1.0:
            m.dof_damping[self.dof_adr] = self._orig_dof_damping[self.dof_adr] * float(max(0.0, cfg.damping_scale))
        if cfg.friction_scale != 1.0:
            m.dof_frictionloss[self.dof_adr] = (
                self._orig_dof_frictionloss[self.dof_adr] * float(max(0.0, cfg.friction_scale))
            )

    def _set_actuator_pd(
        self,
        *,
        kp_vec: np.ndarray,
        kd_vec: np.ndarray,
        dq_des_vec: np.ndarray,
        tau_ff_vec: np.ndarray,
        servo_active_mask: tuple[bool, bool, bool],
        cfg: RolloutConfig,
    ) -> None:
        """Apply exact MIT PD + feedforward for DM20 and active/passive gains for 3 servos."""
        m = self.model
        kp_s = float(max(0.0, cfg.kp_scale))
        kd_s = float(max(0.0, cfg.kd_scale))

        for i in self._dm_indices:
            aid = int(self.act_ids[i])
            if cfg.gain_mode == "bundle_gains":
                kp = float(self._orig_gainprm[aid, 0]) * kp_s
                kd = float(-self._orig_biasprm[aid, 2]) * kd_s
                dq_d = 0.0
                t_ff = 0.0
            else:
                kp = float(max(0.0, kp_vec[i])) * kp_s
                kd = float(max(0.0, kd_vec[i])) * kd_s
                dq_d = float(dq_des_vec[i])
                t_ff = float(tau_ff_vec[i])
            m.actuator_gainprm[aid, 0] = kp
            m.actuator_biasprm[aid, 0] = kd * dq_d + t_ff
            m.actuator_biasprm[aid, 1] = -kp
            m.actuator_biasprm[aid, 2] = -kd

        for k_s, i in enumerate(self._servo_indices):
            aid = int(self.act_ids[i])
            if cfg.servo_mode == "passive":
                is_on = False
            elif cfg.servo_mode == "active":
                is_on = True
            else:
                is_on = bool(servo_active_mask[k_s]) if k_s < len(servo_active_mask) else False
            if is_on:
                kp = float(self._orig_gainprm[aid, 0]) * kp_s
                kd = float(-self._orig_biasprm[aid, 2]) * kd_s
            else:
                kp = 0.0
                kd = 0.0
            m.actuator_gainprm[aid, 0] = kp
            m.actuator_biasprm[aid, 0] = 0.0
            m.actuator_biasprm[aid, 1] = -kp
            m.actuator_biasprm[aid, 2] = -kd

    def _read_sensor(self, name: str) -> np.ndarray:
        adr, dim = self._sensor_adr[name]
        return self.data.sensordata[adr : adr + dim].copy()

    def _sim_robot_state(self, step_index: int, neutral_indices: tuple[int, ...]) -> RobotState:
        d = self.data
        q = d.qpos[self.qpos_adr].astype(np.float32)
        qd = d.qvel[self.dof_adr].astype(np.float32)
        tau = d.actuator_force[self.act_ids].astype(np.float32)
        root_pos = d.qpos[0:3].astype(np.float64)
        root_quat = d.qpos[3:7].astype(np.float64)
        root_lin_w = d.qvel[0:3].astype(np.float64)
        rot = d.xmat[self.root_body_id].reshape(3, 3)
        root_ang_w = rot @ d.qvel[3:6].astype(np.float64)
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
            joint_torque=tau,
            joint_limits=self.joint_limits,
            neutral_joint_indices=neutral_indices,
            step_index=step_index,
            sim_time=float(d.time),
        )

    def _detect_policy_name(self, rec: RealRecording, start_idx: int, end_idx: int, override: str) -> str:
        if override in ("biped", "crawl"):
            return override
        sub_pol = rec.active_policy[start_idx:end_idx]
        valid = [str(p) for p in sub_pol if str(p) in ("biped", "crawl")]
        if valid:
            vals, cnts = np.unique(valid, return_counts=True)
            return str(vals[int(np.argmax(cnts))])
        # Fallback: infer from projected gravity (crawl has pg_x > 0.5)
        pg = projected_gravity(quat_normalize(rec.quat_wxyz[start_idx].astype(np.float64)))
        return "crawl" if float(pg[0]) > 0.5 else "biped"

    def _detect_gain_diffs(self, rec: RealRecording, start_idx: int, end_idx: int) -> list[str]:
        diffs: list[str] = []
        sub_kp = rec.kp[start_idx:end_idx]
        sub_kd = rec.kd[start_idx:end_idx]
        med_kp = np.median(sub_kp, axis=0)
        med_kd = np.median(sub_kd, axis=0)
        for i in self._dm_indices:
            aid = int(self.act_ids[i])
            b_kp = float(self._orig_gainprm[aid, 0])
            b_kd = float(-self._orig_biasprm[aid, 2])
            if med_kp[i] > 0.1 and (abs(med_kp[i] - b_kp) > 0.5 or abs(med_kd[i] - b_kd) > 0.08):
                diffs.append(
                    f"{self.topology_meta[i]['short']}({self.bundle.joint_names[i].replace('_joint','')}): "
                    f"实机 kp={med_kp[i]:.2f}/kd={med_kd[i]:.2f} vs 训练 {b_kp:.2f}/{b_kd:.2f}"
                )
        return diffs

    def run_l0_parity(
        self,
        rec: RealRecording,
        start_idx: int,
        end_idx: int,
        *,
        policy_name: str,
        mask_unmounted_tail: bool = True,
    ) -> L0ParityResult:
        """L0: Feed recorded real observations into offline ONNX and compare vs recorded q_des."""
        cm = self.bundle.controllers[policy_name]
        session = self._get_session(policy_name)
        obs_builder = ObservationBuilder(self.bundle)
        obs_builder.reset()

        decim = int(self.bundle.decimation)
        neutral = self._unmounted_tail_indices if mask_unmounted_tail else ()
        if rec.servo_mode == "hold_zero":
            neutral = self._servo_indices

        indices = list(range(start_idx, end_idx, decim))
        if not indices:
            indices = [start_idx]
        m_cnt = len(indices)
        q_des_real = np.zeros((m_cnt, 23), dtype=np.float32)
        q_des_onnx = np.zeros((m_cnt, 23), dtype=np.float32)
        t_rel = np.zeros(m_cnt, dtype=np.float64)

        safe_scale = np.where(np.abs(cm.action_scale) > 1e-6, cm.action_scale, 1.0)
        prev_idx = max(0, start_idx - decim)
        prev_raw = np.where(
            np.abs(cm.action_scale) > 1e-6,
            (rec.q_des[prev_idx] - cm.default_joint_pos) / safe_scale,
            0.0,
        ).astype(np.float32)

        for step_i, idx in enumerate(indices):
            quat_w = quat_normalize(rec.quat_wxyz[idx].astype(np.float64))
            gyro_b = rec.gyro_b[idx].astype(np.float64)
            acc_b = rec.acc_b[idx].astype(np.float64)
            q_pol = rec.q[idx].astype(np.float32).copy()
            dq_pol = rec.dq[idx].astype(np.float32).copy()
            tau_pol = rec.tau[idx].astype(np.float32).copy()
            if neutral:
                for ni in neutral:
                    q_pol[ni] = cm.default_joint_pos[ni]
                    dq_pol[ni] = 0.0
                    tau_pol[ni] = 0.0
            state = RobotState(
                root_pos_w=np.array([0.0, 0.0, self.bundle.biped_stand_height_m], dtype=np.float64),
                root_quat_w=quat_w,
                root_lin_vel_w=np.zeros(3, dtype=np.float64),
                root_ang_vel_w=quat_apply(quat_w, gyro_b),
                imu_lin_vel_b=np.zeros(3, dtype=np.float64),
                imu_ang_vel_b=gyro_b,
                imu_acc_b=acc_b,
                imu_quat_w=quat_w,
                joint_pos=q_pol,
                joint_vel=dq_pol,
                joint_torque=tau_pol,
                joint_limits=self.joint_limits,
                neutral_joint_indices=neutral,
                step_index=step_i,
                sim_time=float(rec.t_rel[idx] - rec.t_rel[start_idx]),
            )
            obs = obs_builder.build(policy_name, state, rec.cmd_vel[idx], prev_raw)
            raw_act = session(obs)
            q_onnx = cm.default_joint_pos + cm.action_scale * raw_act
            q_onnx = np.clip(q_onnx, self.soft_limits[:, 0], self.soft_limits[:, 1])

            q_des_real[step_i] = rec.q_des[idx]
            q_des_onnx[step_i] = q_onnx
            t_rel[step_i] = float(rec.t_rel[idx] - rec.t_rel[start_idx])

            # Teacher-forced prev_raw from real log so step-wise L0 error does not compound
            prev_raw = np.where(
                np.abs(cm.action_scale) > 1e-6,
                (rec.q_des[idx] - cm.default_joint_pos) / safe_scale,
                0.0,
            ).astype(np.float32)

        err_rad = q_des_onnx - q_des_real
        per_j_deg = np.degrees(np.sqrt(np.mean(err_rad ** 2, axis=0)))
        dm_idx = list(self._dm_indices)
        dm20_rmse = float(np.degrees(np.sqrt(np.mean(err_rad[:, dm_idx] ** 2))))
        overall_rmse = float(np.degrees(np.sqrt(np.mean(err_rad ** 2))))
        worst_i = int(np.argmax(per_j_deg[dm_idx]))
        worst_j = self.bundle.joint_names[dm_idx[worst_i]]
        return L0ParityResult(
            controller=policy_name,
            frame_indices=np.array([i - start_idx for i in indices], dtype=np.int64),
            t_rel=t_rel,
            q_des_real=q_des_real,
            q_des_onnx=q_des_onnx,
            err_rad=err_rad,
            per_joint_rmse_deg=per_j_deg.astype(np.float32),
            overall_rmse_deg=overall_rmse,
            dm20_rmse_deg=dm20_rmse,
            max_abs_err_deg=float(np.degrees(np.max(np.abs(err_rad[:, dm_idx])))),
            worst_joint=worst_j,
        )

    def compute_real_frame_qpos_and_com(self, q_joint: np.ndarray, quat_wxyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Fast single-frame FK grounded placement for lazy 3D real-only playback."""
        q_j = np.asarray(q_joint, dtype=np.float64)
        quat = quat_normalize(np.asarray(quat_wxyz, dtype=np.float64))
        z_k, _ = compute_grounded_z0(
            self.model, self._ghost_data, self._collision_cache, q_j, quat, self.qpos_adr
        )
        self._ghost_data.qpos[0:3] = np.array([0.0, 0.0, z_k], dtype=np.float64)
        self._ghost_data.qpos[3:7] = quat
        self._ghost_data.qpos[self.qpos_adr] = q_j
        mujoco.mj_kinematics(self.model, self._ghost_data)
        mujoco.mj_comPos(self.model, self._ghost_data)
        com = self._ghost_data.subtree_com[self.root_body_id].copy()
        return self._ghost_data.qpos.copy(), com

    def run_real_playback(self, rec: RealRecording, cfg: RolloutConfig) -> RolloutResult:
        """Pure real-robot log playback (no MuJoCo physics rollout; supports full-segment durations)."""
        self.load_bundle_version(cfg.bundle_version)
        sim_dt = float(self.bundle.sim_dt)
        start_idx = max(0, min(rec.num_frames - 2, int(cfg.start_idx)))
        if cfg.end_idx is not None:
            end_idx = max(start_idx + 2, min(rec.num_frames, int(cfg.end_idx)))
        elif cfg.horizon_s <= 0.0:
            end_idx = rec.num_frames
        else:
            n_steps = max(4, int(round(float(cfg.horizon_s) / sim_dt)))
            end_idx = min(rec.num_frames, start_idx + n_steps)

        policy_name = self._detect_policy_name(rec, start_idx, end_idx, cfg.policy_override)
        gain_diffs = self._detect_gain_diffs(rec, start_idx, end_idx)
        warnings: list[str] = []
        if gain_diffs:
            warnings.append(f"实机增益与训练默认存在差异 ({len(gain_diffs)} 轴)")
        _, max_age_val, max_age_j = rec.max_can_age_index(start_idx, end_idx)
        if max_age_val > 25.0:
            warnings.append(f"窗口内存在 CAN 延迟毛刺: {max_age_j} 达 {max_age_val:.1f} ms")
        if np.any(rec.estop[start_idx:end_idx] > 0) or np.any(rec.fsm_state[start_idx:end_idx] == "E_STOP"):
            warnings.append("窗口包含 E_STOP 急停事件")

        q_real = rec.q[start_idx:end_idx].copy()
        dq_real = rec.dq[start_idx:end_idx].copy()
        tau_real = rec.tau[start_idx:end_idx].copy()
        q_des_real = rec.q_des[start_idx:end_idx].copy()
        kp_real = rec.kp[start_idx:end_idx].copy()
        kd_real = rec.kd[start_idx:end_idx].copy()
        quat_real = rec.quat_wxyz[start_idx:end_idx].copy()
        gyro_real = rec.gyro_b[start_idx:end_idx].copy()
        cmd_vel_arr = rec.cmd_vel[start_idx:end_idx].copy()
        data_age = rec.data_age_ms[start_idx:end_idx].copy()
        t_rec = rec.t_rel[start_idx:end_idx].copy()
        t_win = t_rec - t_rec[0]

        # Vectorized projected gravity (R(q)^T * [0, 0, -1]) for instant long-segment loading
        qn = quat_real.astype(np.float64)
        norms = np.linalg.norm(qn, axis=1, keepdims=True)
        qn = qn / np.maximum(norms, 1e-8)
        w, x, y, z = qn[:, 0], qn[:, 1], qn[:, 2], qn[:, 3]
        pg_real = np.stack(
            (
                -2.0 * (x * z - w * y),
                -2.0 * (y * z + w * x),
                -(1.0 - 2.0 * (x * x + y * y)),
            ),
            axis=-1,
        ).astype(np.float32)

        qpos0, com0 = self.compute_real_frame_qpos_and_com(q_real[0], quat_real[0])
        k_len = len(t_win)
        root_pos = np.zeros((k_len, 3), dtype=np.float64)
        root_pos[:, 2] = float(qpos0[2])
        com_arr = np.broadcast_to(com0, (k_len, 3)).copy()

        return RolloutResult(
            config=cfg,
            recording_name=rec.name,
            bundle_version=self.bundle.short_version,
            policy_name=policy_name,
            joint_names=self.bundle.joint_names,
            start_idx=start_idx,
            end_idx=end_idx,
            t_window=t_win,
            t_recording=t_rec,
            init_z0=float(qpos0[2]),
            init_base_vel=np.zeros(3, dtype=np.float64),
            support_contacts=["real_playback"],
            q_real=q_real,
            dq_real=dq_real,
            tau_real=tau_real,
            q_des_real=q_des_real,
            kp_real=kp_real,
            kd_real=kd_real,
            quat_real=quat_real,
            gyro_real=gyro_real,
            proj_grav_real=pg_real,
            cmd_vel=cmd_vel_arr,
            data_age_ms=data_age,
            # In REAL mode, sim fields mirror real (lazy 3D FK avoids precomputing 27k frames)
            q_sim=q_real,
            dq_sim=dq_real,
            tau_sim=tau_real,
            q_des_sim=q_des_real,
            root_pos_sim=root_pos,
            quat_sim=quat_real,
            gyro_sim=gyro_real,
            proj_grav_sim=pg_real,
            com_sim=com_arr,
            sim_qpos=np.empty((0, self.model.nq), dtype=np.float64),
            ghost_qpos=None,
            ghost_com=None,
            l0_parity=None,
            gain_diffs=gain_diffs,
            warnings=warnings,
        )

    def run_rollout(self, rec: RealRecording, cfg: RolloutConfig) -> RolloutResult:
        """Execute a short-horizon rollout (REAL playback, L1 open-loop, L2 closed-loop, or L0+L1)."""
        if cfg.mode.upper() == "REAL":
            return self.run_real_playback(rec, cfg)
        self.load_bundle_version(cfg.bundle_version)
        self._apply_physics_overrides(cfg)

        sim_dt = float(self.bundle.sim_dt)
        decim = int(self.bundle.decimation)
        start_idx = max(0, min(rec.num_frames - 2, int(cfg.start_idx)))
        n_steps = max(4, int(round(float(cfg.horizon_s) / sim_dt)))
        end_idx = min(rec.num_frames, start_idx + n_steps)
        k_len = end_idx - start_idx
        if k_len < 2:
            raise ValueError(f"Window too short at start_idx={start_idx} (num_frames={rec.num_frames})")

        policy_name = self._detect_policy_name(rec, start_idx, end_idx, cfg.policy_override)
        gain_diffs = self._detect_gain_diffs(rec, start_idx, end_idx)
        warnings: list[str] = []
        if gain_diffs:
            warnings.append(f"实机增益与训练默认存在差异 ({len(gain_diffs)} 轴)")
        max_age_i, max_age_val, max_age_j = rec.max_can_age_index(start_idx, end_idx)
        if max_age_val > 25.0:
            warnings.append(f"窗口内存在 CAN 延迟毛刺: {max_age_j} 达 {max_age_val:.1f} ms")
        if np.any(rec.estop[start_idx:end_idx] > 0) or np.any(rec.fsm_state[start_idx:end_idx] == "E_STOP"):
            warnings.append("窗口包含 E_STOP 急停事件")

        # 1. Initialize MuJoCo to real state at start_idx
        mujoco.mj_resetData(self.model, self.data)
        q0 = rec.q[start_idx].astype(np.float64)
        dq0 = rec.dq[start_idx].astype(np.float64)
        quat0 = quat_normalize(rec.quat_wxyz[start_idx].astype(np.float64))
        gyro0 = rec.gyro_b[start_idx].astype(np.float64)

        z0, _ = compute_grounded_z0(
            self.model, self.data, self._collision_cache, q0, quat0, self.qpos_adr
        )
        v0, support_contacts = estimate_initial_base_vel(
            self.model,
            self.data,
            self._collision_cache,
            q0,
            dq0,
            quat0,
            gyro0,
            self.qpos_adr,
            self.dof_adr,
            z0,
            mode=cfg.vel_init_mode,
        )

        self.data.qpos[0:3] = np.array([0.0, 0.0, z0], dtype=np.float64)
        self.data.qpos[3:7] = quat0
        self.data.qpos[self.qpos_adr] = q0
        self.data.qvel[:] = 0.0
        self.data.qvel[0:3] = v0
        self.data.qvel[3:6] = gyro0
        self.data.qvel[self.dof_adr] = dq0
        self.data.ctrl[self.act_ids] = rec.q_des[start_idx].astype(np.float64)
        mujoco.mj_forward(self.model, self.data)

        # Delay buffers per joint (PACE delay + user extra delay)
        delay_steps = [
            max(0, d + int(cfg.extra_delay_steps)) for d in self._pace_delay_steps
        ]
        delay_bufs: list[deque[float]] = [deque(maxlen=d + 1) for d in delay_steps]
        for i, buf in enumerate(delay_bufs):
            init_cmd = float(rec.q_des[start_idx, i])
            for _ in range(buf.maxlen or 1):
                buf.append(init_cmd)

        hp_aid = int(self.act_ids[self._head_pitch_idx])
        head_backlash = HeadPitchBacklash(
            enabled=cfg.head_backlash,
            gap_deg=cfg.head_backlash_deg,
            physics_dt=sim_dt,
            stiffness=float(self._orig_gainprm[hp_aid, 0]),
            damping=float(-self._orig_biasprm[hp_aid, 2]),
            effort_limit=float(self.effort_limits[self._head_pitch_idx]),
        )
        head_backlash.motor_pos = float(q0[self._head_pitch_idx])
        head_backlash.motor_vel = float(dq0[self._head_pitch_idx])

        # Prepare L2 closed-loop policy state if needed
        is_l2 = cfg.mode.upper() == "L2"
        session: OnnxPolicySession | None = None
        cm = self.bundle.controllers[policy_name]
        obs_builder: ObservationBuilder | None = None
        neutral_indices = self._unmounted_tail_indices if cfg.mask_unmounted_tail else ()
        if rec.servo_mode == "hold_zero":
            neutral_indices = self._servo_indices
        prev_raw_act = np.zeros(23, dtype=np.float32)
        cur_target_q = rec.q_des[start_idx].astype(np.float32).copy()
        if is_l2:
            session = self._get_session(policy_name)
            obs_builder = ObservationBuilder(self.bundle)
            obs_builder.reset()
            safe_scale = np.where(np.abs(cm.action_scale) > 1e-6, cm.action_scale, 1.0)
            prev_raw_act = np.where(
                np.abs(cm.action_scale) > 1e-6,
                (rec.q_des[start_idx] - cm.default_joint_pos) / safe_scale,
                0.0,
            ).astype(np.float32)

        # Allocate output buffers
        q_sim = np.zeros((k_len, 23), dtype=np.float32)
        dq_sim = np.zeros((k_len, 23), dtype=np.float32)
        tau_sim = np.zeros((k_len, 23), dtype=np.float32)
        q_des_sim = np.zeros((k_len, 23), dtype=np.float32)
        root_pos_sim = np.zeros((k_len, 3), dtype=np.float64)
        quat_sim = np.zeros((k_len, 4), dtype=np.float32)
        gyro_sim = np.zeros((k_len, 3), dtype=np.float32)
        proj_grav_sim = np.zeros((k_len, 3), dtype=np.float32)
        com_sim = np.zeros((k_len, 3), dtype=np.float64)
        sim_qpos = np.zeros((k_len, self.model.nq), dtype=np.float64)

        cmd_vel_arr = rec.cmd_vel[start_idx:end_idx].copy()
        if cfg.cmd_vel_override is not None:
            cmd_vel_arr[:] = np.asarray(cfg.cmd_vel_override, dtype=np.float32)

        # Frame 0 snapshot (before stepping)
        def _record_step(k: int, q_des_k: np.ndarray) -> None:
            d = self.data
            q_sim[k] = d.qpos[self.qpos_adr].astype(np.float32)
            dq_sim[k] = d.qvel[self.dof_adr].astype(np.float32)
            tau_sim[k] = d.actuator_force[self.act_ids].astype(np.float32)
            q_des_sim[k] = q_des_k
            root_pos_sim[k] = d.qpos[0:3].copy()
            q_w = quat_normalize(self._read_sensor("imu_quat").astype(np.float64))
            quat_sim[k] = q_w.astype(np.float32)
            gyro_sim[k] = self._read_sensor("imu_ang_vel").astype(np.float32)
            proj_grav_sim[k] = projected_gravity(q_w).astype(np.float32)
            mujoco.mj_comPos(self.model, d)
            com_sim[k] = d.subtree_com[self.root_body_id].copy()
            sim_qpos[k] = d.qpos.copy()

        _record_step(0, cur_target_q)

        # Main 200 Hz simulation loop
        policy_step = 0
        for k in range(1, k_len):
            rec_i = start_idx + k - 1
            if is_l2:
                if (k - 1) % decim == 0:
                    st = self._sim_robot_state(policy_step, neutral_indices)
                    obs = obs_builder.build(policy_name, st, cmd_vel_arr[k - 1], prev_raw_act)
                    raw_act = session(obs)
                    prev_raw_act = raw_act.copy()
                    cur_target_q = np.clip(
                        cm.default_joint_pos + cm.action_scale * raw_act,
                        self.soft_limits[:, 0],
                        self.soft_limits[:, 1],
                    ).astype(np.float32)
                    policy_step += 1
                target_k = cur_target_q
                kp_vec = rec.kp[rec_i]
                kd_vec = rec.kd[rec_i]
                dq_des_vec = np.zeros(23, dtype=np.float32)
                tau_ff_vec = np.zeros(23, dtype=np.float32)
            else:
                if cfg.inject_real_data_age:
                    target_k = np.empty(23, dtype=np.float32)
                    for j in range(23):
                        age = rec.data_age_ms[rec_i, j]
                        shift = int(round(age / (sim_dt * 1000.0))) if np.isfinite(age) else 0
                        shift = max(0, min(shift, 40))
                        src_i = max(0, rec_i - shift)
                        target_k[j] = rec.q_des[src_i, j]
                else:
                    target_k = rec.q_des[rec_i]
                kp_vec = rec.kp[rec_i]
                kd_vec = rec.kd[rec_i]
                dq_des_vec = rec.dq_des[rec_i]
                tau_ff_vec = rec.tau_ff[rec_i]

            servo_mask = tuple(bool(rec.servo_torque[rec_i, s]) and not bool(rec.servo_passive[rec_i]) for s in range(3))
            self._set_actuator_pd(
                kp_vec=kp_vec,
                kd_vec=kd_vec,
                dq_des_vec=dq_des_vec,
                tau_ff_vec=tau_ff_vec,
                servo_active_mask=servo_mask,  # type: ignore[arg-type]
                cfg=cfg,
            )

            # Push through per-joint delay buffer & head pitch backlash
            cmd_ctrl = np.empty(23, dtype=np.float64)
            q_now = self.data.qpos[self.qpos_adr]
            qd_now = self.data.qvel[self.dof_adr]
            hp_kp_now = float(self.model.actuator_gainprm[hp_aid, 0])
            hp_kd_now = float(-self.model.actuator_biasprm[hp_aid, 2])
            for j in range(23):
                buf = delay_bufs[j]
                buf.append(float(target_k[j]))
                val = buf[0]
                if j == self._head_pitch_idx and cfg.head_backlash and hp_kp_now > 1e-3:
                    head_backlash.stiffness = hp_kp_now
                    head_backlash.damping = hp_kd_now
                    val = head_backlash.apply(val, float(q_now[j]), float(qd_now[j]))
                cmd_ctrl[j] = val

            self.data.ctrl[self.act_ids] = cmd_ctrl
            mujoco.mj_step(self.model, self.data)
            _record_step(k, target_k)

        # Real slice & projected gravity
        q_real = rec.q[start_idx:end_idx].copy()
        dq_real = rec.dq[start_idx:end_idx].copy()
        tau_real = rec.tau[start_idx:end_idx].copy()
        q_des_real = rec.q_des[start_idx:end_idx].copy()
        kp_real = rec.kp[start_idx:end_idx].copy()
        kd_real = rec.kd[start_idx:end_idx].copy()
        quat_real = rec.quat_wxyz[start_idx:end_idx].copy()
        gyro_real = rec.gyro_b[start_idx:end_idx].copy()
        data_age = rec.data_age_ms[start_idx:end_idx].copy()
        t_rec = rec.t_rel[start_idx:end_idx].copy()
        t_win = t_rec - t_rec[0]

        proj_grav_real = np.zeros((k_len, 3), dtype=np.float32)
        for k in range(k_len):
            proj_grav_real[k] = projected_gravity(quat_normalize(quat_real[k].astype(np.float64))).astype(np.float32)

        # Build pure-kinematic Real Ghost for 3D visualization
        ghost_qpos: np.ndarray | None = None
        ghost_com: np.ndarray | None = None
        if cfg.compute_ghost:
            ghost_qpos, ghost_com = build_real_ghost_qpos(
                self.model,
                self._ghost_data,
                self._collision_cache,
                self.qpos_adr,
                q_real,
                quat_real,
                root_pos_sim[:, :2],
            )

        # Optional L0 parity check (always run for L0+L1, or when RL frames exist)
        l0_res: L0ParityResult | None = None
        if cfg.mode.upper() in ("L0+L1", "L0", "L1"):
            try:
                l0_res = self.run_l0_parity(
                    rec,
                    start_idx,
                    end_idx,
                    policy_name=policy_name,
                    mask_unmounted_tail=cfg.mask_unmounted_tail,
                )
            except Exception as exc:
                warnings.append(f"L0 策略核对跳过: {exc}")

        return RolloutResult(
            config=cfg,
            recording_name=rec.name,
            bundle_version=self.bundle.short_version,
            policy_name=policy_name,
            joint_names=self.bundle.joint_names,
            start_idx=start_idx,
            end_idx=end_idx,
            t_window=t_win,
            t_recording=t_rec,
            init_z0=z0,
            init_base_vel=v0,
            support_contacts=support_contacts,
            q_real=q_real,
            dq_real=dq_real,
            tau_real=tau_real,
            q_des_real=q_des_real,
            kp_real=kp_real,
            kd_real=kd_real,
            quat_real=quat_real,
            gyro_real=gyro_real,
            proj_grav_real=proj_grav_real,
            cmd_vel=cmd_vel_arr,
            data_age_ms=data_age,
            q_sim=q_sim,
            dq_sim=dq_sim,
            tau_sim=tau_sim,
            q_des_sim=q_des_sim,
            root_pos_sim=root_pos_sim,
            quat_sim=quat_sim,
            gyro_sim=gyro_sim,
            proj_grav_sim=proj_grav_sim,
            com_sim=com_sim,
            sim_qpos=sim_qpos,
            ghost_qpos=ghost_qpos,
            ghost_com=ghost_com,
            l0_parity=l0_res,
            gain_diffs=gain_diffs,
            warnings=warnings,
        )
