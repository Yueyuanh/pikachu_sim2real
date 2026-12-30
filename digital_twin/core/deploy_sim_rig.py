"""Real-hardware-equivalent MuJoCo simulation rig for Stage 05 L0 Deploy verification.

Exposes the exact same physical I/O contract as the real Pikachu V038 robot:
  - Input : 20 Damiao MIT commands `(kp, kd, q_des, dq_des, tau_ff)` + 3 DSPower servo targets
            (with `readonly | hold_zero | full` modes and `torque_scale` limiting)
  - Output: 20 DM motor telemetry (`q, dq, tau, t_mos, t_rotor, err, online`)
            + 3 DSPower servo telemetry (`q, dq, raw_ticks, voltage, temp, status, torque_enabled, online`)
            + HI13-equivalent IMU telemetry (`quat_wxyz, gyro_rad_s, acc_m_s2, online`)

Reuses Stage 03 `v038_pace_v3/scene.xml` directly along with `HeadPitchBacklash` and
`policy_core.bundle.load_bundle` from `04-sim2sim-onnx` (zero `mjlab`/`torch` dependency).
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import threading
import time
import xml.etree.ElementTree as ET
from typing import Any, Mapping, Sequence

import mujoco
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM2SIM_DIR = REPO_ROOT / "04-sim2sim-onnx"
if str(SIM2SIM_DIR) not in sys.path:
    sys.path.insert(0, str(SIM2SIM_DIR))

from mujoco_harness.sim_env import HeadPitchBacklash  # noqa: E402
from policy_core.bundle import DEFAULT_BUNDLE_DIR, BundleMeta, load_bundle  # noqa: E402

TOPOLOGY_PATH = REPO_ROOT / "configs" / "robot_topology.yaml"
NOMINAL_ACTUATORS_PATH = REPO_ROOT / "configs" / "actuators" / "nominal_actuators.yaml"


class DeploySimRig:
    """Thread-safe standalone MuJoCo rig speaking real-robot MIT / Servo / IMU protocol."""

    def __init__(
        self,
        bundle_dir: str | Path = DEFAULT_BUNDLE_DIR,
        *,
        start_posture: str = "biped",
        head_backlash: bool = True,
        head_backlash_deg: float = 1.0,
    ) -> None:
        self._lock = threading.RLock()
        self.bundle: BundleMeta = load_bundle(bundle_dir)
        # One inactive support per scene. Only L3 suspends the torso.
        scene = self.bundle.scene_xml
        root = ET.parse(scene).getroot()
        compiler = root.find("compiler")
        compiler.set("meshdir", str(scene.parent / compiler.get("meshdir", ".")))
        # Remove physical tail link geometry & mass (tail is not mounted) while keeping
        # tail_pitch_joint / tail_yaw_joint as locked 0-rad policy stubs for 23-DoF compatibility.
        for body_el in root.iter("body"):
            if body_el.attrib.get("name", "").startswith("tail_"):
                for geom_el in list(body_el.findall("geom")):
                    body_el.remove(geom_el)
                iner_el = body_el.find("inertial")
                if iner_el is not None:
                    iner_el.set("pos", "0 0 0")
                    iner_el.set("quat", "1 0 0 0")
                    iner_el.set("mass", "1e-05")
                    iner_el.set("diaginertia", "1e-08 1e-08 1e-08")
        equality = root.find("equality")
        if equality is None:
            equality = ET.SubElement(root, "equality")
        existing_eq_joints = {el.attrib.get("joint1") for el in equality.findall("joint")}
        for tail_j in ("tail_pitch_joint", "tail_yaw_joint"):
            if tail_j not in existing_eq_joints:
                ET.SubElement(
                    equality,
                    "joint",
                    name=f"{tail_j}_locked",
                    joint1=tail_j,
                    polycoef="0 0 0 0 0",
                )
        self._supports = {}
        for key in ("biped", "crawl", "prone"):
            if key not in self.bundle.init_states:
                continue
            init = self.bundle.init_states[key]
            pose = [*init["pos"], *init["rot_wxyz"]]
            pose[2] += 0.15
            self._supports[key] = pose
            ET.SubElement(equality, "weld", name=f"support_{key}", body1="world", body2="base_link",
                          relpose=" ".join(map(str, pose)), active="false",
                          solref="0.002 1.0", solimp="0.99 0.999 0.001")
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        self.data = mujoco.MjData(self.model)
        self.sim_dt = float(self.bundle.sim_dt)
        self.decimation = int(self.bundle.decimation)
        self.model.opt.timestep = self.sim_dt

        topo = yaml.safe_load(TOPOLOGY_PATH.read_text(encoding="utf-8"))
        nominal = yaml.safe_load(NOMINAL_ACTUATORS_PATH.read_text(encoding="utf-8"))
        self.counts_per_turn = float(
            nominal["actuators"]["DSPOWER_SERVO"]["nominal_counts_per_turn"]
        )
        self._topo_by_mjcf = {j["mjcf_name"]: j for j in topo["joints"]}
        self._topo_by_name = {j["name"]: j for j in topo["joints"]}
        self.joint_names = tuple(self.bundle.joint_names)
        self.short_names = tuple(self._topo_by_mjcf[n]["name"] for n in self.joint_names)
        self.name_to_idx = {self.short_names[i]: i for i in range(len(self.joint_names))}
        self.mjcf_to_idx = {self.joint_names[i]: i for i in range(len(self.joint_names))}

        self.dm_indices = [
            i for i, n in enumerate(self.joint_names)
            if self._topo_by_mjcf[n]["actuator"] != "DSPOWER_SERVO"
        ]
        self.servo_indices = [
            i for i, n in enumerate(self.joint_names)
            if self._topo_by_mjcf[n]["actuator"] == "DSPOWER_SERVO"
        ]
        self.servo_id_by_idx = {
            i: int(self._topo_by_mjcf[self.joint_names[i]]["servo_id"])
            for i in self.servo_indices
        }

        self.joint_ids = np.array(
            [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in self.joint_names],
            dtype=np.int64,
        )
        self.qpos_adr = np.array([int(self.model.jnt_qposadr[j]) for j in self.joint_ids], dtype=np.int64)
        self.dof_adr = np.array([int(self.model.jnt_dofadr[j]) for j in self.joint_ids], dtype=np.int64)
        self.act_ids = np.array(
            [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in self.joint_names],
            dtype=np.int64,
        )
        if (self.joint_ids < 0).any() or (self.act_ids < 0).any():
            raise RuntimeError("Missing expected joint or actuator in scene.xml")

        self.orig_gainprm = self.model.actuator_gainprm.copy()
        self.orig_biasprm = self.model.actuator_biasprm.copy()
        self.orig_forcerange = self.model.actuator_forcerange.copy()
        self.effort_limits = np.min(np.abs(self.orig_forcerange[self.act_ids]), axis=-1).astype(np.float64)
        self.root_body_id = max(1, mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"))

        self._sensor_adr: dict[str, tuple[int, int]] = {}
        for sname in ("imu_lin_vel", "imu_ang_vel", "imu_acc", "imu_quat"):
            sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, sname)
            if sid < 0:
                raise RuntimeError(f"Missing sensor {sname!r} in scene.xml")
            self._sensor_adr[sname] = (int(self.model.sensor_adr[sid]), int(self.model.sensor_dim[sid]))

        self._head_pitch_idx = self.mjcf_to_idx["head_pitch_joint"]
        hp_act_id = int(self.act_ids[self._head_pitch_idx])
        self.head_backlash = HeadPitchBacklash(
            enabled=head_backlash,
            gap_deg=head_backlash_deg,
            physics_dt=self.sim_dt,
            stiffness=float(self.orig_gainprm[hp_act_id, 0]),
            damping=float(-self.orig_biasprm[hp_act_id, 2]),
            effort_limit=float(self.effort_limits[self._head_pitch_idx]),
        )

        self.enabled_motors: set[str] = set()
        self.servo_torque_enabled: dict[int, bool] = {sid: False for sid in self.servo_id_by_idx.values()}
        self.servo_mode: str = "readonly"
        self.last_dm_commands: dict[str, tuple[float, float, float, float, float]] = {}
        self.last_servo_targets: dict[str, float] = {self.short_names[i]: 0.0 for i in self.servo_indices}
        self.last_torque_scale: float = 1.0
        self.last_q_target = np.zeros(len(self.joint_names), dtype=np.float64)
        self.step_count = 0
        self.start_posture = start_posture
        self.reset(start_posture)

    def _resolve_short_name(self, name: str) -> str | None:
        if name in self.name_to_idx:
            return name
        if name in self.mjcf_to_idx:
            return self.short_names[self.mjcf_to_idx[name]]
        return None

    def reset(self, posture: str = "biped") -> dict[str, Any]:
        with self._lock:
            suspended = posture.endswith("_suspended")
            base_posture = posture.removesuffix("_suspended")
            if base_posture == "prone" and "prone" in self.bundle.init_states:
                key = "prone"
            elif base_posture in ("quad", "crawl", "crawl_clamped"):
                key = "crawl"
            else:
                key = "biped"
            init = self.bundle.init_states[key]
            mujoco.mj_resetData(self.model, self.data)
            self.model.actuator_gainprm[:] = self.orig_gainprm
            self.model.actuator_biasprm[:] = self.orig_biasprm
            self.model.actuator_forcerange[:] = self.orig_forcerange
            self.data.qpos[0:3] = np.asarray(init["pos"], dtype=np.float64)
            self.data.qpos[3:7] = np.asarray(init["rot_wxyz"], dtype=np.float64)
            if suspended:
                self.data.qpos[:7] = self._supports[key]
                self.data.eq_active[self.model.equality(f"support_{key}").id] = 1
            q_init = self.bundle.init_joint_pos_vec(key).astype(np.float64)
            if key == "prone":
                if "left_arm_pitch_joint" in self.mjcf_to_idx:
                    q_init[self.mjcf_to_idx["left_arm_pitch_joint"]] = math.pi / 2.0
                if "right_arm_pitch_joint" in self.mjcf_to_idx:
                    q_init[self.mjcf_to_idx["right_arm_pitch_joint"]] = -math.pi / 2.0
            for tail_j in ("tail_pitch_joint", "tail_yaw_joint"):
                if tail_j in self.mjcf_to_idx:
                    q_init[self.mjcf_to_idx[tail_j]] = 0.0
            self.data.qpos[self.qpos_adr] = q_init
            self.data.qvel[:] = 0.0
            self.data.ctrl[self.act_ids] = 0.0
            self.head_backlash.reset()
            self.enabled_motors.clear()
            for sid in self.servo_torque_enabled:
                self.servo_torque_enabled[sid] = False
            self.last_dm_commands.clear()
            self.last_servo_targets = {self.short_names[i]: 0.0 for i in self.servo_indices}
            self.last_q_target = q_init.copy()
            self.step_count = 0
            self.start_posture = key
            # Zero actuators while disabled on fresh reset
            for aid in self.act_ids:
                self.model.actuator_gainprm[aid, 0] = 0.0
                self.model.actuator_biasprm[aid, :] = 0.0
            mujoco.mj_forward(self.model, self.data)
            return self.get_hardware_state()

    def enable_motors(self, joint_names: Sequence[str] | None = None) -> list[str]:
        with self._lock:
            if joint_names is None:
                targets = [self.short_names[i] for i in self.dm_indices]
            else:
                targets = []
                for raw in joint_names:
                    sn = self._resolve_short_name(str(raw))
                    if sn is not None and self.name_to_idx[sn] in self.dm_indices:
                        targets.append(sn)
            self.enabled_motors.update(targets)
            return sorted(self.enabled_motors)

    def disable_all(self, repeats: int = 3) -> dict[str, Any]:
        del repeats
        with self._lock:
            self.enabled_motors.clear()
            for sid in self.servo_torque_enabled:
                self.servo_torque_enabled[sid] = False
            self.last_dm_commands.clear()
            for aid in self.act_ids:
                self.model.actuator_gainprm[aid, 0] = 0.0
                self.model.actuator_biasprm[aid, :] = 0.0
                self.data.ctrl[aid] = 0.0
            return self.get_hardware_state()

    def set_servo_mode(self, mode: str) -> str:
        with self._lock:
            if mode not in ("readonly", "hold_zero", "full"):
                raise ValueError(f"Unsupported servo_mode: {mode!r}")
            self.servo_mode = mode
            if mode == "readonly":
                for sid in self.servo_torque_enabled:
                    self.servo_torque_enabled[sid] = False
            elif mode == "hold_zero":
                for sid in self.servo_torque_enabled:
                    self.servo_torque_enabled[sid] = False
            return self.servo_mode

    def set_servo_torque(self, servo_ids: Sequence[int] | None, enabled: bool) -> dict[int, bool]:
        with self._lock:
            targets = list(self.servo_torque_enabled.keys()) if servo_ids is None else [int(s) for s in servo_ids]
            for sid in targets:
                if sid in self.servo_torque_enabled:
                    self.servo_torque_enabled[sid] = bool(enabled)
            return dict(self.servo_torque_enabled)

    def step_mit(
        self,
        dm_commands: Mapping[str, Sequence[float]] | None = None,
        servo_targets: Mapping[str, float] | None = None,
        *,
        substeps: int = 1,
        servo_mode: str | None = None,
        torque_scale: float = 1.0,
    ) -> dict[str, Any]:
        """Advance MuJoCo using exact MIT parameters (kp, kd, q_des, dq_des, tau_ff) + servo targets."""
        with self._lock:
            if servo_mode is not None:
                self.set_servo_mode(servo_mode)
            t_scale = float(np.clip(torque_scale, 0.1, 1.0))
            self.last_torque_scale = t_scale

            if dm_commands:
                for raw_name, cmd in dm_commands.items():
                    sn = self._resolve_short_name(str(raw_name))
                    if sn is None or len(cmd) != 5:
                        continue
                    self.last_dm_commands[sn] = (
                        float(cmd[0]),
                        float(cmd[1]),
                        float(cmd[2]),
                        float(cmd[3]),
                        float(cmd[4]),
                    )
                    self.last_q_target[self.name_to_idx[sn]] = float(cmd[2])

            if servo_targets:
                for raw_name, q_val in servo_targets.items():
                    sn = self._resolve_short_name(str(raw_name))
                    if sn is None:
                        continue
                    self.last_servo_targets[sn] = float(q_val)
                    self.last_q_target[self.name_to_idx[sn]] = float(q_val)

            n_sub = max(1, min(20, int(substeps)))
            for _ in range(n_sub):
                q_now = self.data.qpos[self.qpos_adr]
                qd_now = self.data.qvel[self.dof_adr]

                # 20 Damiao motors (MIT control law: tau = kp*(q_des-q) + kd*(dq_des-qd) + tau_ff)
                for idx in self.dm_indices:
                    sn = self.short_names[idx]
                    aid = int(self.act_ids[idx])
                    lim = float(self.effort_limits[idx]) * t_scale
                    self.model.actuator_forcerange[aid, 0] = -lim
                    self.model.actuator_forcerange[aid, 1] = lim
                    if sn not in self.enabled_motors:
                        self.model.actuator_gainprm[aid, 0] = 0.0
                        self.model.actuator_biasprm[aid, :] = 0.0
                        self.data.ctrl[aid] = 0.0
                        continue
                    kp, kd, q_des, dq_des, tau_ff = self.last_dm_commands.get(
                        sn, (0.0, 0.0, float(q_now[idx]), 0.0, 0.0)
                    )
                    if kp == 0.0 and kd == 0.0 and tau_ff == 0.0:
                        self.model.actuator_gainprm[aid, 0] = 0.0
                        self.model.actuator_biasprm[aid, :] = 0.0
                        self.data.ctrl[aid] = 0.0
                    elif kp == 0.0 and kd > 0.0:
                        self.model.actuator_gainprm[aid, 0] = 0.0
                        self.model.actuator_biasprm[aid, 0] = kd * dq_des + tau_ff
                        self.model.actuator_biasprm[aid, 1] = 0.0
                        self.model.actuator_biasprm[aid, 2] = -kd
                        self.data.ctrl[aid] = 0.0
                    else:
                        q_cmd = q_des
                        if idx == self._head_pitch_idx:
                            q_cmd = self.head_backlash.apply(q_cmd, float(q_now[idx]), float(qd_now[idx]))
                        self.model.actuator_gainprm[aid, 0] = kp
                        self.model.actuator_biasprm[aid, 0] = kd * dq_des + tau_ff
                        self.model.actuator_biasprm[aid, 1] = -kp
                        self.model.actuator_biasprm[aid, 2] = -kd
                        self.data.ctrl[aid] = q_cmd

                # 3 DSPower servos (position ring or passive; tail_pitch/tail_yaw are unmounted stubs pinned at 0)
                for idx in self.servo_indices:
                    sn = self.short_names[idx]
                    sid = self.servo_id_by_idx[idx]
                    aid = int(self.act_ids[idx])
                    lim = float(self.effort_limits[idx])
                    self.model.actuator_forcerange[aid, 0] = -lim
                    self.model.actuator_forcerange[aid, 1] = lim
                    if sn in ("tail_pitch", "tail_yaw"):
                        self.model.actuator_gainprm[aid, 0] = 0.0
                        self.model.actuator_biasprm[aid, :] = 0.0
                        self.data.ctrl[aid] = 0.0
                        self.data.qpos[self.qpos_adr[idx]] = 0.0
                        self.data.qvel[self.dof_adr[idx]] = 0.0
                        continue
                    if self.servo_mode == "full" and self.servo_torque_enabled.get(sid, False):
                        kp_s = float(self.orig_gainprm[aid, 0])
                        kd_s = float(-self.orig_biasprm[aid, 2])
                        self.model.actuator_gainprm[aid, 0] = kp_s
                        self.model.actuator_biasprm[aid, 0] = 0.0
                        self.model.actuator_biasprm[aid, 1] = -kp_s
                        self.model.actuator_biasprm[aid, 2] = -kd_s
                        self.data.ctrl[aid] = float(self.last_servo_targets.get(sn, 0.0))
                    elif self.servo_mode == "hold_zero":
                        # Torque off on physical servo; keep virtual joint softly parked at 0 for clean biped sim
                        kp_s = float(self.orig_gainprm[aid, 0])
                        kd_s = float(-self.orig_biasprm[aid, 2])
                        self.model.actuator_gainprm[aid, 0] = kp_s
                        self.model.actuator_biasprm[aid, 0] = 0.0
                        self.model.actuator_biasprm[aid, 1] = -kp_s
                        self.model.actuator_biasprm[aid, 2] = -kd_s
                        self.data.ctrl[aid] = 0.0
                    else:
                        # readonly: passive / torque off
                        self.model.actuator_gainprm[aid, 0] = 0.0
                        self.model.actuator_biasprm[aid, :] = 0.0
                        self.data.ctrl[aid] = 0.0

                mujoco.mj_step(self.model, self.data)
                for tail_j in ("tail_pitch_joint", "tail_yaw_joint"):
                    tidx = self.mjcf_to_idx.get(tail_j)
                    if tidx is not None:
                        self.data.qpos[self.qpos_adr[tidx]] = 0.0
                        self.data.qvel[self.dof_adr[tidx]] = 0.0
            self.step_count += 1
            return self.get_hardware_state()

    def _read_sensor(self, name: str) -> np.ndarray:
        adr, dim = self._sensor_adr[name]
        return self.data.sensordata[adr : adr + dim].copy()

    def get_hardware_state(self) -> dict[str, Any]:
        with self._lock:
            now = time.monotonic()
            q = self.data.qpos[self.qpos_adr].astype(np.float64)
            qd = self.data.qvel[self.dof_adr].astype(np.float64)
            tau = self.data.actuator_force[self.act_ids].astype(np.float64)

            dm_motors: dict[str, dict[str, Any]] = {}
            for idx in self.dm_indices:
                sn = self.short_names[idx]
                dm_motors[sn] = {
                    "q": float(q[idx]),
                    "dq": float(qd[idx]),
                    "tau": float(tau[idx]),
                    "t_mos": 28.0 + min(12.0, abs(float(tau[idx])) * 0.8),
                    "t_rotor": 31.0 + min(15.0, abs(float(tau[idx])) * 1.1),
                    "err": 1 if sn in self.enabled_motors else 0,
                    "online": True,
                    "enabled": sn in self.enabled_motors,
                }

            servos: dict[str, dict[str, Any]] = {}
            for idx in self.servo_indices:
                sn = self.short_names[idx]
                sid = self.servo_id_by_idx[idx]
                direction = int(self._topo_by_name[sn]["direction"])
                q_rad = float(q[idx])
                ticks = int(round(2048.0 + direction * (math.degrees(q_rad) / 360.0) * self.counts_per_turn))
                ticks = max(0, min(4095, ticks))
                servos[sn] = {
                    "id": sid,
                    "q": q_rad,
                    "dq": float(qd[idx]),
                    "raw_ticks": ticks,
                    "voltage": 11.9,
                    "temp": 29.0,
                    "status": 0,
                    "torque_enabled": bool(
                        self.servo_torque_enabled.get(sid, False)
                    ),
                    "online": True,
                }

            imu_quat = self._read_sensor("imu_quat")
            imu_gyro = self._read_sensor("imu_ang_vel")
            imu_acc = self._read_sensor("imu_acc")
            if self.step_count == 0 and not self.enabled_motors:
                # Frozen reset pose is supported, while mj_forward reports free fall.
                rotation = np.empty(9)
                mujoco.mju_quat2Mat(rotation, imu_quat)
                imu_acc = rotation.reshape(3, 3).T @ -self.model.opt.gravity

            return {
                "timestamp_s": now,
                "sim_time_s": float(self.data.time),
                "step_count": int(self.step_count),
                "contacts_count": int(self.data.ncon),
                "base_pos_w": [float(v) for v in self.data.qpos[0:3]],
                "base_quat_w": [float(v) for v in self.data.qpos[3:7]],
                "servo_mode": self.servo_mode,
                "torque_scale": self.last_torque_scale,
                "dm_motors": dm_motors,
                "servos": servos,
                "imu": {
                    "quat_wxyz": [float(v) for v in imu_quat],
                    "gyro_rad_s": [float(v) for v in imu_gyro],
                    "acc_m_s2": [float(v) for v in imu_acc],
                    "online": True,
                    "rate_hz": 200.0,
                },
            }

    def read_registers(self, joint_name: str) -> dict[str, Any]:
        sn = self._resolve_short_name(joint_name)
        if sn is None:
            raise ValueError(f"Unknown joint: {joint_name}")
        j = self._topo_by_name[sn]
        act = j["actuator"]
        nominal = yaml.safe_load(NOMINAL_ACTUATORS_PATH.read_text(encoding="utf-8"))
        if act == "DSPOWER_SERVO":
            return {"CTRL_MODE": 0, "SERVOID": j.get("servo_id")}
        lim = nominal["actuators"][act]["mit_limits"]
        return {
            "CTRL_MODE": 1,
            "PMAX": float(lim["p_max"]),
            "VMAX": float(lim["v_max"]),
            "TMAX": float(lim["t_max"]),
            "TIMEOUT": 500,
        }
