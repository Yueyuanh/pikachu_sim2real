"""mjlab / MuJoCo unified multi-mode backend for Pikachu V038 Digital Twin.

Supports live hot-switching between 4 standard modes on the exact V038 MJCF asset:
  1. SYNC_MIRROR : Live 20 DM motors (4-ch USB2CANFD_D, read-only/disabled) + HiPNUC IMU
  2. IN_AIR      : Fixed-base hanging rig (z=0.65m) with optional live IMU orientation,
                   manual joint sliders, preset poses, and safe chirp / sine experiments
  3. ON_GROUND   : Full 6-DoF floating-base MuJoCo physics + ground plane contact + 23-DoF
                   PD controller (auto-loads identified_pace.yaml when status == IDENTIFIED)
  4. REPLAY      : Frame-accurate playback of recorded .npz / .pt datasets
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET
from typing import Any

import mujoco
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
PACE_DIR = REPO_ROOT / "02-real2sim-pace"
if str(PACE_DIR) not in sys.path:
    sys.path.insert(0, str(PACE_DIR))

from common.config import IDENTIFIED_PACE_PATH, PaceWorkspaceConfig, load_pace_config  # noqa: E402
from common.kinematics_map import check_coupled_interference  # noqa: E402

from .experiment_hooks import (  # noqa: E402
    HoldPoseExperiment,
    ReplayClip,
    TwinExperiment,
)
from .hardware_bridge import BaseHardwareMirror  # noqa: E402
from .imu_driver import BaseImuSource  # noqa: E402
from .state_bus import (  # noqa: E402
    CANONICAL_MJCF_JOINTS,
    MJCF_TO_IDX,
    NUM_DOF,
    ImuReading,
    RobotStateSnapshot,
    TwinMode,
    quat_normalize,
    quat_to_euler_rpy,
)

# Import V038 constants from mjlab_pikachu
from mjlab.asset_zoo.robots.pikachu.pikachu_v038_constants import (  # noqa: E402
    ASSET_DIR as V038_ASSET_DIR,
    BIPED_JOINT_POS,
    BIPED_STAND_HEIGHT,
    CRAWL_BASE_QUAT,
    CRAWL_JOINT_POS,
    CRAWL_RESET_HEIGHT,
    PIKACHU_V038_XML,
    STAND_HEIGHT,
)


def build_v038_twin_mj_model(
    twin_cfg: dict[str, Any],
    pace_cfg: PaceWorkspaceConfig,
    *,
    identified_pace_path: Path = IDENTIFIED_PACE_PATH,
) -> tuple[mujoco.MjModel, bool]:
    """Compile Pikachu V038 MJCF with ground floor, studio lights, and optional PACE dynamics."""
    if not PIKACHU_V038_XML.is_file():
        raise FileNotFoundError(f"未找到 V038 MJCF 文件: {PIKACHU_V038_XML}")

    root = ET.fromstring(PIKACHU_V038_XML.read_text(encoding="utf-8"))
    compiler = root.find("compiler")
    if compiler is not None:
        compiler.set("meshdir", str((V038_ASSET_DIR / "meshes").resolve()))

    # Add simulation option
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.set("timestep", str(float(twin_cfg.get("server", {}).get("physics_dt", 0.005))))
    option.set("gravity", "0 0 -9.81")

    # Match mjlab/sim2sim scene.xml visual & lighting defaults verbatim
    visual = root.find("visual")
    if visual is None:
        visual = ET.SubElement(root, "visual")
    headlight = visual.find("headlight")
    if headlight is None:
        headlight = ET.SubElement(visual, "headlight")
    headlight.set("active", "1")
    headlight.set("diffuse", "0.6 0.6 0.6")
    headlight.set("ambient", "0.3 0.3 0.3")
    headlight.set("specular", "0 0 0")
    rgba_el = visual.find("rgba")
    if rgba_el is None:
        rgba_el = ET.SubElement(visual, "rgba")
    rgba_el.set("force", "1 0 0 1")
    rgba_el.set("haze", "0.15 0.25 0.35 1")
    global_el = visual.find("global")
    if global_el is None:
        global_el = ET.SubElement(visual, "global")
    global_el.set("azimuth", "135")
    global_el.set("elevation", "-25")
    global_el.set("offwidth", "1920")
    global_el.set("offheight", "1080")
    quality = visual.find("quality")
    if quality is None:
        quality = ET.SubElement(visual, "quality")
    quality.set("shadowsize", "8192")

    stat_el = root.find("statistic")
    if stat_el is None:
        stat_el = ET.SubElement(root, "statistic")
    stat_el.set("meansize", "0.03")

    # Exact mjlab TerrainEntityCfg default infinite blue checkerboard groundplane
    asset = root.find("asset")
    assert asset is not None
    ET.SubElement(
        asset,
        "texture",
        name="groundplane",
        type="2d",
        builtin="checker",
        rgb1="0.2 0.3 0.4",
        rgb2="0.1 0.2 0.3",
        mark="edge",
        markrgb="0.8 0.8 0.8",
        width="300",
        height="300",
    )
    ET.SubElement(
        asset,
        "material",
        name="groundplane",
        texture="groundplane",
        texrepeat="4 4",
        texuniform="true",
        reflectance="0.2",
    )

    world = root.find("worldbody")
    assert world is not None
    fric = float(twin_cfg.get("simulation", {}).get("ground_friction", 0.85))
    floor = ET.Element(
        "geom",
        name="terrain",
        type="plane",
        size="0 0 0.05",
        material="groundplane",
        condim="3",
        friction=f"{fric} 0.005 0.0001",
        contype="1",
        conaffinity="1",
    )
    world.insert(0, floor)

    # Exact mjlab _DEFAULT_SUN_LIGHT directional light with crisp ground shadows
    world.insert(
        1,
        ET.Element(
            "light",
            name="sun",
            directional="true",
            pos="0 0 1.5",
            dir="0 0 -1",
            castshadow="true",
        ),
    )

    # Restore distinct multi-color Pikachu V038 limb coding while keeping mjlab/sim2sim lighting & ground,
    # and disable non-foot concave-hull self-contacts to keep ground physics clean.
    limb_rgba = {
        "base_link": "0.96 0.81 0.23 1",
        "head_": "0.98 0.84 0.26 1",
        "tail_": "0.86 0.54 0.16 1",
        "left_arm_": "0.22 0.52 0.89 1",
        "left_elbow": "0.22 0.52 0.89 1",
        "right_arm_": "0.14 0.64 0.58 1",
        "right_elbow": "0.14 0.64 0.58 1",
        "left_hip_": "0.31 0.44 0.83 1",
        "left_knee": "0.31 0.44 0.83 1",
        "left_ankle": "0.20 0.30 0.62 1",
        "right_hip_": "0.16 0.56 0.50 1",
        "right_knee": "0.16 0.56 0.50 1",
        "right_ankle": "0.11 0.40 0.36 1",
    }
    for geom in root.iter("geom"):
        gname = geom.attrib.get("name", "")
        if gname.endswith("_visual"):
            for prefix, rgba in limb_rgba.items():
                if gname.startswith(prefix):
                    geom.set("rgba", rgba)
                    break
        elif gname.endswith("_collision") and "foot" not in gname:
            geom.set("contype", "0")
            geom.set("conaffinity", "0")

    # Add direct torque actuators in canonical 23-DoF order for ON_GROUND PD control
    actuator_el = root.find("actuator")
    if actuator_el is None:
        actuator_el = ET.SubElement(root, "actuator")
    for mjcf_name in CANONICAL_MJCF_JOINTS:
        jrec = pace_cfg.by_mjcf[mjcf_name]
        lim = jrec.mit_limits.t_max if jrec.mit_limits is not None else 3.0
        ET.SubElement(
            actuator_el,
            "motor",
            name=f"act_{mjcf_name}",
            joint=mjcf_name,
            ctrllimited="true",
            ctrlrange=f"{-lim:g} {lim:g}",
        )

    model = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode")).compile()

    # Optionally inject identified PACE armature/damping/friction if available
    pace_applied = False
    if (
        twin_cfg.get("simulation", {}).get("apply_identified_pace", True)
        and identified_pace_path.is_file()
    ):
        idoc = yaml.safe_load(identified_pace_path.read_text(encoding="utf-8")) or {}
        if str(idoc.get("metadata", {}).get("status", "")).upper() == "IDENTIFIED":
            jmap = idoc.get("joints", {})
            for jrec in pace_cfg.joints:
                p = jmap.get(jrec.name)
                if not p:
                    continue
                jid = model.joint(jrec.mjcf_name).id
                dof_adr = model.jnt_dofadr[jid]
                model.dof_armature[dof_adr] = float(p.get("armature_kgm2", model.dof_armature[dof_adr]))
                model.dof_damping[dof_adr] = float(p.get("damping_nms", model.dof_damping[dof_adr]))
                model.dof_frictionloss[dof_adr] = float(
                    p.get("friction_nm", model.dof_frictionloss[dof_adr])
                )
            pace_applied = True

    return model, pace_applied


class MjlabDigitalTwinBackend:
    """Core multi-mode physics & kinematic engine backed by mjlab's Pikachu V038 MJCF."""

    def __init__(
        self,
        twin_cfg: dict[str, Any],
        pace_cfg: PaceWorkspaceConfig | None = None,
        *,
        hw_mirror: BaseHardwareMirror | None = None,
        imu_source: BaseImuSource | None = None,
    ) -> None:
        self.twin_cfg = twin_cfg
        self.pace_cfg = pace_cfg or load_pace_config()
        self.hw_mirror = hw_mirror
        self.imu_source = imu_source

        self.mj_model, self.pace_dynamics_applied = build_v038_twin_mj_model(
            twin_cfg, self.pace_cfg
        )
        self.mj_data = mujoco.MjData(self.mj_model)

        self.dt = float(self.mj_model.opt.timestep)
        self.mount_height = float(twin_cfg.get("in_air_mount_height_m", 0.65))

        # Index mappings between canonical 23-DoF vector and MuJoCo qpos/qvel/ctrl
        self._qpos_adrs = np.array(
            [self.mj_model.jnt_qposadr[self.mj_model.joint(n).id] for n in CANONICAL_MJCF_JOINTS],
            dtype=np.int32,
        )
        self._qvel_adrs = np.array(
            [self.mj_model.jnt_dofadr[self.mj_model.joint(n).id] for n in CANONICAL_MJCF_JOINTS],
            dtype=np.int32,
        )
        self._ctrl_ids = np.array(
            [self.mj_model.actuator(f"act_{n}").id for n in CANONICAL_MJCF_JOINTS],
            dtype=np.int32,
        )

        # PD gains & effort limits per canonical joint
        pd_cfg = twin_cfg.get("simulation", {}).get("pd_gains", {})
        self.kp = np.zeros(NUM_DOF, dtype=np.float64)
        self.kd = np.zeros(NUM_DOF, dtype=np.float64)
        self.effort_limit = np.zeros(NUM_DOF, dtype=np.float64)
        for i, mjcf_name in enumerate(CANONICAL_MJCF_JOINTS):
            jrec = self.pace_cfg.by_mjcf[mjcf_name]
            if jrec.actuator in ("DM4310", "DM4310P"):
                self.kp[i] = float(pd_cfg.get("j4310_kp", 28.0))
                self.kd[i] = float(pd_cfg.get("j4310_kd", 1.8))
                self.effort_limit[i] = 10.0
            elif jrec.actuator == "DM3507":
                self.kp[i] = float(pd_cfg.get("j3507_kp", 12.0))
                self.kd[i] = float(pd_cfg.get("j3507_kd", 0.6))
                self.effort_limit[i] = 5.0
            else:
                self.kp[i] = float(pd_cfg.get("servo_kp", 10.0))
                self.kd[i] = float(pd_cfg.get("servo_kd", 0.5))
                self.effort_limit[i] = 3.0

        # Built-in canonical presets (23-DoF)
        self.presets: dict[str, tuple[np.ndarray, np.ndarray, float]] = self._build_presets()

        # Runtime state
        default_mode_str = str(twin_cfg.get("default_mode", "in_air"))
        self.mode: TwinMode = TwinMode(default_mode_str)
        self.paused: bool = False
        self.estop_active: bool = False
        self.estop_reason: str = ""
        self._last_snapshot: RobotStateSnapshot | None = None
        self.use_imu_in_mirror: bool = bool(twin_cfg.get("imu", {}).get("use_imu_in_mirror", True))
        self.use_imu_in_air: bool = bool(twin_cfg.get("imu", {}).get("use_imu_in_air", False))
        self.enable_ground_physics: bool = bool(
            twin_cfg.get("simulation", {}).get("enable_ground_physics", False)
        )
        self.enforce_safe_clamp: bool = True
        self._ground_base_quat = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self._foot_site_ids = [
            sid
            for sname in ("left_foot", "right_foot")
            if (sid := mujoco.mj_name2id(self.mj_model, mujoco.mjtObj.mjOBJ_SITE, sname)) >= 0
        ]
        self._foot_geom_ids = [
            gid
            for gid in range(self.mj_model.ngeom)
            if "foot" in (mujoco.mj_id2name(self.mj_model, mujoco.mjtObj.mjOBJ_GEOM, gid) or "")
        ]

        self.manual_target_q = self.presets["hanging_neutral"][0].copy()
        self.active_experiment: TwinExperiment = HoldPoseExperiment(self.manual_target_q)
        self.replay_clip: ReplayClip | None = None
        self.replay_frame: int = 0
        self.replay_speed: float = 1.0
        self._replay_accum_s: float = 0.0
        self._pending_push = np.zeros(3, dtype=np.float64)

        self.reset_pose("hanging_neutral" if self.mode != TwinMode.ON_GROUND else "biped_stand")

    def _build_presets(self) -> dict[str, tuple[np.ndarray, np.ndarray, float]]:
        def _vec(mapping: dict[str, float]) -> np.ndarray:
            v = np.zeros(NUM_DOF, dtype=np.float64)
            for k, val in mapping.items():
                if k in MJCF_TO_IDX:
                    v[MJCF_TO_IDX[k]] = float(val)
            return v

        q_zero = np.zeros(NUM_DOF, dtype=np.float64)
        q_neutral = np.array(
            [self.pace_cfg.by_mjcf[n].chirp_center_rad for n in CANONICAL_MJCF_JOINTS],
            dtype=np.float64,
        )
        q_biped = _vec(BIPED_JOINT_POS)
        q_crawl = _vec(CRAWL_JOINT_POS)
        q_id = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        return {
            "urdf_zero": (q_zero, q_id, float(STAND_HEIGHT) + 0.005),
            "hanging_neutral": (q_neutral, q_id, self.mount_height),
            "biped_stand": (q_biped, q_id, float(BIPED_STAND_HEIGHT) + 0.004),
            "quad_crawl": (q_crawl, quat_normalize(CRAWL_BASE_QUAT), float(CRAWL_RESET_HEIGHT) + 0.004),
        }

    def set_mode(self, new_mode: TwinMode) -> None:
        self.mode = new_mode
        if new_mode == TwinMode.ON_GROUND:
            self.active_experiment.on_stop()
            self.active_experiment = HoldPoseExperiment(self.presets["biped_stand"][0])
            self.reset_pose("biped_stand")
        elif new_mode == TwinMode.IN_AIR:
            self.reset_pose("hanging_neutral")
        elif new_mode == TwinMode.SYNC_MIRROR:
            self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), np.array([1.0, 0.0, 0.0, 0.0]))
            mujoco.mj_forward(self.mj_model, self.mj_data)
        elif new_mode == TwinMode.REPLAY:
            self.replay_frame = 0
            self._replay_accum_s = 0.0

    def _snap_feet_to_ground(self, base_quat: np.ndarray | None = None) -> None:
        """Keep robot planted upright on z=0 floor with zero slip/fall (kinematic ON_GROUND)."""
        quat = quat_normalize(self._ground_base_quat if base_quat is None else base_quat)
        cur_z = float(self.mj_data.qpos[2]) if float(self.mj_data.qpos[2]) > 0.05 else float(BIPED_STAND_HEIGHT)
        self._place_floating_base(np.array([0.0, 0.0, cur_z], dtype=np.float64), quat)
        mujoco.mj_forward(self.mj_model, self.mj_data)

        zs: list[float] = []
        for sid in self._foot_site_ids:
            zs.append(float(self.mj_data.site_xpos[sid, 2]))
        for gid in self._foot_geom_ids:
            r = float(self.mj_model.geom_size[gid, 0])
            zs.append(float(self.mj_data.geom_xpos[gid, 2]) - r)
        if zs:
            min_z = min(zs)
            self.mj_data.qpos[2] = cur_z - min_z
            self.mj_data.qvel[0:6] = 0.0
            mujoco.mj_forward(self.mj_model, self.mj_data)

    def reset_pose(self, preset_name: str = "hanging_neutral") -> None:
        if preset_name not in self.presets:
            raise KeyError(f"未知预设姿态: {preset_name}")
        q_j, quat, z_ground = self.presets[preset_name]
        self._ground_base_quat = quat_normalize(quat)
        z = self.mount_height if self.mode in (TwinMode.IN_AIR, TwinMode.SYNC_MIRROR, TwinMode.REPLAY) else z_ground
        mujoco.mj_resetData(self.mj_model, self.mj_data)
        self._place_floating_base(np.array([0.0, 0.0, z], dtype=np.float64), quat)
        self.mj_data.qpos[self._qpos_adrs] = q_j
        self.mj_data.qvel[:] = 0.0
        self.manual_target_q = q_j.copy()
        if isinstance(self.active_experiment, HoldPoseExperiment):
            self.active_experiment.set_target(q_j)
        if self.mode == TwinMode.ON_GROUND and not self.enable_ground_physics:
            self._snap_feet_to_ground(quat)
        else:
            mujoco.mj_forward(self.mj_model, self.mj_data)

    def set_experiment(self, exp: TwinExperiment) -> None:
        self.active_experiment.on_stop()
        self.active_experiment = exp
        self.active_experiment.on_start(self.mj_data.qpos[self._qpos_adrs].copy())

    def set_manual_joint(self, mjcf_name: str, angle_rad: float) -> None:
        idx = MJCF_TO_IDX[mjcf_name]
        if self.enforce_safe_clamp:
            lo, hi = self.pace_cfg.by_mjcf[mjcf_name].safe_range_rad
            angle_rad = max(lo, min(hi, float(angle_rad)))
        self.manual_target_q[idx] = float(angle_rad)
        if not isinstance(self.active_experiment, HoldPoseExperiment):
            self.active_experiment = HoldPoseExperiment(self.manual_target_q)
        else:
            self.active_experiment.set_target(self.manual_target_q)

    def set_replay_clip(self, clip: ReplayClip) -> None:
        self.replay_clip = clip
        self.replay_frame = 0
        self._replay_accum_s = 0.0

    def apply_base_push(self, fx: float, fy: float, fz: float = 0.0) -> None:
        """Apply an impulsive velocity push in ON_GROUND mode to test balance robustness."""
        self._pending_push = np.array([float(fx), float(fy), float(fz)], dtype=np.float64)

    def trigger_estop(self, reason: str = "操作员点击紧急急停") -> str:
        """Immediately halt simulation/experiments and broadcast 3x 0xFD disable to hardware."""
        self.estop_active = True
        self.paused = True
        self.active_experiment.on_stop()
        self.active_experiment = HoldPoseExperiment(self.mj_data.qpos[self._qpos_adrs].copy())
        hw_msg = "未连接硬件"
        if self.hw_mirror is not None:
            _, hw_msg = self.hw_mirror.emergency_stop_all(repeats=3)
        self.estop_reason = f"急停生效 ({reason}) · {hw_msg}"
        return self.estop_reason

    def clear_estop(self) -> None:
        """Release software E-STOP latch (does NOT enable any physical motors)."""
        self.estop_active = False
        self.estop_reason = ""
        self.paused = False

    def _place_floating_base(self, pos: np.ndarray, quat_wxyz: np.ndarray) -> None:
        self.mj_data.qpos[0:3] = pos
        self.mj_data.qpos[3:7] = quat_normalize(quat_wxyz)
        self.mj_data.qvel[0:6] = 0.0

    def _evaluate_safety(
        self,
        q_pos: np.ndarray,
        imu: ImuReading,
        hw_max_mos: float,
        hw_faults: list[str],
    ) -> tuple[str, list[str]]:
        warnings: list[str] = []
        tone = "pass"
        if self.estop_active:
            tone = "trip"
            warnings.append(self.estop_reason or "急停生效")
        safety_cfg = self.twin_cfg.get("safety", {})
        margin_rad = math.radians(float(safety_cfg.get("soft_limit_margin_deg", 2.0)))

        # Map to short names for coupled interference checker
        q_by_short = {
            self.pace_cfg.by_mjcf[name].name: float(q_pos[i])
            for i, name in enumerate(CANONICAL_MJCF_JOINTS)
        }
        coupled = check_coupled_interference(q_by_short)
        if coupled:
            tone = "trip"
            warnings.extend(coupled)

        over_limit: list[str] = []
        for i, name in enumerate(CANONICAL_MJCF_JOINTS):
            jrec = self.pace_cfg.by_mjcf[name]
            lo, hi = jrec.safe_range_rad
            if q_pos[i] < lo - margin_rad or q_pos[i] > hi + margin_rad:
                over_limit.append(f"{jrec.name}({math.degrees(q_pos[i]):+.1f}°)")
        if over_limit:
            tone = "warning" if tone == "pass" else tone
            warnings.append("超出 STL 安全软限位: " + ", ".join(over_limit[:4]))

        if hw_faults:
            tone = "trip"
            warnings.append("硬件故障: " + ", ".join(hw_faults))

        if hw_max_mos >= float(safety_cfg.get("trip_temp_c", 68.0)):
            tone = "trip"
            warnings.append(f"MOS 过温 {hw_max_mos:.1f}°C")
        elif hw_max_mos >= float(safety_cfg.get("warn_temp_c", 55.0)):
            tone = "warning" if tone == "pass" else tone
            warnings.append(f"MOS 偏高 {hw_max_mos:.1f}°C")

        max_tilt = float(safety_cfg.get("max_tilt_warn_deg", 45.0))
        if imu.connected and imu.tilt_deg > max_tilt:
            tone = "warning" if tone == "pass" else tone
            warnings.append(f"机身倾角 {imu.tilt_deg:.1f}° > {max_tilt:.0f}°")

        return tone, warnings

    def step(self, dt_wall: float | None = None, *, substeps: int = 1) -> RobotStateSnapshot:
        """Advance Digital Twin by one update cycle and return the canonical snapshot."""
        now = time.monotonic()
        imu_read = self.imu_source.get_latest() if self.imu_source is not None else ImuReading()
        hw_snap = self.hw_mirror.get_snapshot() if self.hw_mirror is not None else None

        q_target = self.manual_target_q.copy()
        exp_name = self.active_experiment.name

        if self.mode == TwinMode.SYNC_MIRROR:
            exp_name = "live_hardware_mirror"
            base_quat = (
                imu_read.quat_wxyz
                if (self.use_imu_in_mirror and imu_read.connected)
                else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
            )
            self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), base_quat)
            if hw_snap is not None and hw_snap["summary"].connected:
                # Mirror online joints; keep offline joints (e.g. servos) at neutral/last
                q_cur = self.mj_data.qpos[self._qpos_adrs].copy()
                on_mask = hw_snap["joint_online"]
                q_cur[on_mask] = hw_snap["joint_pos"][on_mask]
                self.mj_data.qpos[self._qpos_adrs] = q_cur
                self.mj_data.qvel[self._qvel_adrs] = hw_snap["joint_vel"]
                q_target = q_cur.copy()
            mujoco.mj_forward(self.mj_model, self.mj_data)

        elif self.mode == TwinMode.IN_AIR:
            base_quat = (
                imu_read.quat_wxyz
                if (self.use_imu_in_air and imu_read.connected)
                else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
            )
            self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), base_quat)
            if not self.paused:
                for _ in range(max(1, substeps)):
                    cur_snap = self._pack_snapshot(now, imu_read, hw_snap, q_target, exp_name)
                    cmd = self.active_experiment.compute_command(cur_snap, self.dt)
                    q_des = cmd.q_des.copy()
                    if self.enforce_safe_clamp:
                        for i, name in enumerate(CANONICAL_MJCF_JOINTS):
                            lo, hi = self.pace_cfg.by_mjcf[name].safe_range_rad
                            q_des[i] = max(lo, min(hi, float(q_des[i])))
                    q_target = q_des
                    # Kinematic direct tracking in IN_AIR with smooth first-order response
                    q_now = self.mj_data.qpos[self._qpos_adrs]
                    alpha = min(1.0, self.dt / 0.025)
                    q_next = q_now + alpha * (q_des - q_now)
                    self.mj_data.qvel[self._qvel_adrs] = (q_next - q_now) / self.dt
                    self.mj_data.qpos[self._qpos_adrs] = q_next
                    self.mj_data.time += self.dt
            mujoco.mj_forward(self.mj_model, self.mj_data)

        elif self.mode == TwinMode.ON_GROUND:
            if not self.enable_ground_physics:
                # Stable kinematic standing on z=0 floor (no slip / no fall; physics off by default)
                if not self.paused:
                    for _ in range(max(1, substeps)):
                        cur_snap = self._pack_snapshot(now, imu_read, hw_snap, q_target, exp_name)
                        cmd = self.active_experiment.compute_command(cur_snap, self.dt)
                        q_des = cmd.q_des.copy()
                        if self.enforce_safe_clamp:
                            for i, name in enumerate(CANONICAL_MJCF_JOINTS):
                                lo, hi = self.pace_cfg.by_mjcf[name].safe_range_rad
                                q_des[i] = max(lo, min(hi, float(q_des[i])))
                        q_target = q_des
                        q_now = self.mj_data.qpos[self._qpos_adrs]
                        alpha = min(1.0, self.dt / 0.025)
                        q_next = q_now + alpha * (q_des - q_now)
                        self.mj_data.qvel[self._qvel_adrs] = (q_next - q_now) / self.dt
                        self.mj_data.qpos[self._qpos_adrs] = q_next
                        self.mj_data.time += self.dt
                self._snap_feet_to_ground()
            else:
                if np.any(self._pending_push != 0.0):
                    self.mj_data.qvel[0:3] += self._pending_push
                    self._pending_push[:] = 0.0
                if not self.paused:
                    for _ in range(max(1, substeps)):
                        cur_snap = self._pack_snapshot(now, imu_read, hw_snap, q_target, exp_name)
                        cmd = self.active_experiment.compute_command(cur_snap, self.dt)
                        q_des = cmd.q_des.copy()
                        q_target = q_des
                        q_now = self.mj_data.qpos[self._qpos_adrs]
                        dq_now = self.mj_data.qvel[self._qvel_adrs]
                        tau = (
                            (self.kp * cmd.kp_scale) * (q_des - q_now)
                            + (self.kd * cmd.kd_scale) * (cmd.dq_des - dq_now)
                            + cmd.tau_ff
                        )
                        tau = np.clip(tau, -self.effort_limit, self.effort_limit)
                        self.mj_data.ctrl[self._ctrl_ids] = tau
                        mujoco.mj_step(self.mj_model, self.mj_data)
                else:
                    mujoco.mj_forward(self.mj_model, self.mj_data)
            # In ON_GROUND mode populate simulated IMU reading if real IMU is offline
            if not imu_read.connected:
                sim_q = quat_normalize(self.mj_data.qpos[3:7])
                imu_read = ImuReading(
                    connected=True,
                    source="sim",
                    timestamp_s=now,
                    rate_hz=1.0 / self.dt,
                    quat_wxyz=sim_q,
                    euler_rpy_rad=quat_to_euler_rpy(sim_q),
                    gyro_rad_s=self.mj_data.qvel[3:6].copy(),
                    acc_m_s2=np.array([0.0, 0.0, 9.81], dtype=np.float64),
                )

        elif self.mode == TwinMode.REPLAY:
            exp_name = "dataset_replay"
            self._place_floating_base(
                np.array([0.0, 0.0, self.mount_height]), np.array([1.0, 0.0, 0.0, 0.0])
            )
            if self.replay_clip is not None and self.replay_clip.num_frames > 0:
                if not self.paused:
                    adv = (dt_wall if dt_wall is not None else self.dt * substeps) * self.replay_speed
                    self._replay_accum_s += adv
                    step_frames = int(self._replay_accum_s / self.replay_clip.dt)
                    if step_frames > 0:
                        self._replay_accum_s -= step_frames * self.replay_clip.dt
                        self.replay_frame = (self.replay_frame + step_frames) % self.replay_clip.num_frames
                idx = min(self.replay_frame, self.replay_clip.num_frames - 1)
                self.mj_data.qpos[self._qpos_adrs] = self.replay_clip.q_measured[idx]
                q_target = self.replay_clip.q_target[idx].copy()
            mujoco.mj_forward(self.mj_model, self.mj_data)

        snap = self._pack_snapshot(now, imu_read, hw_snap, q_target, exp_name)
        self._last_snapshot = snap
        return snap

    def get_latest_snapshot(self) -> RobotStateSnapshot | None:
        return self._last_snapshot

    def _pack_snapshot(
        self,
        now: float,
        imu_read: ImuReading,
        hw_snap: dict[str, Any] | None,
        q_target: np.ndarray,
        exp_name: str,
    ) -> RobotStateSnapshot:
        q_pos = self.mj_data.qpos[self._qpos_adrs].copy()
        q_vel = self.mj_data.qvel[self._qvel_adrs].copy()
        q_tau = (
            hw_snap["joint_tau"].copy()
            if (self.mode == TwinMode.SYNC_MIRROR and hw_snap is not None)
            else self.mj_data.ctrl[self._ctrl_ids].copy()
        )
        if hw_snap is not None:
            hw_summary = hw_snap["summary"]
            j_online = hw_snap["joint_online"].copy()
            j_mos = hw_snap["joint_temp_mos"].copy()
            j_rot = hw_snap["joint_temp_rotor"].copy()
            j_err = hw_snap["joint_err"].copy()
        else:
            from .state_bus import HardwareBusSummary

            hw_summary = HardwareBusSummary()
            j_online = np.zeros(NUM_DOF, dtype=bool)
            j_mos = np.zeros(NUM_DOF, dtype=np.float64)
            j_rot = np.zeros(NUM_DOF, dtype=np.float64)
            j_err = np.zeros(NUM_DOF, dtype=np.int32)

        tone, warns = self._evaluate_safety(
            q_pos, imu_read, hw_summary.max_mos_temp_c, hw_summary.fault_joints
        )
        return RobotStateSnapshot(
            timestamp_s=now,
            mode=self.mode,
            base_pos=self.mj_data.qpos[0:3].copy(),
            base_quat_wxyz=quat_normalize(self.mj_data.qpos[3:7]),
            base_lin_vel=self.mj_data.qvel[0:3].copy(),
            base_ang_vel=self.mj_data.qvel[3:6].copy(),
            joint_pos=q_pos,
            joint_vel=q_vel,
            joint_tau=q_tau,
            joint_target=q_target,
            joint_online=j_online,
            joint_temp_mos=j_mos,
            joint_temp_rotor=j_rot,
            joint_err=j_err,
            imu=imu_read,
            hw_summary=hw_summary,
            safety_tone=tone,
            safety_warnings=warns,
            active_experiment=exp_name,
            sim_time_s=float(self.mj_data.time),
            contacts_count=int(self.mj_data.ncon),
        )
