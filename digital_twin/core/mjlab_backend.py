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
import threading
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
from .dspower import JOINTS, ServoBridge
from .hardware_bridge import BaseHardwareMirror  # noqa: E402
from .imu_driver import BaseImuSource  # noqa: E402
from .pd_tuner import PDTuningManager, pose_command_bounds_rad  # noqa: E402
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

    # Add simulation option (2 ms implicitfast timestep for rock-solid PD dynamics with zero jitter)
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.set("timestep", str(min(0.002, float(twin_cfg.get("server", {}).get("physics_dt", 0.002)))))
    option.set("gravity", "0 0 -9.81")
    option.set("integrator", "implicitfast")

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

    # Remove physical tail link geometry & mass (tail is not mounted on current sim/real robot)
    # while keeping tail_pitch_joint / tail_yaw_joint as locked 0-rad policy stubs for 23-DoF compatibility.
    for body_el in root.iter("body"):
        bname = body_el.attrib.get("name", "")
        if bname.startswith("tail_"):
            for geom_el in list(body_el.findall("geom")):
                body_el.remove(geom_el)
            iner_el = body_el.find("inertial")
            if iner_el is not None:
                iner_el.set("pos", "0 0 0")
                iner_el.set("quat", "1 0 0 0")
                iner_el.set("mass", "1e-05")
                iner_el.set("diaginertia", "1e-08 1e-08 1e-08")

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

    # Always inject physical motor rotor reflected inertia (armature) & nominal damping
    # so lightweight distal links never suffer numerical jitter during PD simulation.
    nominal_armature = {
        "DM4310P": (0.002206, 0.04, 0.04),
        "DM4310": (0.002206, 0.04, 0.04),
        "DM3507": (0.000328, 0.015, 0.015),
        "DSPOWER_SERVO": (0.000400, 0.03, 0.02),
    }
    for j_el in root.iter("joint"):
        jname_mjcf = j_el.attrib.get("name", "")
        if jname_mjcf in pace_cfg.by_mjcf:
            act = pace_cfg.by_mjcf[jname_mjcf].actuator
            arm, dmp, frl = nominal_armature.get(act, (0.0022, 0.04, 0.03))
            j_el.set("armature", f"{arm:.6f}")
            j_el.set("damping", f"{dmp:.6f}")
            j_el.set("frictionloss", f"{frl:.6f}")

    # Add toggleable MuJoCo weld fixing base_link to the hoist at mount_height in SIM_PD_TUNE.
    # Without a physical weld, a freejoint base falls at -9.81 m/s^2 during mj_step(), creating
    # zero-G weightlessness! With this weld active, base_link is physically supported by the hoist
    # and every limb experiences true 1g (9.81 m/s^2) gravity & gravitational steady-state droop.
    mount_z = float(twin_cfg.get("in_air_mount_height_m", 0.65))
    eq_el = root.find("equality")
    if eq_el is None:
        eq_el = ET.SubElement(root, "equality")
    existing_eq_joints = {el.attrib.get("joint1") for el in eq_el.findall("joint")}
    for tail_j in ("tail_pitch_joint", "tail_yaw_joint"):
        if tail_j not in existing_eq_joints:
            ET.SubElement(
                eq_el,
                "joint",
                name=f"{tail_j}_locked",
                joint1=tail_j,
                polycoef="0 0 0 0 0",
            )
    ET.SubElement(
        eq_el,
        "weld",
        name="hoist_base_weld",
        body1="world",
        body2="base_link",
        relpose=f"0 0 {mount_z:.4f} 1 0 0 0",
        active="false",
        solref="0.002 1.0",
        solimp="0.99 0.999 0.001",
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
        self.bam = None
        self.deploy_only = False
        self.servos = ServoBridge()
        self.imu_source = imu_source

        self.mj_model, self.pace_dynamics_applied = build_v038_twin_mj_model(
            twin_cfg, self.pace_cfg
        )
        self.mj_data = mujoco.MjData(self.mj_model)
        # Reentrant lock serializing ALL MuJoCo C calls (mj_step/mj_forward/mj_resetData)
        # across the 60 Hz main loop thread and Viser's WebSocket GUI callback threads.
        self._mj_lock = threading.RLock()

        self.dt = float(self.mj_model.opt.timestep)
        self.mount_height = float(twin_cfg.get("in_air_mount_height_m", 0.65))
        self._hoist_weld_id = mujoco.mj_name2id(
            self.mj_model, mujoco.mjtObj.mjOBJ_EQUALITY, "hoist_base_weld"
        )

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
        self.sync_paused: bool = False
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

        # Global limit policy: sync safety limits to real URDF/XML mechanical limits across all modes
        init_use_xml = bool(twin_cfg.get("safety", {}).get("use_xml_limits", False)) or bool(
            self.pace_cfg.pace_cfg.get("safety", {}).get("sync_safe_limits_to_xml", False)
        )
        # Per-joint PD controller tuner (SIM_PD_TUNE -> REAL_PD_TUNE)
        self.pd_tuner = PDTuningManager(
            self.pace_cfg,
            safety_margin_deg=float(twin_cfg.get("safety", {}).get("soft_limit_margin_deg", 3.0)),
            use_xml_limits=init_use_xml,
        )
        self._check_mj_data = mujoco.MjData(self.mj_model)
        self.last_interference_ok: bool = True
        self.last_interference_msg: str = "无干涉"
        self.last_interference_mm: float = 50.0
        # Mouse-drag direct body-point external force (mjswan / MuJoCo style)
        self._drag_body_id: int = -1
        self._drag_local_pt = np.zeros(3, dtype=np.float64)
        self._drag_target_w: np.ndarray | None = None
        self._drag_stiffness: float = 110.0
        self._drag_max_force_n: float = 28.0
        self._last_drag_force_w = np.zeros(3, dtype=np.float64)
        self._pulse_joint_idx: int = -1
        self._pulse_tau_nm: float = 0.0
        self._pulse_until_s: float = 0.0
        # Remote PACE identification mode (supports both twin_sim in PACE_REMOTE and real hardware in SYNC_MIRROR)
        self._pace_remote_rig: Any = None
        self._pace_remote_backend: str = "twin_sim"  # "twin_sim" | "hardware"
        self._pace_remote_joints: list[Any] = []
        self._pace_remote_q_target: np.ndarray = self.presets["hanging_neutral"][0].copy()
        self._pace_remote_tau: np.ndarray = np.zeros(NUM_DOF, dtype=np.float64)
        self._pace_remote_sim_params: dict[str, Any] | None = None
        self._pace_remote_step_count: int = 0
        self._pace_remote_label: str = "idle"
        self._pace_hw_resume_mirror: bool = False
        self._pace_hw_io_lock = threading.Lock()
        self._pace_hw_last_fb: dict[str, Any] = {}
        # Stage 05 Deploy Simulation & Real-Robot Mirror mode
        self._deploy_rig: Any = None
        self._deploy_mirror_state: dict[str, Any] | None = None
        self._deploy_q_target: np.ndarray = self.presets["biped_stand"][0].copy()
        self._deploy_tau: np.ndarray = np.zeros(NUM_DOF, dtype=np.float64)
        self._deploy_label: str = "idle"
        # Map each joint mjcf_name to its child body id & list of draggable limb bodies
        self._joint_child_body_id: dict[str, int] = {}
        self._draggable_body_ids: list[int] = []
        for mjcf_name in CANONICAL_MJCF_JOINTS:
            jid = mujoco.mj_name2id(self.mj_model, mujoco.mjtObj.mjOBJ_JOINT, mjcf_name)
            if jid >= 0:
                bid = int(self.mj_model.jnt_bodyid[jid])
                self._joint_child_body_id[mjcf_name] = bid
                if bid not in self._draggable_body_ids:
                    self._draggable_body_ids.append(bid)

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
        if self.deploy_only and new_mode != TwinMode.DEPLOY_REMOTE:
            raise RuntimeError("Deploy 专用孪生，请从 Stage 05 工作台操作")
        # Leaving any hardware-armed mode (REAL_PD_TUNE or SYNC_MIRROR jog) MUST always disarm!
        if new_mode != self.mode:
            if self.hw_mirror is not None and self.hw_mirror.pd_active:
                self.hw_mirror.disarm_pd_control(reason="切换运行模式自动失能")
        with self._mj_lock:
            if new_mode != self.mode:
                self.servos.release()
            self.pd_tuner.cancel_pose()
            self.mode = new_mode
            self.clear_drag_force()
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
            elif new_mode == TwinMode.SIM_PD_TUNE:
                self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), np.array([1.0, 0.0, 0.0, 0.0]))
                plan = self.pd_tuner.build_control_plan(float(self.mj_data.time), is_real=False)
                q_init = self.pd_tuner.build_full_23dof_targets(plan)
                self.mj_data.qpos[self._qpos_adrs] = q_init
                self.mj_data.qvel[:] = 0.0
                self.pd_tuner.waveform_t0 = float(self.mj_data.time)
                mujoco.mj_forward(self.mj_model, self.mj_data)
            elif new_mode == TwinMode.REAL_PD_TUNE:
                self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), np.array([1.0, 0.0, 0.0, 0.0]))
                self.pd_tuner.waveform_t0 = time.monotonic()
                mujoco.mj_forward(self.mj_model, self.mj_data)
            elif new_mode == TwinMode.PACE_REMOTE:
                self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), np.array([1.0, 0.0, 0.0, 0.0]))
                if self._pace_remote_rig is not None:
                    self._sync_pace_remote_to_mjdata()
                else:
                    self.mj_data.qpos[self._qpos_adrs] = self.presets["hanging_neutral"][0]
                    self.mj_data.qvel[:] = 0.0
                mujoco.mj_forward(self.mj_model, self.mj_data)
            elif new_mode == TwinMode.DEPLOY_REMOTE:
                if self._deploy_rig is not None:
                    self._sync_deploy_rig_to_mjdata()
                else:
                    q_j, quat, z_ground = self.presets["biped_stand"]
                    self._place_floating_base(np.array([0.0, 0.0, z_ground]), quat)
                    self.mj_data.qpos[self._qpos_adrs] = q_j
                    self.mj_data.qvel[:] = 0.0
                mujoco.mj_forward(self.mj_model, self.mj_data)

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
        with self._mj_lock:
            q_j, quat, z_ground = self.presets[preset_name]
            self._ground_base_quat = quat_normalize(quat)
            z = (
                self.mount_height
                if self.mode in (
                    TwinMode.IN_AIR,
                    TwinMode.SYNC_MIRROR,
                    TwinMode.REPLAY,
                    TwinMode.SIM_PD_TUNE,
                    TwinMode.REAL_PD_TUNE,
                    TwinMode.PACE_REMOTE,
                )
                else z_ground
            )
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
        with self._mj_lock:
            self.active_experiment.on_stop()
            self.active_experiment = exp
            self.active_experiment.on_start(self.mj_data.qpos[self._qpos_adrs].copy())

    @property
    def use_xml_limits(self) -> bool:
        """Global flag: True syncs all safety/clamp/PD limits to real URDF/XML mechanical limits."""
        return bool(self.pd_tuner.use_xml_limits)

    @use_xml_limits.setter
    def use_xml_limits(self, enabled: bool) -> None:
        self.set_use_xml_limits(enabled)

    def set_use_xml_limits(self, enabled: bool) -> None:
        """Synchronize global safety limits to URDF/XML mechanical limits across all modes."""
        with self._mj_lock:
            flag = bool(enabled)
            self.pd_tuner.use_xml_limits = flag
            self.twin_cfg.setdefault("safety", {})["use_xml_limits"] = flag

    def get_joint_bounds_rad(self, jrec: Any) -> tuple[float, float]:
        """Active global joint limits in radians (XML mechanical range when global switch is enabled)."""
        return jrec.xml_range_rad if self.use_xml_limits else jrec.safe_range_rad

    def set_manual_joint(self, mjcf_name: str, angle_rad: float) -> None:
        idx = MJCF_TO_IDX[mjcf_name]
        if self.enforce_safe_clamp:
            lo, hi = self.get_joint_bounds_rad(self.pace_cfg.by_mjcf[mjcf_name])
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

    def get_joint_child_world_pos(self, jname: str) -> np.ndarray:
        """World-frame position of the active joint's child link CoM/anchor (for mouse-drag gizmo)."""
        mjcf = self.pace_cfg.by_name[jname].mjcf_name
        bid = self._joint_child_body_id.get(mjcf, -1)
        if bid < 0:
            return np.array([0.0, 0.0, self.mount_height], dtype=np.float64)
        with self._mj_lock:
            return np.asarray(self.mj_data.xipos[bid], dtype=np.float64).copy()

    def get_draggable_body_spheres(self) -> list[list[float]]:
        """Return compact [[body_id, x, y, z, radius], ...] for direct mouse ray-picking in JS."""
        spheres: list[list[float]] = []
        with self._mj_lock:
            for bid in self._draggable_body_ids:
                # Prefer visual geom bounds on this body for accurate clickable silhouette
                g_start = int(self.mj_model.body_geomadr[bid])
                g_num = int(self.mj_model.body_geomnum[bid])
                added = False
                for gid in range(g_start, g_start + g_num):
                    r = float(self.mj_model.geom_rbound[gid])
                    if r <= 1e-4:
                        continue
                    gname = mujoco.mj_id2name(self.mj_model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
                    if gname.endswith("_collision") and g_num > 1:
                        continue
                    p = self.mj_data.geom_xpos[gid]
                    rad = max(0.038, min(0.14, r * 0.92))
                    spheres.append([int(bid), round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4), round(rad, 4)])
                    added = True
                if not added:
                    p = self.mj_data.xipos[bid]
                    spheres.append([int(bid), round(float(p[0]), 4), round(float(p[1]), 4), round(float(p[2]), 4), 0.055])
        return spheres

    def set_direct_drag_force(
        self,
        hit_pos_w: np.ndarray,
        target_pos_w: np.ndarray,
        *,
        stiffness: float = 110.0,
        new_grab: bool = False,
        body_id: int | None = None,
    ) -> None:
        """Apply mjswan/MuJoCo-style mouse drag force directly on the grabbed robot body point."""
        hit = np.asarray(hit_pos_w, dtype=np.float64).reshape(3)
        tgt = np.asarray(target_pos_w, dtype=np.float64).reshape(3)
        with self._mj_lock:
            if new_grab or self._drag_body_id < 0:
                best_bid = -1
                if body_id is not None and int(body_id) in self._draggable_body_ids:
                    best_bid = int(body_id)
                else:
                    best_d = 1e9
                    for bid in self._draggable_body_ids:
                        d = float(np.linalg.norm(self.mj_data.xipos[bid] - hit))
                        if d < best_d:
                            best_d = d
                            best_bid = bid
                if best_bid < 0:
                    return
                self._drag_body_id = best_bid
                bpos = np.asarray(self.mj_data.xpos[best_bid], dtype=np.float64)
                brot = np.asarray(self.mj_data.xmat[best_bid], dtype=np.float64).reshape(3, 3)
                self._drag_local_pt = brot.T @ (hit - bpos)
            self._drag_target_w = tgt.copy()
            self._drag_stiffness = max(0.0, min(400.0, float(stiffness)))

    def set_drag_force_target(
        self,
        jname: str,
        target_pos_w: np.ndarray | None,
        *,
        stiffness: float = 110.0,
    ) -> None:
        """Attach virtual spring force to active joint's child link (used by tests/tools)."""
        with self._mj_lock:
            if target_pos_w is None:
                self.clear_drag_force()
                return
            mjcf = self.pace_cfg.by_name[jname].mjcf_name
            bid = self._joint_child_body_id.get(mjcf, -1)
            if bid < 0:
                return
            self._drag_body_id = bid
            self._drag_local_pt = np.asarray(self.mj_model.body_ipos[bid], dtype=np.float64).copy()
            self._drag_target_w = np.asarray(target_pos_w, dtype=np.float64).reshape(3).copy()
            self._drag_stiffness = max(0.0, min(400.0, float(stiffness)))

    def clear_drag_force(self) -> None:
        with self._mj_lock:
            self._drag_body_id = -1
            self._drag_local_pt[:] = 0.0
            self._drag_target_w = None
            self._last_drag_force_w[:] = 0.0

    def get_drag_arrow(self) -> tuple[np.ndarray, np.ndarray, float] | None:
        """Return (anchor_pos_w, mouse_target_w, force_norm_n) when mouse-drag force is active."""
        with self._mj_lock:
            if self._drag_body_id < 0 or self._drag_target_w is None:
                return None
            bpos = np.asarray(self.mj_data.xpos[self._drag_body_id], dtype=np.float64)
            brot = np.asarray(self.mj_data.xmat[self._drag_body_id], dtype=np.float64).reshape(3, 3)
            anchor_w = bpos + brot @ self._drag_local_pt
            fnorm = float(np.linalg.norm(self._last_drag_force_w))
            if fnorm < 0.2:
                return None
            return anchor_w, self._drag_target_w.copy(), fnorm

    def apply_joint_pulse(self, jname: str, tau_nm: float, *, duration_s: float = 0.22) -> None:
        """Inject a brief disturbance torque pulse onto one joint in SIM_PD_TUNE."""
        with self._mj_lock:
            mjcf = self.pace_cfg.by_name[jname].mjcf_name
            self._pulse_joint_idx = MJCF_TO_IDX[mjcf]
            self._pulse_tau_nm = max(-4.0, min(4.0, float(tau_nm)))
            self._pulse_until_s = float(self.mj_data.time) + max(0.05, float(duration_s))

    def check_pose_interference(
        self,
        q_rad: np.ndarray,
        *,
        active_mjcf_names: set[str] | None = None,
        use_xml_limits: bool | None = None,
        whole_pose: bool = False,
    ) -> tuple[bool, float, str]:
        """Real-time V038 self-interference & active-joint limit check using MuJoCo FK.

        When `active_mjcf_names` is provided, unpowered/non-enabled joints are ignored for
        joint-limit checks (e.g. hanging unpowered arms at -82 deg while tuning legs).
        When `use_xml_limits` is None, follows global `self.use_xml_limits`.

        Returns `(is_safe, min_clearance_mm, reason)`.
        """
        with self._mj_lock:
            resolved_xml = self.use_xml_limits if use_xml_limits is None else bool(use_xml_limits)
            return self._check_pose_interference_unlocked(
                q_rad,
                active_mjcf_names=active_mjcf_names,
                use_xml_limits=resolved_xml,
                whole_pose=whole_pose,
            )

    def _check_pose_interference_unlocked(
        self,
        q_rad: np.ndarray,
        *,
        active_mjcf_names: set[str] | None = None,
        use_xml_limits: bool | None = None,
        whole_pose: bool = False,
    ) -> tuple[bool, float, str]:
        q = np.asarray(q_rad, dtype=np.float64).reshape(NUM_DOF)
        use_xml = self.use_xml_limits if use_xml_limits is None else bool(use_xml_limits)
        # 1. Per-joint limit check (ONLY enabled joints when active_mjcf_names is specified!)
        tol = math.radians(2.5)
        lim_label = "真实机械限位" if use_xml else "安全防干涉限位"
        for i, mjcf_name in enumerate(CANONICAL_MJCF_JOINTS):
            if active_mjcf_names is not None and mjcf_name not in active_mjcf_names:
                continue
            jrec = self.pace_cfg.by_mjcf[mjcf_name]
            lo, hi = (
                pose_command_bounds_rad(self.pace_cfg, jrec.name, use_xml_limits=use_xml)
                if whole_pose else (jrec.xml_range_rad if use_xml else jrec.safe_range_rad)
            )
            if float(q[i]) < lo - tol or float(q[i]) > hi + tol:
                return (
                    False,
                    0.0,
                    f"关节 {mjcf_name} ({math.degrees(q[i]):+.1f}°) 越过{lim_label} [{math.degrees(lo):.0f}°, {math.degrees(hi):.0f}°]",
                )

        # 2. Run FK on isolated MjData to measure real 3D body-to-body clearances
        d = self._check_mj_data
        d.qpos[0:3] = [0.0, 0.0, self.mount_height]
        d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        d.qpos[self._qpos_adrs] = q
        mujoco.mj_forward(self.mj_model, d)

        # Map active joints to limb prefixes so unpowered limbs don't falsely trip unrelated tuning
        active_limbs: set[str] | None = None
        if active_mjcf_names is not None:
            active_limbs = set()
            for mn in active_mjcf_names:
                if mn.startswith("left_hip") or mn.startswith("left_knee") or mn.startswith("left_ankle"):
                    active_limbs.add("left_leg")
                elif mn.startswith("right_hip") or mn.startswith("right_knee") or mn.startswith("right_ankle"):
                    active_limbs.add("right_leg")
                elif mn.startswith("left_arm") or mn.startswith("left_elbow"):
                    active_limbs.add("left_arm")
                elif mn.startswith("right_arm") or mn.startswith("right_elbow"):
                    active_limbs.add("right_arm")
                elif mn.startswith("head_"):
                    active_limbs.add("head")

        critical_pairs = (
            ("head_yaw_link", "left_elbow_link", 0.145, "头部与左小臂干涉风险", ("head", "left_arm")),
            ("head_yaw_link", "right_elbow_link", 0.145, "头部与右小臂干涉风险", ("head", "right_arm")),
            ("head_yaw_link", "left_arm_roll_link", 0.135, "头部与左大臂干涉风险", ("head", "left_arm")),
            ("head_yaw_link", "right_arm_roll_link", 0.135, "头部与右大臂干涉风险", ("head", "right_arm")),
            ("left_knee_link", "right_knee_link", 0.095, "左右膝盖碰撞干涉风险", ("left_leg", "right_leg")),
            ("left_ankle_link", "right_ankle_link", 0.085, "左右脚踝碰撞干涉风险", ("left_leg", "right_leg")),
        )
        min_clr_mm = 999.0
        for b1, b2, min_dist_m, label, pair_limbs in critical_pairs:
            if active_limbs is not None and not (active_limbs & set(pair_limbs)):
                continue
            id1 = mujoco.mj_name2id(self.mj_model, mujoco.mjtObj.mjOBJ_BODY, b1)
            id2 = mujoco.mj_name2id(self.mj_model, mujoco.mjtObj.mjOBJ_BODY, b2)
            if id1 < 0 or id2 < 0:
                continue
            dist_m = float(np.linalg.norm(d.xipos[id1] - d.xipos[id2]))
            clr_mm = (dist_m - min_dist_m) * 1000.0
            if clr_mm < min_clr_mm:
                min_clr_mm = clr_mm
            if clr_mm < 0.0:
                return False, round(clr_mm, 1), f"{label} (净空 {clr_mm:.1f} mm)"

        return True, round(min_clr_mm, 1), f"无干涉 (最小净空 {min_clr_mm:.0f} mm)"

    def trigger_estop(self, reason: str = "操作员点击紧急急停") -> str:
        """Immediately halt simulation/experiments and broadcast 3x 0xFD disable to hardware."""
        with self._mj_lock:
            self.servos.release()
            self.pd_tuner.cancel_pose()
            if self._pace_remote_rig is not None:
                try:
                    self._pace_remote_rig.disable_all(repeats=3)
                except Exception:
                    pass
            if self._deploy_rig is not None:
                try:
                    self._deploy_rig.disable_all(repeats=3)
                except Exception:
                    pass
            self.estop_active = True
            self.paused = True
            self.clear_drag_force()
            self.active_experiment.on_stop()
            self.active_experiment = HoldPoseExperiment(self.mj_data.qpos[self._qpos_adrs].copy())
            hw_msg = "未连接硬件"
            if self.hw_mirror is not None:
                hw_msg = self.hw_mirror.disarm_pd_control(reason=reason)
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

        # Global limit mode applies to ALL modes (SYNC_MIRROR / IN_AIR / ON_GROUND / REPLAY / PD_TUNE);
        # in PD tuning modes, additionally restrict limit checks to participating joints only.
        pd_active_mjcf: set[str] | None = None
        use_xml_lim = bool(self.use_xml_limits)
        if self.mode in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE):
            plan_now = self.pd_tuner.build_control_plan(
                time.monotonic() if self.mode == TwinMode.REAL_PD_TUNE else float(self.mj_data.time),
                is_real=(self.mode == TwinMode.REAL_PD_TUNE),
                advance_pose=False,
            )
            pd_active_mjcf = {cmd.mjcf_name for cmd in plan_now.values()}

        over_limit: list[str] = []
        for i, name in enumerate(CANONICAL_MJCF_JOINTS):
            if pd_active_mjcf is not None and name not in pd_active_mjcf:
                continue
            jrec = self.pace_cfg.by_mjcf[name]
            lo, hi = (
                pose_command_bounds_rad(self.pace_cfg, jrec.name, use_xml_limits=use_xml_lim)
                if self.pd_tuner.pose_name is not None
                else (jrec.xml_range_rad if use_xml_lim else jrec.safe_range_rad)
            )
            if q_pos[i] < lo - margin_rad or q_pos[i] > hi + margin_rad:
                over_limit.append(f"{jrec.name}({math.degrees(q_pos[i]):+.1f}°)")
        if over_limit:
            tone = "warning" if tone == "pass" else tone
            lbl_lim = "真实机械限位" if use_xml_lim else "STL 安全软限位"
            warnings.append(f"超出{lbl_lim}: " + ", ".join(over_limit[:4]))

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
        with self._mj_lock:
            return self._step_unlocked(dt_wall=dt_wall, substeps=substeps)

    def _step_unlocked(self, dt_wall: float | None = None, *, substeps: int = 1) -> RobotStateSnapshot:
        now = time.monotonic()
        imu_read = self.imu_source.get_latest() if self.imu_source is not None else ImuReading()
        hw_snap = self.hw_mirror.get_snapshot() if self.hw_mirror is not None else None

        q_target = self.manual_target_q.copy()
        exp_name = self.active_experiment.name
        preview = self.bam
        if preview and preview.source == "SIMULATED" and preview.running and (
            self.mode != TwinMode.IN_AIR or self.estop_active or self.paused
            or not isinstance(self.active_experiment, HoldPoseExperiment)
        ):
            preview.state = "stopped"

        if self.mode == TwinMode.SYNC_MIRROR:
            if self._pace_remote_rig is not None and self._pace_remote_backend == "hardware":
                exp_name = f"live_hardware_mirror(pace_hw:{self._pace_remote_label})"
                base_quat = (
                    imu_read.quat_wxyz
                    if (self.use_imu_in_mirror and imu_read.connected)
                    else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
                )
                self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), base_quat)
                self._sync_pace_feedback_to_mjdata(self._pace_hw_last_fb)
                q_target = self._pace_remote_q_target.copy()
                mujoco.mj_forward(self.mj_model, self.mj_data)
            else:
                exp_name = "live_hardware_mirror(paused)" if self.sync_paused else "live_hardware_mirror"
                if not self.sync_paused:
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
                    self.servos.mirror(self, q_target)
                    mujoco.mj_forward(self.mj_model, self.mj_data)
                else:
                    q_target = self.mj_data.qpos[self._qpos_adrs].copy()

            if self.hw_mirror is not None and self.hw_mirror.pd_active:
                exp_name = "live_hardware_mirror(jog_armed)"
                pd_cmds = self.hw_mirror.get_pd_commands()
                if pd_cmds:
                    active_mjcf: set[str] = set()
                    for cmd in pd_cmds.values():
                        q_target[cmd.idx] = cmd.q_des_rad
                        active_mjcf.add(cmd.mjcf_name)
                    ok_meas, clr_m, msg_m = self.check_pose_interference(
                        self.mj_data.qpos[self._qpos_adrs],
                        active_mjcf_names=active_mjcf,
                        use_xml_limits=bool(self.use_xml_limits),
                    )
                    ok_des, clr_d, msg_d = self.check_pose_interference(
                        q_target,
                        active_mjcf_names=active_mjcf,
                        use_xml_limits=bool(self.use_xml_limits),
                    )
                    self.last_interference_ok = ok_meas and ok_des
                    self.last_interference_mm = min(clr_m, clr_d)
                    self.last_interference_msg = msg_m if not ok_meas else (msg_d if not ok_des else msg_m)
                    if not self.last_interference_ok:
                        self.trigger_estop(reason=f"镜像控制干涉拦截: {self.last_interference_msg}")
            elif (
                self.hw_mirror is not None
                and self.hw_mirror.pd_trip_reason.startswith("PD 保护触发:")
                and not self.estop_active
            ):
                self.estop_active = True
                self.estop_reason = self.hw_mirror.pd_trip_reason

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
                            lo, hi = self.get_joint_bounds_rad(self.pace_cfg.by_mjcf[name])
                            q_des[i] = max(lo, min(hi, float(q_des[i])))
                    q_target = q_des
                    # Kinematic direct tracking in IN_AIR with smooth first-order response
                    q_now = self.mj_data.qpos[self._qpos_adrs]
                    alpha = min(1.0, self.dt / 0.025)
                    q_next = q_now + alpha * (q_des - q_now)
                    self.mj_data.qvel[self._qvel_adrs] = (q_next - q_now) / self.dt
                    self.mj_data.qpos[self._qpos_adrs] = q_next
                    if preview and preview.source == "SIMULATED" and preview.running:
                        preview.advance(self.dt)
                        i = preview.idx
                        exp_name = "BAM " + preview.model.__class__.__name__ + " " + preview.settings["model"]
                        q_target[i] = preview.goal(preview.t)
                        self.mj_data.qpos[self._qpos_adrs[i]] = preview.q
                        self.mj_data.qvel[self._qvel_adrs[i]] = preview.v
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
                                lo, hi = self.get_joint_bounds_rad(self.pace_cfg.by_mjcf[name])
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
                if self._hoist_weld_id >= 0:
                    self.mj_data.eq_active[self._hoist_weld_id] = 0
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

        elif self.mode == TwinMode.SIM_PD_TUNE:
            exp_name = f"sim_pd:{self.pd_tuner.active_joint}({self.pd_tuner.waveform})"
            plan = self.pd_tuner.build_control_plan(float(self.mj_data.time), is_real=False)
            q_target = self.pd_tuner.build_full_23dof_targets(plan)
            controlled_idxs = {cmd.idx for cmd in plan.values()}
            if self._hoist_weld_id >= 0:
                self.mj_data.eq_active[self._hoist_weld_id] = 1
            if not self.paused:
                for _ in range(max(1, substeps)):
                    plan = self.pd_tuner.build_control_plan(float(self.mj_data.time), is_real=False)
                    q_target = self.pd_tuner.build_full_23dof_targets(plan)
                    # Keep base_link welded to hoist (1g real gravity acts on all limbs!)
                    # Hold non-controlled joints completely calm at their target so ONLY the tuned
                    # joint + its serial chain move dynamically (eliminates whole-body jitter!)
                    for i in range(NUM_DOF):
                        if i not in controlled_idxs:
                            self.mj_data.qpos[self._qpos_adrs[i]] = q_target[i]
                            self.mj_data.qvel[self._qvel_adrs[i]] = 0.0

                    q_now = self.mj_data.qpos[self._qpos_adrs]
                    dq_now = self.mj_data.qvel[self._qvel_adrs]

                    tau = np.zeros(NUM_DOF, dtype=np.float64)
                    for cmd in plan.values():
                        tau[cmd.idx] = cmd.kp * (cmd.q_des_rad - q_now[cmd.idx]) - cmd.kd * dq_now[cmd.idx]
                    if self._pulse_joint_idx >= 0 and float(self.mj_data.time) <= self._pulse_until_s:
                        tau[self._pulse_joint_idx] += self._pulse_tau_nm
                    else:
                        self._pulse_joint_idx = -1
                    tau = np.clip(tau, -self.effort_limit, self.effort_limit)
                    self.mj_data.ctrl[self._ctrl_ids] = tau

                    # Apply mjswan-style direct mouse-drag force at clicked point on body
                    self.mj_data.xfrc_applied[:] = 0.0
                    if self._drag_body_id >= 0 and self._drag_target_w is not None:
                        bpos = np.asarray(self.mj_data.xpos[self._drag_body_id], dtype=np.float64)
                        brot = np.asarray(self.mj_data.xmat[self._drag_body_id], dtype=np.float64).reshape(3, 3)
                        anchor_w = bpos + brot @ self._drag_local_pt
                        com_w = np.asarray(self.mj_data.xipos[self._drag_body_id], dtype=np.float64)
                        f_w = self._drag_stiffness * (self._drag_target_w - anchor_w)
                        fnorm = float(np.linalg.norm(f_w))
                        if fnorm > self._drag_max_force_n:
                            f_w = f_w * (self._drag_max_force_n / fnorm)
                        self._last_drag_force_w = f_w
                        self.mj_data.xfrc_applied[self._drag_body_id, :3] = f_w
                        self.mj_data.xfrc_applied[self._drag_body_id, 3:6] = np.cross(anchor_w - com_w, f_w)
                    else:
                        self._last_drag_force_w[:] = 0.0

                    mujoco.mj_step(self.mj_model, self.mj_data)
                    for i in range(NUM_DOF):
                        if i not in controlled_idxs:
                            self.mj_data.qpos[self._qpos_adrs[i]] = q_target[i]
                            self.mj_data.qvel[self._qvel_adrs[i]] = 0.0
                mujoco.mj_forward(self.mj_model, self.mj_data)
            else:
                self._place_floating_base(
                    np.array([0.0, 0.0, self.mount_height], dtype=np.float64),
                    np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64),
                )
                mujoco.mj_forward(self.mj_model, self.mj_data)
            active_mjcf = {cmd.mjcf_name for cmd in plan.values()}
            ok_i, clr_mm, msg_i = self.check_pose_interference(
                self.mj_data.qpos[self._qpos_adrs],
                active_mjcf_names=active_mjcf,
                use_xml_limits=bool(self.pd_tuner.use_xml_limits),
                whole_pose=self.pd_tuner.pose_name is not None,
            )
            self.last_interference_ok = ok_i
            self.last_interference_mm = clr_mm
            self.last_interference_msg = msg_i

        elif self.mode == TwinMode.REAL_PD_TUNE:
            exp_name = f"real_pd:{self.pd_tuner.active_joint}({self.pd_tuner.waveform})"
            base_quat = (
                imu_read.quat_wxyz
                if (self.use_imu_in_mirror and imu_read.connected)
                else np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
            )
            self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), base_quat)
            if hw_snap is not None and hw_snap["summary"].connected:
                q_cur = self.mj_data.qpos[self._qpos_adrs].copy()
                on_mask = hw_snap["joint_online"]
                q_cur[on_mask] = hw_snap["joint_pos"][on_mask]
                self.mj_data.qpos[self._qpos_adrs] = q_cur
                self.mj_data.qvel[self._qvel_adrs] = hw_snap["joint_vel"]
            plan = self.pd_tuner.build_control_plan(now, is_real=True, advance_pose=not self.paused)
            q_target = self.pd_tuner.build_full_23dof_targets(plan)
            self.servos.mirror(self, q_target)
            mujoco.mj_forward(self.mj_model, self.mj_data)
            active_mjcf = {cmd.mjcf_name for cmd in plan.values()}
            use_xml = bool(self.pd_tuner.use_xml_limits)

            q_meas_all = self.mj_data.qpos[self._qpos_adrs]
            q_des_check = q_meas_all.copy()
            for cmd in plan.values():
                q_des_check[cmd.idx] = cmd.q_des_rad

            ok_meas, clr_m, msg_m = self.check_pose_interference(
                q_meas_all,
                active_mjcf_names=active_mjcf,
                use_xml_limits=use_xml,
                whole_pose=self.pd_tuner.pose_name is not None,
            )
            ok_des, clr_d, msg_d = self.check_pose_interference(
                q_des_check,
                active_mjcf_names=active_mjcf,
                use_xml_limits=use_xml,
                whole_pose=self.pd_tuner.pose_name is not None,
            )
            bypass_pose_guard = (
                self.pd_tuner.pose_name is not None and not self.pd_tuner.pose_limit_protection
            )
            self.last_interference_ok = True if bypass_pose_guard else (ok_meas and ok_des)
            self.last_interference_mm = min(clr_m, clr_d)
            raw_int_msg = msg_m if not ok_meas else (msg_d if not ok_des else msg_m)
            self.last_interference_msg = (
                f"限位/干涉保护已关 ({raw_int_msg})" if bypass_pose_guard else raw_int_msg
            )

            if self.hw_mirror is not None and self.hw_mirror.pd_active:
                if not self.last_interference_ok:
                    self.trigger_estop(reason=f"仿真实时干涉拦截: {self.last_interference_msg}")
                elif not self.paused:
                    self.hw_mirror.update_pd_targets(plan)
            elif self.hw_mirror is not None and self.hw_mirror.pd_trip_reason and not self.estop_active:
                self.pd_tuner.cancel_pose()
                self.estop_active = True
                self.estop_reason = self.hw_mirror.pd_trip_reason

        elif self.mode == TwinMode.PACE_REMOTE:
            exp_name = f"pace_remote:{self._pace_remote_label}"
            self._place_floating_base(np.array([0.0, 0.0, self.mount_height]), np.array([1.0, 0.0, 0.0, 0.0]))
            if self._pace_remote_rig is not None:
                self._sync_pace_remote_to_mjdata()
                q_target = self._pace_remote_q_target.copy()
                self.mj_data.qfrc_applied[self._qvel_adrs] = self._pace_remote_tau
            else:
                q_target = self.mj_data.qpos[self._qpos_adrs].copy()
            mujoco.mj_forward(self.mj_model, self.mj_data)

        elif self.mode == TwinMode.DEPLOY_REMOTE:
            exp_name = f"deploy:{self._deploy_label}"
            if self._deploy_rig is not None:
                self._sync_deploy_rig_to_mjdata()
                q_target = self._deploy_q_target.copy()
            elif self._deploy_mirror_state is not None:
                self._sync_deploy_mirror_to_mjdata()
                q_target = self._deploy_q_target.copy()
            else:
                q_target = self.mj_data.qpos[self._qpos_adrs].copy()
            mujoco.mj_forward(self.mj_model, self.mj_data)
            if self._deploy_rig is not None or self._deploy_mirror_state is not None or not imu_read.connected:
                sim_q = quat_normalize(self.mj_data.qpos[3:7])
                imu_read = ImuReading(
                    connected=True,
                    source="deploy_sim" if self._deploy_rig is not None else "deploy_mirror",
                    timestamp_s=now,
                    rate_hz=50.0,
                    quat_wxyz=sim_q,
                    euler_rpy_rad=quat_to_euler_rpy(sim_q),
                    gyro_rad_s=self.mj_data.qvel[3:6].copy(),
                    acc_m_s2=np.array([0.0, 0.0, 9.81], dtype=np.float64),
                )

        snap = self._pack_snapshot(now, imu_read, hw_snap, q_target, exp_name)
        if self.mode == TwinMode.DEPLOY_REMOTE and (self._deploy_rig is not None or self._deploy_mirror_state is not None):
            snap.joint_tau = self._deploy_tau.copy()
        if self.mode == TwinMode.PACE_REMOTE and self._pace_remote_rig is not None:
            snap.joint_tau = self._pace_remote_tau.copy()
        elif self.mode == TwinMode.SYNC_MIRROR and self._pace_remote_rig is not None and self._pace_remote_backend == "hardware":
            snap.joint_tau = self._pace_remote_tau.copy()
            if self._pace_hw_last_fb:
                max_mos = 0.0
                max_rot = 0.0
                for jname, fb in self._pace_hw_last_fb.items():
                    j = self.pace_cfg.by_name.get(jname)
                    if j is None:
                        continue
                    idx = MJCF_TO_IDX[j.mjcf_name]
                    snap.joint_online[idx] = bool(fb.fresh)
                    snap.joint_temp_mos[idx] = float(fb.t_mos)
                    snap.joint_temp_rotor[idx] = float(fb.t_rotor)
                    snap.joint_err[idx] = int(fb.err)
                    max_mos = max(max_mos, float(fb.t_mos))
                    max_rot = max(max_rot, float(fb.t_rotor))
                snap.hw_summary.connected = True
                snap.hw_summary.source = "dmcan_fd(pace_sync)"
                snap.hw_summary.poll_hz = 200.0
                snap.hw_summary.online_total = len(self._pace_hw_last_fb)
                snap.hw_summary.max_mos_temp_c = max_mos
                snap.hw_summary.max_rotor_temp_c = max_rot
        self._last_snapshot = snap
        return snap

    # ------------------------------------------------------------------
    # Remote PACE Identification Interface (supports both Twin Sim & Real Hardware in SYNC_MIRROR)
    # ------------------------------------------------------------------
    def _sync_pace_feedback_to_mjdata(self, fb_map: dict[str, Any]) -> None:
        """Mirror real hardware MotorFeedback map directly onto live 3D MjData."""
        if not fb_map:
            return
        q_full = self.mj_data.qpos[self._qpos_adrs].copy()
        dq_full = self.mj_data.qvel[self._qvel_adrs].copy()
        tau_full = self._pace_remote_tau.copy()
        for jname, fb in fb_map.items():
            j = self.pace_cfg.by_name.get(jname)
            if j is None:
                continue
            idx = MJCF_TO_IDX[j.mjcf_name]
            q_full[idx] = float(fb.q_robot)
            dq_full[idx] = float(fb.dq_robot)
            tau_full[idx] = float(fb.tau_robot)
        self.mj_data.qpos[self._qpos_adrs] = q_full
        self.mj_data.qvel[self._qvel_adrs] = dq_full
        self._pace_remote_tau = tau_full

    def _sync_pace_remote_to_mjdata(self) -> None:
        """Mirror internal MujocoPaceRig state onto the live 3D Digital Twin MjData."""
        rig = self._pace_remote_rig
        if rig is None:
            return
        if self._pace_remote_backend == "hardware":
            self._sync_pace_feedback_to_mjdata(self._pace_hw_last_fb)
            return
        q_full = self.presets["hanging_neutral"][0].copy()
        dq_full = np.zeros(NUM_DOF, dtype=np.float64)
        tau_full = np.zeros(NUM_DOF, dtype=np.float64)
        for i, j in enumerate(rig.joints):
            idx = MJCF_TO_IDX[j.mjcf_name]
            q_full[idx] = float(rig.data.qpos[rig.qadr[i]] - rig.bias[i])
            dq_full[idx] = float(rig.data.qvel[rig.vadr[i]])
            tau_full[idx] = float(rig.last_torque[i])
        self.mj_data.qpos[self._qpos_adrs] = q_full
        self.mj_data.qvel[self._qvel_adrs] = dq_full
        self._pace_remote_tau = tau_full

    @staticmethod
    def _feedback_to_dict(fb_map: dict[str, Any]) -> dict[str, dict[str, Any]]:
        return {
            name: {
                "joint_name": fb.joint_name,
                "q_motor": float(fb.q_motor),
                "dq_motor": float(fb.dq_motor),
                "tau_motor": float(fb.tau_motor),
                "q_robot": float(fb.q_robot),
                "dq_robot": float(fb.dq_robot),
                "tau_robot": float(fb.tau_robot),
                "err": int(fb.err),
                "t_mos": float(fb.t_mos),
                "t_rotor": float(fb.t_rotor),
                "age_ms": float(fb.age_ms),
                "fresh": bool(fb.fresh),
            }
            for name, fb in fb_map.items()
        }

    def pace_remote_set_sim_params(self, params: dict[str, Any] | None) -> dict[str, Any]:
        """Configure simulated ground-truth actuator parameters for PACE verification on Digital Twin."""
        with self._mj_lock:
            self._pace_remote_sim_params = dict(params) if params is not None else None
            if self._pace_remote_rig is not None and self._pace_remote_sim_params is not None:
                self._apply_pace_sim_params_to_rig(self._pace_remote_rig, self._pace_remote_sim_params)
            return self.pace_remote_status()

    @staticmethod
    def _apply_pace_sim_params_to_rig(rig: Any, spec: dict[str, Any]) -> None:
        n = len(rig.joints)
        def _expand(key: str, default_val: float) -> list[float]:
            val = spec.get(key, default_val)
            if isinstance(val, (list, tuple)):
                if len(val) == n:
                    return [float(x) for x in val]
                return [float(val[0]) if val else default_val] * n
            if isinstance(val, dict):
                return [float(val.get(j.name, val.get(j.mjcf_name, default_val))) for j in rig.joints]
            return [float(val)] * n

        # Support either explicit parameter vectors or scalar/scale presets
        if "armature" in spec or "damping" in spec or "friction" in spec or "bias" in spec or "delay_steps" in spec:
            defaults_arm = [float(rig.model.dof_armature[rig.vadr[i]]) for i in range(n)]
            arm = [
                float(spec["armature"][i]) if isinstance(spec.get("armature"), list) and len(spec["armature"]) == n
                else float(spec.get("armature_scale", 1.0)) * defaults_arm[i]
                if "armature" not in spec else float(spec["armature"])
                for i in range(n)
            ]
            params = {
                "armature": arm,
                "damping": _expand("damping", 0.12),
                "friction": _expand("friction", 0.10),
                "bias": _expand("bias", 0.0),
                "delay_steps": int(spec.get("delay_steps", 2)),
            }
            rig.set_parameters(params)

    def pace_remote_open(
        self,
        joint_names: list[str],
        *,
        backend: str = "twin_sim",
        dt: float = 0.005,
        physics_dt: float = 0.001,
        sim_params: dict[str, Any] | None = None,
        label: str = "",
    ) -> dict[str, Any]:
        """Open a remote PACE session (either `twin_sim` in PACE_REMOTE or real `hardware` in SYNC_MIRROR)."""
        from .pace_rig import MujocoPaceRig

        backend_key = str(backend or "twin_sim").strip()
        if backend_key not in ("twin_sim", "hardware"):
            raise ValueError(f"未知 PACE 远程后端: {backend_key}")

        with self._mj_lock:
            if self.bam and self.bam.running:
                raise ValueError("请先停止 BAM 预览")
            self.servos.release()
            if self._pace_remote_rig is not None:
                self.pace_remote_close()
            if self.hw_mirror is not None and self.hw_mirror.pd_active:
                self.hw_mirror.disarm_pd_control(reason="进入 PACE 远程控制前自动失能原有控制")
            self.clear_estop()
            self.pd_tuner.cancel_pose()
            joints = [self.pace_cfg.get_joint(n) for n in joint_names]

            if backend_key == "hardware":
                # Pause Digital Twin's background CAN mirror so DMCanFDRig claims USB2CANFD_D cleanly without conflict
                was_conn = bool(self.hw_mirror is not None and self.hw_mirror.get_snapshot()["summary"].connected)
                if was_conn and self.hw_mirror is not None:
                    self.hw_mirror.stop()
                from common.hardware_io import DMCanFDRig  # type: ignore

                rig = DMCanFDRig(self.pace_cfg, joints)
                try:
                    rig.open()
                except Exception:
                    if was_conn and self.hw_mirror is not None:
                        try:
                            self.hw_mirror.start()
                        except Exception:
                            pass
                    raise
                self._pace_hw_resume_mirror = was_conn
                self._pace_remote_backend = "hardware"
                self._pace_remote_rig = rig
                self._pace_remote_joints = joints
                self._pace_remote_step_count = 0
                self._pace_remote_label = label or f"{len(joints)}dof"
                self.sync_paused = False
                self.mode = TwinMode.SYNC_MIRROR
                fb = rig.refresh_all(wait_ms=4.0)
                self._pace_hw_last_fb = fb
                self._pace_remote_q_target = self.mj_data.qpos[self._qpos_adrs].copy()
                self._sync_pace_feedback_to_mjdata(fb)
                for j in joints:
                    if j.name in fb:
                        self._pace_remote_q_target[MJCF_TO_IDX[j.mjcf_name]] = float(fb[j.name].q_robot)
                mujoco.mj_forward(self.mj_model, self.mj_data)
                return {
                    "ok": True,
                    "backend_name": "hardware",
                    "mode": self.mode.value,
                    "joints": [j.name for j in joints],
                    "dt": float(dt),
                    "feedback": self._feedback_to_dict(fb),
                }

            rig = MujocoPaceRig(self.pace_cfg, joints, dt=float(dt), physics_dt=float(physics_dt))
            active_params = sim_params if sim_params is not None else self._pace_remote_sim_params
            if active_params is not None:
                self._apply_pace_sim_params_to_rig(rig, active_params)
                rig.reset()
            rig.open()
            self._pace_hw_resume_mirror = False
            self._pace_hw_last_fb = {}
            self._pace_remote_backend = "twin_sim"
            self._pace_remote_rig = rig
            self._pace_remote_joints = joints
            self._pace_remote_q_target = self.presets["hanging_neutral"][0].copy()
            for j in joints:
                self._pace_remote_q_target[MJCF_TO_IDX[j.mjcf_name]] = float(j.chirp_center_rad)
            self._pace_remote_step_count = 0
            self._pace_remote_label = label or f"{len(joints)}dof"
            self.mode = TwinMode.PACE_REMOTE
            self._sync_pace_remote_to_mjdata()
            mujoco.mj_forward(self.mj_model, self.mj_data)
            return {
                "ok": True,
                "backend_name": "mujoco_twin_remote",
                "mode": self.mode.value,
                "joints": [j.name for j in joints],
                "dt": float(dt),
                "feedback": self._feedback_to_dict(rig.refresh_all()),
            }

    def pace_remote_refresh_all(self, wait_ms: float = 0.0) -> dict[str, Any]:
        with self._mj_lock:
            if self._pace_remote_rig is None:
                raise RuntimeError("PACE 远程会话尚未打开，请先调用 /api/pace/open")
            fb = self._pace_remote_rig.refresh_all(wait_ms=wait_ms)
            if self._pace_remote_backend == "hardware":
                self._pace_hw_last_fb = fb
            self._sync_pace_remote_to_mjdata()
            return {"ok": True, "feedback": self._feedback_to_dict(fb)}

    def pace_remote_switch_mit_mode(self, joint_names: list[str] | None = None) -> dict[str, Any]:
        with self._mj_lock:
            if self._pace_remote_rig is None:
                raise RuntimeError("PACE 远程会话尚未打开")
            res = self._pace_remote_rig.switch_mit_mode(joint_names)
            return {"ok": True, "switched": res}

    def pace_remote_enable_joints(self, joint_names: list[str] | None = None) -> dict[str, Any]:
        with self._mj_lock:
            if self._pace_remote_rig is None:
                raise RuntimeError("PACE 远程会话尚未打开")
            if self.estop_active:
                raise RuntimeError(f"数字孪生处于急停状态: {self.estop_reason}")
            self._pace_remote_rig.enable_joints(joint_names)
            enabled = sorted(getattr(self._pace_remote_rig, "enabled", joint_names or [j.name for j in self._pace_remote_joints]))
            return {"ok": True, "enabled": enabled}

    def pace_remote_send_mit_robot(self, commands: dict[str, list[float]], wait_ms: float = 0.0) -> dict[str, Any]:
        # Fast lock-free-of-Viser path for real hardware: NEVER block 200 Hz CAN I/O
        # on self._mj_lock (which Viser's 60 Hz 3D scene update holds for ~15-25 ms).
        if self._pace_remote_backend == "hardware":
            with self._pace_hw_io_lock:
                rig = self._pace_remote_rig
                if rig is None:
                    raise RuntimeError("PACE 远程会话尚未打开")
                if self.estop_active:
                    rig.disable_all(repeats=3)
                    raise RuntimeError(f"数字孪生急停已触发: {self.estop_reason}")
                parsed = {
                    name: (float(v[0]), float(v[1]), float(v[2]), float(v[3]), float(v[4]))
                    for name, v in commands.items()
                }
                fb = rig.send_mit_robot(parsed, wait_ms=float(wait_ms))
                self._pace_hw_last_fb = fb
                for name, (_, _, q_des, _, _) in parsed.items():
                    j = self.pace_cfg.by_name.get(name)
                    if j is not None:
                        self._pace_remote_q_target[MJCF_TO_IDX[j.mjcf_name]] = q_des
                self._pace_remote_step_count += 1
                step_now = self._pace_remote_step_count
            if self._mj_lock.acquire(blocking=False):
                try:
                    self._sync_pace_remote_to_mjdata()
                finally:
                    self._mj_lock.release()
            return {"ok": True, "step": step_now, "feedback": self._feedback_to_dict(fb)}

        with self._mj_lock:
            if self._pace_remote_rig is None:
                raise RuntimeError("PACE 远程会话尚未打开")
            if self.estop_active:
                self._pace_remote_rig.disable_all(repeats=3)
                raise RuntimeError(f"数字孪生急停已触发: {self.estop_reason}")
            parsed = {
                name: (float(v[0]), float(v[1]), float(v[2]), float(v[3]), float(v[4]))
                for name, v in commands.items()
            }
            for name, (_, _, q_des, _, _) in parsed.items():
                j = self.pace_cfg.by_name.get(name)
                if j is not None:
                    self._pace_remote_q_target[MJCF_TO_IDX[j.mjcf_name]] = q_des
            fb = self._pace_remote_rig.send_mit_robot(parsed, wait_ms=float(wait_ms))
            self._pace_remote_step_count += 1
            self._sync_pace_remote_to_mjdata()
            return {"ok": True, "step": self._pace_remote_step_count, "feedback": self._feedback_to_dict(fb)}

    def pace_remote_disable_all(self, repeats: int = 3) -> dict[str, Any]:
        if self._pace_remote_backend == "hardware":
            with self._pace_hw_io_lock:
                rig = self._pace_remote_rig
                if rig is None:
                    return {"ok": True, "feedback": {}}
                fb = rig.disable_all(repeats=repeats)
                self._pace_hw_last_fb = fb
            if self._mj_lock.acquire(blocking=False):
                try:
                    self._sync_pace_remote_to_mjdata()
                finally:
                    self._mj_lock.release()
            return {"ok": True, "feedback": self._feedback_to_dict(fb)}
        with self._mj_lock:
            if self._pace_remote_rig is None:
                return {"ok": True, "feedback": {}}
            fb = self._pace_remote_rig.disable_all(repeats=repeats)
            self._sync_pace_remote_to_mjdata()
            return {"ok": True, "feedback": self._feedback_to_dict(fb)}

    def pace_remote_clear_faults(self, joint_names: list[str] | None = None) -> dict[str, Any]:
        with self._mj_lock:
            if self._pace_remote_rig is not None:
                self._pace_remote_rig.clear_faults(joint_names)
            return {"ok": True}

    def pace_remote_read_registers(self, joint_name: str) -> dict[str, Any]:
        with self._mj_lock:
            if self._pace_remote_rig is not None and self._pace_remote_backend == "hardware":
                regs = self._pace_remote_rig.read_registers(joint_name)
                return {"ok": True, "registers": regs}
            j = self.pace_cfg.get_joint(joint_name)
            lim = j.mit_limits
            regs = {
                "CTRL_MODE": 1,
                "PMAX": lim.p_max if lim else 12.5,
                "VMAX": lim.v_max if lim else 30.0,
                "TMAX": lim.t_max if lim else 10.0,
                "TIMEOUT": 500,
            }
            return {"ok": True, "registers": regs}

    def pace_remote_close(self) -> dict[str, Any]:
        with self._mj_lock:
            resume_hw = self._pace_hw_resume_mirror
            self._pace_hw_resume_mirror = False
            if self._pace_remote_rig is not None:
                try:
                    self._pace_remote_rig.disable_all(repeats=3)
                    self._pace_remote_rig.close()
                except Exception:
                    pass
                self._pace_remote_rig = None
                self._pace_remote_joints = []
            self._pace_hw_last_fb = {}
            self._pace_remote_backend = "twin_sim"
            self._pace_remote_label = "idle"
            if resume_hw and self.hw_mirror is not None:
                try:
                    self.hw_mirror.start()
                except Exception:
                    pass
            return {"ok": True}

    def pace_remote_status(self) -> dict[str, Any]:
        with self._mj_lock:
            rig = self._pace_remote_rig
            applied = None
            if rig is not None and self._pace_remote_backend == "twin_sim" and hasattr(rig, "model"):
                applied = {
                    "armature": [round(float(rig.model.dof_armature[rig.vadr[i]]), 6) for i in range(len(rig.joints))],
                    "damping": [round(float(rig.model.dof_damping[rig.vadr[i]]), 5) for i in range(len(rig.joints))],
                    "friction": [round(float(rig.model.dof_frictionloss[rig.vadr[i]]), 5) for i in range(len(rig.joints))],
                    "bias": [round(float(rig.bias[i]), 5) for i in range(len(rig.joints))],
                    "delay_steps": int(rig.delay_steps),
                }
            hw_summary = self.hw_mirror.get_snapshot()["summary"] if self.hw_mirror is not None else None
            return {
                "ok": True,
                "mode": self.mode.value,
                "mode_label": self.mode.label_zh,
                "remote_backend": self._pace_remote_backend,
                "session_open": rig is not None,
                "joints": [j.name for j in self._pace_remote_joints],
                "enabled_joints": sorted(getattr(rig, "enabled", [])) if rig is not None else [],
                "step_count": self._pace_remote_step_count,
                "estop_active": bool(self.estop_active),
                "estop_reason": self.estop_reason,
                "use_xml_limits": bool(self.use_xml_limits),
                "hw_mirror_connected": bool(hw_summary.connected) if hw_summary is not None else False,
                "hw_mirror_online_total": int(hw_summary.online_total) if hw_summary is not None else 0,
                "sim_params_configured": self._pace_remote_sim_params,
                "sim_params_applied": applied,
            }

    # ------------------------------------------------------------------
    # Stage 05 Deploy Simulation & Real-Robot Mirror RPC methods
    # ------------------------------------------------------------------
    def _sync_deploy_rig_to_mjdata(self) -> None:
        rig = self._deploy_rig
        if rig is None:
            return
        self.mj_data.qpos[0:7] = rig.data.qpos[0:7]
        self.mj_data.qvel[0:6] = rig.data.qvel[0:6]
        for i, mjcf_name in enumerate(rig.joint_names):
            idx = MJCF_TO_IDX.get(mjcf_name)
            if idx is None:
                continue
            self.mj_data.qpos[self._qpos_adrs[idx]] = rig.data.qpos[rig.qpos_adr[i]]
            self.mj_data.qvel[self._qvel_adrs[idx]] = rig.data.qvel[rig.dof_adr[i]]
            self._deploy_tau[idx] = float(rig.data.actuator_force[rig.act_ids[i]])
        self._deploy_q_target = rig.last_q_target.copy()
        self.mj_data.time = float(rig.data.time)

    def _sync_deploy_mirror_to_mjdata(self) -> None:
        st = self._deploy_mirror_state
        if not st:
            return
        if "base_pos_w" in st and len(st["base_pos_w"]) == 3:
            self.mj_data.qpos[0:3] = np.asarray(st["base_pos_w"], dtype=np.float64)
        else:
            self.mj_data.qpos[0:3] = np.array([0.0, 0.0, 0.45], dtype=np.float64)
        if "quat_wxyz" in st and len(st["quat_wxyz"]) == 4:
            self.mj_data.qpos[3:7] = quat_normalize(st["quat_wxyz"])
        if "q_policy" in st and len(st["q_policy"]) == NUM_DOF:
            self.mj_data.qpos[self._qpos_adrs] = np.asarray(st["q_policy"], dtype=np.float64)
        if "dq_policy" in st and len(st["dq_policy"]) == NUM_DOF:
            self.mj_data.qvel[self._qvel_adrs] = np.asarray(st["dq_policy"], dtype=np.float64)
        if "tau_policy" in st and len(st["tau_policy"]) == NUM_DOF:
            self._deploy_tau = np.asarray(st["tau_policy"], dtype=np.float64)
        if "q_target_policy" in st and len(st["q_target_policy"]) == NUM_DOF:
            self._deploy_q_target = np.asarray(st["q_target_policy"], dtype=np.float64)
        self.mj_data.qvel[0:6] = 0.0

    def _is_real_hw_mirror(self) -> bool:
        if self.hw_mirror is None or self.deploy_only:
            return False
        from .hardware_bridge import MockHardwareMirror

        return not isinstance(self.hw_mirror, MockHardwareMirror)

    def _require_deploy_available(self, *, release_readonly: bool = False) -> None:
        if self.estop_active:
            raise RuntimeError("孪生急停已锁存，请先在孪生端解除")
        if self._pace_remote_rig is not None:
            raise RuntimeError("PACE 会话占用中，请先断开 PACE")
        if self.bam is not None and getattr(self.bam, "running", False):
            raise RuntimeError("BAM 辨识实验占用中，请先停止 BAM")

        real_hw = self._is_real_hw_mirror()
        if real_hw and self.hw_mirror.pd_active:
            raise RuntimeError("实机电机 PD 使能占用中，请先在数字孪生端失能并断开")
        if self.servos.connected and (
            self.servos.claimed or self.servos.unconfirmed or self.servos.bam_record is not None
        ):
            raise RuntimeError("实机舵机扭矩或实验占用中，请先在数字孪生端释放扭矩并断开")

        if release_readonly:
            # Passive read-only monitors (e.g. auto-connected DSPower TTL on launch,
            # or read-only CAN polling with no torque enabled) can be cleanly closed
            # without touching physical torque so Stage 05 deploy/mirror can connect.
            if self.servos.connected:
                self.servos.close()
            if real_hw and self.hw_mirror.get_snapshot()["summary"].connected:
                self.hw_mirror.stop()
        elif self.servos.connected or (real_hw and self.hw_mirror.get_snapshot()["summary"].connected):
            raise RuntimeError("实机硬件连接占用中，请先在数字孪生端断开")

    def deploy_remote_open(
        self,
        *,
        posture: str = "biped",
        bundle_dir: str | None = None,
        head_backlash: bool = True,
        head_backlash_deg: float = 1.0,
        label: str = "l0_sim",
    ) -> dict[str, Any]:
        from .deploy_sim_rig import DeploySimRig

        with self._mj_lock:
            self._require_deploy_available(release_readonly=True)
            if self._deploy_rig is not None:
                raise RuntimeError("已有孪生控制会话，请先断开")
            kwargs: dict[str, Any] = {
                "start_posture": posture,
                "head_backlash": bool(head_backlash),
                "head_backlash_deg": float(head_backlash_deg),
            }
            if bundle_dir:
                kwargs["bundle_dir"] = bundle_dir
            self._deploy_rig = DeploySimRig(**kwargs)
            self._deploy_mirror_state = None
            self._deploy_label = label
            self.paused = False
            self.mode = TwinMode.DEPLOY_REMOTE
            self._sync_deploy_rig_to_mjdata()
            mujoco.mj_forward(self.mj_model, self.mj_data)
            state = self._deploy_rig.get_hardware_state()
            return {"ok": True, "mode": self.mode.value, "state": state}

    def deploy_remote_reset(self, posture: str = "biped") -> dict[str, Any]:
        with self._mj_lock:
            self._require_deploy_available()
            if self._deploy_rig is None:
                raise RuntimeError("孪生已断开")
            self.paused = False
            state = self._deploy_rig.reset(posture)
            self._sync_deploy_rig_to_mjdata()
            mujoco.mj_forward(self.mj_model, self.mj_data)
            return {"ok": True, "state": state}

    def deploy_remote_enable(self, joint_names: list[str] | None = None) -> dict[str, Any]:
        with self._mj_lock:
            if self._deploy_rig is None:
                raise RuntimeError("Deploy simulation rig not open; call /api/deploy/open first")
            if self.estop_active:
                raise RuntimeError(f"数字孪生急停生效中: {self.estop_reason}")
            enabled = self._deploy_rig.enable_motors(joint_names)
            return {"ok": True, "enabled": enabled}

    def deploy_remote_disable_all(self, repeats: int = 3) -> dict[str, Any]:
        with self._mj_lock:
            if self._deploy_rig is None:
                return {"ok": True, "state": None}
            state = self._deploy_rig.disable_all(repeats=repeats)
            self._sync_deploy_rig_to_mjdata()
            return {"ok": True, "state": state}

    def deploy_remote_set_servo_torque(self, servo_ids: list[int] | None, enabled: bool) -> dict[str, Any]:
        with self._mj_lock:
            if self._deploy_rig is None:
                raise RuntimeError("Deploy simulation rig not open")
            if enabled:
                self._require_deploy_available()
            status = self._deploy_rig.set_servo_torque(servo_ids, enabled)
            return {"ok": True, "servo_torque": {str(k): v for k, v in status.items()}}

    def deploy_remote_step(
        self,
        dm_commands: dict[str, list[float]] | None = None,
        servo_targets: dict[str, float] | None = None,
        *,
        substeps: int = 1,
        servo_mode: str | None = None,
        torque_scale: float = 1.0,
    ) -> dict[str, Any]:
        with self._mj_lock:
            if self._deploy_rig is None:
                raise RuntimeError("Deploy simulation rig not open; call /api/deploy/open first")
            if self.estop_active:
                state = self._deploy_rig.disable_all(repeats=3)
                return {"ok": False, "estop_active": True, "error": self.estop_reason, "state": state}
            state = self._deploy_rig.step_mit(
                dm_commands,
                servo_targets,
                substeps=substeps,
                servo_mode=servo_mode,
                torque_scale=torque_scale,
            )
            self._sync_deploy_rig_to_mjdata()
            mujoco.mj_forward(self.mj_model, self.mj_data)
            return {"ok": True, "state": state}

    def deploy_remote_mirror_push(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._mj_lock:
            self._require_deploy_available(release_readonly=True)
            if self._deploy_rig is not None:
                raise RuntimeError("仿真正在占用孪生，拒绝覆盖")
            for key, size in (("q_policy", NUM_DOF), ("q_target_policy", NUM_DOF), ("tau_policy", NUM_DOF),
                              ("dq_policy", NUM_DOF), ("quat_wxyz", 4), ("base_pos_w", 3)):
                if key in payload or key in ("q_policy", "quat_wxyz"):
                    value = np.asarray(payload.get(key), dtype=np.float64)
                    if value.shape != (size,) or not np.isfinite(value).all():
                        raise ValueError(f"镜像数据无效 {key}")
            if abs(np.linalg.norm(payload["quat_wxyz"]) - 1) > 0.05:
                raise ValueError("镜像姿态无效")
            self._deploy_mirror_state = dict(payload)
            self._deploy_label = str(payload.get("label", "real_mirror"))
            if self._deploy_rig is None:
                if self.mode != TwinMode.DEPLOY_REMOTE:
                    self.mode = TwinMode.DEPLOY_REMOTE
                self._sync_deploy_mirror_to_mjdata()
                mujoco.mj_forward(self.mj_model, self.mj_data)
            return {"ok": True, "mode": self.mode.value}

    def deploy_remote_read_registers(self, joint_name: str) -> dict[str, Any]:
        with self._mj_lock:
            if self._deploy_rig is None:
                raise RuntimeError("Deploy simulation rig not open")
            return {"ok": True, "registers": self._deploy_rig.read_registers(joint_name)}

    def deploy_remote_status(self) -> dict[str, Any]:
        with self._mj_lock:
            rig = self._deploy_rig
            return {
                "ok": True,
                "mode": self.mode.value,
                "mode_label": self.mode.label_zh,
                "deploy_sim_open": rig is not None,
                "mirror_active": self._deploy_mirror_state is not None and rig is None,
                "label": self._deploy_label,
                "enabled_motors": sorted(rig.enabled_motors) if rig is not None else [],
                "servo_mode": rig.servo_mode if rig is not None else None,
                "step_count": int(rig.step_count) if rig is not None else 0,
                "estop_active": bool(self.estop_active),
                "estop_reason": self.estop_reason,
            }

    def deploy_remote_close(self) -> dict[str, Any]:
        with self._mj_lock:
            if self._deploy_rig is not None:
                try:
                    self._deploy_rig.disable_all(repeats=3)
                except Exception:
                    pass
                self._deploy_rig = None
            self._deploy_mirror_state = None
            self._deploy_label = "idle"
            return {"ok": True}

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
            if (self.mode in (TwinMode.SYNC_MIRROR, TwinMode.REAL_PD_TUNE) and hw_snap is not None)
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
        servo_feedback = {}
        for sid, joint in JOINTS.items():
            frame = self.servos.frames[sid]
            idx = MJCF_TO_IDX[joint["mjcf_name"]]
            j_online[idx] = frame.online
            if frame.online:
                j_mos[idx] = frame.value(0x3F)
                j_err[idx] = frame.status
            alarm = self.servos.alarms.get(sid)
            servo_feedback[idx] = {
                "calibrated": sid in self.servos.cal, "alarm": alarm,
                "preview": (sid not in self.servos.cal and sid in self.servos.preview_origin
                            and self.mode == TwinMode.SYNC_MIRROR and frame.online
                            and not (self.hw_mirror and self.hw_mirror.pd_active)
                            and self._pace_remote_rig is None),
                "torque": bool(frame.value(0x28)) if frame.online else False,
                "ticks": frame.value(0x38) if frame.online else None,
                "speed": math.radians(frame.value(0x3A)) if frame.online else None,
            }
            if alarm:
                warns.append(f"{joint['name']} · {alarm}")
                if tone == "pass":
                    tone = "warning"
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
            servo_feedback=servo_feedback,
        )
