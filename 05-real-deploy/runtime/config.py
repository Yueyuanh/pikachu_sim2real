"""SSOT configuration merger for Pikachu V038 Stage 05 (`05-real-deploy`).

Merges:
  - configs/robot_topology.yaml
  - configs/actuators/nominal_actuators.yaml
  - 02-real2sim-pace/configs/joint_calibration.yaml
  - digital_twin/configs/real2twin_mapping.yaml
  - digital_twin/configs/dspower_calibration.yaml
  - 03-model-bridge/imported/v038_pace_v4/policy_meta.yaml   (SSOT for RL kp/kd/scale/effort; V4 R08 biped + V3 crawl/transitions)
  - 03-model-bridge/imported/v038_pace_v3/scene.xml          (jnt_range & axis, referenced by policy_meta.yaml)
  - configs/deploy/deploy_safety.yaml                        (freq, watchdog, arbiter rules)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from ._paths import REPO_ROOT, bootstrap_paths

bootstrap_paths()

TOPOLOGY_PATH = REPO_ROOT / "configs" / "robot_topology.yaml"
NOMINAL_ACTUATORS_PATH = REPO_ROOT / "configs" / "actuators" / "nominal_actuators.yaml"
JOINT_CAL_PATH = REPO_ROOT / "02-real2sim-pace" / "configs" / "joint_calibration.yaml"
REAL2TWIN_MAPPING_PATH = REPO_ROOT / "digital_twin" / "configs" / "real2twin_mapping.yaml"
DSPOWER_CAL_PATH = REPO_ROOT / "digital_twin" / "configs" / "dspower_calibration.yaml"
DEPLOY_SAFETY_PATH = REPO_ROOT / "configs" / "deploy" / "deploy_safety.yaml"
GAMEPAD_VELOCITY_PATH = REPO_ROOT / "configs" / "deploy" / "gamepad_velocity.yaml"
GAMEPAD_MOTIONS_PATH = REPO_ROOT / "configs" / "deploy" / "gamepad_motions.yaml"
DEFAULT_BUNDLE_DIR = REPO_ROOT / "03-model-bridge" / "imported" / "v0385_pace_v5_1_biped"

DEPLOY_BUNDLE_CATALOG: tuple[tuple[str, str, str, str], ...] = (
    ("v5_1", "v0385_pace_v5_1_biped", "03-model-bridge/imported/v0385_pace_v5_1_biped", "V5.1 · v0385 仅双足V5.1 + 四足/其余V5 (9模型·默认)"),
    ("v5", "v0385_pace_v5", "03-model-bridge/imported/v0385_pace_v5", "V5 · v0385 实机称重全套 (9模型)"),
    ("v4opt", "v038_pace_v4opt", "03-model-bridge/imported/v038_pace_v4opt", "V4-Opt · R12 实机优化版 (单帧)"),
    ("v4", "v038_pace_v4", "03-model-bridge/imported/v038_pace_v4", "V4 · R08 双足承重 (单帧)"),
    ("v4h15", "v038_pace_v4h15", "03-model-bridge/imported/v038_pace_v4h15", "V4 · R07 双足承重 (15 帧)"),
    ("v3", "v038_pace_v3", "03-model-bridge/imported/v038_pace_v3", "V3 · 纯本体基线 (BAM)"),
)


@dataclass(frozen=True)
class DeployModeCapabilities:
    key: str
    label: str
    level: int  # 1..7 for incremental ladder; 0 for legacy compatibility aliases
    allow_crawl: bool
    allow_biped: bool
    allow_down: bool
    allow_up: bool
    allow_power: bool
    allow_motion_crawl: bool
    allow_motion_biped: bool
    allow_recovery: bool
    incremental: bool = True

    def to_dict(self) -> dict[str, Any]:
        return {
            "key": self.key,
            "label": self.label,
            "level": self.level,
            "incremental": self.incremental,
            "allow_crawl": self.allow_crawl,
            "allow_biped": self.allow_biped,
            "allow_down": self.allow_down,
            "allow_up": self.allow_up,
            "allow_transition": self.allow_down or self.allow_up,
            "allow_power": self.allow_power,
            "allow_motion_crawl": self.allow_motion_crawl,
            "allow_motion_biped": self.allow_motion_biped,
            "allow_motions": self.allow_motion_crawl or self.allow_motion_biped,
            "allow_recovery": self.allow_recovery,
        }


INCREMENTAL_DEPLOY_MODES: tuple[DeployModeCapabilities, ...] = (
    DeployModeCapabilities("crawl-only", "1. 四足", 1, True, False, False, False, False, False, False, False),
    DeployModeCapabilities("biped-crawl", "2. +双足（四足 + 双足）", 2, True, True, False, False, False, False, False, False),
    DeployModeCapabilities("allow-transition", "3. +姿态转换（双足 ↔ 四足）", 3, True, True, True, True, False, False, False, False),
    DeployModeCapabilities("allow-power", "4. +开关机（B 键关机/开机）", 4, True, True, True, True, True, False, False, False),
    DeployModeCapabilities("allow-motions", "5. +四足双足表演动作", 5, True, True, True, True, True, True, True, False),
    DeployModeCapabilities("allow-recovery", "6. +倒地恢复", 6, True, True, True, True, True, True, True, True),
    DeployModeCapabilities("full", "7. 全量（全部能力 · 默认）", 7, True, True, True, True, True, True, True, True),
)

LEGACY_DEPLOY_MODES: tuple[DeployModeCapabilities, ...] = (
    DeployModeCapabilities("biped-only", "兼容 · 仅双足", 0, False, True, False, False, False, False, False, False, incremental=False),
    DeployModeCapabilities("allow-down", "兼容 · 允许趴下", 0, True, True, True, False, False, False, False, False, incremental=False),
    DeployModeCapabilities("allow-up", "兼容 · 允许起立", 0, True, True, False, True, False, False, False, False, incremental=False),
)

DEPLOY_MODE_MAP: dict[str, DeployModeCapabilities] = {
    m.key: m for m in (*INCREMENTAL_DEPLOY_MODES, *LEGACY_DEPLOY_MODES)
}
VALID_DEPLOY_MODE_KEYS: tuple[str, ...] = tuple(DEPLOY_MODE_MAP.keys())


def get_deploy_mode_capabilities(mode: str) -> DeployModeCapabilities:
    cap = DEPLOY_MODE_MAP.get(str(mode))
    if cap is None:
        raise ValueError(f"Unsupported deploy_mode: {mode!r}; valid: {VALID_DEPLOY_MODE_KEYS}")
    return cap


def list_incremental_deploy_modes() -> list[dict[str, Any]]:
    return [m.to_dict() for m in INCREMENTAL_DEPLOY_MODES]


@dataclass(frozen=True)
class GamepadMotionBindings:
    dpad_x_axis: int = 6
    dpad_y_axis: int = 7
    dpad_threshold: float = 0.5
    biped: dict[str, str] = field(default_factory=dict)
    crawl: dict[str, str] = field(default_factory=dict)

    def skill_for(self, posture: str, direction: str) -> str:
        table = self.crawl if posture == "crawl" else self.biped
        return str(table.get(direction, "") or "").strip()

    def to_dict(self) -> dict[str, Any]:
        return {
            "dpad": {
                "x_axis": self.dpad_x_axis,
                "y_axis": self.dpad_y_axis,
                "threshold": self.dpad_threshold,
            },
            "biped": {d: self.biped.get(d, "") for d in ("up", "down", "left", "right")},
            "crawl": {d: self.crawl.get(d, "") for d in ("up", "down", "left", "right")},
        }


def default_gamepad_motion_bindings() -> GamepadMotionBindings:
    return GamepadMotionBindings(
        dpad_x_axis=6,
        dpad_y_axis=7,
        dpad_threshold=0.5,
        biped={
            "up": "biped:06",
            "down": "biped:01",
            "left": "biped:03",
            "right": "biped:02",
        },
        crawl={
            "up": "crawl:02",
            "down": "crawl:01",
            "left": "crawl:03",
            "right": "crawl:04",
        },
    )


def load_gamepad_motion_bindings(path: Path | str = GAMEPAD_MOTIONS_PATH) -> GamepadMotionBindings:
    defaults = default_gamepad_motion_bindings()
    cfg_path = Path(path)
    if not cfg_path.is_file():
        return defaults
    try:
        raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    except Exception:
        return defaults
    if not isinstance(raw, dict):
        return defaults
    dpad_cfg = raw.get("dpad") if isinstance(raw.get("dpad"), dict) else {}
    x_axis = int(dpad_cfg.get("x_axis", defaults.dpad_x_axis))
    y_axis = int(dpad_cfg.get("y_axis", defaults.dpad_y_axis))
    # Never let D-pad read analog joystick axes 0..3
    if x_axis < 4:
        x_axis = defaults.dpad_x_axis
    if y_axis < 4:
        y_axis = defaults.dpad_y_axis
    thresh = _safe_bound(dpad_cfg.get("threshold"), 0.2, 0.95, defaults.dpad_threshold)
    out_tables: dict[str, dict[str, str]] = {}
    for posture in ("biped", "crawl"):
        src = raw.get(posture)
        base_tbl = defaults.biped if posture == "biped" else defaults.crawl
        if isinstance(src, dict):
            out_tables[posture] = {
                d: str(src.get(d, base_tbl.get(d, "")) or "").strip()
                for d in ("up", "down", "left", "right")
            }
        else:
            out_tables[posture] = dict(base_tbl)
    return GamepadMotionBindings(
        dpad_x_axis=x_axis,
        dpad_y_axis=y_axis,
        dpad_threshold=thresh,
        biped=out_tables["biped"],
        crawl=out_tables["crawl"],
    )


def list_deploy_bundles() -> list[dict[str, str]]:
    """Return installed deployable policy bundles in UI display order."""
    out: list[dict[str, str]] = []
    for short, bid, rel, label in DEPLOY_BUNDLE_CATALOG:
        bdir = (REPO_ROOT / rel).resolve()
        if (bdir / "policy_meta.yaml").is_file():
            out.append({"key": short, "bundle_id": bid, "label": label, "path": str(bdir)})
    return out


def resolve_deploy_bundle_dir(spec: Path | str) -> Path:
    """Resolve short key (v4opt/v4/v4h15/v3), bundle_id, or explicit path to bundle directory."""
    raw = str(spec).strip()
    low = raw.lower()
    for short, bid, rel, _label in DEPLOY_BUNDLE_CATALOG:
        if low in (short, bid.lower()):
            return (REPO_ROOT / rel).resolve()
    p = Path(raw)
    if not p.is_absolute() and (REPO_ROOT / p).is_dir():
        return (REPO_ROOT / p).resolve()
    return p.resolve()

ZH_NAMES: dict[str, str] = {
    "left_hip_pitch": "左髋俯仰",
    "left_hip_roll": "左髋横滚",
    "left_hip_yaw": "左髋偏航",
    "left_knee": "左膝",
    "left_ankle_pitch": "左踝俯仰",
    "right_hip_pitch": "右髋俯仰",
    "right_hip_roll": "右髋横滚",
    "right_hip_yaw": "右髋偏航",
    "right_knee": "右膝",
    "right_ankle_pitch": "右踝俯仰",
    "left_arm_pitch": "左肩俯仰",
    "left_arm_roll": "左肩横滚",
    "left_arm_yaw": "左臂偏航",
    "left_elbow": "左肘",
    "right_arm_pitch": "右肩俯仰",
    "right_arm_roll": "右肩横滚",
    "right_arm_yaw": "右臂偏航",
    "right_elbow": "右肘",
    "head_pitch": "头俯仰",
    "head_roll": "头横滚",
    "head_yaw": "头偏航",
    "tail_pitch": "尾俯仰",
    "tail_yaw": "尾偏航",
}


@dataclass(frozen=True)
class MitLimits:
    p_max: float
    v_max: float
    t_max: float
    kp_min: float = 0.0
    kp_max: float = 500.0
    kd_min: float = 0.0
    kd_max: float = 5.0


# Deploy static prone-ready pose (平趴状态·开机准备):
# Arms pitched ±90° (same sign as crawl ±121.6°) so arms rest flat on the floor instead of T-pose edge-on.
# Note: recovery.onnx keeps policy_meta.yaml init_states.prone (0° arm_pitch) as its NN observation offset.
DEPLOY_PRONE_ARM_PITCH_RAD: dict[str, float] = {
    "left_arm_pitch_joint": math.pi / 2.0,
    "right_arm_pitch_joint": -math.pi / 2.0,
}

DEFAULT_PRONE_FALLBACK_RAD: dict[str, float] = {
    "left_arm_pitch_joint": math.pi / 2.0,
    "left_arm_roll_joint": 0.0,
    "left_arm_yaw_joint": 0.0,
    "left_elbow_joint": 0.0,
    "right_arm_pitch_joint": -math.pi / 2.0,
    "right_arm_roll_joint": 0.0,
    "right_arm_yaw_joint": 0.0,
    "right_elbow_joint": 0.0,
    "left_hip_pitch_joint": -0.2767727972,
    "left_hip_roll_joint": -0.0119203139,
    "left_hip_yaw_joint": 0.0009707858,
    "left_knee_joint": 0.0405897695,
    "left_ankle_joint": 0.4712906023,
    "right_hip_pitch_joint": 0.2820509793,
    "right_hip_roll_joint": -0.099754462,
    "right_hip_yaw_joint": 0.0094283306,
    "right_knee_joint": -0.0275312893,
    "right_ankle_joint": -0.4786633308,
    "head_pitch_joint": 0.0,
    "head_roll_joint": 0.0,
    "head_yaw_joint": 0.0,
    "tail_pitch_joint": -0.2286079055,
    "tail_yaw_joint": 0.0,
}


@dataclass(frozen=True)
class JointDeploySpec:
    real_idx: int
    policy_idx: int
    name: str
    mjcf_name: str
    zh_name: str
    group: str
    bus: str
    channel: int | None
    actuator: str
    is_dm_motor: bool
    is_servo: bool
    tx_id: int | None
    rx_id: int | None
    servo_id: int | None
    direction: int
    motor_zero_rad: float
    verified_direction: bool
    verified_zero: bool
    mit_limits: MitLimits | None
    soft_limit_rad: tuple[float, float]
    jnt_range_rad: tuple[float, float]
    default_pos_biped: float
    default_pos_crawl: float
    default_pos_prone: float
    kp_nom: float
    kd_nom: float
    effort_limit_nm: float
    damping_kd: float
    urdf_axis: tuple[float, float, float]
    locked_stub: bool = False
    counts_per_turn: float = 4096.0
    external_ratio: float = 1.0


@dataclass
class SafetyThresholds:
    initial_torque_scale: float = 1.0
    static_kp_scale: float = 0.5
    max_tilt_deg: float = 55.0
    max_joint_pos_err_rad: float = 1.2
    max_target_step_rad: float = 0.35
    max_mos_temp_c: float = 70.0
    max_rotor_temp_c: float = 80.0
    hw_error_estop_threshold: int = 8
    policy_heartbeat_timeout_ms: float = 80.0
    control_heartbeat_timeout_ms: float = 150.0
    enable_timeout_ms: float = 200.0
    disable_timeout_ms: float = 60.0
    firmware_stop_max_ms: float = 100.0
    can_timeout_ms: float = 150.0
    can_max_consecutive_drops: int = 8
    imu_timeout_ms: float = 120.0
    imu_quat_norm_tol: float = 0.05
    servo_timeout_ms: float = 100.0
    gamepad_timeout_ms: float = 300.0
    disable_on_gamepad_loss: bool = True
    require_deadman: bool = False
    stand_up_transition_s: float = 3.0
    rl_blend_in_s: float = 0.30
    damping_release_s: float = 1.50
    damping_protection_scale: float = 1.5
    micro_step_kp: float = 4.0
    micro_step_kd: float = 0.5
    micro_step_max_torque_nm: float = 1.5
    micro_step_amp_deg: float = 4.0
    micro_step_duration_s: float = 1.5
    rl_dm3507_kp_max: float = 7.0
    rl_dm3507_kd_max: float = 0.35


@dataclass(frozen=True)
class PostureVelocityLimits:
    """Per-posture gamepad velocity limits & trapezoidal ramp duration."""

    vx_fwd: float
    vx_rev: float
    vy_max: float
    wz_max: float
    ramp_seconds: float = 0.80

    def to_twist_limits(self) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
        return (
            (-float(self.vx_rev), float(self.vx_fwd)),
            (-float(self.vy_max), float(self.vy_max)),
            (-float(self.wz_max), float(self.wz_max)),
        )

    def to_dict(self) -> dict[str, float]:
        return {
            "vx_fwd": round(float(self.vx_fwd), 3),
            "vx_rev": round(float(self.vx_rev), 3),
            "vy_max": round(float(self.vy_max), 3),
            "wz_max": round(float(self.wz_max), 3),
            "ramp_seconds": round(float(self.ramp_seconds), 3),
        }


def default_gamepad_velocity_limits(
    twist_ranges: dict[str, tuple[tuple[float, float], tuple[float, float], tuple[float, float]]],
    *,
    biped_reverse_mps: float = 0.20,
) -> dict[str, PostureVelocityLimits]:
    """Factory defaults capped at (0.30, 0.20, 0.30) and within each posture's trained twist_ranges."""
    bi = twist_ranges["biped"]
    cr = twist_ranges["crawl"]
    return {
        "biped": PostureVelocityLimits(
            vx_fwd=min(0.30, float(bi[0][1])),
            vx_rev=min(float(biped_reverse_mps), 0.30, abs(float(bi[0][0]))),
            vy_max=min(0.20, float(bi[1][1]), abs(float(bi[1][0]))),
            wz_max=min(0.30, float(bi[2][1]), abs(float(bi[2][0]))),
            ramp_seconds=0.80,
        ),
        "crawl": PostureVelocityLimits(
            vx_fwd=min(0.30, float(cr[0][1])),
            vx_rev=min(0.30, abs(float(cr[0][0]))),
            vy_max=min(0.20, float(cr[1][1]), abs(float(cr[1][0]))),
            wz_max=min(0.30, float(cr[2][1]), abs(float(cr[2][0]))),
            ramp_seconds=0.80,
        ),
    }


def _safe_bound(value: object, lo: float, hi: float, fallback: float) -> float:
    try:
        v = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return fallback
    if not math.isfinite(v):
        return fallback
    return max(lo, min(hi, v))


def clamp_posture_velocity_limits(
    posture: str,
    raw: dict[str, Any] | PostureVelocityLimits,
    twist_ranges: dict[str, tuple[tuple[float, float], tuple[float, float], tuple[float, float]]],
    fallback: PostureVelocityLimits,
) -> PostureVelocityLimits:
    tr = twist_ranges["crawl" if posture == "crawl" else "biped"]
    src = raw.to_dict() if isinstance(raw, PostureVelocityLimits) else (raw if isinstance(raw, dict) else {})
    return PostureVelocityLimits(
        vx_fwd=_safe_bound(src.get("vx_fwd"), 0.0, float(tr[0][1]), fallback.vx_fwd),
        vx_rev=_safe_bound(src.get("vx_rev"), 0.0, abs(float(tr[0][0])), fallback.vx_rev),
        vy_max=_safe_bound(src.get("vy_max"), 0.0, min(abs(float(tr[1][0])), float(tr[1][1])), fallback.vy_max),
        wz_max=_safe_bound(src.get("wz_max"), 0.0, min(abs(float(tr[2][0])), float(tr[2][1])), fallback.wz_max),
        ramp_seconds=_safe_bound(src.get("ramp_seconds"), 0.10, 3.00, fallback.ramp_seconds),
    )


def load_gamepad_velocity_limits(
    twist_ranges: dict[str, tuple[tuple[float, float], tuple[float, float], tuple[float, float]]],
    *,
    path: Path | str = GAMEPAD_VELOCITY_PATH,
    biped_reverse_mps: float = 0.20,
) -> dict[str, PostureVelocityLimits]:
    defaults = default_gamepad_velocity_limits(twist_ranges, biped_reverse_mps=biped_reverse_mps)
    cfg_path = Path(path)
    if not cfg_path.is_file():
        return defaults
    try:
        raw = yaml.safe_load(cfg_path.read_text(encoding="utf-8")) or {}
    except Exception:
        return defaults
    if not isinstance(raw, dict):
        return defaults
    return {
        posture: clamp_posture_velocity_limits(posture, raw.get(posture, {}), twist_ranges, defaults[posture])
        for posture in ("biped", "crawl")
    }


def save_gamepad_velocity_limits(
    limits: dict[str, PostureVelocityLimits],
    twist_ranges: dict[str, tuple[tuple[float, float], tuple[float, float], tuple[float, float]]],
    *,
    path: Path | str = GAMEPAD_VELOCITY_PATH,
    biped_reverse_mps: float = 0.20,
) -> tuple[dict[str, PostureVelocityLimits], Path]:
    defaults = default_gamepad_velocity_limits(twist_ranges, biped_reverse_mps=biped_reverse_mps)
    clamped = {
        posture: clamp_posture_velocity_limits(posture, limits.get(posture, defaults[posture]), twist_ranges, defaults[posture])
        for posture in ("biped", "crawl")
    }
    cfg_path = Path(path)
    cfg_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {posture: clamped[posture].to_dict() for posture in ("biped", "crawl")}
    header = (
        "# Pikachu V038 遥控器速度范围与梯形斜坡默认配置（双足 / 四足分开配置）\n"
        "# 由 05-real-deploy 调试界面「保存为默认配置」自动维护，加载时自动按模型 twist_ranges 安全钳位。\n"
    )
    cfg_path.write_text(header + yaml.safe_dump(payload, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return clamped, cfg_path.resolve()


@dataclass
class DeployConfig:
    bundle_dir: Path
    bundle_id: str
    pace_version: str
    policy_freq_hz: float
    low_level_freq_hz: float
    servo_freq_hz: float
    default_mode: str
    default_servo_mode: str
    biped_reverse_mps: float
    mirror_twin_hz: float
    require_preflight_stamp: bool
    external_gear_ratio: float
    buses: dict[str, dict[str, Any]]
    imu_cfg: dict[str, Any]
    joints: tuple[JointDeploySpec, ...]               # real_idx order (0..22)
    policy_joints: tuple[JointDeploySpec, ...]        # policy_idx order (0..22)
    by_name: dict[str, JointDeploySpec]
    by_mjcf: dict[str, JointDeploySpec]
    real_to_policy_perm: np.ndarray
    policy_to_real_perm: np.ndarray
    soft_limits_policy: np.ndarray                    # (23, 2)
    jnt_limits_policy: np.ndarray                     # (23, 2)
    default_biped_policy: np.ndarray                  # (23,)
    default_crawl_policy: np.ndarray                  # (23,)
    default_prone_policy: np.ndarray                  # (23,)
    kp_policy: np.ndarray                             # (23,)
    kd_policy: np.ndarray                             # (23,)
    effort_limits_policy: np.ndarray                  # (23,)
    damping_kd_policy: np.ndarray                     # (23,)
    safety: SafetyThresholds
    dspower_cal: dict[str, dict[str, Any]]
    recordings_dir: Path
    auto_flush_on_estop: bool = True
    auto_record_in_l4: bool = True
    ring_buffer_frames: int = 60000
    hardware_validation: dict[str, Any] = field(default_factory=dict)
    twist_ranges: dict[str, tuple[tuple[float, float], tuple[float, float], tuple[float, float]]] = field(default_factory=dict)
    gamepad_velocity_limits: dict[str, PostureVelocityLimits] = field(default_factory=dict)
    gamepad_velocity_path: Path = GAMEPAD_VELOCITY_PATH
    gamepad_motion_bindings: GamepadMotionBindings = field(default_factory=default_gamepad_motion_bindings)
    gamepad_motions_path: Path = GAMEPAD_MOTIONS_PATH

    @property
    def policy_dt(self) -> float:
        return 1.0 / max(self.policy_freq_hz, 1.0)

    @property
    def low_level_dt(self) -> float:
        return 1.0 / max(self.low_level_freq_hz, 1.0)

    @property
    def dm_joints(self) -> tuple[JointDeploySpec, ...]:
        return tuple(j for j in self.joints if j.is_dm_motor)

    @property
    def servo_joints(self) -> tuple[JointDeploySpec, ...]:
        return tuple(j for j in self.joints if j.is_servo)

    def real_to_policy(self, real_vec: np.ndarray) -> np.ndarray:
        return np.asarray(real_vec)[self.real_to_policy_perm]

    def policy_to_real(self, policy_vec: np.ndarray) -> np.ndarray:
        return np.asarray(policy_vec)[self.policy_to_real_perm]

    def compute_prone_pose(self) -> tuple[np.ndarray, list[dict[str, Any]]]:
        """Return limp-prone power-on ready pose (policy order) checked against scene.xml limits."""
        raw = self.default_prone_policy.copy()
        overflows: list[dict[str, Any]] = []
        for j in self.policy_joints:
            val = float(raw[j.policy_idx])
            lo, hi = j.jnt_range_rad
            if val < lo - 1e-6 or val > hi + 1e-6:
                overflow_deg = math.degrees((val - lo) if val < lo else (val - hi))
                overflows.append(
                    {
                        "name": j.name,
                        "zh_name": j.zh_name,
                        "raw_deg": round(math.degrees(val), 2),
                        "soft_limit_deg": [round(math.degrees(lo), 2), round(math.degrees(hi), 2)],
                        "overflow_deg": round(overflow_deg, 2),
                    }
                )
        return raw, overflows

    def compute_crawl_pose(self, clamped: bool = False) -> tuple[np.ndarray, list[dict[str, Any]]]:
        """Return crawl initial pose (policy order) checked against scene.xml joint limits."""
        del clamped
        raw = self.default_crawl_policy.copy()
        overflows: list[dict[str, Any]] = []
        for j in self.policy_joints:
            val = float(raw[j.policy_idx])
            lo, hi = j.jnt_range_rad
            if val < lo - 1e-6 or val > hi + 1e-6:
                overflow_deg = math.degrees((val - lo) if val < lo else (val - hi))
                overflows.append(
                    {
                        "name": j.name,
                        "zh_name": j.zh_name,
                        "raw_deg": round(math.degrees(val), 2),
                        "soft_limit_deg": [round(math.degrees(lo), 2), round(math.degrees(hi), 2)],
                        "overflow_deg": round(overflow_deg, 2),
                    }
                )
        return raw, overflows


def _parse_scene_xml_joints(scene_xml: Path) -> tuple[dict[str, tuple[float, float]], dict[str, tuple[float, float, float]]]:
    ranges: dict[str, tuple[float, float]] = {}
    axes: dict[str, tuple[float, float, float]] = {}
    if not scene_xml.is_file():
        return ranges, axes
    root = ET.fromstring(scene_xml.read_text(encoding="utf-8"))
    for j_el in root.iter("joint"):
        name = j_el.attrib.get("name", "")
        if not name:
            continue
        r_str = j_el.attrib.get("range", "")
        if r_str:
            parts = [float(x) for x in r_str.split()]
            if len(parts) == 2:
                ranges[name] = (parts[0], parts[1])
        a_str = j_el.attrib.get("axis", "")
        if a_str:
            parts = [float(x) for x in a_str.split()]
            if len(parts) == 3:
                axes[name] = (parts[0], parts[1], parts[2])
    return ranges, axes


def _group_damping_kd(group: str, damp_cfg: dict[str, Any], joint_name: str = "") -> float:
    if joint_name and joint_name in damp_cfg:
        return float(damp_cfg[joint_name])
    if group.startswith("leg"):
        return float(damp_cfg.get("leg", 1.5))
    if group.startswith("arm"):
        return float(damp_cfg.get("arm", 0.8))
    if group == "head":
        return float(damp_cfg.get("head", 0.5))
    return 0.0


def load_deploy_config(
    *,
    bundle_dir: Path | str | None = None,
    safety_path: Path | str | None = None,
) -> DeployConfig:
    topo = yaml.safe_load(TOPOLOGY_PATH.read_text(encoding="utf-8"))
    nominal = yaml.safe_load(NOMINAL_ACTUATORS_PATH.read_text(encoding="utf-8"))
    deploy_raw = yaml.safe_load(Path(safety_path or DEPLOY_SAFETY_PATH).read_text(encoding="utf-8"))

    cal_raw = (
        yaml.safe_load(JOINT_CAL_PATH.read_text(encoding="utf-8")) or {}
        if JOINT_CAL_PATH.is_file()
        else {}
    )
    map_raw = (
        yaml.safe_load(REAL2TWIN_MAPPING_PATH.read_text(encoding="utf-8")) or {}
        if REAL2TWIN_MAPPING_PATH.is_file()
        else {}
    )
    ds_cal_raw = (
        yaml.safe_load(DSPOWER_CAL_PATH.read_text(encoding="utf-8")) or {}
        if DSPOWER_CAL_PATH.is_file()
        else {}
    )

    if bundle_dir is None:
        rel = deploy_raw.get("policy", {}).get("bundle_dir", "03-model-bridge/imported/v0385_pace_v5_1_biped")
        bdir = (REPO_ROOT / rel).resolve()
    else:
        bdir = resolve_deploy_bundle_dir(bundle_dir)

    meta_path = bdir / "policy_meta.yaml"
    meta = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
    scene_xml = (bdir / meta["scene_xml"]).resolve()
    xml_ranges, xml_axes = _parse_scene_xml_joints(scene_xml)

    act_specs = nominal["actuators"]
    cal_joints = cal_raw.get("joints", {}) if isinstance(cal_raw, dict) else {}
    map_joints = map_raw.get("joints", {}) if isinstance(map_raw, dict) else {}
    meta_acts = meta.get("actuators", {})
    biped_init = meta["init_states"]["biped"]["joint_pos"]
    crawl_init = meta["init_states"]["crawl"]["joint_pos"]
    prone_init = meta["init_states"].get("prone", {}).get("joint_pos", DEFAULT_PRONE_FALLBACK_RAD)

    policy_order = list(topo["policy_joint_order"])
    policy_idx_map = {n: i for i, n in enumerate(policy_order)}

    pd_cfg = deploy_raw.get("pd_gains", {})
    damp_cfg = pd_cfg.get("damping_kd", {})
    dm3507_cap_cfg = pd_cfg.get("rl_dm3507_cap", {})
    ms_cfg = pd_cfg.get("micro_step", {})
    saf_cfg = deploy_raw.get("safety", {})
    rt_cfg = deploy_raw.get("runtime", {})
    tel_cfg = deploy_raw.get("telemetry", {})

    safety = SafetyThresholds(
        initial_torque_scale=float(saf_cfg["initial_torque_scale"]),
        static_kp_scale=float(saf_cfg["static_kp_scale"]),
        max_tilt_deg=float(saf_cfg.get("max_tilt_deg", 55.0)),
        max_joint_pos_err_rad=float(saf_cfg.get("max_joint_pos_err_rad", 1.2)),
        max_target_step_rad=float(saf_cfg.get("max_target_step_rad", 0.35)),
        max_mos_temp_c=float(saf_cfg.get("max_mos_temp_c", 70.0)),
        max_rotor_temp_c=float(saf_cfg.get("max_rotor_temp_c", 80.0)),
        hw_error_estop_threshold=int(saf_cfg.get("hw_error_estop_threshold", 8)),
        policy_heartbeat_timeout_ms=float(saf_cfg.get("policy_heartbeat_timeout_ms", 80.0)),
        control_heartbeat_timeout_ms=float(saf_cfg.get("control_heartbeat_timeout_ms", 150.0)),
        enable_timeout_ms=float(saf_cfg.get("enable_timeout_ms", 200.0)),
        disable_timeout_ms=float(saf_cfg.get("disable_timeout_ms", 60.0)),
        firmware_stop_max_ms=float(saf_cfg.get("firmware_stop_max_ms", 100.0)),
        can_timeout_ms=float(saf_cfg.get("can_timeout_ms", 150.0)),
        can_max_consecutive_drops=int(saf_cfg.get("can_max_consecutive_drops", 8)),
        imu_timeout_ms=float(saf_cfg.get("imu_timeout_ms", 120.0)),
        imu_quat_norm_tol=float(saf_cfg.get("imu_quat_norm_tol", 0.05)),
        servo_timeout_ms=float(saf_cfg.get("servo_timeout_ms", 100.0)),
        gamepad_timeout_ms=float(saf_cfg.get("gamepad_timeout_ms", 300.0)),
        disable_on_gamepad_loss=bool(saf_cfg.get("disable_on_gamepad_loss", True)),
        require_deadman=bool(saf_cfg.get("require_deadman", False)),
        stand_up_transition_s=float(pd_cfg.get("stand_up_transition_s", 3.0)),
        rl_blend_in_s=float(pd_cfg.get("rl_blend_in_s", 0.30)),
        damping_release_s=float(pd_cfg.get("damping_release_s", 1.50)),
        damping_protection_scale=float(pd_cfg.get("damping_protection_scale", 1.5)),
        micro_step_kp=float(ms_cfg.get("kp", 4.0)),
        micro_step_kd=float(ms_cfg.get("kd", 0.5)),
        micro_step_max_torque_nm=float(ms_cfg.get("max_torque_nm", 1.5)),
        micro_step_amp_deg=float(ms_cfg.get("amp_deg", 4.0)),
        micro_step_duration_s=float(ms_cfg.get("duration_s", 1.5)),
        rl_dm3507_kp_max=float(dm3507_cap_cfg.get("kp_max", 7.0)),
        rl_dm3507_kd_max=float(dm3507_cap_cfg.get("kd_max", 0.35)),
    )

    joints_list: list[JointDeploySpec] = []
    for raw_j in sorted(topo["joints"], key=lambda x: int(x["real_idx"])):
        name = str(raw_j["name"])
        mjcf_name = str(raw_j["mjcf_name"])
        act_type = str(raw_j["actuator"])
        is_servo = act_type == "DSPOWER_SERVO"
        is_dm = not is_servo
        act_spec = act_specs[act_type]

        cal_e = cal_joints.get(name, {}) if isinstance(cal_joints.get(name), dict) else {}
        map_e = map_joints.get(name, {}) if isinstance(map_joints.get(name), dict) else {}

        direction = int(raw_j.get("direction", 1))
        external_ratio = float(
            raw_j.get("external_ratio", topo.get("robot", {}).get("external_gear_ratio", 1.0))
        )
        if not math.isfinite(external_ratio) or external_ratio <= 0.0:
            raise ValueError(f"{name} external_ratio 必须为正数: {external_ratio}")
        motor_zero_rad = float(raw_j.get("zero_offset_rad", 0.0))
        verified_dir = bool(cal_e.get("verified_direction", False))
        verified_zero = bool(cal_e.get("verified_zero", False))
        for source in (map_e, cal_e):
            if "direction" in source and int(source["direction"]) != direction:
                raise ValueError(f"{name} 方向与 robot_topology.yaml 冲突")
        if map_e:
            sim_off_rad = math.radians(float(map_e.get("sim_zero_offset_deg", 0.0)))
            m_zero = float(map_e.get("motor_zero_rad", cal_e.get("motor_zero_rad", motor_zero_rad)))
            motor_zero_rad = m_zero - direction * sim_off_rad * external_ratio
            if "verified_direction" in map_e:
                verified_dir = bool(map_e["verified_direction"])
            if "verified_zero" in map_e:
                verified_zero = bool(map_e["verified_zero"])
        elif cal_e:
            if "motor_zero_rad" in cal_e:
                motor_zero_rad = float(cal_e["motor_zero_rad"])

        if is_dm:
            ml = act_spec["mit_limits"]
            mit_limits: MitLimits | None = MitLimits(
                p_max=float(ml["p_max"]),
                v_max=float(ml["v_max"]),
                t_max=float(ml["t_max"]),
                kp_min=float(ml["kp_range"][0]),
                kp_max=float(ml["kp_range"][1]),
                kd_min=float(ml["kd_range"][0]),
                kd_max=float(ml["kd_range"][1]),
            )
            counts_per_turn = 4096.0
        else:
            mit_limits = None
            counts_per_turn = float(act_spec.get("nominal_counts_per_turn", 4096))

        fallback_lim = (float(raw_j["soft_limit_rad"][0]), float(raw_j["soft_limit_rad"][1]))
        jnt_range = xml_ranges.get(mjcf_name, fallback_lim)
        soft_lim = jnt_range
        axis = xml_axes.get(mjcf_name, tuple(float(v) for v in map_e.get("urdf_axis", (0.0, 1.0, 0.0))))

        ma = meta_acts.get(mjcf_name, {})
        group = str(raw_j["group"])
        joints_list.append(
            JointDeploySpec(
                real_idx=int(raw_j["real_idx"]),
                policy_idx=int(policy_idx_map[name]),
                name=name,
                mjcf_name=mjcf_name,
                zh_name=ZH_NAMES.get(name, name),
                group=group,
                bus=str(raw_j["bus"]),
                channel=int(raw_j["channel"]) if "channel" in raw_j and raw_j["channel"] is not None else None,
                actuator=act_type,
                is_dm_motor=is_dm,
                is_servo=is_servo,
                tx_id=int(raw_j["tx_id"]) if "tx_id" in raw_j and raw_j["tx_id"] is not None else None,
                rx_id=int(raw_j["rx_id"]) if "rx_id" in raw_j and raw_j["rx_id"] is not None else None,
                servo_id=int(raw_j["servo_id"]) if "servo_id" in raw_j and raw_j["servo_id"] is not None else None,
                direction=direction,
                motor_zero_rad=motor_zero_rad,
                external_ratio=external_ratio,
                verified_direction=verified_dir,
                verified_zero=verified_zero,
                mit_limits=mit_limits,
                soft_limit_rad=soft_lim,
                jnt_range_rad=jnt_range,
                default_pos_biped=float(biped_init[mjcf_name]),
                default_pos_crawl=float(crawl_init[mjcf_name]),
                default_pos_prone=float(
                    DEPLOY_PRONE_ARM_PITCH_RAD.get(
                        mjcf_name,
                        prone_init.get(mjcf_name, DEFAULT_PRONE_FALLBACK_RAD.get(mjcf_name, 0.0)),
                    )
                ),
                kp_nom=float(ma.get("kp", 0.0)),
                kd_nom=float(ma.get("kd", 0.0)),
                effort_limit_nm=float(ma.get("effort_limit_nm", 2.0 if is_servo else 10.0)),
                damping_kd=_group_damping_kd(group, damp_cfg, name),
                urdf_axis=(float(axis[0]), float(axis[1]), float(axis[2])),
                locked_stub=bool(ma.get("locked_stub", False)),
                counts_per_turn=counts_per_turn,
            )
        )

    joints = tuple(joints_list)
    by_name = {j.name: j for j in joints}
    by_mjcf = {j.mjcf_name: j for j in joints}
    policy_joints = tuple(by_name[n] for n in policy_order)

    r2p = np.array([by_name[n].real_idx for n in policy_order], dtype=np.int64)
    p2r = np.empty_like(r2p)
    for p_idx, r_idx in enumerate(r2p):
        p2r[r_idx] = p_idx

    rec_dir = (REPO_ROOT / str(tel_cfg.get("recordings_dir", "05-real-deploy/telemetry/recordings"))).resolve()

    if safety.initial_torque_scale != 1.0 or not 0 < safety.static_kp_scale <= 1.0:
        raise ValueError("部署固定使用完整增益，低刚度只允许配置在 static_kp_scale")

    for name in ("enable_timeout_ms", "disable_timeout_ms", "firmware_stop_max_ms"):
        if not 0 < getattr(safety, name) <= 1000:
            raise ValueError(f"{name} 必须在 (0, 1000] ms 内")
    reverse = float(rt_cfg["biped_reverse_mps"])
    if not 0 < reverse <= -float(meta["twist_ranges"]["biped"]["lin_vel_x"][0]):
        raise ValueError("双足后退指令须在模型速度范围内")
    twist_ranges: dict[str, tuple[tuple[float, float], tuple[float, float], tuple[float, float]]] = {}
    for mode_key in ("biped", "crawl"):
        tr = meta["twist_ranges"][mode_key]
        twist_ranges[mode_key] = (
            (float(tr["lin_vel_x"][0]), float(tr["lin_vel_x"][1])),
            (float(tr["lin_vel_y"][0]), float(tr["lin_vel_y"][1])),
            (float(tr["ang_vel_z"][0]), float(tr["ang_vel_z"][1])),
        )
    gp_vel_limits = load_gamepad_velocity_limits(
        twist_ranges,
        path=GAMEPAD_VELOCITY_PATH,
        biped_reverse_mps=reverse,
    )
    gp_motion_bindings = load_gamepad_motion_bindings(GAMEPAD_MOTIONS_PATH)
    return DeployConfig(
        bundle_dir=bdir,
        bundle_id=str(meta.get("bundle_id", bdir.name)),
        pace_version=str(meta.get("pace_version", "")),
        policy_freq_hz=float(rt_cfg.get("policy_freq_hz", meta.get("control_freq_hz", 50))),
        low_level_freq_hz=float(rt_cfg.get("low_level_freq_hz", 200)),
        servo_freq_hz=float(rt_cfg.get("servo_freq_hz", 50)),
        default_mode=str(rt_cfg.get("default_mode", "full")),
        default_servo_mode=str(rt_cfg.get("default_servo_mode", "full")),
        biped_reverse_mps=reverse,
        mirror_twin_hz=float(rt_cfg.get("mirror_twin_hz", 30)),
        require_preflight_stamp=bool(rt_cfg.get("require_preflight_stamp", True)),
        external_gear_ratio=float(topo["robot"]["external_gear_ratio"]),
        buses=dict(topo["buses"]),
        imu_cfg={**deploy_raw.get("imu", {}), **topo["imu"]},
        joints=joints,
        policy_joints=policy_joints,
        by_name=by_name,
        by_mjcf=by_mjcf,
        real_to_policy_perm=r2p,
        policy_to_real_perm=p2r,
        soft_limits_policy=np.array([j.soft_limit_rad for j in policy_joints], dtype=np.float32),
        jnt_limits_policy=np.array([j.jnt_range_rad for j in policy_joints], dtype=np.float32),
        default_biped_policy=np.array([j.default_pos_biped for j in policy_joints], dtype=np.float32),
        default_crawl_policy=np.array([j.default_pos_crawl for j in policy_joints], dtype=np.float32),
        default_prone_policy=np.array([j.default_pos_prone for j in policy_joints], dtype=np.float32),
        kp_policy=np.array([j.kp_nom for j in policy_joints], dtype=np.float32),
        kd_policy=np.array([j.kd_nom for j in policy_joints], dtype=np.float32),
        effort_limits_policy=np.array([j.effort_limit_nm for j in policy_joints], dtype=np.float32),
        damping_kd_policy=np.array([j.damping_kd for j in policy_joints], dtype=np.float32),
        safety=safety,
        dspower_cal=ds_cal_raw if isinstance(ds_cal_raw, dict) else {},
        recordings_dir=rec_dir,
        auto_flush_on_estop=bool(tel_cfg.get("auto_flush_on_estop", True)),
        auto_record_in_l4=bool(tel_cfg.get("auto_record_in_l4", True)),
        ring_buffer_frames=int(tel_cfg.get("ring_buffer_frames", 60000)),
        hardware_validation=dict(deploy_raw.get("hardware_validation", {}) or {}),
        twist_ranges=twist_ranges,
        gamepad_velocity_limits=gp_vel_limits,
        gamepad_velocity_path=GAMEPAD_VELOCITY_PATH,
        gamepad_motion_bindings=gp_motion_bindings,
        gamepad_motions_path=GAMEPAD_MOTIONS_PATH,
    )
