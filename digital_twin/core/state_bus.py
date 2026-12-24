"""Unified Software/Hardware Standard State Contract for Pikachu V038 (23-DoF).

All Stage 01~05 modules, real hardware bridges (20 DM motors + 3 DSPower servos + HiPNUC IMU),
mjlab simulation backends, PACE excitation scripts, and future ONNX policies exchange state
through these canonical data structures:
  - Joint ordering : V038 POLICY_ACTION_JOINT_NAMES (23-DoF, exact MJCF order)
  - Units          : position [rad], velocity [rad/s], torque [N·m], temp [°C]
  - Base frame     : base_link (+X forward, +Y left, +Z up), quaternion in WXYZ order
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Sequence

import numpy as np

# Canonical V038 23-DoF order (matches mjlab_pikachu pikachu_v038_constants.POLICY_ACTION_JOINT_NAMES)
CANONICAL_MJCF_JOINTS: tuple[str, ...] = (
    "left_arm_pitch_joint",
    "left_arm_roll_joint",
    "left_arm_yaw_joint",
    "left_elbow_joint",
    "right_arm_pitch_joint",
    "right_arm_roll_joint",
    "right_arm_yaw_joint",
    "right_elbow_joint",
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_joint",
    "head_pitch_joint",
    "head_roll_joint",
    "head_yaw_joint",
    "tail_pitch_joint",
    "tail_yaw_joint",
)

NUM_DOF = len(CANONICAL_MJCF_JOINTS)
MJCF_TO_IDX: dict[str, int] = {name: i for i, name in enumerate(CANONICAL_MJCF_JOINTS)}


class TwinMode(str, Enum):
    """Operating modes of the unified Pikachu V038 Digital Twin."""

    SYNC_MIRROR = "sync_mirror"   # Live real-hardware + IMU mirroring (motors stay disabled / read-only)
    IN_AIR = "in_air"             # Fixed-base hanging mode (z=0.65m): manual sliders, poses, chirp preview
    ON_GROUND = "on_ground"       # Kinematic stable standing on z=0 floor (physics optional)
    REPLAY = "replay"             # Playback recorded raw_hardware_log.npz / chirp_data.pt with shadow target
    SIM_PD_TUNE = "sim_pd_tune"   # Hanging fixed-base MuJoCo PD tuning + mouse-drag disturbance
    REAL_PD_TUNE = "real_pd_tune" # Real-hardware per-joint PD tuning with 8-layer safety & interference guard
    PACE_REMOTE = "pace_remote"   # Remote PACE identification mode (exposes real-equivalent MIT motor API over bridge)
    DEPLOY_REMOTE = "deploy"      # Real-equivalent MIT/Servo/IMU deploy simulation & real-robot mirror

    @property
    def label_zh(self) -> str:
        return {
            TwinMode.SYNC_MIRROR: "同步映射 · Real Mirror",
            TwinMode.IN_AIR: "悬空固定 · In-Air",
            TwinMode.ON_GROUND: "地面站立 · On-Ground",
            TwinMode.REPLAY: "轨迹回放 · Replay",
            TwinMode.SIM_PD_TUNE: "仿真 PD 调试 · Sim PD",
            TwinMode.REAL_PD_TUNE: "实机 PD 调试 · Real PD",
            TwinMode.PACE_REMOTE: "PACE 辨识受控 · Twin Sim",
            TwinMode.DEPLOY_REMOTE: "实机部署仿真 · Deploy",
        }[self]


@dataclass
class ImuReading:
    """Canonical IMU sample expressed in robot `base_link` frame (+X fwd, +Y left, +Z up)."""

    connected: bool = False
    source: str = "offline"               # "hipnuc_serial" | "mock_imu" | "sim" | "offline"
    timestamp_s: float = 0.0
    rate_hz: float = 0.0
    quat_wxyz: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64))
    euler_rpy_rad: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    gyro_rad_s: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    acc_m_s2: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 9.81], dtype=np.float64))
    temperature_c: float = 0.0
    packet_count: int = 0
    error: str = ""

    @property
    def tilt_deg(self) -> float:
        w, x, y, z = (float(v) for v in self.quat_wxyz)
        # Body +Z projected onto World +Z: R[2,2] = 1 - 2*(x^2 + y^2)
        r33 = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
        return math.degrees(math.acos(r33))


@dataclass
class HardwareBusSummary:
    """Per-channel hardware health snapshot for the 4-channel dual-USB2CANFD_D setup."""

    connected: bool = False
    source: str = "offline"               # "dmcan_fd" | "mock_hw" | "offline"
    poll_hz: float = 0.0
    online_total: int = 0
    expected_total: int = 20
    per_channel: dict[str, tuple[int, int]] = field(
        default_factory=lambda: {
            "lower/ch0": (0, 5),
            "lower/ch1": (0, 5),
            "upper/ch0": (0, 4),
            "upper/ch1": (0, 6),
        }
    )
    max_mos_temp_c: float = 0.0
    max_rotor_temp_c: float = 0.0
    fault_joints: list[str] = field(default_factory=list)
    error: str = ""


@dataclass
class RobotStateSnapshot:
    """Canonical 23-DoF + Floating-Base state frame shared across sim, hardware & UI."""

    timestamp_s: float = 0.0
    mode: TwinMode = TwinMode.IN_AIR
    base_pos: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.65], dtype=np.float64))
    base_quat_wxyz: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64))
    base_lin_vel: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    base_ang_vel: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    joint_pos: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    joint_vel: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    joint_tau: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    joint_target: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    joint_online: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=bool))
    joint_temp_mos: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    joint_temp_rotor: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    joint_err: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.int32))
    imu: ImuReading = field(default_factory=ImuReading)
    hw_summary: HardwareBusSummary = field(default_factory=HardwareBusSummary)
    safety_tone: str = "pass"             # "pass" | "warning" | "trip"
    safety_warnings: list[str] = field(default_factory=list)
    active_experiment: str = "idle"
    sim_time_s: float = 0.0
    contacts_count: int = 0
    # Indexed by canonical MJCF slot, independent of the physical bus ID.
    servo_feedback: dict[int, dict] = field(default_factory=dict)


@dataclass
class RobotCommand:
    """Canonical joint target command in Robot URDF coordinates (23-DoF)."""

    q_des: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    dq_des: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    tau_ff: np.ndarray = field(default_factory=lambda: np.zeros(NUM_DOF, dtype=np.float64))
    kp_scale: float = 1.0
    kd_scale: float = 1.0


def quat_normalize(q: Sequence[float] | np.ndarray) -> np.ndarray:
    arr = np.asarray(q, dtype=np.float64).reshape(4)
    n = float(np.linalg.norm(arr))
    if n < 1e-12 or not math.isfinite(n):
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return arr / n


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float64)


def quat_rotate_vec(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    vq = np.array([0.0, v[0], v[1], v[2]], dtype=np.float64)
    return quat_mul(quat_mul(q, vq), quat_conj(q))[1:]


def euler_rpy_to_quat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    return quat_normalize(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ]
    )


def quat_to_euler_rpy(q: np.ndarray) -> np.ndarray:
    w, x, y, z = quat_normalize(q)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return np.array([roll, pitch, yaw], dtype=np.float64)
