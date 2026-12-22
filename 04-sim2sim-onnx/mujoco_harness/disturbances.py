"""Pure-NumPy disturbance forces for standalone 04-sim2sim-onnx.

Ports sim2sim_gate / ViserPlayViewer's Controlled Push module 1:1 and adds
mjswan-style damped spring mouse-drag forces. Zero dependency on mjlab or torch.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class PushLevel:
    """Human-interaction force preset matching sim2sim_gate / ViserPlayViewer."""

    name: str
    behavior: str
    force_range_n: tuple[float, float]

    @property
    def default_force_n(self) -> float:
        return sum(self.force_range_n) / 2.0


PUSH_LEVELS = (
    PushLevel("L1", "轻触、轻拍", (2.0, 5.0)),
    PushLevel("L2", "轻推、触碰肩膀", (5.0, 15.0)),
    PushLevel("L3", "明显推搡、拉扯", (15.0, 30.0)),
    PushLevel("L4", "较强推挤、突然碰撞", (30.0, 50.0)),
)
PUSH_LEVELS_BY_NAME = {level.name: level for level in PUSH_LEVELS}
DIRECTION_NAMES = ("+X", "-X", "+Y", "-Y", "+wZ", "-wZ")


def link_wrench_from_direction(
    direction: str, force_n: float, yaw_torque_nm: float
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Map UI direction to robot link-frame force & world yaw torque."""
    force_by_direction = {
        "+X": (0.0, force_n, 0.0),
        "-X": (0.0, -force_n, 0.0),
        "+Y": (force_n, 0.0, 0.0),
        "-Y": (-force_n, 0.0, 0.0),
    }
    torque_by_direction = {
        "+wZ": (0.0, 0.0, yaw_torque_nm),
        "-wZ": (0.0, 0.0, -yaw_torque_nm),
    }
    return (
        force_by_direction.get(direction, (0.0, 0.0, 0.0)),
        torque_by_direction.get(direction, (0.0, 0.0, 0.0)),
    )


def link_xy_vector_to_world_horizontal(
    vector_link: np.ndarray,
    body_xmat: np.ndarray,
    eps: float = 1e-6,
) -> np.ndarray:
    """Rotate a link-XY vector into the world horizontal plane preserving norm."""
    vec = np.asarray(vector_link, dtype=np.float64).reshape(3)
    magnitude = float(np.linalg.norm(vec))
    if magnitude <= eps:
        return np.zeros(3, dtype=np.float64)
    rot = np.asarray(body_xmat, dtype=np.float64).reshape(3, 3)
    rotated = rot @ vec
    horizontal = np.array([rotated[0], rotated[1], 0.0], dtype=np.float64)
    h_norm = float(np.linalg.norm(horizontal))
    if h_norm > eps:
        return (horizontal / h_norm) * magnitude
    fallback = np.array([vec[0], vec[1], 0.0], dtype=np.float64)
    f_norm = float(np.linalg.norm(fallback))
    if f_norm <= eps:
        return np.zeros(3, dtype=np.float64)
    return (fallback / f_norm) * magnitude


@dataclass
class ActivePush:
    """A rectangular link-frame wrench pulse quantized to control steps."""

    level: str
    body_id: int
    body_name: str
    force_link: tuple[float, float, float]
    torque_w: tuple[float, float, float]
    duration_s: float
    total_steps: int
    steps_left: int


@dataclass
class DragTuning:
    """Damped spring parameters for mjswan-style interactive mouse-drag pulling."""

    stiffness: float = 80.0
    damping: float = 4.0
    max_force: float = 40.0


@dataclass
class ActiveDrag:
    """Live mouse-drag grab state attached to a robot body."""

    client_id: int
    body_id: int
    body_name: str
    grab_local: np.ndarray
    target_scene: np.ndarray


def compute_drag_wrench(
    grab_local: np.ndarray,
    target_scene: np.ndarray,
    scene_offset: np.ndarray,
    body_pos_w: np.ndarray,
    body_xmat: np.ndarray,
    body_com_w: np.ndarray,
    body_lin_vel_w: np.ndarray,
    body_ang_vel_w: np.ndarray,
    tuning: DragTuning,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Compute world-frame spring force and CoM lever-arm torque for mouse drag.

    Returns ``(force_w, torque_w, grab_world, target_world)``.
    """
    rot = np.asarray(body_xmat, dtype=np.float64).reshape(3, 3)
    grab_world = np.asarray(body_pos_w, dtype=np.float64) + rot @ np.asarray(
        grab_local, dtype=np.float64
    )
    target_world = np.asarray(target_scene, dtype=np.float64) - np.asarray(
        scene_offset, dtype=np.float64
    )
    disp = target_world - grab_world
    r_arm = grab_world - np.asarray(body_com_w, dtype=np.float64)
    v_grab = np.asarray(body_lin_vel_w, dtype=np.float64) + np.cross(
        np.asarray(body_ang_vel_w, dtype=np.float64), r_arm
    )
    force_w = float(tuning.stiffness) * disp - float(tuning.damping) * v_grab
    f_norm = float(np.linalg.norm(force_w))
    max_f = max(0.0, float(tuning.max_force))
    if f_norm > max_f and f_norm > 1e-12:
        force_w = force_w * (max_f / f_norm)
    torque_w = np.cross(r_arm, force_w)
    return force_w, torque_w, grab_world, target_world
