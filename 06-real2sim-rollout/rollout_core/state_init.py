"""Exact MuJoCo collision-geometry ground contact placement & kinematic velocity estimation."""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from ._paths import bootstrap_paths

bootstrap_paths()
from policy_core.math_utils import quat_normalize  # noqa: E402


@dataclass(frozen=True)
class CollisionGeomCache:
    """Pre-extracted robot collision geom geometry for fast exact FK ground-contact queries."""

    geom_ids: tuple[int, ...]
    geom_types: tuple[int, ...]
    geom_sizes: tuple[np.ndarray, ...]
    mesh_verts: tuple[np.ndarray | None, ...]
    support_site_ids: tuple[int, ...]
    support_site_names: tuple[str, ...]


def build_collision_cache(model: mujoco.MjModel) -> CollisionGeomCache:
    gids: list[int] = []
    gtypes: list[int] = []
    gsizes: list[np.ndarray] = []
    mverts: list[np.ndarray | None] = []
    for gid in range(model.ngeom):
        if int(model.geom_bodyid[gid]) <= 0:
            continue
        if not (int(model.geom_contype[gid]) or int(model.geom_conaffinity[gid])):
            continue
        gtype = int(model.geom_type[gid])
        gids.append(gid)
        gtypes.append(gtype)
        gsizes.append(model.geom_size[gid].copy())
        if gtype == int(mujoco.mjtGeom.mjGEOM_MESH):
            mid = int(model.geom_dataid[gid])
            vadr = int(model.mesh_vertadr[mid])
            vnum = int(model.mesh_vertnum[mid])
            mverts.append(model.mesh_vert[vadr : vadr + vnum].astype(np.float64, copy=True))
        else:
            mverts.append(None)

    site_ids: list[int] = []
    site_names: list[str] = []
    for sname in ("left_foot", "right_foot", "left_hand", "right_hand"):
        sid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, sname))
        if sid >= 0:
            site_ids.append(sid)
            site_names.append(sname)

    return CollisionGeomCache(
        geom_ids=tuple(gids),
        geom_types=tuple(gtypes),
        geom_sizes=tuple(gsizes),
        mesh_verts=tuple(mverts),
        support_site_ids=tuple(site_ids),
        support_site_names=tuple(site_names),
    )


def _geom_lowest_z_world(
    data: mujoco.MjData,
    gid: int,
    gtype: int,
    size: np.ndarray,
    verts: np.ndarray | None,
) -> float:
    pos = data.geom_xpos[gid]
    rz = data.geom_xmat[gid].reshape(3, 3)[2, :]  # world Z row of rotation matrix
    if gtype == int(mujoco.mjtGeom.mjGEOM_MESH) and verts is not None and len(verts) > 0:
        return float(pos[2] + np.min(verts @ rz))
    if gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
        # Capsule axis is local Z with half-length size[1] and radius size[0]
        return float(pos[2] - abs(float(rz[2])) * float(size[1]) - float(size[0]))
    if gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
        return float(pos[2] - float(size[0]))
    if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
        return float(pos[2] - np.sum(np.abs(rz) * size))
    if gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER):
        sin_t = float(np.sqrt(max(0.0, 1.0 - float(rz[2]) ** 2)))
        return float(pos[2] - abs(float(rz[2])) * float(size[1]) - sin_t * float(size[0]))
    return float(pos[2])


def compute_grounded_z0(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    cache: CollisionGeomCache,
    q_joint: np.ndarray,
    quat_wxyz: np.ndarray,
    qpos_adr: np.ndarray,
    *,
    clearance_m: float = 0.0005,
    root_xy: tuple[float, float] = (0.0, 0.0),
) -> tuple[float, list[tuple[int, float]]]:
    """Place robot with exact FK so lowest collision surface kisses z = clearance_m."""
    probe_z = 0.5
    data.qpos[0] = float(root_xy[0])
    data.qpos[1] = float(root_xy[1])
    data.qpos[2] = probe_z
    data.qpos[3:7] = quat_normalize(np.asarray(quat_wxyz, dtype=np.float64))
    data.qpos[qpos_adr] = np.asarray(q_joint, dtype=np.float64)
    mujoco.mj_kinematics(model, data)

    geom_z: list[tuple[int, float]] = []
    min_z = float("inf")
    for gid, gtype, size, verts in zip(
        cache.geom_ids, cache.geom_types, cache.geom_sizes, cache.mesh_verts, strict=True
    ):
        z_lo = _geom_lowest_z_world(data, gid, gtype, size, verts)
        geom_z.append((gid, z_lo))
        if z_lo < min_z:
            min_z = z_lo

    if not np.isfinite(min_z):
        return 0.228, []
    z0 = probe_z - min_z + float(clearance_m)
    # Return per-geom heights relative to ground after shift
    shifted = [(gid, z_lo - min_z + float(clearance_m)) for gid, z_lo in geom_z]
    shifted.sort(key=lambda item: item[1])
    return float(z0), shifted


def estimate_initial_base_vel(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    cache: CollisionGeomCache,
    q_joint: np.ndarray,
    dq_joint: np.ndarray,
    quat_wxyz: np.ndarray,
    gyro_b: np.ndarray,
    qpos_adr: np.ndarray,
    dof_adr: np.ndarray,
    z0: float,
    *,
    mode: str = "kinematic_contact",
    contact_threshold_m: float = 0.035,
) -> tuple[np.ndarray, list[str]]:
    """Estimate initial base linear velocity in world frame using no-slip support kinematics."""
    if mode == "zero":
        return np.zeros(3, dtype=np.float64), []

    data.qpos[0:3] = np.array([0.0, 0.0, float(z0)], dtype=np.float64)
    data.qpos[3:7] = quat_normalize(np.asarray(quat_wxyz, dtype=np.float64))
    data.qpos[qpos_adr] = np.asarray(q_joint, dtype=np.float64)
    data.qvel[:] = 0.0
    data.qvel[3:6] = np.asarray(gyro_b, dtype=np.float64)
    data.qvel[dof_adr] = np.asarray(dq_joint, dtype=np.float64)
    mujoco.mj_forward(model, data)

    # Measure world linear velocity of support sites when base linear vel == 0.
    candidates: list[tuple[str, float, np.ndarray]] = []
    vel6 = np.zeros(6, dtype=np.float64)
    for sid, sname in zip(cache.support_site_ids, cache.support_site_names, strict=True):
        sz = float(data.site_xpos[sid, 2])
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_SITE, sid, vel6, 0)
        v_lin_w = vel6[3:6].copy()
        candidates.append((sname, sz, v_lin_w))

    if not candidates:
        return np.zeros(3, dtype=np.float64), []

    min_sz = min(c[1] for c in candidates)
    active = [c for c in candidates if (c[1] - min_sz) <= contact_threshold_m and c[1] <= 0.12]
    if not active:
        active = [min(candidates, key=lambda c: c[1])]

    weights = np.array([np.exp(-max(0.0, c[1] - min_sz) / 0.015) for c in active], dtype=np.float64)
    weights /= np.sum(weights)
    v_contact = np.sum([w * c[2] for w, c in zip(weights, active, strict=True)], axis=0)
    v_base = -v_contact
    v_base[0] = float(np.clip(v_base[0], -1.5, 1.5))
    v_base[1] = float(np.clip(v_base[1], -1.5, 1.5))
    v_base[2] = float(np.clip(v_base[2], -0.25, 0.25))
    return v_base, [c[0] for c in active]


def build_real_ghost_qpos(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    cache: CollisionGeomCache,
    qpos_adr: np.ndarray,
    q_real: np.ndarray,
    quat_real: np.ndarray,
    sim_root_xy: np.ndarray,
    *,
    clearance_m: float = 0.0005,
) -> tuple[np.ndarray, np.ndarray]:
    """Compute grounded kinematic qpos & CoM trajectory for the Real Ghost robot."""
    k_steps = len(q_real)
    ghost_qpos = np.zeros((k_steps, model.nq), dtype=np.float64)
    ghost_com = np.zeros((k_steps, 3), dtype=np.float64)
    for k in range(k_steps):
        xy = (float(sim_root_xy[k, 0]), float(sim_root_xy[k, 1]))
        z_k, _ = compute_grounded_z0(
            model, data, cache, q_real[k], quat_real[k], qpos_adr,
            clearance_m=clearance_m, root_xy=xy,
        )
        data.qpos[0] = xy[0]
        data.qpos[1] = xy[1]
        data.qpos[2] = z_k
        data.qpos[3:7] = quat_normalize(quat_real[k].astype(np.float64))
        data.qpos[qpos_adr] = q_real[k].astype(np.float64)
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        ghost_qpos[k] = data.qpos.copy()
        ghost_com[k] = data.subtree_com[1].copy() if model.nbody > 1 else data.qpos[:3].copy()
    return ghost_qpos, ghost_com
