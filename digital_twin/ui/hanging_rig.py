"""Visual-only Hanging Hoist (移位机), Rear-Arm Lifting Shaft, 2 Vertical Ropes & Dual Rear Support Rods.

Strictly visual (zero MuJoCo collision, zero mass/inertia, zero extra DoFs):
  - Hoist (`chassisLink` + boom + hanger + electric actuator) rests squarely on the
    z=0 ground plane (all 4 caster wheels touching the floor).
  - A transverse lifting shaft sits cleanly behind Pikachu's shoulder/arm-pitch joints
    (`local x=-0.005, z=+0.166`, spanning `y in [-0.184, +0.184]`), clear of both arms
    and clear below the head.
  - 2 nearly vertical lifting ropes run straight up from the left/right ends of that
    rear-arm shaft (`y=±0.178`) to the hoist spreader hooks (`y=±0.180, z=1.198`),
    staying cleanly outside Pikachu's head (`|y| <= 0.161`) with zero interference.
  - 2 rigid rear support rods + mounting backplate & mast clamp collars connect the
    rear of `base_link` (`z≈0.765 m`) straight back to the hoist frame crossbar
    (`x=-1.045, y=±0.155, z=0.750 m`).
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import trimesh
from trimesh.exchange.gltf import export_glb
from trimesh.visual.material import PBRMaterial
import viser
import viser.transforms as vtf

from mjlab.viewer.viser.appearance import matte_glb

LIFTING_MACHINE_MESH_DIR = (
    Path(__file__).resolve().parent.parent / "assets" / "lifting_machine" / "meshes"
)

# Exact assembly offsets from liftingMachine.xml (chassis sits flush on z=0.0)
_BOOM_POS = np.array([-1.2007, 0.0, 1.5368], dtype=np.float64)
_HANGER_POS = _BOOM_POS + np.array([1.1957, 0.0, -0.22395], dtype=np.float64)
_EROD_POS = np.array([-1.0125, 0.0, 0.75763], dtype=np.float64)

# Spreader bar hook world positions (matching liftingMachine.xml hangingPoint1/2)
_HOOK_LEFT_W = _HANGER_POS + np.array([0.0, +0.180, -0.115], dtype=np.float64)
_HOOK_RIGHT_W = _HANGER_POS + np.array([0.0, -0.180, -0.115], dtype=np.float64)

# Rear hoist crossbar attachment points (measured directly on chassisLink.STL at z=0.75)
_MAST_CLAMP_LEFT_W = np.array([-1.045, +0.155, 0.750], dtype=np.float64)
_MAST_CLAMP_RIGHT_W = np.array([-1.045, -0.155, 0.750], dtype=np.float64)

# Rear-arm horizontal lifting shaft in base_link frame:
#   - Behind arm_pitch joints (arm_pitch at local x=+0.065, z=+0.166)
#   - Below head_yaw_link bottom (local z=+0.203)
#   - Rope anchor y=±0.178 clears head width (|y| <= 0.161) and hangs virtually vertical to y=±0.180
_SHOULDER_SHAFT_LEFT_LOCAL = np.array([-0.005, +0.186, +0.166], dtype=np.float64)
_SHOULDER_SHAFT_RIGHT_LOCAL = np.array([-0.005, -0.186, +0.166], dtype=np.float64)
_HARNESS_LOCAL = (
    (_HOOK_LEFT_W, np.array([-0.005, +0.178, +0.166], dtype=np.float64)),
    (_HOOK_RIGHT_W, np.array([-0.005, -0.178, +0.166], dtype=np.float64)),
)
_REAR_ROD_LOCAL = (
    (_MAST_CLAMP_LEFT_W, np.array([-0.042, +0.048, +0.115], dtype=np.float64)),
    (_MAST_CLAMP_RIGHT_W, np.array([-0.042, -0.048, +0.115], dtype=np.float64)),
)
_BACKPLATE_LOCAL_POS = np.array([-0.046, 0.0, 0.115], dtype=np.float64)

_SHAFT_RADIUS = 0.0075
_SHAFT_RGBA = (132, 142, 156, 255)
_ROPE_RADIUS = 0.0044
_ROPE_RGBA = (46, 52, 62, 255)
_ROD_RADIUS = 0.0090
_ROD_RGBA = (158, 168, 182, 255)


def _mesh_to_matte_glb(mesh: trimesh.Trimesh, rgba_u8: tuple[int, int, int, int]) -> bytes:
    """Export a trimesh with clean non-metallic mjlab PBR shading."""
    m = mesh.copy()
    mat = PBRMaterial(
        baseColorFactor=np.asarray(rgba_u8, dtype=np.uint8),
        metallicFactor=0.0,
        roughnessFactor=0.82,
        doubleSided=True,
    )
    m.visual = trimesh.visual.TextureVisuals(material=mat)
    raw = export_glb(trimesh.Scene(m))
    return matte_glb(raw)


def _cylinder_glb(radius: float, length: float, rgba_u8: tuple[int, int, int, int]) -> bytes:
    """Exact-length cylinder GLB along local +Z centered at origin (scale=1.0)."""
    cyl = trimesh.creation.cylinder(radius=radius, height=max(float(length), 0.005), sections=16)
    return _mesh_to_matte_glb(cyl, rgba_u8)


def _segment_pose(p0: np.ndarray, p1: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Return midpoint, wxyz quaternion aligning local +Z along (p1 - p0), and exact length."""
    diff = p1 - p0
    length = float(np.linalg.norm(diff))
    mid = 0.5 * (p0 + p1)
    if length < 1e-6:
        return mid, np.array([1.0, 0.0, 0.0, 0.0]), 0.005
    z_axis = diff / length
    ref = np.array([0.0, 1.0, 0.0]) if abs(z_axis[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
    x_axis = np.cross(ref, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    rot = np.column_stack([x_axis, y_axis, z_axis])
    wxyz = vtf.SO3.from_matrix(rot).wxyz
    return mid, wxyz, length


class HangingRigVisual:
    """Viser scene rig: grounded hoist + rear-arm shaft + 2 vertical ropes + 2 rear support rods."""

    def __init__(
        self,
        server: viser.ViserServer,
        *,
        visible: bool = True,
        rear_support_visible: bool = True,
    ) -> None:
        self.server = server
        self._visible = bool(visible)
        self._rear_support_visible = bool(rear_support_visible)
        self._loaded_meshes: list[str] = []
        self._static_handles: list[Any] = []
        self._rear_support_static_handles: list[Any] = []
        self._shaft_handles: list[Any] = [None]
        self._shaft_lengths: list[float] = [0.0]
        self._rope_handles: list[Any] = [None] * len(_HARNESS_LOCAL)
        self._rod_handles: list[Any] = [None] * len(_REAR_ROD_LOCAL)
        self._rope_lengths: list[float] = [0.0] * len(_HARNESS_LOCAL)
        self._rod_lengths: list[float] = [0.0] * len(_REAR_ROD_LOCAL)
        self._backplate_handle: Any | None = None
        self._last_base_pose: tuple[tuple[float, ...], tuple[float, ...]] | None = None
        self._last_scene_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)

        self._root = server.scene.add_frame(
            "/pikachu_rig",
            position=(0.0, 0.0, 0.0),
            show_axes=False,
            visible=self._visible,
        )

        # 1. Load static lifting machine STL parts flush on z=0.0
        parts = [
            ("chassis", "chassisLink.STL", np.zeros(3), (212, 218, 226, 255)),
            ("boom", "cantileverBeamLink.STL", _BOOM_POS, (206, 212, 222, 255)),
            ("hanger", "hangerLink.STL", _HANGER_POS, (88, 95, 106, 255)),
            ("actuator_outer", "electricRod1Link.STL", _EROD_POS, (64, 70, 80, 255)),
            ("actuator_inner", "electricRod2Link.STL", _EROD_POS, (186, 194, 204, 255)),
        ]
        for key, fname, pos, rgba in parts:
            stl_path = LIFTING_MACHINE_MESH_DIR / fname
            if not stl_path.is_file():
                continue
            mesh = trimesh.load(stl_path, force="mesh")
            glb = _mesh_to_matte_glb(mesh, rgba)
            h = server.scene.add_glb(
                f"/pikachu_rig/hoist/{key}",
                glb,
                position=tuple(float(v) for v in pos),
                cast_shadow=True,
                receive_shadow=True,
                visible=self._visible,
            )
            self._static_handles.append(h)
            self._loaded_meshes.append(key)

        # 2. Mast clamp collars where the two rear rigid rods bolt onto the hoist crossbar
        rear_vis = self._visible and self._rear_support_visible
        collar_mesh = trimesh.creation.box(extents=(0.052, 0.044, 0.046))
        collar_glb = _mesh_to_matte_glb(collar_mesh, (72, 78, 88, 255))
        for side_name, clamp_pos in (("left", _MAST_CLAMP_LEFT_W), ("right", _MAST_CLAMP_RIGHT_W)):
            h = server.scene.add_glb(
                f"/pikachu_rig/mast_clamp_{side_name}",
                collar_glb,
                position=tuple(float(v) for v in clamp_pos),
                cast_shadow=True,
                receive_shadow=True,
                visible=rear_vis,
            )
            self._rear_support_static_handles.append(h)

        # 3. Rear mounting plate bolted on the back of Pikachu's base_link
        plate_mesh = trimesh.creation.box(extents=(0.014, 0.118, 0.044))
        plate_glb = _mesh_to_matte_glb(plate_mesh, (76, 84, 96, 255))
        self._backplate_handle = server.scene.add_glb(
            "/pikachu_rig/rear_backplate",
            plate_glb,
            position=(0.0, 0.0, 0.765),
            cast_shadow=True,
            receive_shadow=True,
            visible=rear_vis,
        )
        self._rear_support_static_handles.append(self._backplate_handle)

        # 4. Initialize shaft, 2 vertical ropes, and 2 rear support rods at nominal hanging pose
        self.update(np.array([0.0, 0.0, 0.65]), np.eye(3))

    @property
    def visible(self) -> bool:
        return self._visible

    @property
    def rear_support_visible(self) -> bool:
        return self._rear_support_visible

    @property
    def loaded_mesh_names(self) -> list[str]:
        return list(self._loaded_meshes)

    def set_visible(self, visible: bool) -> None:
        v = bool(visible)
        if v == self._visible:
            return
        self._visible = v
        self._root.visible = v
        for group in (self._static_handles, self._shaft_handles, self._rope_handles):
            for h in group:
                if h is not None:
                    h.visible = v
        rear_v = v and self._rear_support_visible
        for group in (self._rear_support_static_handles, self._rod_handles):
            for h in group:
                if h is not None:
                    h.visible = rear_v

    def set_rear_support_visible(self, visible: bool) -> None:
        rv = bool(visible)
        self._rear_support_visible = rv
        eff = self._visible and rv
        for group in (self._rear_support_static_handles, self._rod_handles):
            for h in group:
                if h is not None:
                    h.visible = eff

    def _upsert_segment(
        self,
        handles: list[Any],
        lengths: list[float],
        idx: int,
        name: str,
        p0: np.ndarray,
        p1: np.ndarray,
        *,
        radius: float,
        rgba: tuple[int, int, int, int],
        cast_shadow: bool,
        visible: bool | None = None,
    ) -> None:
        mid, wxyz, length = _segment_pose(p0, p1)
        pos_t = tuple(float(x) for x in mid)
        wxyz_t = tuple(float(x) for x in wxyz)
        vis = self._visible if visible is None else bool(visible)
        if handles[idx] is None or abs(length - lengths[idx]) > 0.004:
            glb = _cylinder_glb(radius=radius, length=length, rgba_u8=rgba)
            handles[idx] = self.server.scene.add_glb(
                name,
                glb,
                position=pos_t,
                wxyz=wxyz_t,
                cast_shadow=cast_shadow,
                receive_shadow=cast_shadow,
                visible=vis,
            )
            lengths[idx] = length
        else:
            handles[idx].position = pos_t
            handles[idx].wxyz = wxyz_t
            handles[idx].visible = vis

    def update(
        self,
        base_pos: np.ndarray,
        base_rot_mat: np.ndarray,
        *,
        scene_offset: np.ndarray | None = None,
    ) -> None:
        """Update rear-arm shaft, 2 vertical lifting ropes, 2 rear support rods, and backplate."""
        if scene_offset is not None:
            off_t = tuple(round(float(x), 4) for x in np.asarray(scene_offset).reshape(3))
            if off_t != self._last_scene_offset:
                self._last_scene_offset = off_t
                self._root.position = off_t

        if not self._visible:
            return
        bp = np.asarray(base_pos, dtype=np.float64).reshape(3)
        rm = np.asarray(base_rot_mat, dtype=np.float64).reshape(3, 3)

        key = (
            tuple(round(float(x), 4) for x in bp),
            tuple(round(float(x), 4) for x in rm.ravel()),
        )
        if key == self._last_base_pose:
            return
        self._last_base_pose = key

        # Rear mounting plate on base_link
        if self._backplate_handle is not None:
            plate_w = bp + rm @ _BACKPLATE_LOCAL_POS
            self._backplate_handle.position = tuple(float(x) for x in plate_w)
            self._backplate_handle.wxyz = tuple(float(x) for x in vtf.SO3.from_matrix(rm).wxyz)

        # Transverse lifting shaft behind both arm-pitch joints
        shaft_l = bp + rm @ _SHOULDER_SHAFT_LEFT_LOCAL
        shaft_r = bp + rm @ _SHOULDER_SHAFT_RIGHT_LOCAL
        self._upsert_segment(
            self._shaft_handles,
            self._shaft_lengths,
            0,
            "/pikachu_rig/rear_arm_shaft",
            shaft_r,
            shaft_l,
            radius=_SHAFT_RADIUS,
            rgba=_SHAFT_RGBA,
            cast_shadow=True,
        )

        # 2 nearly vertical lifting ropes from rear-arm shaft outer ends up to hanger hooks (clear of head)
        for i, (hook_w, local_pt) in enumerate(_HARNESS_LOCAL):
            anchor_w = bp + rm @ local_pt
            self._upsert_segment(
                self._rope_handles,
                self._rope_lengths,
                i,
                f"/pikachu_rig/rope_{i}",
                anchor_w,
                hook_w,
                radius=_ROPE_RADIUS,
                rgba=_ROPE_RGBA,
                cast_shadow=False,
            )

        # 2 rigid rear support rods from hoist mast clamps to back of base_link
        rear_vis = self._visible and self._rear_support_visible
        for i, (mast_w, local_pt) in enumerate(_REAR_ROD_LOCAL):
            anchor_w = bp + rm @ local_pt
            self._upsert_segment(
                self._rod_handles,
                self._rod_lengths,
                i,
                f"/pikachu_rig/rear_rod_{i}",
                mast_w,
                anchor_w,
                radius=_ROD_RADIUS,
                rgba=_ROD_RGBA,
                cast_shadow=True,
                visible=rear_vis,
            )
