"""Offscreen MuJoCo XML 3D renderer for `real-deploy` web UI (real Pikachu V038 STL meshes).

Runs all EGL/MuJoCo `Renderer` calls on a single dedicated worker thread so OpenGL/EGL
thread-affinity is always respected under `ThreadingHTTPServer`.
"""

from __future__ import annotations

from concurrent.futures import Future
import io
import math
import os
from pathlib import Path
import queue
import threading
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

from runtime._paths import bootstrap_paths

bootstrap_paths()

from runtime.config import DeployConfig  # noqa: E402

# Multi-color Pikachu V038 limb coding (matches digital_twin/core/mjlab_backend.py)
_LIMB_RGBA: dict[str, tuple[float, float, float, float]] = {
    "base_link": (0.96, 0.81, 0.23, 1.0),
    "head_": (0.98, 0.84, 0.26, 1.0),
    "tail_": (0.86, 0.54, 0.16, 1.0),
    "left_arm_": (0.22, 0.52, 0.89, 1.0),
    "left_elbow": (0.22, 0.52, 0.89, 1.0),
    "right_arm_": (0.14, 0.64, 0.58, 1.0),
    "right_elbow": (0.14, 0.64, 0.58, 1.0),
    "left_hip_": (0.31, 0.44, 0.83, 1.0),
    "left_knee": (0.31, 0.44, 0.83, 1.0),
    "left_ankle": (0.20, 0.30, 0.62, 1.0),
    "right_hip_": (0.16, 0.56, 0.50, 1.0),
    "right_knee": (0.16, 0.56, 0.50, 1.0),
    "right_ankle": (0.11, 0.40, 0.36, 1.0),
}
_HIGHLIGHT_RGBA = (0.98, 0.34, 0.16, 1.0)


def _euler_rpy_deg_to_quat_wxyz(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    r, p, y = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    cr, sr = math.cos(0.5 * r), math.sin(0.5 * r)
    cp, sp = math.cos(0.5 * p), math.sin(0.5 * p)
    cy, sy = math.cos(0.5 * y), math.sin(0.5 * y)
    return np.array(
        [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ],
        dtype=np.float64,
    )


def _camera_for_joint(name: str) -> tuple[float, float]:
    # MuJoCo azimuth is the viewing direction. The left side is +Y.
    side = -1 if name.startswith("left_") else 1
    if name.startswith("tail_"):
        return (22, -68) if name.endswith("yaw") else (63, -12)
    if "roll" in name or "elbow" in name:
        return 180 - side * 16, -10
    if name.endswith("yaw") and "arm" not in name:
        return side * 133, -58
    return side * 108, -12


def _fit(model, data, cam, ids, aspect, anchor=None):
    """Fit oriented mesh bounds to the perspective frustum, including their depth."""
    signs = np.array([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)])
    boxes = model.geom_aabb[ids]
    corners = boxes[:, None, :3] + signs * boxes[:, None, 3:]
    points = (corners @ data.geom_xmat[ids].reshape(-1, 3, 3).transpose(0, 2, 1)
              + data.geom_xpos[ids, None, :]).reshape(-1, 3)
    az, el = np.radians([cam.azimuth, cam.elevation])
    forward = np.array([np.cos(az)*np.cos(el), np.sin(az)*np.cos(el), np.sin(el)])
    right = np.array([np.sin(az), -np.cos(az), 0])
    up = np.cross(right, forward)
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    if anchor is not None:
        center = 0.55 * anchor + 0.45 * center
        points = np.vstack((points, anchor))
    cam.lookat[:] = center
    rel = points - center
    size = np.maximum(np.abs(rel @ up), np.abs(rel @ right) / aspect)
    cam.distance = max(0.36, np.max(size / (0.84 * math.tan(math.radians(model.vis.global_.fovy/2)))
                                    - rel @ forward))
    return forward


def _pointer(mujoco, scene, origin, direction, forward, cam, *, heading=False):
    # Draw a hinge marker on a plane in front of the model. Perspective division
    # preserves the exact projected pivot even when a cover hides the joint.
    eye = cam.lookat - forward * cam.distance
    def project(point):
        ray = point - eye
        return eye + ray * (0.25 * cam.distance / (ray @ forward))
    start = project(origin)
    end = project(origin + direction * ((0.20 if heading else 0.135) * cam.distance))
    # Normalize the projected length so even close-up views have a legible indicator.
    axis = end - start
    length = np.linalg.norm(axis)
    if length > 1e-6:
        end = start + axis / length * cam.distance * (0.103 if heading else 0.065)
    unit = cam.distance * 0.25
    for shape, size, color in (
        (mujoco.mjtGeom.mjGEOM_ARROW, 0.011, [0.14, 0.025, 0.26, 1]),
        (mujoco.mjtGeom.mjGEOM_SPHERE, 0.025, [0.04, 0.08, 0.16, 1]),
        (mujoco.mjtGeom.mjGEOM_SPHERE, 0.016, [1, 0.95, 0.85, 1]),
    ):
        g = scene.geoms[scene.ngeom]
        scene.ngeom += 1
        offset = 0.022 if color[1] > 0.9 else 0
        mujoco.mjv_initGeom(g, shape, np.full(3, size*unit), start-forward*unit*offset,
                            np.eye(3).ravel(), np.array(color, dtype=np.float32))
        if shape == mujoco.mjtGeom.mjGEOM_ARROW:
            mujoco.mjv_connector(g, shape, size*unit, start, end)
        g.emission = 0.35


class RobotXmlRenderer:
    """Thread-safe offscreen MuJoCo XML renderer with static pose caching."""

    def __init__(self, cfg: DeployConfig, *, width: int = 560, height: int = 420) -> None:
        self.cfg = cfg
        self.width = int(width)
        self.height = int(height)
        self._queue: queue.Queue[tuple[str, dict[str, Any], Future] | None] = queue.Queue()
        self._cache: dict[str, bytes] = {}
        self._ready = threading.Event()
        self._init_error: str = ""
        self._thread = threading.Thread(target=self._worker, name="mujoco-xml-renderer", daemon=True)
        self._thread.start()
        self._ready.wait(timeout=10.0)

    def _build_bright_model(self):
        import mujoco
        import yaml

        meta_path = self.cfg.bundle_dir / "policy_meta.yaml"
        scene_rel = "scene.xml"
        if meta_path.is_file():
            meta = yaml.safe_load(meta_path.read_text(encoding="utf-8")) or {}
            scene_rel = str(meta.get("scene_xml", "scene.xml"))
        scene_xml = (self.cfg.bundle_dir / scene_rel).resolve()
        root = ET.fromstring(scene_xml.read_text(encoding="utf-8"))
        compiler = root.find("compiler")
        if compiler is not None:
            compiler.set("meshdir", str((scene_xml.parent / "meshes").resolve()))

        # Bright Apple studio skybox & crisp lighting
        asset = root.find("asset")
        if asset is not None:
            for tex in list(asset.findall("texture")):
                if tex.attrib.get("type") == "skybox":
                    asset.remove(tex)
            ET.SubElement(
                asset,
                "texture",
                type="skybox",
                builtin="gradient",
                rgb1="0.93 0.96 1.0",
                rgb2="0.82 0.89 0.97",
                width="256",
                height="256",
            )
            for tex in asset.findall("texture"):
                if tex.attrib.get("name") == "groundplane":
                    tex.set("rgb1", "0.89 0.93 0.98")
                    tex.set("rgb2", "0.84 0.89 0.95")
                    tex.set("markrgb", "0.75 0.82 0.90")

        visual = root.find("visual")
        if visual is None:
            visual = ET.SubElement(root, "visual")
        settings = visual.find("global")
        if settings is None:
            settings = ET.SubElement(visual, "global")
        settings.set("offwidth", str(self.width))
        settings.set("offheight", str(self.height))
        headlight = visual.find("headlight")
        if headlight is None:
            headlight = ET.SubElement(visual, "headlight")
        headlight.set("active", "1")
        headlight.set("diffuse", "0.72 0.72 0.74")
        headlight.set("ambient", "0.42 0.44 0.48")
        headlight.set("specular", "0.18 0.18 0.22")

        # Remove physical tail geometry so rendered previews match the tailless model
        for body_el in root.iter("body"):
            if body_el.attrib.get("name", "").startswith("tail_"):
                for geom_el in list(body_el.findall("geom")):
                    body_el.remove(geom_el)

        # Apply Pikachu limb colors directly to visual geoms
        for geom in root.iter("geom"):
            gname = geom.attrib.get("name", "")
            if gname.endswith("_visual"):
                for prefix, rgba in _LIMB_RGBA.items():
                    if gname.startswith(prefix):
                        geom.set("rgba", " ".join(f"{v:.2f}" for v in rgba))
                        break

        xml_str = ET.tostring(root, encoding="unicode")
        return mujoco.MjModel.from_xml_string(xml_str)

    def _worker(self) -> None:
        os.environ.setdefault("MUJOCO_GL", "egl")
        try:
            import mujoco
            from PIL import Image

            model = self._build_bright_model()
            data = mujoco.MjData(model)
            renderer = mujoco.Renderer(model, height=self.height, width=self.width)
            orig_geom_rgba = model.geom_rgba.copy()

            qpos_adr = {}
            child_body_id = {}
            for j in self.cfg.policy_joints:
                jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j.mjcf_name)
                if jid >= 0:
                    qpos_adr[j.name] = int(model.jnt_qposadr[jid])
                    child_body_id[j.name] = int(model.jnt_bodyid[jid])

            body_geoms: dict[int, list[int]] = {}
            for gid in range(model.ngeom):
                bid = int(model.geom_bodyid[gid])
                gname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
                if gname.endswith("_visual"):
                    body_geoms.setdefault(bid, []).append(gid)

            self._ready.set()

            while True:
                item = self._queue.get()
                if item is None:
                    break
                kind, params, fut = item
                try:
                    img_bytes = self._render_one(
                        mujoco, Image, model, data, renderer, orig_geom_rgba, qpos_adr, child_body_id, body_geoms, kind, params
                    )
                    fut.set_result(img_bytes)
                except Exception as exc:
                    fut.set_exception(exc)
            renderer.close()
        except Exception as exc:
            self._init_error = str(exc)
            self._ready.set()

    def _render_one(
        self,
        mujoco,
        Image,
        model,
        data,
        renderer,
        orig_geom_rgba: np.ndarray,
        qpos_adr: dict[str, int],
        child_body_id: dict[str, int],
        body_geoms: dict[int, list[int]],
        kind: str,
        params: dict[str, Any],
    ) -> bytes:
        model.geom_rgba[:] = orig_geom_rgba
        mujoco.mj_resetData(model, data)

        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [0.0, 0.0, 0.28]
        cam.azimuth = 138.0
        cam.elevation = -18.0
        cam.distance = 0.88

        ids = [gid for group in body_geoms.values() for gid in group]
        pointer = None
        if kind == "imu":
            data.qpos[0:3] = [0.0, 0.0, 0.36]
            if params.get("quat_wxyz") is not None:
                q = np.asarray(params["quat_wxyz"], dtype=np.float64)
                n = float(np.linalg.norm(q))
                data.qpos[3:7] = (q / n) if n > 1e-6 else [1.0, 0.0, 0.0, 0.0]
            else:
                rpy = params.get("rpy_deg", [0.0, 0.0, 0.0])
                data.qpos[3:7] = _euler_rpy_deg_to_quat_wxyz(float(rpy[0]), float(rpy[1]), float(rpy[2]))
            q_pol = params.get("q_policy")
            for j in self.cfg.policy_joints:
                adr = qpos_adr.get(j.name)
                if adr is not None:
                    data.qpos[adr] = float(q_pol[j.policy_idx]) if q_pol is not None else float(j.default_pos_biped)
            axis = params.get("step_id", "level").split("_")[0]
            cam.azimuth, cam.elevation = {
                "roll": (180, -4), "pitch": (90, -4), "yaw": (0, -89),
            }.get(axis, (138, -16))

        elif kind == "joint":
            jname = str(params["joint_name"])
            j = self.cfg.by_name[jname]
            pose = str(params.get("pose", "live"))
            data.qpos[0:3] = [0.0, 0.0, 0.42]
            data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
            q_pol = params.get("q_policy")
            for jj in self.cfg.policy_joints:
                adr = qpos_adr.get(jj.name)
                if adr is not None:
                    if pose == "live" and q_pol is not None:
                        data.qpos[adr] = float(q_pol[jj.policy_idx])
                    else:
                        data.qpos[adr] = float(jj.default_pos_biped)
            # Override the target joint angle for low / pos / high reference poses
            adr_t = qpos_adr.get(jname)
            if adr_t is not None and pose != "live":
                lo, hi = j.jnt_range_rad
                if pose == "low":
                    data.qpos[adr_t] = lo
                elif pose in ("pos", "high"):
                    data.qpos[adr_t] = hi
                else:
                    raise ValueError("未知关节视图")

            mujoco.mj_forward(model, data)
            jid = model.joint(j.mjcf_name).id
            bid = child_body_id[jname]
            anchor = data.xanchor[jid]
            cam.azimuth, cam.elevation = _camera_for_joint(jname)
            selected = body_geoms.get(bid, [])
            scope = {bid}
            for child in range(bid+1, model.nbody):
                if model.body_parentid[child] in scope:
                    scope.add(child)
            moving = [gid for body in scope for gid in body_geoms.get(body, [])]
            # Stub bodies (e.g. tailless tail_pitch_link / tail_yaw_policy_stub) have no mesh.
            if not moving:
                anc = model.body_parentid[bid]
                while anc > 0 and not body_geoms.get(anc):
                    anc = model.body_parentid[anc]
                moving = body_geoms.get(anc, list(ids))
            model.geom_rgba[ids, :3] = [0.46, 0.56, 0.68]
            model.geom_rgba[ids, 3] = 0.16
            model.geom_rgba[moving] = [0.16, 0.44, 0.76, 0.65]
            if selected:
                model.geom_rgba[selected] = _HIGHLIGHT_RGBA
            forward = _fit(model, data, cam, moving, self.width/self.height, anchor)
            # A local radial vector rotates with the actual XML hinge.
            axis = model.jnt_axis[jid]
            radial = np.array([-1., 0., 0.]) if abs(axis[2]) > 0.8 else np.array([0., 0., -1.])
            radial -= axis * (axis @ radial)
            direction = data.xmat[bid].reshape(3, 3) @ (radial / np.linalg.norm(radial))
            pointer = (anchor.copy(), direction, forward, cam)

        elif kind == "pose":
            pname = str(params.get("pose_name", "biped"))
            if pname in ("crawl", "crawl_clamped"):
                q_vec, _ = self.cfg.compute_crawl_pose()
                data.qpos[0:3] = [0.0, 0.0, 0.226]
                data.qpos[3:7] = [0.76484219, 0.0, 0.64421769, 0.0]
            elif pname == "live" and params.get("q_policy") is not None:
                q_vec = np.asarray(params["q_policy"], dtype=np.float64)
                bp = params.get("base_pos_w")
                data.qpos[0:3] = bp if bp is not None else [0.0, 0.0, 0.228]
                q = params.get("quat_wxyz")
                data.qpos[3:7] = q if q is not None else [1.0, 0.0, 0.0, 0.0]
            else:
                q_vec = self.cfg.default_biped_policy
                data.qpos[0:3] = [0.0, 0.0, 0.228]
                data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
            for jj in self.cfg.policy_joints:
                adr = qpos_adr.get(jj.name)
                if adr is not None:
                    data.qpos[adr] = float(q_vec[jj.policy_idx])
            cam.lookat[:] = [0.0, 0.0, 0.24]
            cam.azimuth = 135.0
            cam.elevation = -16.0
            cam.distance = 0.88

        mujoco.mj_forward(model, data)
        if kind != "joint":
            forward = _fit(model, data, cam, ids, self.width/self.height)
            if kind == "imu" and axis == "yaw":
                bid = model.body("base_link").id
                pointer = (data.xpos[bid], data.xmat[bid].reshape(3, 3)[:, 0], forward, cam)
        options = mujoco.MjvOption()
        options.geomgroup[:] = 0
        options.geomgroup[2] = 1
        renderer.update_scene(data, camera=cam, scene_option=options)
        if pointer:
            _pointer(mujoco, renderer.scene, *pointer, heading=kind == "imu")
        rgb = renderer.render()
        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, format="JPEG", quality=92)
        return buf.getvalue()

    def _submit(self, kind: str, params: dict[str, Any], *, cache_key: str | None = None) -> bytes:
        if cache_key and cache_key in self._cache:
            return self._cache[cache_key]
        if self._init_error:
            raise RuntimeError(f"MuJoCo 渲染器不可用: {self._init_error}")
        fut: Future = Future()
        self._queue.put((kind, params, fut))
        data = fut.result(timeout=5.0)
        if cache_key:
            self._cache[cache_key] = data
        return data

    def render_imu_target(self, step_id: str, rpy_deg: list[float]) -> bytes:
        return self._submit("imu", {"rpy_deg": rpy_deg, "step_id": step_id}, cache_key=f"imu_target:{step_id}")

    def render_imu_live(self, step_id: str, quat_wxyz: list[float]) -> bytes:
        return self._submit("imu", {"quat_wxyz": quat_wxyz, "step_id": step_id})

    def render_joint(self, joint_name: str, pose: str = "pos", q_policy: list[float] | None = None) -> bytes:
        ck = f"joint:{joint_name}:{pose}" if pose != "live" else None
        return self._submit("joint", {"joint_name": joint_name, "pose": pose, "q_policy": q_policy}, cache_key=ck)

    def render_pose(
        self,
        pose_name: str = "biped",
        q_policy: list[float] | None = None,
        quat_wxyz: list[float] | None = None,
        base_pos_w: list[float] | None = None,
    ) -> bytes:
        ck = f"pose:{pose_name}" if pose_name != "live" else None
        return self._submit(
            "pose",
            {"pose_name": pose_name, "q_policy": q_policy, "quat_wxyz": quat_wxyz, "base_pos_w": base_pos_w},
            cache_key=ck,
        )

    def close(self) -> None:
        self._queue.put(None)
        if self._thread.is_alive():
            self._thread.join(timeout=1.5)
