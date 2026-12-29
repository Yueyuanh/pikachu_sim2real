"""Viser 3D dual-robot viewer & interactive Real2Sim short-horizon rollout workbench."""

from __future__ import annotations

from dataclasses import replace
import html
import json
import math
from pathlib import Path
import threading
import time
from typing import Any

import mujoco
import numpy as np
import viser
from viser import Icon, _messages

from .._paths import RECORDINGS_DIR, bootstrap_paths
from ..log_loader import RealRecording, RecordingSegment, discover_recordings, load_recording
from ..metrics import (
    BatchEvalSummary,
    RolloutMetrics,
    SweepResult,
    compute_rollout_metrics,
    run_parameter_sensitivity_sweep,
    run_sliding_window_batch,
)
from ..physics_rollout import RolloutConfig, RolloutResult, ShortHorizonRolloutEngine

bootstrap_paths()
from policy_core.bundle import BUNDLE_DIRS  # noqa: E402

WEB_ASSETS_DIR = Path(__file__).resolve().parent / "web_assets"
BRIDGE_LABEL = "rollout_ui_bridge"


def _mat_to_wxyz(mat9: np.ndarray) -> np.ndarray:
    q = np.empty(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q, mat9.reshape(9))
    return q


def _quat_wxyz_to_rpy_deg(q: np.ndarray) -> list[float]:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return [round(math.degrees(roll), 2), round(math.degrees(pitch), 2), round(math.degrees(yaw), 2)]


def _build_browser_script(motors: list[dict[str, Any]]) -> str:
    assets = {
        "html": (WEB_ASSETS_DIR / "rollout_dock.html").read_text(encoding="utf-8"),
        "css": (WEB_ASSETS_DIR / "rollout_dock.css").read_text(encoding="utf-8"),
        "motors": motors,
    }
    return (
        (WEB_ASSETS_DIR / "rollout_dock.js")
        .read_text(encoding="utf-8")
        .replace("__R2S_ASSETS__", json.dumps(assets, ensure_ascii=False))
    )


class Real2SimViserViewer:
    """Interactive Viser 3D dual-robot viewer + Real-vs-Sim chart dock."""

    MODE_LABELS: dict[str, str] = {
        "REAL · 纯实机数据回放 (无仿真推演)": "REAL",
        "L0+L1 · 开环推演 + L0 策略核对": "L0+L1",
        "L1 · 纯开环动作推演": "L1",
        "L2 · 闭环 ONNX 策略推演": "L2",
    }
    DISPLAY_LABELS: dict[str, str] = {
        "重叠对比 (Overlay)": "overlay",
        "并排对比 (Side-by-Side)": "side_by_side",
        "仅仿真 (Sim Only)": "sim_only",
        "仅实机 (Real Only)": "real_only",
    }
    VEL_LABELS: dict[str, str] = {
        "支撑端无滑移反推 (kinematic)": "kinematic_contact",
        "零初速度 (zero)": "zero",
    }
    GAIN_LABELS: dict[str, str] = {
        "实机实发增益 (log_gains)": "log_gains",
        "训练默认增益 (bundle_gains)": "bundle_gains",
    }

    def __init__(
        self,
        *,
        recordings_dir: Path | str = RECORDINGS_DIR,
        initial_npz: Path | str | None = None,
        initial_mode: str = "L0+L1",
        initial_t0: float | None = None,
        initial_horizon: float = 1.0,
        bundle_version: str = "v3",
        host: str = "0.0.0.0",
        port: int = 8086,
        headless_test: bool = False,
    ) -> None:
        self.recordings_dir = Path(recordings_dir)
        self.engine = ShortHorizonRolloutEngine(bundle_version=bundle_version)
        self._vis_sim_data = mujoco.MjData(self.engine.model)
        self._vis_real_data = mujoco.MjData(self.engine.model)

        self._recordings = discover_recordings(self.recordings_dir, include_twin=True, min_duration_s=0.5)
        if initial_npz is not None:
            init_path = Path(initial_npz).resolve()
            if not any(Path(r["path"]).resolve() == init_path for r in self._recordings):
                self._recordings.insert(
                    0,
                    {
                        "label": f"[FILE] {init_path.name}",
                        "name": init_path.name,
                        "path": str(init_path),
                        "target": "custom",
                        "duration_s": 0.0,
                        "rl_duration_s": 0.0,
                        "rl_policy": "",
                    },
                )
        if not self._recordings:
            raise RuntimeError(f"No valid Stage 05 blackbox .npz recordings found in {self.recordings_dir}")

        chosen_path = Path(initial_npz).resolve() if initial_npz is not None else Path(self._recordings[0]["path"])
        self.rec: RealRecording = load_recording(chosen_path)
        self._active_seg: RecordingSegment | None = self.rec.best_rl_segment()

        if initial_t0 is not None:
            start_idx = self.rec.index_at_time(initial_t0)
        elif self._active_seg is not None:
            start_idx = self._active_seg.start_idx + max(0, self._active_seg.num_frames // 3)
        else:
            start_idx = 0

        self.cfg = RolloutConfig(
            mode=initial_mode.upper(),
            start_idx=start_idx,
            horizon_s=float(np.clip(initial_horizon, 0.2, 60.0 if initial_mode.upper() == "REAL" else 3.0)),
            bundle_version=bundle_version,
            ground_friction=self.engine.default_ground_friction,
            compute_ghost=(initial_mode.upper() != "REAL"),
        )
        self.result: RolloutResult = self.engine.run_rollout(self.rec, self.cfg)
        self.metrics: RolloutMetrics = compute_rollout_metrics(self.result, soft_limits=self.engine.soft_limits)
        self._last_batch: BatchEvalSummary | None = None
        self._last_sweep: SweepResult | None = None

        # Playback & view state
        self._lock = threading.Lock()
        self._queue: list[dict[str, Any]] = []
        self._suppress_ui = False
        self._frame_idx = 0
        self._play_accum = 0.0
        self._paused = False
        self._scrubbing = False
        self._sidebar_seek_hold_until = 0.0
        self._loop = True
        self._speed = 0.5
        self._display_mode = "overlay"
        self._camera_tracking = True
        self._show_com_markers = True
        self._show_dock = True
        self._data_seq = 0
        self._cursor_seq = 0
        self._last_cursor_state: tuple[int, bool, bool] | None = None
        self._last_slider_sync_idx = -1
        self._scene_offset = np.zeros(3, dtype=np.float64)
        self._grid_section_size = 2.0
        az = math.radians(135.0)
        el = math.radians(22.0)
        self._default_cam_offset = (
            np.array([-math.cos(el) * math.cos(az), -math.cos(el) * math.sin(az), math.sin(el)], dtype=np.float64)
            * 1.45
        )

        self._sim_handles: dict[int, viser.SceneNodeHandle] = {}
        self._real_handles: dict[int, viser.SceneNodeHandle] = {}
        self.server: viser.ViserServer | None = None
        if not headless_test:
            self.server = viser.ViserServer(
                host=host,
                port=port,
                label="Pikachu Real2Sim Short-Horizon Rollout",
            )
            self._build_scene()
            self._build_gui()
            self._sync_3d_frame(0)
            self._publish_rollout_payload()
            self._publish_cursor(force=True)
            self._publish_diagnostics_html()

    def _enqueue(self, item: dict[str, Any]) -> None:
        with self._lock:
            self._queue.append(item)

    # ------------------------------------------------------------------
    # 3D Dual-Robot Scene Construction
    # ------------------------------------------------------------------
    def _add_robot_geoms(
        self,
        prefix: str,
        *,
        override_color: tuple[int, int, int] | None = None,
        override_opacity: float | None = None,
    ) -> dict[int, viser.SceneNodeHandle]:
        assert self.server is not None
        s = self.server
        m = self.engine.model
        handles: dict[int, viser.SceneNodeHandle] = {}
        for gid in range(m.ngeom):
            gtype = int(m.geom_type[gid])
            if gtype == int(mujoco.mjtGeom.mjGEOM_PLANE):
                continue
            if int(m.geom_group[gid]) == 3:
                continue
            rgba = m.geom_rgba[gid]
            color = override_color or tuple(int(np.clip(c * 255.0, 0, 255)) for c in rgba[:3])
            opacity = float(override_opacity) if override_opacity is not None else float(np.clip(rgba[3], 0.1, 1.0))
            name = f"/{prefix}/geom_{gid}"
            if gtype == int(mujoco.mjtGeom.mjGEOM_MESH):
                mid = int(m.geom_dataid[gid])
                vadr = int(m.mesh_vertadr[mid])
                vnum = int(m.mesh_vertnum[mid])
                fadr = int(m.mesh_faceadr[mid])
                fnum = int(m.mesh_facenum[mid])
                h = s.scene.add_mesh_simple(
                    name,
                    vertices=m.mesh_vert[vadr : vadr + vnum].astype(np.float32),
                    faces=m.mesh_face[fadr : fadr + fnum].astype(np.int32),
                    color=color,
                    opacity=opacity,
                    flat_shading=False,
                )
            elif gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
                h = s.scene.add_box(name, dimensions=tuple((m.geom_size[gid] * 2.0).tolist()), color=color, opacity=opacity)
            elif gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
                h = s.scene.add_icosphere(name, radius=float(m.geom_size[gid, 0]), color=color, opacity=opacity)
            elif gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
                h = s.scene.add_cylinder(
                    name,
                    radius=float(m.geom_size[gid, 0]),
                    height=float(m.geom_size[gid, 1] * 2.0),
                    color=color,
                    opacity=opacity,
                )
            else:
                continue
            handles[gid] = h
        return handles

    def _build_scene(self) -> None:
        assert self.server is not None
        s = self.server
        s.scene.set_up_direction("+z")
        self._ground_grid = s.scene.add_grid(
            "/ground/grid",
            width=20.0,
            height=20.0,
            cell_size=0.25,
            section_size=self._grid_section_size,
        )
        s.scene.add_light_ambient("/lights/ambient", color=(255, 255, 255), intensity=0.6)
        s.scene.add_light_directional("/lights/sun", color=(255, 250, 240), intensity=1.9, position=(3.0, 2.0, 5.0))

        self._sim_handles = self._add_robot_geoms("sim")
        self._real_handles = self._add_robot_geoms("real", override_color=(56, 189, 248), override_opacity=0.40)

        self._sim_com_dot = s.scene.add_icosphere("/markers/sim_com", radius=0.018, color=(245, 158, 11))
        self._real_com_dot = s.scene.add_icosphere("/markers/real_com", radius=0.018, color=(56, 189, 248))
        dummy = np.array([[[0.0, 0.0, 0.01], [0.0, 0.0, 0.02]]], dtype=np.float32)
        self._com_arrow = s.scene.add_arrows(
            "/markers/com_link",
            points=dummy,
            colors=np.array([[244, 63, 94]], dtype=np.uint8),
            shaft_radius=0.006,
            head_radius=0.014,
            head_length=0.026,
            visible=False,
        )

    def _apply_default_camera(self, client: viser.ClientHandle) -> None:
        try:
            client.camera.position = self._default_cam_offset
            client.camera.look_at = np.array([0.0, 0.0, 0.20], dtype=np.float64)
            client.camera.fov = math.radians(55.0)
        except Exception:
            pass

    def _sync_3d_frame(self, idx: int) -> None:
        if self.server is None:
            return
        res = self.result
        k = max(0, min(len(res.t_window) - 1, int(idx)))
        self._frame_idx = k

        m = self.engine.model
        is_real_only = res.config.mode.upper() == "REAL"
        if is_real_only:
            qpos_k, com_k = self.engine.compute_real_frame_qpos_and_com(res.q_real[k], res.quat_real[k])
            self._vis_sim_data.qpos[:] = qpos_k
            mujoco.mj_kinematics(m, self._vis_sim_data)
            has_ghost = False
            com_sim_k = com_k
        else:
            self._vis_sim_data.qpos[:] = res.sim_qpos[k]
            mujoco.mj_kinematics(m, self._vis_sim_data)
            com_sim_k = res.com_sim[k]
            has_ghost = res.ghost_qpos is not None
            if has_ghost:
                self._vis_real_data.qpos[:] = res.ghost_qpos[k]
                mujoco.mj_kinematics(m, self._vis_real_data)

        root_xy = self._vis_sim_data.xpos[self.engine.root_body_id].astype(np.float64)
        if self._camera_tracking:
            offset = np.array([-root_xy[0], -root_xy[1], 0.0], dtype=np.float64)
            step = self._grid_section_size
            grid_xy = np.round(root_xy[:2] / step) * step
            grid_pos = np.array([grid_xy[0] + offset[0], grid_xy[1] + offset[1], 0.0], dtype=np.float32)
        else:
            offset = np.zeros(3, dtype=np.float64)
            grid_pos = np.zeros(3, dtype=np.float32)
        self._scene_offset = offset

        show_sim = True if is_real_only else (self._display_mode in ("overlay", "side_by_side", "sim_only"))
        show_real = (not is_real_only) and has_ghost and self._display_mode in ("overlay", "side_by_side", "real_only")
        real_shift = np.array([0.0, 0.55, 0.0], dtype=np.float64) if self._display_mode == "side_by_side" else np.zeros(3)

        with self.server.atomic():
            self._ground_grid.position = grid_pos
            for gid, h in self._sim_handles.items():
                h.visible = show_sim
                if show_sim:
                    h.position = (self._vis_sim_data.geom_xpos[gid] + offset).astype(np.float32)
                    h.wxyz = _mat_to_wxyz(self._vis_sim_data.geom_xmat[gid]).astype(np.float32)
            for gid, h in self._real_handles.items():
                h.visible = show_real
                if show_real:
                    h.position = (self._vis_real_data.geom_xpos[gid] + offset + real_shift).astype(np.float32)
                    h.wxyz = _mat_to_wxyz(self._vis_real_data.geom_xmat[gid]).astype(np.float32)

            show_m = self._show_com_markers
            sim_c = np.array([com_sim_k[0] + offset[0], com_sim_k[1] + offset[1], 0.012], dtype=np.float32)
            self._sim_com_dot.visible = show_m and show_sim
            self._sim_com_dot.position = sim_c

            if show_m and show_real and res.ghost_com is not None:
                real_c = np.array(
                    [
                        res.ghost_com[k, 0] + offset[0] + real_shift[0],
                        res.ghost_com[k, 1] + offset[1] + real_shift[1],
                        0.012,
                    ],
                    dtype=np.float32,
                )
                self._real_com_dot.visible = True
                self._real_com_dot.position = real_c
                diff = float(np.linalg.norm(sim_c[:2] - real_c[:2]))
                if self._display_mode == "overlay" and diff > 0.015:
                    self._com_arrow.points = np.array([[real_c, sim_c]], dtype=np.float32)
                    self._com_arrow.visible = True
                else:
                    self._com_arrow.visible = False
            else:
                self._real_com_dot.visible = False
                self._com_arrow.visible = False

    # ------------------------------------------------------------------
    # Right Floating Viser GUI
    # ------------------------------------------------------------------
    def _segment_options(self) -> dict[str, RecordingSegment]:
        if self.rec.segments:
            return {seg.label: seg for seg in self.rec.segments}
        full = RecordingSegment(
            seg_id=0,
            start_idx=0,
            end_idx=self.rec.num_frames,
            t_start_s=0.0,
            t_end_s=self.rec.duration_s,
            fsm_state="ALL",
            active_policy="auto",
        )
        return {full.label: full}

    def _build_gui(self) -> None:
        assert self.server is not None
        s = self.server
        s.gui.configure_theme(control_layout="floating", control_width="large")

        # 1. Recording & Segment
        with s.gui.add_folder("1 · 实机录包与片段", expand_by_default=True):
            self._rec_map = {r["label"]: r["path"] for r in self._recordings}
            init_rec_lbl = next(
                (lbl for lbl, p in self._rec_map.items() if Path(p).resolve() == self.rec.path.resolve()),
                self._recordings[0]["label"],
            )
            self._rec_dd = s.gui.add_dropdown("实机录包 (.npz)", options=list(self._rec_map.keys()), initial_value=init_rec_lbl)
            self._rec_dd.on_update(
                lambda e: None if (e.client is None or self._suppress_ui) else self._enqueue({"type": "load_rec", "path": self._rec_map[str(e.target.value)]})
            )

            self._seg_map = self._segment_options()
            init_seg_lbl = (
                self._active_seg.label if (self._active_seg is not None and self._active_seg.label in self._seg_map)
                else next(iter(self._seg_map.keys()))
            )
            self._seg_dd = s.gui.add_dropdown("连续段 (FSM/策略)", options=list(self._seg_map.keys()), initial_value=init_seg_lbl)
            self._seg_dd.on_update(
                lambda e: None if (e.client is None or self._suppress_ui) else self._enqueue({"type": "select_seg", "label": str(e.target.value)})
            )

            jump_grp = s.gui.add_button_group("快捷定位", options=["段中点", "急停前2s", "CAN最差点", "批量最差窗"])
            jump_grp.on_click(lambda e: self._enqueue({"type": "quick_jump", "target": str(e.target.value)}))

        # 2. Rollout Config
        with s.gui.add_folder("2 · 短时 Rollout 配置", expand_by_default=True):
            init_mode_lbl = next((k for k, v in self.MODE_LABELS.items() if v == self.cfg.mode), next(iter(self.MODE_LABELS)))
            self._mode_dd = s.gui.add_dropdown("推演模式", options=list(self.MODE_LABELS.keys()), initial_value=init_mode_lbl)
            self._mode_dd.on_update(
                lambda e: None if (e.client is None or self._suppress_ui) else self._enqueue({"type": "set_cfg", "mode": self.MODE_LABELS[str(e.target.value)]})
            )

            self._ver_map: dict[str, str] = {}
            for k, lbl in (("v4opt", "V4-Opt · R12 双足实机优化版 (推荐)"), ("v4", "V4 · R08 双足承重"), ("v3", "V3 · 纯本体部署包"), ("v2", "V2 · 含特权观测")):
                p = BUNDLE_DIRS.get(k)
                if p is not None and (p / "policy_meta.yaml").is_file():
                    self._ver_map[lbl] = k
            init_v_lbl = next((lbl for lbl, k in self._ver_map.items() if k == self.cfg.bundle_version), next(iter(self._ver_map)))
            self._ver_dd = s.gui.add_dropdown("仿真模型包", options=list(self._ver_map.keys()), initial_value=init_v_lbl)
            self._ver_dd.on_update(
                lambda e: None if (e.client is None or self._suppress_ui) else self._enqueue({"type": "set_cfg", "bundle_version": self._ver_map[str(e.target.value)]})
            )

            seg_lo = self._active_seg.t_start_s if self._active_seg else 0.0
            seg_hi = max(seg_lo + 0.2, (self._active_seg.t_end_s if self._active_seg else self.rec.duration_s) - 0.2)
            t0_init = float(np.clip(self.rec.t_rel[self.cfg.start_idx], seg_lo, seg_hi))
            self._t0_sl = s.gui.add_slider("窗口起点 t0 (s)", min=round(seg_lo, 2), max=round(seg_hi, 2), step=0.05, initial_value=round(t0_init, 2))
            self._t0_sl.on_update(lambda e: None if (e.client is None or self._suppress_ui) else self._enqueue({"type": "set_t0", "t0": float(e.target.value)}))

            self._horizon_sl = s.gui.add_slider(
                "窗口时长 H (s)",
                min=0.2,
                max=60.0 if self.cfg.mode == "REAL" else 3.0,
                step=0.2,
                initial_value=round(self.cfg.horizon_s, 1),
            )
            self._horizon_sl.on_update(lambda e: None if (e.client is None or self._suppress_ui) else self._enqueue({"type": "set_cfg", "horizon_s": float(e.target.value), "end_idx": None}))
            s.gui.add_button("纯回放当前整段 (REAL Full Segment)", icon=Icon.HISTORY, color="green").on_click(
                lambda _e: self._enqueue({"type": "play_full_segment"})
            )

            self._vel_dd = s.gui.add_dropdown("初速度估计", options=list(self.VEL_LABELS.keys()), initial_value=next(iter(self.VEL_LABELS)))
            self._vel_dd.on_update(
                lambda e: None if self._suppress_ui else self._enqueue({"type": "set_cfg", "vel_init_mode": self.VEL_LABELS[str(e.target.value)]})
            )

            self._gain_dd = s.gui.add_dropdown("控制器增益来源", options=list(self.GAIN_LABELS.keys()), initial_value=next(iter(self.GAIN_LABELS)))
            self._gain_dd.on_update(
                lambda e: None if self._suppress_ui else self._enqueue({"type": "set_cfg", "gain_mode": self.GAIN_LABELS[str(e.target.value)]})
            )

            self._age_cb = s.gui.add_checkbox("注入实机 data_age_ms 动态延迟", initial_value=self.cfg.inject_real_data_age)
            self._age_cb.on_update(
                lambda e: None if self._suppress_ui else self._enqueue({"type": "set_cfg", "inject_real_data_age": bool(e.target.value)})
            )

            s.gui.add_button("重新推演 (Run Rollout)", icon=Icon.PLAYER_PLAY, color="blue").on_click(
                lambda _e: self._enqueue({"type": "rerun"})
            )

        # 3. Playback & View
        with s.gui.add_folder("3 · 3D 播放与视图", expand_by_default=True):
            self._play_btn = s.gui.add_button("暂停", icon=Icon.PLAYER_PAUSE)
            self._play_btn.on_click(lambda _e: self._enqueue({"type": "toggle_play"}))
            step_grp = s.gui.add_button_group("步进控制", options=["起点", "-5ms", "+5ms", "+50ms"])
            step_grp.on_click(lambda e: self._enqueue({"type": "step_cmd", "cmd": str(e.target.value)}))

            self._cursor_sl = s.gui.add_slider(
                "播放游标 t (s)",
                min=0.0,
                max=max(0.05, round(float(self.result.t_window[-1]), 3)),
                step=0.005,
                initial_value=0.0,
            )
            self._cursor_sl.on_update(
                lambda e: None if e.client is None else self._enqueue({"type": "sidebar_seek_t", "t": float(e.target.value)})
            )

            self._speed_sl = s.gui.add_slider("播放倍速", min=0.1, max=2.0, step=0.1, initial_value=self._speed)
            self._speed_sl.on_update(lambda e: self._enqueue({"type": "speed", "value": float(e.target.value)}))

            self._loop_cb = s.gui.add_checkbox("循环播放 (Loop)", initial_value=self._loop)
            self._loop_cb.on_update(lambda e: self._enqueue({"type": "loop", "value": bool(e.target.value)}))

            self._disp_dd = s.gui.add_dropdown("双机显示模式", options=list(self.DISPLAY_LABELS.keys()), initial_value=next(iter(self.DISPLAY_LABELS)))
            self._disp_dd.on_update(
                lambda e: self._enqueue({"type": "display_mode", "mode": self.DISPLAY_LABELS[str(e.target.value)]})
            )

            self._track_cb = s.gui.add_checkbox("视角跟踪机器人", initial_value=self._camera_tracking)
            self._track_cb.on_update(lambda e: self._enqueue({"type": "camera_tracking", "value": bool(e.target.value)}))
            self._com_cb = s.gui.add_checkbox("显示 CoM 投影与偏移箭头", initial_value=self._show_com_markers)
            self._com_cb.on_update(lambda e: self._enqueue({"type": "show_com", "value": bool(e.target.value)}))
            self._dock_cb = s.gui.add_checkbox("显示底部数据对比曲线", initial_value=self._show_dock)
            self._dock_cb.on_update(lambda e: self._enqueue({"type": "show_dock", "value": bool(e.target.value)}))
            s.gui.add_button("重置视角", icon=Icon.CAMERA).on_click(lambda _e: self._enqueue({"type": "reset_camera"}))

        # 4. Real2Sim Physics Overrides & Sweep
        with s.gui.add_folder("4 · Real2Sim 物理参数与扫描", expand_by_default=False):
            self._com_x_sl = s.gui.add_slider("质心 X 偏移 (cm)", min=-5.0, max=5.0, step=0.5, initial_value=0.0)
            self._com_y_sl = s.gui.add_slider("质心 Y 偏移 (cm)", min=-5.0, max=5.0, step=0.5, initial_value=0.0)
            self._com_z_sl = s.gui.add_slider("质心 Z 偏移 (cm)", min=-5.0, max=5.0, step=0.5, initial_value=0.0)
            self._fric_sl = s.gui.add_slider("地面摩擦 μ", min=0.1, max=2.0, step=0.05, initial_value=round(self.engine.default_ground_friction, 2))
            self._damp_sl = s.gui.add_slider("关节阻尼倍率", min=0.2, max=3.0, step=0.1, initial_value=1.0)
            self._jfric_sl = s.gui.add_slider("关节干摩擦倍率", min=0.0, max=3.0, step=0.1, initial_value=1.0)
            self._delay_sl = s.gui.add_slider("额外延迟 (步@200Hz)", min=0, max=6, step=1, initial_value=0)
            self._bl_cb = s.gui.add_checkbox("启用头部俯仰齿隙", initial_value=self.cfg.head_backlash)
            self._bl_sl = s.gui.add_slider("齿隙空行程 (°)", min=0.0, max=5.0, step=0.1, initial_value=self.cfg.head_backlash_deg)

            s.gui.add_button("应用物理参数并重演", color="green").on_click(lambda _e: self._enqueue({"type": "apply_physics"}))
            s.gui.add_button("恢复默认物理参数", color="gray").on_click(lambda _e: self._enqueue({"type": "reset_physics"}))
            s.gui.add_button("滑窗批量扫描当前段", icon=Icon.CHART_BAR).on_click(lambda _e: self._enqueue({"type": "run_batch"}))
            s.gui.add_button("灵敏度扫描 (CoM/摩擦/阻尼)", icon=Icon.ADJUSTMENTS).on_click(lambda _e: self._enqueue({"type": "run_sweep"}))
            self._analysis_html = s.gui.add_html('<div style="font-size:11px;opacity:0.75">点击上方按钮可运行全段滑窗扫描或 Real2Sim 敏感度扫描。</div>')

        # 5. Diagnostics Summary
        with s.gui.add_folder("5 · 诊断摘要 (Real vs Sim)", expand_by_default=True):
            self._diag_html = s.gui.add_html("")

        # Hidden transport folder for bottom chart dock
        with s.gui.add_folder("Rollout Bridge", expand_by_default=True):
            s.gui.add_html('<span id="pikachu-r2s-bridge-marker"></span>')
            self._data_bridge_html = s.gui.add_html("")
            self._cursor_bridge_html = s.gui.add_html("")
            bridge_inp = s.gui.add_text(BRIDGE_LABEL, initial_value="")

            @bridge_inp.on_update
            def _on_bridge(ev) -> None:
                try:
                    raw = ev.target.value if hasattr(ev, "target") else bridge_inp.value
                    pkt = json.loads(raw)
                    if not isinstance(pkt, dict):
                        return
                    act = pkt.get("action")
                    if act == "seek" and "t" in pkt:
                        self._enqueue({"type": "seek_t", "t": float(pkt["t"])})
                    elif act == "scrub_start" and "t" in pkt:
                        self._enqueue({"type": "scrub_start", "t": float(pkt["t"])})
                    elif act == "scrub_end" and "t" in pkt:
                        self._enqueue({"type": "scrub_end", "t": float(pkt["t"])})
                    elif act == "toggle_play":
                        self._enqueue({"type": "toggle_play"})
                except Exception:
                    return

        script = _build_browser_script(self.engine.topology_meta)

        @s.on_client_connect
        def _on_connect(client: viser.ClientHandle) -> None:
            self._apply_default_camera(client)
            client._websock_connection.queue_message(_messages.RunJavascriptMessage(source=script))

    # ------------------------------------------------------------------
    # Data Publishing to Sidebar & Bottom Chart Dock
    # ------------------------------------------------------------------
    def _publish_rollout_payload(self) -> None:
        if self.server is None:
            return
        res = self.result
        m = self.metrics
        self._data_seq += 1
        # Adaptive downsampling so even 300s full-segment REAL playback stays ~400-800 chart points (fast JSON)
        n_pts = len(res.t_window)
        stride = max(1, int(math.ceil(n_pts / 600))) if res.config.mode.upper() == "REAL" else (2 if n_pts > 120 else 1)
        sl = slice(0, n_pts, stride)
        r2d = 180.0 / math.pi

        rpy_real = [_quat_wxyz_to_rpy_deg(q) for q in res.quat_real[sl]]
        rpy_sim = rpy_real if res.config.mode.upper() == "REAL" else [_quat_wxyz_to_rpy_deg(q) for q in res.quat_sim[sl]]

        l0_obj: dict[str, Any] | None = None
        if res.l0_parity is not None:
            l0_obj = {
                "t": [round(float(x), 3) for x in res.l0_parity.t_rel],
                "q_des_real": np.round(res.l0_parity.q_des_real * r2d, 2).tolist(),
                "q_des_onnx": np.round(res.l0_parity.q_des_onnx * r2d, 2).tolist(),
                "dm20_rmse_deg": round(res.l0_parity.dm20_rmse_deg, 2),
            }

        payload = {
            "mode": res.config.mode,
            "policy": res.policy_name,
            "recording": res.recording_name,
            "t_rec_start_s": round(float(res.t_recording[0]), 3),
            "duration_s": round(float(res.t_window[-1]), 3),
            "t": [round(float(x), 3) for x in res.t_window[sl]],
            "q_real": np.round(res.q_real[sl] * r2d, 2).tolist(),
            "q_sim": np.round(res.q_sim[sl] * r2d, 2).tolist(),
            "q_des_sim": np.round(res.q_des_sim[sl] * r2d, 2).tolist(),
            "dq_real": np.round(res.dq_real[sl], 2).tolist(),
            "dq_sim": np.round(res.dq_sim[sl], 2).tolist(),
            "tau_real": np.round(res.tau_real[sl], 2).tolist(),
            "tau_sim": np.round(res.tau_sim[sl], 2).tolist(),
            "rpy_real": rpy_real,
            "rpy_sim": rpy_sim,
            "pg_real": np.round(res.proj_grav_real[sl], 3).tolist(),
            "pg_sim": np.round(res.proj_grav_sim[sl], 3).tolist(),
            "gyro_real": np.round(res.gyro_real[sl], 3).tolist(),
            "gyro_sim": np.round(res.gyro_sim[sl], 3).tolist(),
            "cmd_vel": np.round(res.cmd_vel[sl], 3).tolist(),
            "per_joint_q_rmse_deg": [round(v, 2) for v in m.per_joint_q_rmse_deg],
            "per_joint_tau_rmse_nm": [round(v, 2) for v in m.per_joint_tau_rmse_nm],
            "l0": l0_obj,
            "metrics": m.to_dict(),
            "motors": self.engine.topology_meta,
        }
        encoded = html.escape(json.dumps(payload, separators=(",", ":"), ensure_ascii=False), quote=True)
        self._data_bridge_html.content = (
            f'<div id="pikachu-rollout-data" data-seq="{self._data_seq}" data-payload="{encoded}"></div>'
        )

    def _publish_cursor(self, *, force: bool = False, sync_sidebar_slider: bool = True) -> None:
        if self.server is None:
            return
        cur_state = (self._frame_idx, self._paused, self._show_dock)
        if not force and cur_state == self._last_cursor_state:
            return
        self._last_cursor_state = cur_state
        t_cur = float(self.result.t_window[self._frame_idx])
        self._cursor_seq += 1
        self._cursor_bridge_html.content = (
            f'<div id="pikachu-rollout-cursor" data-seq="{self._cursor_seq}" '
            f'data-t="{t_cur:.4f}" data-paused="{int(self._paused)}" data-show="{int(self._show_dock)}"></div>'
        )
        if (
            sync_sidebar_slider
            and time.monotonic() >= self._sidebar_seek_hold_until
            and (force or abs(self._frame_idx - self._last_slider_sync_idx) >= 2)
        ):
            self._last_slider_sync_idx = self._frame_idx
            self._suppress_ui = True
            try:
                self._cursor_sl.value = round(t_cur, 3)
            finally:
                self._suppress_ui = False

    def _publish_diagnostics_html(self) -> None:
        if self.server is None:
            return
        res = self.result
        m = self.metrics
        fell_badge = (
            '<span style="color:#f43f5e;font-weight:700">仿真倾倒</span>'
            if m.fell_in_sim
            else '<span style="color:#10b981;font-weight:700">稳定未倒</span>'
        )
        l0_txt = f"{m.l0_dm20_rmse_deg:.2f}°" if m.l0_dm20_rmse_deg is not None else "—"
        top_rows = "".join(
            f'<div style="display:flex;justify-content:space-between;font-size:11px">'
            f'<span>{html.escape(self.engine.topology_meta[j["idx"]]["short"])}</span>'
            f'<b>q {j["q_rmse_deg"]:.2f}° (偏置 {j["q_bias_deg"]:+.1f}°) · τ {j["tau_rmse_nm"]:.2f} Nm</b></div>'
            for j in m.top_worst_joints[:3]
        )
        warn_items = res.warnings + res.gain_diffs[:3]
        warn_html = (
            '<div style="margin-top:6px;padding:5px 7px;border-radius:6px;'
            'background:rgba(245,158,11,0.14);border:1px solid rgba(245,158,11,0.35);'
            'font-size:11px;line-height:1.45">'
            + "<br>".join(f"⚠ {html.escape(w)}" for w in warn_items)
            + "</div>"
            if warn_items
            else ""
        )
        contacts_str = ", ".join(res.support_contacts) if res.support_contacts else "无"
        v0 = res.init_base_vel
        if res.config.mode.upper() == "REAL":
            self._diag_html.content = (
                '<div style="font-size:12px;line-height:1.6;font-variant-numeric:tabular-nums">'
                f'<div style="display:flex;justify-content:space-between"><span>模式 / 策略</span><b>REAL 纯数据回放 · {html.escape(res.policy_name)}</b></div>'
                f'<div style="display:flex;justify-content:space-between"><span>回放时间 (绝对)</span><b>{res.t_recording[0]:.2f}s → {res.t_recording[-1]:.2f}s ({res.t_window[-1]:.2f}s)</b></div>'
                f'<div style="display:flex;justify-content:space-between"><span>左右晃动 Roll std / 峰峰值</span><b>{m.real_roll_std_deg:.2f}° / {m.real_roll_p2p_deg:.2f}°</b></div>'
                f'<div style="display:flex;justify-content:space-between"><span>Roll 晃动主频 / Pitch 均值</span><b>{m.real_roll_peak_hz:.2f} Hz · {m.real_pitch_mean_deg:+.2f}°</b></div>'
                f'<div style="display:flex;justify-content:space-between"><span>实机跟踪 RMSE (q_des-q)</span><b>{m.real_track_rmse_dm20_deg:.2f}° · 峰值力矩 {m.real_peak_tau_nm:.2f} Nm</b></div>'
                '<div style="margin-top:6px;padding-top:5px;border-top:1px solid rgba(128,128,128,0.28)">'
                '<div style="font-size:11px;opacity:0.75;margin-bottom:2px">实机跟踪误差最大关节 Top-3（q_des - q）：</div>'
                f"{top_rows}</div>"
                f"{warn_html}"
                "</div>"
            )
            return
        self._diag_html.content = (
            '<div style="font-size:12px;line-height:1.6;font-variant-numeric:tabular-nums">'
            f'<div style="display:flex;justify-content:space-between"><span>模式 / 策略 / 稳定</span><b>{html.escape(res.config.mode)} · {html.escape(res.policy_name)} · {fell_badge}</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>窗口时间 (绝对)</span><b>{res.t_recording[0]:.2f}s → {res.t_recording[-1]:.2f}s ({res.t_window[-1]:.2f}s)</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>DM20 角度 RMSE / Max</span><b>{m.q_rmse_dm20_deg:.2f}° / {m.q_max_err_dm20_deg:.2f}°</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>重力倾角误差 RMSE / Max</span><b>{m.grav_angle_rmse_deg:.2f}° / {m.grav_angle_max_deg:.2f}°</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>陀螺仪 ω / 力矩 τ RMSE</span><b>{m.gyro_rmse_rad_s:.2f} r/s · {m.tau_rmse_dm20_nm:.2f} Nm</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>L0 策略核对 (DM20)</span><b>{l0_txt}</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>最大倾角 (Sim vs Real)</span><b>{m.sim_max_tilt_deg:.1f}° vs {m.real_max_tilt_deg:.1f}°</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>初始高度 z0 / 支撑</span><b>{res.init_z0:.4f} m · {html.escape(contacts_str)}</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>初始线速度 v0</span><b>[{v0[0]:+.2f}, {v0[1]:+.2f}, {v0[2]:+.2f}] m/s</b></div>'
            '<div style="margin-top:6px;padding-top:5px;border-top:1px solid rgba(128,128,128,0.28)">'
            '<div style="font-size:11px;opacity:0.75;margin-bottom:2px">误差最大关节 Top-3（跳过前 50ms 瞬态）：</div>'
            f"{top_rows}</div>"
            f"{warn_html}"
            "</div>"
        )

    # ------------------------------------------------------------------
    # Recompute & Event Loop
    # ------------------------------------------------------------------
    def _recompute_rollout(self) -> None:
        self.result = self.engine.run_rollout(self.rec, self.cfg)
        self.metrics = compute_rollout_metrics(self.result, soft_limits=self.engine.soft_limits)
        self._frame_idx = 0
        self._play_accum = 0.0
        self._scrubbing = False
        self._last_cursor_state = None
        if self.server is not None:
            self._suppress_ui = True
            try:
                self._cursor_sl.max = max(0.05, round(float(self.result.t_window[-1]), 3))
                self._cursor_sl.value = 0.0
            finally:
                self._suppress_ui = False
        self._sync_3d_frame(0)
        self._publish_rollout_payload()
        self._publish_cursor(force=True)
        self._publish_diagnostics_html()

    def _sync_segment_slider_bounds(self) -> None:
        if self.server is None:
            return
        seg = self._active_seg
        lo = seg.t_start_s if seg else 0.0
        hi = max(lo + 0.2, (seg.t_end_s if seg else self.rec.duration_s) - 0.2)
        t_cur = float(np.clip(self.rec.t_rel[self.cfg.start_idx], lo, hi))
        self._suppress_ui = True
        try:
            self._t0_sl.min = round(lo, 2)
            self._t0_sl.max = round(hi, 2)
            self._t0_sl.value = round(t_cur, 2)
        finally:
            self._suppress_ui = False

    def _process_events(self) -> None:
        with self._lock:
            events = self._queue
            self._queue = []
        if not events:
            return

        need_rerun = False
        pending_seek_t: float | None = None
        pending_seek_from_sidebar = False
        for ev in events:
            et = ev["type"]
            if et == "load_rec":
                self.rec = load_recording(ev["path"])
                self._active_seg = self.rec.best_rl_segment()
                self._last_batch = None
                self._last_sweep = None
                self._seg_map = self._segment_options()
                init_seg_lbl = (
                    self._active_seg.label
                    if (self._active_seg and self._active_seg.label in self._seg_map)
                    else next(iter(self._seg_map))
                )
                s_idx = (
                    self._active_seg.start_idx + max(0, self._active_seg.num_frames // 3)
                    if self._active_seg
                    else 0
                )
                self.cfg = replace(self.cfg, start_idx=s_idx)
                if self.server is not None:
                    self._suppress_ui = True
                    try:
                        self._seg_dd.options = list(self._seg_map.keys())
                        self._seg_dd.value = init_seg_lbl
                    finally:
                        self._suppress_ui = False
                    self._sync_segment_slider_bounds()
                need_rerun = True
            elif et == "select_seg":
                seg = self._seg_map.get(ev["label"])
                if seg is not None:
                    self._active_seg = seg
                    s_idx = seg.start_idx + max(0, seg.num_frames // 3)
                    self.cfg = replace(self.cfg, start_idx=s_idx)
                    self._sync_segment_slider_bounds()
                    need_rerun = True
            elif et == "quick_jump":
                tgt = ev["target"]
                seg = self._active_seg
                if tgt == "段中点" and seg is not None:
                    s_idx = seg.start_idx + max(0, seg.num_frames // 2 - int(self.cfg.horizon_s / 0.01))
                elif tgt == "急停前2s":
                    ei = self.rec.first_estop_index()
                    base = ei if ei is not None else (self.rec.num_frames - 1)
                    s_idx = max(0, base - int(2.0 / self.engine.bundle.sim_dt))
                elif tgt == "CAN最差点":
                    s_lo = seg.start_idx if seg else 0
                    s_hi = seg.end_idx if seg else self.rec.num_frames
                    mi, _, _ = self.rec.max_can_age_index(s_lo, s_hi)
                    s_idx = max(0, mi - int(0.4 / self.engine.bundle.sim_dt))
                elif tgt == "批量最差窗" and self._last_batch is not None:
                    s_idx = self._last_batch.worst_window.start_idx
                else:
                    s_idx = self.cfg.start_idx
                self.cfg = replace(self.cfg, start_idx=s_idx)
                if self.server is not None:
                    t_v = float(self.rec.t_rel[s_idx])
                    self._suppress_ui = True
                    try:
                        if t_v < self._t0_sl.min:
                            self._t0_sl.min = round(t_v, 2)
                        if t_v > self._t0_sl.max:
                            self._t0_sl.max = round(t_v + 0.5, 2)
                        self._t0_sl.value = round(t_v, 2)
                    finally:
                        self._suppress_ui = False
                need_rerun = True
            elif et == "set_t0":
                s_idx = self.rec.index_at_time(ev["t0"])
                self.cfg = replace(self.cfg, start_idx=s_idx, end_idx=None)
                need_rerun = True
            elif et == "play_full_segment":
                seg = self._active_seg
                s0 = seg.start_idx if seg else 0
                s1 = seg.end_idx if seg else self.rec.num_frames
                dur = max(0.2, float(self.rec.t_rel[s1 - 1] - self.rec.t_rel[s0]))
                self.cfg = replace(self.cfg, mode="REAL", start_idx=s0, end_idx=s1, horizon_s=dur, compute_ghost=False)
                if self.server is not None:
                    self._suppress_ui = True
                    try:
                        real_lbl = next(k for k, v in self.MODE_LABELS.items() if v == "REAL")
                        self._mode_dd.value = real_lbl
                        self._horizon_sl.max = max(60.0, round(dur, 1))
                        self._horizon_sl.value = round(dur, 1)
                        self._t0_sl.value = round(float(self.rec.t_rel[s0]), 2)
                    finally:
                        self._suppress_ui = False
                need_rerun = True
            elif et == "set_cfg":
                updates = {k: v for k, v in ev.items() if k != "type"}
                if "mode" in updates:
                    is_r = str(updates["mode"]).upper() == "REAL"
                    updates["compute_ghost"] = not is_r
                    updates["end_idx"] = None
                    if not is_r and self.cfg.horizon_s > 3.0:
                        updates["horizon_s"] = 1.0
                    if self.server is not None:
                        self._suppress_ui = True
                        try:
                            self._horizon_sl.max = 60.0 if is_r else 3.0
                            if not is_r and self._horizon_sl.value > 3.0:
                                self._horizon_sl.value = 1.0
                        finally:
                            self._suppress_ui = False
                self.cfg = replace(self.cfg, **updates)
                need_rerun = True
            elif et == "apply_physics":
                self.cfg = replace(
                    self.cfg,
                    com_offset_m=(
                        float(self._com_x_sl.value) / 100.0,
                        float(self._com_y_sl.value) / 100.0,
                        float(self._com_z_sl.value) / 100.0,
                    ),
                    ground_friction=float(self._fric_sl.value),
                    damping_scale=float(self._damp_sl.value),
                    friction_scale=float(self._jfric_sl.value),
                    extra_delay_steps=int(self._delay_sl.value),
                    head_backlash=bool(self._bl_cb.value),
                    head_backlash_deg=float(self._bl_sl.value),
                )
                need_rerun = True
            elif et == "reset_physics":
                self._suppress_ui = True
                try:
                    self._com_x_sl.value = 0.0
                    self._com_y_sl.value = 0.0
                    self._com_z_sl.value = 0.0
                    self._fric_sl.value = round(self.engine.default_ground_friction, 2)
                    self._damp_sl.value = 1.0
                    self._jfric_sl.value = 1.0
                    self._delay_sl.value = 0
                    self._bl_cb.value = True
                    self._bl_sl.value = 1.0
                finally:
                    self._suppress_ui = False
                self.cfg = replace(
                    self.cfg,
                    com_offset_m=(0.0, 0.0, 0.0),
                    ground_friction=self.engine.default_ground_friction,
                    damping_scale=1.0,
                    friction_scale=1.0,
                    extra_delay_steps=0,
                    head_backlash=True,
                    head_backlash_deg=1.0,
                )
                need_rerun = True
            elif et == "rerun":
                need_rerun = True
            elif et == "run_batch":
                seg = self._active_seg
                s0 = seg.start_idx if seg else 0
                s1 = seg.end_idx if seg else self.rec.num_frames
                if self.server is not None:
                    self._analysis_html.content = '<div style="font-size:11px;color:#38bdf8">正在对当前段执行滑窗批量评估（最多 25 窗）...</div>'
                batch = run_sliding_window_batch(
                    self.engine, self.rec, self.cfg,
                    seg_start_idx=s0, seg_end_idx=s1,
                    stride_s=max(0.4, self.cfg.horizon_s * 0.5),
                    max_windows=25,
                )
                self._last_batch = batch
                if self.server is not None:
                    w = batch.worst_window
                    self._analysis_html.content = (
                        '<div style="font-size:11px;line-height:1.5;font-variant-numeric:tabular-nums">'
                        f'<b>滑窗批量评估完成 ({batch.num_windows} 窗 · H={batch.horizon_s:.1f}s)</b><br>'
                        f'q RMSE 中位/P90: <b>{batch.median_q_rmse_deg:.2f}° / {batch.p90_q_rmse_deg:.2f}°</b><br>'
                        f'倾角误差 中位/P90: <b>{batch.median_grav_err_deg:.2f}° / {batch.p90_grav_err_deg:.2f}°</b><br>'
                        f'力矩 RMSE 中位: <b>{batch.median_tau_rmse_nm:.2f} Nm</b> · 倾倒率: <b>{batch.fall_rate*100:.1f}%</b><br>'
                        f'最差窗: <b>t0={w.t0_s:.2f}s</b> (q={w.q_rmse_dm20_deg:.2f}°, 倾角={w.grav_angle_rmse_deg:.2f}°) — 点上方「批量最差窗」直达'
                        "</div>"
                    )
            elif et == "run_sweep":
                if self.server is not None:
                    self._analysis_html.content = '<div style="font-size:11px;color:#38bdf8">正在执行 CoM / 摩擦 / 阻尼 / 延迟 敏感度扫描...</div>'
                sw = run_parameter_sensitivity_sweep(self.engine, self.rec, self.cfg, start_indices=[self.cfg.start_idx])
                self._last_sweep = sw
                if self.server is not None:
                    # Best row per parameter
                    by_p: dict[str, dict[str, Any]] = {}
                    for r in sw.rows:
                        p = r["param"]
                        if p not in by_p or r["composite_loss"] < by_p[p]["composite_loss"]:
                            by_p[p] = r
                    lines = "".join(
                        f'<div style="display:flex;justify-content:space-between">'
                        f'<span>{html.escape(r["label"])}</span>'
                        f'<b>{r["value"]:g} ({r["delta_pct"]:+.1f}%)</b></div>'
                        for r in by_p.values()
                    )
                    self._analysis_html.content = (
                        '<div style="font-size:11px;line-height:1.5;font-variant-numeric:tabular-nums">'
                        f'<b>敏感度扫描完成</b> (基准 Loss={sw.baseline_loss:.3f})<br>'
                        f'最有效单项: <b>{html.escape(sw.best_param)}={sw.best_value:g}</b> ({sw.improvement_pct:+.1f}%)<br>'
                        f"{lines}</div>"
                    )
            elif et == "toggle_play":
                self._scrubbing = False
                self._paused = not self._paused
                if self.server is not None:
                    self._play_btn.name = "播放" if self._paused else "暂停"
                    self._play_btn.icon = Icon.PLAYER_PLAY if self._paused else Icon.PLAYER_PAUSE
                self._publish_cursor(force=True)
            elif et == "step_cmd":
                self._scrubbing = False
                cmd = ev["cmd"]
                n = len(self.result.t_window)
                if cmd == "起点":
                    self._frame_idx = 0
                elif cmd == "-5ms":
                    self._paused = True
                    self._frame_idx = max(0, self._frame_idx - 1)
                elif cmd == "+5ms":
                    self._paused = True
                    self._frame_idx = min(n - 1, self._frame_idx + 1)
                elif cmd == "+50ms":
                    self._paused = True
                    self._frame_idx = min(n - 1, self._frame_idx + 10)
                if self.server is not None and self._paused:
                    self._play_btn.name = "播放"
                    self._play_btn.icon = Icon.PLAYER_PLAY
                self._sync_3d_frame(self._frame_idx)
                self._publish_cursor(force=True)
            elif et == "scrub_start":
                self._scrubbing = True
                pending_seek_t = float(ev["t"])
                pending_seek_from_sidebar = False
            elif et == "scrub_end":
                self._scrubbing = False
                pending_seek_t = float(ev["t"])
                pending_seek_from_sidebar = False
            elif et == "sidebar_seek_t":
                self._sidebar_seek_hold_until = time.monotonic() + 0.45
                pending_seek_t = float(ev["t"])
                pending_seek_from_sidebar = True
            elif et == "seek_t":
                pending_seek_t = float(ev["t"])
                pending_seek_from_sidebar = False
            elif et == "speed":
                self._speed = max(0.1, min(2.0, float(ev["value"])))
            elif et == "loop":
                self._loop = bool(ev["value"])
            elif et == "display_mode":
                self._display_mode = str(ev["mode"])
                self._sync_3d_frame(self._frame_idx)
            elif et == "camera_tracking":
                self._camera_tracking = bool(ev["value"])
                self._sync_3d_frame(self._frame_idx)
            elif et == "show_com":
                self._show_com_markers = bool(ev["value"])
                self._sync_3d_frame(self._frame_idx)
            elif et == "show_dock":
                self._show_dock = bool(ev["value"])
                self._publish_cursor(force=True)
            elif et == "reset_camera" and self.server is not None:
                for client in self.server.get_clients().values():
                    self._apply_default_camera(client)

        if need_rerun:
            self._recompute_rollout()
        elif pending_seek_t is not None:
            idx = int(np.searchsorted(self.result.t_window, pending_seek_t, side="left"))
            idx = max(0, min(len(self.result.t_window) - 1, idx))
            self._frame_idx = idx
            self._play_accum = 0.0
            self._sync_3d_frame(idx)
            self._publish_cursor(force=True, sync_sidebar_slider=not pending_seek_from_sidebar)

    def run(self) -> None:
        assert self.server is not None
        print(f"[06-real2sim-rollout] Viser viewer running at http://localhost:{self.server.get_port()}")
        print(f"[06-real2sim-rollout] Loaded recording: {self.rec.name} ({self.result.policy_name}, t0={self.metrics.t0_s:.2f}s)")
        last_t = time.monotonic()
        last_cursor_pub = 0.0
        dt_step = float(self.engine.bundle.sim_dt)
        try:
            while True:
                now = time.monotonic()
                dt_wall = min(0.1, max(0.0, now - last_t))
                last_t = now
                self._process_events()
                if (
                    not self._paused
                    and not self._scrubbing
                    and now >= self._sidebar_seek_hold_until
                    and len(self.result.t_window) > 1
                ):
                    self._play_accum += dt_wall * self._speed
                    advance = int(self._play_accum / dt_step)
                    if advance > 0:
                        self._play_accum -= advance * dt_step
                        nxt = self._frame_idx + advance
                        n = len(self.result.t_window)
                        if nxt >= n:
                            nxt = (nxt % n) if self._loop else (n - 1)
                            if not self._loop:
                                self._paused = True
                        self._sync_3d_frame(nxt)
                if now - last_cursor_pub >= 0.033:
                    self._publish_cursor(force=False)
                    last_cursor_pub = now
                time.sleep(0.016)
        except KeyboardInterrupt:
            pass
        finally:
            self.server.stop()
