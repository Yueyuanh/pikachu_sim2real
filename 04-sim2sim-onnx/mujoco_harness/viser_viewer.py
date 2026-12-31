"""Viser viewer for standalone 04-sim2sim-onnx (PACE V2/V3/V4 4-model switcher + right-sidebar gamepad)."""

from __future__ import annotations

import csv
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
import yaml

from policy_core.bundle import BUNDLE_DIRS
from policy_core.gamepad import (
    DEFAULT_GAMEPAD_CONFIG_PATH,
    DriveMapping,
    GamepadCommand,
    GamepadCommandBackend,
)
from policy_core.safety import SafetyPolicy

from .disturbances import (
    DIRECTION_NAMES,
    PUSH_LEVELS,
    PUSH_LEVELS_BY_NAME,
    ActiveDrag,
    ActivePush,
    DragTuning,
    compute_drag_wrench,
    link_wrench_from_direction,
    link_xy_vector_to_world_horizontal,
)
from .sim_env import CONTACT_PROFILES, StandaloneMuJoCoEnv

_CONTACT_PROFILE_LABELS: tuple[tuple[str, str], ...] = (
    ("default", "default (名义)"),
    ("stiff", "stiff (偏硬)"),
    ("soft", "soft (偏软)"),
    ("stress_soft", "stress_soft (极软压测)"),
    ("custom", "custom (自定义)"),
)
_CONTACT_LABEL_TO_KEY = {lbl: k for k, lbl in _CONTACT_PROFILE_LABELS}
_CONTACT_KEY_TO_LABEL = {k: lbl for k, lbl in _CONTACT_PROFILE_LABELS}

WEB_ASSETS_DIR = Path(__file__).resolve().parent / "web_assets"
TOPOLOGY_YAML = Path(__file__).resolve().parents[2] / "configs/robot_topology.yaml"
DRIVE_KEYS = (("KeyW", "KeyS"), ("KeyA", "KeyD"), ("KeyQ", "KeyE"))
KEYS = frozenset(key for pair in DRIVE_KEYS for key in pair)
BRIDGE_LABEL = "sim2sim keyboard transport"
UI_ACTIONS = frozenset(
    (
        "pause",
        "step",
        "reset",
        "slower",
        "normal",
        "faster",
        "damping",
        "restart",
        "zero",
        "velocity",
        "hints",
        "safety_watch",
        "charts_watch",
        "gamepad_refresh",
    )
)

_SHORT_ZH = {
    "left_hip_pitch_joint": "左髋俯仰",
    "left_hip_roll_joint": "左髋横滚",
    "left_hip_yaw_joint": "左髋偏航",
    "left_knee_joint": "左膝",
    "left_ankle_joint": "左踝",
    "right_hip_pitch_joint": "右髋俯仰",
    "right_hip_roll_joint": "右髋横滚",
    "right_hip_yaw_joint": "右髋偏航",
    "right_knee_joint": "右膝",
    "right_ankle_joint": "右踝",
    "left_arm_pitch_joint": "左肩俯仰",
    "left_arm_roll_joint": "左肩横滚",
    "left_arm_yaw_joint": "左臂偏航",
    "left_elbow_joint": "左肘",
    "right_arm_pitch_joint": "右肩俯仰",
    "right_arm_roll_joint": "右肩横滚",
    "right_arm_yaw_joint": "右臂偏航",
    "right_elbow_joint": "右肘",
    "head_pitch_joint": "头俯仰",
    "head_roll_joint": "头横滚",
    "head_yaw_joint": "头偏航",
    "tail_pitch_joint": "尾俯仰",
    "tail_yaw_joint": "尾偏航",
}


def _infer_joint_group(jname: str) -> str:
    if jname.startswith(("left_hip", "left_knee", "left_ankle")):
        return "leg_l"
    if jname.startswith(("right_hip", "right_knee", "right_ankle")):
        return "leg_r"
    if jname.startswith(("left_arm", "left_elbow")):
        return "arm_l"
    if jname.startswith(("right_arm", "right_elbow")):
        return "arm_r"
    if jname.startswith("head_"):
        return "head"
    if jname.startswith("tail_"):
        return "tail"
    return "other"


def _build_motor_meta(joint_names: tuple[str, ...]) -> list[dict[str, Any]]:
    by_mjcf: dict[str, dict[str, Any]] = {}
    if TOPOLOGY_YAML.is_file():
        try:
            topo = yaml.safe_load(TOPOLOGY_YAML.read_text(encoding="utf-8"))
            for item in topo.get("joints", ()):
                by_mjcf[str(item["mjcf_name"])] = item
        except Exception:
            pass
    motors: list[dict[str, Any]] = []
    for idx, jname in enumerate(joint_names):
        entry = by_mjcf.get(jname, {})
        servo = str(entry.get("actuator", "")) == "DSPOWER_SERVO" or jname in (
            "head_yaw_joint",
            "tail_pitch_joint",
            "tail_yaw_joint",
        )
        if servo:
            sid = entry.get("servo_id", idx)
            jid = f"S{sid}"
        elif "tx_id" in entry:
            jid = f"0x{int(entry['tx_id']):02X}"
        else:
            jid = f"J{idx}"
        motors.append(
            {
                "idx": idx,
                "id": jid,
                "name": jname,
                "short": _SHORT_ZH.get(jname, jname.replace("_joint", "")),
                "group": _infer_joint_group(jname),
                "servo": servo,
            }
        )
    return motors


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


def _browser_script(motors: list[dict[str, Any]]) -> str:
    assets = {
        "html": (WEB_ASSETS_DIR / "sim2sim_controls.html").read_text(encoding="utf-8"),
        "css": (WEB_ASSETS_DIR / "sim2sim_controls.css").read_text(encoding="utf-8"),
        "motors": motors,
    }
    return (
        (WEB_ASSETS_DIR / "sim2sim_controls.js")
        .read_text(encoding="utf-8")
        .replace("__SIM2SIM_ASSETS__", json.dumps(assets))
    )


def _gamepad_sidebar_html() -> str:
    return (
        '<section class="sw-gamepad-sidebar" id="pikachu-gamepad-sidebar" '
        'aria-label="手柄实时状态" data-stale="true">'
        '<div class="sw-pad-header">'
        '<span class="sw-pad-pill" data-pad-pill data-tone="off">'
        '<span class="sw-pad-dot"></span><span data-pad-pill-text>未连接</span></span>'
        '<div class="sw-pad-header-right">'
        '<span class="sw-pad-battery" data-pad-battery>电量：—</span>'
        '<button type="button" class="sw-pad-refresh" data-pad-refresh title="立即重扫手柄设备">刷新</button>'
        "</div></div>"
        '<div class="sw-gamepad-meta">'
        '<span class="sw-pad-name" data-pad-status>等待接收机</span>'
        '<span class="sw-pad-device" data-pad-device>点击「刷新」重扫</span></div>'
        '<svg class="sw-gamepad-svg" viewBox="0 0 340 184" role="img" '
        'aria-label="手柄按键与摇杆位置">'
        "<defs>"
        '<linearGradient id="sw-pad-shell-grad" x1="0" y1="0" x2="0" y2="1">'
        '<stop offset="0%" stop-color="#f8fbff"/>'
        '<stop offset="55%" stop-color="#e8eff8"/>'
        '<stop offset="100%" stop-color="#d2dceb"/>'
        "</linearGradient>"
        '<linearGradient id="sw-pad-shell-dark" x1="0" y1="0" x2="0" y2="1">'
        '<stop offset="0%" stop-color="#3c4658"/>'
        '<stop offset="60%" stop-color="#2c3444"/>'
        '<stop offset="100%" stop-color="#1f2532"/>'
        "</linearGradient>"
        '<radialGradient id="sw-pad-well-grad" cx="50%" cy="42%" r="60%">'
        '<stop offset="0%" stop-color="#8b99ad" stop-opacity="0.32"/>'
        '<stop offset="75%" stop-color="#64748b" stop-opacity="0.46"/>'
        '<stop offset="100%" stop-color="#334155" stop-opacity="0.56"/>'
        "</radialGradient>"
        '<radialGradient id="sw-pad-cap-grad" cx="38%" cy="32%" r="70%">'
        '<stop offset="0%" stop-color="#ffffff"/>'
        '<stop offset="65%" stop-color="#e2e8f0"/>'
        '<stop offset="100%" stop-color="#cbd5e1"/>'
        "</radialGradient>"
        '<filter id="sw-pad-shadow" x="-12%" y="-12%" width="124%" height="130%">'
        '<feDropShadow dx="0" dy="5" stdDeviation="4" flood-color="#0f172a" flood-opacity="0.16"/>'
        "</filter>"
        "</defs>"
        '<path class="pad-key pad-trigger" data-pad-button="8" d="M56 14 Q60 6 76 6 L98 6 Q112 6 114 16 L114 23 L52 23 Z"/>'
        '<text class="pad-lbl-sm" x="83" y="18">LT</text>'
        '<path class="pad-key pad-trigger" data-pad-button="9" d="M226 16 Q228 6 242 6 L264 6 Q280 6 284 14 L288 23 L226 23 Z"/>'
        '<text class="pad-lbl-sm" x="257" y="18">RT</text>'
        '<path class="pad-key pad-bumper" data-pad-button="6" d="M44 37 Q54 22 92 22 L120 22 Q125 22 125 28 L124 35 Q84 31 44 43 Z"/>'
        '<text class="pad-lbl-sm" x="86" y="31">LB</text>'
        '<path class="pad-key pad-bumper" data-pad-button="7" d="M216 35 L215 28 Q215 22 220 22 L248 22 Q286 22 296 37 L296 43 Q256 31 216 35 Z"/>'
        '<text class="pad-lbl-sm" x="254" y="31">RB</text>'
        '<g filter="url(#sw-pad-shadow)">'
        '<path class="pad-shell" d="M84 34 C118 32 138 38 170 38 C202 38 222 32 256 34 '
        'C294 37 310 62 320 112 C328 152 318 172 296 172 C276 172 262 154 244 132 '
        'C234 120 224 116 206 116 L134 116 C116 116 106 120 96 132 '
        'C78 154 64 172 44 172 C22 172 12 152 20 112 C30 62 46 37 84 34 Z"/>'
        "</g>"
        '<path class="pad-highlight" d="M88 38 C120 36 140 42 170 42 C200 42 220 36 252 38"/>'
        '<path class="pad-grip" d="M44 96 C32 122 28 142 36 158 M296 96 C308 122 312 142 304 158"/>'
        '<rect class="pad-key pad-meta-btn" data-pad-button="10" x="136" y="64" width="18" height="9" rx="4.5"/>'
        '<circle class="pad-led-ring" cx="170" cy="56" r="10"/>'
        '<circle class="pad-led" data-pad-led data-tone="off" cx="170" cy="56" r="5.5"/>'
        '<rect class="pad-key pad-meta-btn" data-pad-button="11" x="186" y="64" width="18" height="9" rx="4.5"/>'
        '<circle class="pad-stick-well" cx="88" cy="76" r="23"/>'
        '<line class="pad-cross" x1="69" y1="76" x2="107" y2="76"/>'
        '<line class="pad-cross" x1="88" y1="57" x2="88" y2="95"/>'
        '<circle class="pad-deadzone" cx="88" cy="76" r="3.4"/>'
        '<line class="pad-vec" data-pad-vec="left" x1="88" y1="76" x2="88" y2="76"/>'
        '<g class="pad-stick-group" data-pad-stick="left">'
        '<circle class="pad-stick" cx="88" cy="76" r="12.5"/>'
        '<circle class="pad-stick-inner" cx="88" cy="76" r="7.5"/>'
        "</g>"
        '<circle class="pad-stick-well" cx="206" cy="108" r="23"/>'
        '<line class="pad-cross" x1="187" y1="108" x2="225" y2="108"/>'
        '<line class="pad-cross" x1="206" y1="89" x2="206" y2="127"/>'
        '<circle class="pad-deadzone" cx="206" cy="108" r="3.4"/>'
        '<line class="pad-vec" data-pad-vec="right" x1="206" y1="108" x2="206" y2="108"/>'
        '<g class="pad-stick-group" data-pad-stick="right">'
        '<circle class="pad-stick" cx="206" cy="108" r="12.5"/>'
        '<circle class="pad-stick-inner" cx="206" cy="108" r="7.5"/>'
        "</g>"
        '<circle class="pad-dpad-dish" cx="134" cy="108" r="22"/>'
        '<g class="pad-dpad">'
        '<rect data-pad-hat="up" x="128" y="88" width="12" height="15" rx="2.5"/>'
        '<rect data-pad-hat="down" x="128" y="113" width="12" height="15" rx="2.5"/>'
        '<rect data-pad-hat="left" x="114" y="102" width="15" height="12" rx="2.5"/>'
        '<rect data-pad-hat="right" x="139" y="102" width="15" height="12" rx="2.5"/>'
        '<rect class="pad-dpad-core" x="128" y="102" width="12" height="12" rx="1"/>'
        "</g>"
        '<circle class="pad-key pad-btn-y" data-pad-button="4" cx="256" cy="58" r="11.5"/>'
        '<text class="pad-btn-lbl pad-lbl-y" x="256" y="61.5">Y</text>'
        '<circle class="pad-key pad-btn-x" data-pad-button="3" cx="236" cy="78" r="11.5"/>'
        '<text class="pad-btn-lbl pad-lbl-x" x="236" y="81.5">X</text>'
        '<circle class="pad-key pad-btn-b" data-pad-button="1" cx="276" cy="78" r="11.5"/>'
        '<text class="pad-btn-lbl pad-lbl-b" x="276" y="81.5">B</text>'
        '<circle class="pad-key pad-btn-a" data-pad-button="0" cx="256" cy="98" r="11.5"/>'
        '<text class="pad-btn-lbl pad-lbl-a" x="256" y="101.5">A</text>'
        "</svg>"
        '<div class="sw-pad-grid">'
        '<div class="sw-pad-metric"><span>左摇杆 (vx / vy)</span><b data-pad-axes-l>—</b></div>'
        '<div class="sw-pad-metric"><span>右摇杆 (wz)</span><b data-pad-axes-r>—</b></div>'
        "</div>"
        '<div class="sw-gamepad-axes" data-pad-axes hidden>轴：—</div>'
        '<div class="sw-pad-pressed" data-pad-pressed>按下：无</div>'
        '<div class="sw-gamepad-help">左摇杆 前后 / 横移 · 右摇杆 转向 · '
        "LB 切姿态 · B 重置 · LT 阻尼急停</div>"
        "</section>"
    )


class _KeyboardState:
    def __init__(self) -> None:
        self.held: set[str] = set()
        self.owner: int | None = None
        self.received = -math.inf

    def clear(self) -> None:
        self.held.clear()
        self.owner = None

    def accept(self, keys: list[str], client: int, now: float, stop: bool = False) -> bool:
        if self.owner not in (None, client) and now - self.received <= 0.5:
            return False
        if stop or not keys:
            self.clear()
        else:
            self.owner = client
            self.held = set(keys)
        self.received = now
        return True


def _mat_to_wxyz(mat9: np.ndarray) -> np.ndarray:
    q = np.empty(4, dtype=np.float64)
    mujoco.mju_mat2Quat(q, mat9.reshape(9))
    return q


class StandaloneViserViewer:
    """Native MuJoCo + Viser viewer for strictly 4 PACE V2/V3/V4 gated models."""

    def __init__(
        self,
        env: StandaloneMuJoCoEnv,
        safety: SafetyPolicy,
        *,
        host: str = "0.0.0.0",
        port: int = 8080,
        frame_rate: float = 60.0,
        reports_dir: Path | None = None,
        run_cfg: Any = None,
    ) -> None:
        self.env = env
        self.safety = safety
        self.bundle = env.bundle
        self._run_cfg = run_cfg
        self._switching_version = False
        self._syncing_contact_ui = False
        self._contact_status_html: Any = None
        self._contact_profile_dd: Any = None
        self._contact_tau_sl: Any = None
        self._contact_zeta_sl: Any = None
        self._contact_d0_sl: Any = None
        self._contact_dw_sl: Any = None
        self._contact_width_sl: Any = None
        self.frame_rate = float(frame_rate)
        self.reports_dir = reports_dir or (Path(__file__).resolve().parents[1] / "reports")
        self.server = viser.ViserServer(host=host, port=port, label=f"Pikachu V038 {self.bundle.short_version.upper()} (4-Model Gate)")

        self._lock = threading.Lock()
        self._actions: list[dict[str, Any]] = []
        self._is_paused = False
        self._single_step = False
        self._speed = 1.0
        self._cmd = np.zeros(3, dtype=np.float32)
        self._kb = _KeyboardState()
        self._gamepad_backend = GamepadCommandBackend(config_path=DEFAULT_GAMEPAD_CONFIG_PATH)
        self._generation = 0
        self._last_error = ""
        self._fps = 0.0
        self._stats_last_time = time.monotonic()
        self._stats_steps = 0
        self._stats_frames = 0
        self._actual_rtf = 0.0
        self._step_ms = 0.0
        self._was_capped = False
        self._chart_run = 0
        self._chart_mode: str | None = None
        self._chart_mode_since = 0.0
        self._motors = _build_motor_meta(self.bundle.joint_names)
        self._state = self.env.get_state()
        self._target = self.env.last_target_q.copy()
        self._csv_writer = None
        self._csv_file = None
        self._csv_path: Path | None = None

        self._geom_handles: dict[int, viser.SceneNodeHandle] = {}
        self._geom_body_ids: dict[int, int] = {}
        self._mouse_drag_enabled: bool = True
        self._drag_tuning = DragTuning()
        self._active_drag: ActiveDrag | None = None
        self._pending_drag_update: dict[str, Any] | None = None
        self._drag_vis: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
        self._active_push: ActivePush | None = None
        self._push_vis: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None
        self._push_direction: str = "+X"
        self._push_duration_s: float = 0.1
        self._push_use_custom: bool = False
        body_id = int(mujoco.mj_name2id(self.env.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"))
        self._tracked_body_id: int = body_id if body_id > 0 else (1 if self.env.model.nbody > 1 else 0)
        self._camera_tracking_enabled: bool = True
        self._lock_tracking_height: bool = True
        self._tracking_height: float | None = None
        self._scene_offset: np.ndarray = np.zeros(3, dtype=np.float64)
        self._grid_section_size: float = 2.0
        self._camera_fov_deg: float = 60.0
        az = math.radians(135.0)
        el = math.radians(22.0)
        self._default_camera_offset = (
            np.array(
                [-math.cos(el) * math.cos(az), -math.cos(el) * math.sin(az), math.sin(el)],
                dtype=np.float64,
            )
            * 1.6
        )
        self._build_scene()
        self._build_gui()

    def _enqueue(self, payload: dict[str, Any]) -> None:
        with self._lock:
            self._actions.append(payload)

    def _build_scene(self) -> None:
        s = self.server
        s.scene.set_up_direction("+z")
        self._ground_grid = s.scene.add_grid(
            "/ground/grid",
            width=24.0,
            height=24.0,
            cell_size=0.5,
            section_size=self._grid_section_size,
        )
        s.scene.add_light_ambient("/lights/ambient", color=(255, 255, 255), intensity=0.55)
        s.scene.add_light_directional("/lights/sun", color=(255, 250, 240), intensity=2.0, position=(3.0, 2.0, 5.0))

        m = self.env.model
        for gid in range(m.ngeom):
            gtype = int(m.geom_type[gid])
            if gtype == int(mujoco.mjtGeom.mjGEOM_PLANE):
                continue
            if int(m.geom_group[gid]) == 3:
                continue
            rgba = m.geom_rgba[gid]
            color = tuple(int(np.clip(c * 255.0, 0, 255)) for c in rgba[:3])
            opacity = float(np.clip(rgba[3], 0.05, 1.0))
            name = f"/robot/geom_{gid}"
            if gtype == int(mujoco.mjtGeom.mjGEOM_MESH):
                mid = int(m.geom_dataid[gid])
                vadr = int(m.mesh_vertadr[mid])
                vnum = int(m.mesh_vertnum[mid])
                fadr = int(m.mesh_faceadr[mid])
                fnum = int(m.mesh_facenum[mid])
                handle = s.scene.add_mesh_simple(
                    name,
                    vertices=m.mesh_vert[vadr : vadr + vnum].astype(np.float32),
                    faces=m.mesh_face[fadr : fadr + fnum].astype(np.int32),
                    color=color,
                    opacity=opacity,
                    flat_shading=False,
                )
            elif gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
                handle = s.scene.add_box(name, dimensions=tuple((m.geom_size[gid] * 2.0).tolist()), color=color, opacity=opacity)
            elif gtype == int(mujoco.mjtGeom.mjGEOM_SPHERE):
                handle = s.scene.add_icosphere(name, radius=float(m.geom_size[gid, 0]), color=color, opacity=opacity)
            elif gtype == int(mujoco.mjtGeom.mjGEOM_CAPSULE):
                handle = s.scene.add_cylinder(
                    name,
                    radius=float(m.geom_size[gid, 0]),
                    height=float(m.geom_size[gid, 1] * 2.0),
                    color=color,
                    opacity=opacity,
                )
            else:
                continue
            self._geom_handles[gid] = handle
            self._geom_body_ids[gid] = int(m.geom_bodyid[gid])
        dummy_pts = np.array([[[0.0, 0.0, 0.0], [0.0, 0.0, 0.01]]], dtype=np.float32)
        self._drag_grab_dot = s.scene.add_icosphere(
            "/disturbance/drag_grab", radius=0.022, color=(255, 200, 30), visible=False
        )
        self._drag_target_dot = s.scene.add_icosphere(
            "/disturbance/drag_target", radius=0.018, color=(40, 210, 255), visible=False
        )
        self._drag_arrow = s.scene.add_arrows(
            "/disturbance/drag_arrow",
            points=dummy_pts,
            colors=np.array([[255, 90, 45]], dtype=np.uint8),
            shaft_radius=0.014,
            head_radius=0.032,
            head_length=0.065,
            visible=False,
        )
        self._push_anchor_dot = s.scene.add_icosphere(
            "/disturbance/push_anchor", radius=0.024, color=(255, 217, 25), visible=False
        )
        self._push_force_arrow = s.scene.add_arrows(
            "/disturbance/push_force",
            points=dummy_pts,
            colors=np.array([[255, 31, 31]], dtype=np.uint8),
            shaft_radius=0.014,
            head_radius=0.032,
            head_length=0.065,
            visible=False,
        )
        self._push_torque_arrow = s.scene.add_arrows(
            "/disturbance/push_torque",
            points=dummy_pts,
            colors=np.array([[38, 140, 255]], dtype=np.uint8),
            shaft_radius=0.012,
            head_radius=0.026,
            head_length=0.055,
            visible=False,
        )
        self._set_mouse_drag_enabled(self._mouse_drag_enabled)
        self._sync_scene()

    @staticmethod
    def _format_disturbance_status(body_html: str) -> str:
        return (
            '<div style="font-size:12px;line-height:1.35;height:2.7em;overflow:hidden;'
            'word-break:break-word;opacity:0.86;font-variant-numeric:tabular-nums">'
            f"{body_html}</div>"
        )

    def _set_mouse_drag_enabled(self, enabled: bool) -> None:
        for handle in self._geom_handles.values():
            handle.remove_drag_start_callback()
            handle.remove_drag_update_callback()
            handle.remove_drag_end_callback()
        self._mouse_drag_enabled = bool(enabled)
        if not self._mouse_drag_enabled:
            self._active_drag = None
            self._drag_vis = None
            with self._lock:
                self._pending_drag_update = None
            if hasattr(self, "_drag_status_html"):
                self._drag_status_html.content = self._format_disturbance_status("已禁用鼠标拖拽施力")
            return
        for gid, handle in self._geom_handles.items():
            bid = self._geom_body_ids.get(gid, 0)
            if bid <= 0:
                continue

            @handle.on_drag_start("left", modifier=None)
            async def _on_drag_start(ev, _bid: int = bid) -> None:
                self._enqueue(
                    {
                        "type": "drag_start",
                        "client": ev.client_id,
                        "body_id": _bid,
                        "start_pos": ev.start_position,
                        "end_pos": ev.end_position,
                    }
                )

            @handle.on_drag_update("left", modifier=None)
            async def _on_drag_update(ev, _bid: int = bid) -> None:
                with self._lock:
                    self._pending_drag_update = {
                        "client": ev.client_id,
                        "body_id": _bid,
                        "end_pos": ev.end_position,
                    }

            @handle.on_drag_end("left", modifier=None)
            async def _on_drag_end(ev, _bid: int = bid) -> None:
                self._enqueue({"type": "drag_end", "client": ev.client_id, "body_id": _bid})

        if hasattr(self, "_drag_status_html"):
            self._drag_status_html.content = self._format_disturbance_status(
                "就绪 · 左键按住机器人部位拖动施力，空白处旋转视角"
            )

    def _sync_scene(self) -> None:
        d = self.env.data
        tracked = d.xpos[self._tracked_body_id].astype(np.float64)
        if self._camera_tracking_enabled:
            if self._lock_tracking_height:
                if self._tracking_height is None:
                    self._tracking_height = float(tracked[2])
                offset = np.array(
                    [-tracked[0], -tracked[1], -self._tracking_height], dtype=np.float64
                )
            else:
                self._tracking_height = None
                offset = -tracked
            step = self._grid_section_size
            grid_world_xy = np.round(tracked[:2] / step) * step
            grid_pos = np.array(
                [grid_world_xy[0] + offset[0], grid_world_xy[1] + offset[1], offset[2]],
                dtype=np.float32,
            )
        else:
            self._tracking_height = None
            offset = np.zeros(3, dtype=np.float64)
            grid_pos = np.zeros(3, dtype=np.float32)
        self._scene_offset = offset
        with self.server.atomic():
            self._ground_grid.position = grid_pos
            for gid, handle in self._geom_handles.items():
                handle.position = (d.geom_xpos[gid] + offset).astype(np.float32)
                handle.wxyz = _mat_to_wxyz(d.geom_xmat[gid]).astype(np.float32)
            if self._drag_vis is not None:
                grab_w, target_w, force_w = self._drag_vis
                g_s = (grab_w + offset).astype(np.float32)
                t_s = (target_w + offset).astype(np.float32)
                self._drag_grab_dot.position = g_s
                self._drag_grab_dot.visible = True
                self._drag_target_dot.position = t_s
                self._drag_target_dot.visible = True
                f_norm = float(np.linalg.norm(force_w))
                if f_norm > 1e-3:
                    drag_len = max(float(np.linalg.norm(t_s - g_s)), 0.20 + 0.025 * f_norm)
                    d_end = g_s + (force_w / f_norm * drag_len).astype(np.float32)
                    self._drag_arrow.points = np.array([[g_s, d_end]], dtype=np.float32)
                    self._drag_arrow.visible = True
                else:
                    self._drag_arrow.visible = False
            else:
                self._drag_grab_dot.visible = False
                self._drag_target_dot.visible = False
                self._drag_arrow.visible = False
            if self._push_vis is not None:
                com_w, force_w, torque_w = self._push_vis
                p_s = (com_w + offset).astype(np.float32)
                self._push_anchor_dot.position = p_s
                self._push_anchor_dot.visible = True
                f_norm = float(np.linalg.norm(force_w))
                if f_norm > 1e-6:
                    f_end = p_s + (force_w / f_norm * (0.20 + 0.025 * f_norm)).astype(np.float32)
                    self._push_force_arrow.points = np.array([[p_s, f_end]], dtype=np.float32)
                    self._push_force_arrow.visible = True
                else:
                    self._push_force_arrow.visible = False
                t_norm = float(np.linalg.norm(torque_w))
                if t_norm > 1e-6:
                    t_end = p_s + (torque_w / t_norm * (0.30 + 0.05 * t_norm)).astype(np.float32)
                    self._push_torque_arrow.points = np.array([[p_s, t_end]], dtype=np.float32)
                    self._push_torque_arrow.visible = True
                else:
                    self._push_torque_arrow.visible = False
            else:
                self._push_anchor_dot.visible = False
                self._push_force_arrow.visible = False
                self._push_torque_arrow.visible = False

    def _apply_default_camera(self, client: viser.ClientHandle) -> None:
        try:
            if self._camera_tracking_enabled:
                client.camera.position = self._default_camera_offset
                client.camera.look_at = np.zeros(3, dtype=np.float64)
            else:
                tracked = self.env.data.xpos[self._tracked_body_id].astype(np.float64)
                client.camera.position = tracked + self._default_camera_offset
                client.camera.look_at = tracked
        except Exception:
            pass

    def _build_gui(self) -> None:
        s = self.server
        s.gui.configure_theme(control_layout="floating", control_width="large")

        with s.gui.add_folder("仿真信息", expand_by_default=True):
            self._version_options: dict[str, str] = {}
            for key, label in (
                ("v5_1", "V5.1 · v0385 四足自恢复 + 双足低速起步 (9模型·默认)"),
                ("v5_2", "V5.2 · 双足第 600 轮（仿真候选）"),
                ("v5_4", "V5.4 · 双足 R03 + 四足 R05（仿真候选）"),
                ("v5", "V5 · v0385 实机称重全套 (9模型)"),
                ("v4opt", "V4-Opt · R12 实机优化版 (单帧)"),
                ("v4", "V4 · R08 双足承重 (单帧)"),
                ("v4h15", "V4 · R07 双足承重 (15 帧)"),
                ("v3", "V3 · 纯本体可部署 (BAM head_yaw)"),
                ("v2", "V2 · 含特权观测"),
            ):
                p = BUNDLE_DIRS.get(key)
                if p is not None and (p / "policy_meta.yaml").is_file():
                    self._version_options[label] = key
            cur_ver = self.bundle.short_version
            init_label = next(
                (lbl for lbl, k in self._version_options.items() if k == cur_ver),
                next(iter(self._version_options.keys()), ""),
            )
            if self._version_options:
                self._version_dd = s.gui.add_dropdown(
                    "模型版本",
                    options=list(self._version_options.keys()),
                    initial_value=init_label,
                )
                def _on_ver_change(e) -> None:
                    if self._switching_version:
                        return
                    target_key = self._version_options.get(str(e.target.value))
                    if target_key and target_key != self.bundle.short_version:
                        self._enqueue({"type": "switch_version", "version": target_key})
                self._version_dd.on_update(_on_ver_change)
            else:
                self._version_dd = None
            self._sim_info_html = s.gui.add_html("")
            self._pause_btn = s.gui.add_button("Pause", icon=Icon.PLAYER_PAUSE)
            self._pause_btn.on_click(lambda _e: self._enqueue({"type": "ui", "action": "pause", "received": time.monotonic()}))
            s.gui.add_button("Step", icon=Icon.PLAYER_TRACK_NEXT).on_click(lambda _e: self._enqueue({"type": "ui", "action": "step", "received": time.monotonic()}))
            s.gui.add_button("Reset").on_click(lambda _e: self._enqueue({"type": "ui", "action": "reset", "received": time.monotonic()}))
            speed_sl = s.gui.add_slider("速度倍率", min=0.25, max=2.0, step=0.25, initial_value=1.0)
            speed_sl.on_update(lambda e: self._enqueue({"type": "speed", "value": float(e.target.value)}))

        with s.gui.add_folder("显示面板", expand_by_default=True):
            self.show_hints = s.gui.add_checkbox("显示左上角提示", initial_value=False)
            self.show_safety = s.gui.add_checkbox("左上角监看安全读数与阈值", initial_value=False)
            self.show_charts = s.gui.add_checkbox("展开底部实时曲线（整机 / 电机）", initial_value=False)
            self.camera_tracking_cb = s.gui.add_checkbox(
                "视角跟踪机器人", initial_value=self._camera_tracking_enabled
            )
            self.camera_tracking_cb.on_update(
                lambda e: self._enqueue({"type": "camera_tracking", "enabled": bool(e.target.value)})
            )
            self.lock_tracking_height_cb = s.gui.add_checkbox(
                "锁定跟踪高度（仅水平跟随）", initial_value=self._lock_tracking_height
            )
            self.lock_tracking_height_cb.on_update(
                lambda e: self._enqueue({"type": "lock_tracking_height", "enabled": bool(e.target.value)})
            )
            self.camera_fov_slider = s.gui.add_slider(
                "视角 FOV (°)", min=25, max=110, step=1, initial_value=int(self._camera_fov_deg)
            )
            self.camera_fov_slider.on_update(
                lambda e: self._enqueue({"type": "camera_fov", "fov_deg": float(e.target.value)})
            )
            s.gui.add_button("重置视角", icon=Icon.CAMERA).on_click(
                lambda _e: self._enqueue({"type": "reset_camera"})
            )

        with s.gui.add_folder("姿态切换", expand_by_default=True):
            self._posture_status_html = s.gui.add_html("")
            s.gui.add_button("切换双足", icon=Icon.ARROW_UP).on_click(
                lambda _e: self._enqueue({"type": "posture", "posture": "biped"})
            )
            s.gui.add_button("切换四足", icon=Icon.ARROW_DOWN).on_click(
                lambda _e: self._enqueue({"type": "posture", "posture": "quad"})
            )
            s.gui.add_button("取消过渡", icon=Icon.X).on_click(
                lambda _e: self._enqueue({"type": "cancel"})
            )

        with s.gui.add_folder("安全围栏", expand_by_default=True):
            self._safety_cb = s.gui.add_checkbox("启用自动安全急停", initial_value=self.safety.enabled)
            self._safety_cb.on_update(lambda e: self._enqueue({"type": "safety_enable", "enabled": bool(e.target.value)}))
            s.gui.add_button("阻尼急停", color="red").on_click(lambda _e: self._enqueue({"type": "damping"}))
            s.gui.add_button("重置并解除锁存", color="gray").on_click(lambda _e: self._enqueue({"type": "restart"}))

        with s.gui.add_folder("地面与足底接触", expand_by_default=True):
            fric = s.gui.add_slider(
                "地面摩擦系数 μ", min=0.0, max=2.0, step=0.01, initial_value=self.env.ground_friction
            )
            fric.on_update(lambda e: self._enqueue({"type": "ground_friction", "value": float(e.target.value)}))
            init_profile_lbl = _CONTACT_KEY_TO_LABEL.get(
                self.env.contact_profile_name, _CONTACT_KEY_TO_LABEL["custom"]
            )
            self._contact_profile_dd = s.gui.add_dropdown(
                "接触预设",
                options=[lbl for _, lbl in _CONTACT_PROFILE_LABELS],
                initial_value=init_profile_lbl,
            )

            def _on_profile_change(e: Any) -> None:
                if self._syncing_contact_ui:
                    return
                key = _CONTACT_LABEL_TO_KEY.get(str(e.target.value), "custom")
                if key in CONTACT_PROFILES:
                    self._enqueue({"type": "contact_profile", "name": key})

            self._contact_profile_dd.on_update(_on_profile_change)
            self._contact_tau_sl = s.gui.add_slider(
                "接触时间常数 τ (ms)",
                min=4.0,
                max=60.0,
                step=1.0,
                initial_value=float(np.clip(self.env.ground_solref[0] * 1000.0, 4.0, 60.0)),
            )
            self._contact_zeta_sl = s.gui.add_slider(
                "接触阻尼比 ζ",
                min=0.3,
                max=2.0,
                step=0.05,
                initial_value=float(np.clip(self.env.ground_solref[1], 0.3, 2.0)),
            )
            self._contact_d0_sl = s.gui.add_slider(
                "接触阻抗 d0",
                min=0.02,
                max=0.99,
                step=0.01,
                initial_value=float(np.clip(self.env.ground_solimp[0], 0.02, 0.99)),
            )
            self._contact_dw_sl = s.gui.add_slider(
                "接触阻抗 d_width",
                min=0.02,
                max=0.99,
                step=0.01,
                initial_value=float(np.clip(self.env.ground_solimp[1], 0.02, 0.99)),
            )
            self._contact_width_sl = s.gui.add_slider(
                "过渡宽度 width (mm)",
                min=0.2,
                max=10.0,
                step=0.1,
                initial_value=float(np.clip(self.env.ground_solimp[2] * 1000.0, 0.2, 10.0)),
            )

            def _on_contact_slider(field: str, scale: float = 1.0):
                def _cb(e: Any) -> None:
                    if self._syncing_contact_ui:
                        return
                    self._enqueue({"type": "ground_contact", field: float(e.target.value) * scale})
                return _cb

            self._contact_tau_sl.on_update(_on_contact_slider("timeconst", 1e-3))
            self._contact_zeta_sl.on_update(_on_contact_slider("dampratio", 1.0))
            self._contact_d0_sl.on_update(_on_contact_slider("d0", 1.0))
            self._contact_dw_sl.on_update(_on_contact_slider("d_width", 1.0))
            self._contact_width_sl.on_update(_on_contact_slider("width", 1e-3))
            s.gui.add_button("恢复默认接触", color="gray").on_click(
                lambda _e: self._enqueue({"type": "contact_reset"})
            )
            self._contact_status_html = s.gui.add_html(self._format_contact_status())

        with s.gui.add_folder("干扰力", expand_by_default=True):
            with s.gui.add_folder("鼠标拖拽施力", expand_by_default=True):
                self._drag_enabled_cb = s.gui.add_checkbox("启用鼠标拖拽施力", initial_value=True)
                self._drag_enabled_cb.on_update(
                    lambda e: self._enqueue({"type": "drag_enable", "enabled": bool(e.target.value)})
                )
                self._drag_k_sl = s.gui.add_slider(
                    "弹簧刚度 k (N/m)", min=10.0, max=300.0, step=5.0, initial_value=self._drag_tuning.stiffness
                )
                self._drag_k_sl.on_update(
                    lambda e: self._enqueue({"type": "drag_tuning", "stiffness": float(e.target.value)})
                )
                self._drag_fmax_sl = s.gui.add_slider(
                    "最大拉力 Fmax (N)", min=5.0, max=100.0, step=1.0, initial_value=self._drag_tuning.max_force
                )
                self._drag_fmax_sl.on_update(
                    lambda e: self._enqueue({"type": "drag_tuning", "max_force": float(e.target.value)})
                )
                self._drag_c_sl = s.gui.add_slider(
                    "阻尼系数 c (N·s/m)", min=0.0, max=20.0, step=0.5, initial_value=self._drag_tuning.damping
                )
                self._drag_c_sl.on_update(
                    lambda e: self._enqueue({"type": "drag_tuning", "damping": float(e.target.value)})
                )
                self._drag_status_html = s.gui.add_html(
                    self._format_disturbance_status(
                        "就绪 · 左键按住机器人部位拖动施力，空白处旋转视角"
                    )
                )
            with s.gui.add_folder("定向脉冲推力 (Controlled Push)", expand_by_default=True):
                s.gui.add_html(
                    "<small>±X（前后）/±Y（左右）按 base_link 水平坐标系施加（保持设定力值）；±wZ 固定绕世界 Z 轴。</small>"
                )
                body_names = self.env.body_names()
                default_body = "base_link" if "base_link" in body_names else (body_names[0] if body_names else "")
                initial_level = PUSH_LEVELS[0]
                self._push_level_dd = s.gui.add_dropdown(
                    "Level", options=[lv.name for lv in PUSH_LEVELS], initial_value=initial_level.name
                )
                self._push_level_info = s.gui.add_html("")
                self._push_link_dd = s.gui.add_dropdown(
                    "Link", options=body_names, initial_value=default_body
                )
                push_dir = s.gui.add_button_group("Direction", options=DIRECTION_NAMES)
                self._push_force_sl = s.gui.add_slider(
                    "Force magnitude (N)",
                    min=PUSH_LEVELS[0].force_range_n[0],
                    max=PUSH_LEVELS[-1].force_range_n[1],
                    step=0.5,
                    initial_value=initial_level.default_force_n,
                )
                self._push_torque_sl = s.gui.add_slider(
                    "Yaw torque magnitude (N·m)",
                    min=0.0,
                    max=0.25 * PUSH_LEVELS[-1].force_range_n[1],
                    step=0.25,
                    initial_value=0.25 * initial_level.default_force_n,
                )
                push_dur = s.gui.add_button_group(
                    "Duration", options=["0.1 s", "0.2 s", "0.3 s", "Custom"]
                )
                self._push_custom_dur = s.gui.add_number(
                    "Custom duration (s)", initial_value=0.1, min=0.02, max=10.0, step=0.02
                )
                push_btn = s.gui.add_button("PUSH", icon=Icon.ARROW_RIGHT)
                self._push_status_html = s.gui.add_html(
                    self._format_disturbance_status("Ready · default 0.1 s")
                )

                def _show_level(lv) -> None:
                    lo, hi = lv.force_range_n
                    self._push_force_sl.min = lo
                    self._push_force_sl.max = hi
                    self._push_torque_sl.max = 0.25 * hi
                    self._push_level_info.content = (
                        f"<small>{lv.name} · {lv.behavior} · 允许 {lo:g}–{hi:g} N</small>"
                    )

                _show_level(initial_level)

                @self._push_level_dd.on_update
                def _on_push_level(_) -> None:
                    lv = PUSH_LEVELS_BY_NAME[str(self._push_level_dd.value)]
                    _show_level(lv)
                    self._push_force_sl.value = lv.default_force_n
                    self._push_torque_sl.value = 0.25 * lv.default_force_n

                @push_dir.on_click
                def _on_push_dir(ev) -> None:
                    self._push_direction = str(ev.target.value)

                @push_dur.on_click
                def _on_push_dur(ev) -> None:
                    text = str(ev.target.value)
                    self._push_use_custom = text == "Custom"
                    self._push_duration_s = (
                        float(self._push_custom_dur.value)
                        if self._push_use_custom
                        else float(text.removesuffix(" s"))
                    )
                    self._push_status_html.content = self._format_disturbance_status(
                        f"Duration selected: {self._push_duration_s:g} s"
                    )

                @push_btn.on_click
                def _on_push_click(_) -> None:
                    self._enqueue(
                        {
                            "type": "push",
                            "level": str(self._push_level_dd.value),
                            "body_name": str(self._push_link_dd.value),
                            "direction": self._push_direction,
                            "force_n": float(self._push_force_sl.value),
                            "yaw_torque_nm": float(self._push_torque_sl.value),
                            "duration_s": float(self._push_custom_dur.value)
                            if self._push_use_custom
                            else float(self._push_duration_s),
                        }
                    )

        with s.gui.add_folder("头部控制与遥测录制", expand_by_default=True):
            yaw_lock_cb = s.gui.add_checkbox(
                "锁定头部 Yaw 轴 (设为 0)", initial_value=self.safety.head_yaw_lock
            )
            yaw_lock_cb.on_update(
                lambda e: self._enqueue(
                    {"type": "head_yaw_lock", "enabled": bool(e.target.value)}
                )
            )
            bl_en = s.gui.add_checkbox("启用头部俯仰齿隙", initial_value=self.env.head_backlash.enabled)
            bl_en.on_update(lambda e: self._enqueue({"type": "head_backlash", "enabled": bool(e.target.value)}))
            bl_deg = s.gui.add_slider("齿隙空行程 (°)", min=0.0, max=5.0, step=0.1, initial_value=self.env.head_backlash.gap_deg)
            bl_deg.on_update(lambda e: self._enqueue({"type": "head_backlash", "gap_deg": float(e.target.value)}))
            self._rec_btn = s.gui.add_button("开始 CSV 遥测录制")
            self._rec_btn.on_click(lambda _e: self._enqueue({"type": "toggle_record"}))

        with s.gui.add_folder("键盘与速度", expand_by_default=False):
            self._slider_en = s.gui.add_checkbox("滑条控制", initial_value=False)
            self._speed_profiles = {}
            self._speed_profile = None
            self._limit_fields = []
            self._vel_sliders = []
            ranges = self.bundle.twist_ranges["crawl" if self._mode() == "crawl" else "biped"]
            for label, (lo, hi) in zip(("前后 vx", "横移 vy", "转向 wz"), ranges, strict=True):
                self._vel_sliders.append(s.gui.add_slider(label, min=lo, max=hi, step=0.01, initial_value=0.0))
            s.gui.add_button("速度归零").on_click(lambda _e: self._enqueue({"type": "zero"}))

            self._speed_readout = s.gui.add_html("")
            s.gui.add_html(
                "<b>键盘 / 摇杆速度上限</b><br>"
                "双足、四足分别设置。按键优先，摇杆只接管拨动的方向。松开后恢复滑条值，未勾选时回零。"
            )
            for positive, negative, (lo, hi) in zip(
                ("+vx 前进 (m/s)", "+vy 左移 (m/s)", "+wz 左转 (rad/s)"),
                ("−vx 后退 (m/s)", "−vy 右移 (m/s)", "−wz 右转 (rad/s)"),
                ranges, strict=True,
            ):
                plus = s.gui.add_number(positive, min=0.0, max=hi, step=0.001, initial_value=0.0)
                minus = s.gui.add_number(negative, min=lo, max=0.0, step=0.001, initial_value=0.0)
                self._limit_fields.append((minus, plus))
            self._sync_speed_profile()

        # RIGHT SIDEBAR GAMEPAD VISUALIZATION (no left floating gamepad overlay)
        with s.gui.add_folder("手柄", expand_by_default=True):
            self.gamepad_enabled = s.gui.add_checkbox("允许手柄控制", initial_value=True)
            s.gui.add_html(_gamepad_sidebar_html())
            with s.gui.add_folder("高级选项", expand_by_default=False):
                m = self._gamepad_backend.mapping
                self._gp_deadzone_sl = s.gui.add_slider(
                    "死区范围", min=0.0, max=0.40, step=0.01, initial_value=round(m.deadzone, 2)
                )
                self._gp_deadzone_sl.on_update(
                    lambda e: self._enqueue({"type": "gamepad_tuning", "deadzone": float(e.target.value)})
                )
                self._gp_alpha_sl = s.gui.add_slider(
                    "遥控低通滤波系数 α (越小越平滑)",
                    min=0.05,
                    max=1.0,
                    step=0.01,
                    initial_value=round(m.filter_alpha, 2),
                )
                self._gp_alpha_sl.on_update(
                    lambda e: self._enqueue({"type": "gamepad_tuning", "filter_alpha": float(e.target.value)})
                )
                s.gui.add_button("保存到本地", icon=Icon.DEVICE_FLOPPY).on_click(
                    lambda _e: self._enqueue({"type": "gamepad_save_config"})
                )
                s.gui.add_button("恢复默认", icon=Icon.RESTORE).on_click(
                    lambda _e: self._enqueue({"type": "gamepad_reset_config"})
                )
                init_note = (
                    f"已加载本地配置 ({self._gamepad_backend.config_path.name})"
                    if self._gamepad_backend.loaded_from_file
                    else f"默认参数 · 保存路径 {self._gamepad_backend.config_path.name}"
                )
                self._gp_cfg_status_html = s.gui.add_html(self._format_gp_cfg_status(init_note))

        # Hidden transport bridge for sim2sim_controls.js
        with s.gui.add_folder("键盘传输", expand_by_default=True):
            s.gui.add_html('<span id="pikachu-keyboard-transport"></span>')
            self.readout = s.gui.add_html("")
            bridge = s.gui.add_text(BRIDGE_LABEL, initial_value="")

            @bridge.on_update
            def _on_bridge(event) -> None:
                try:
                    if len(bridge.value) > 1024:
                        return
                    pkt = json.loads(bridge.value)
                    if not isinstance(pkt, dict):
                        return
                    if pkt.get("action") in UI_ACTIONS:
                        self._enqueue(
                            {"type": "ui", "action": pkt["action"], "values": pkt.get("values"), "received": time.monotonic()}
                        )
                        return
                    keys = pkt.get("keys", [])
                    if not isinstance(keys, list) or len(keys) > 6 or any(k not in KEYS for k in keys):
                        return
                    self._enqueue(
                        {
                            "type": "keys",
                            "keys": keys,
                            "stop": bool(pkt.get("stop")),
                            "posture": pkt.get("posture"),
                            "client": event.client_id,
                            "received": time.monotonic(),
                        }
                    )
                except (ValueError, TypeError, AttributeError):
                    return

        script = _browser_script(self._motors)

        @s.on_client_connect
        def _connect(client) -> None:
            try:
                client.camera.fov = math.radians(self._camera_fov_deg)
            except Exception:
                pass
            self._apply_default_camera(client)
            client._websock_connection.queue_message(_messages.RunJavascriptMessage(source=script))

        @s.on_client_disconnect
        def _disconnect(client) -> None:
            self._enqueue({"type": "disconnect", "client": client.client_id})

    @staticmethod
    def _format_gp_cfg_status(note: str) -> str:
        return (
            '<div style="font-size:11px;opacity:0.78;line-height:1.45;'
            'padding:2px 2px 0;font-variant-numeric:tabular-nums">'
            f"{html.escape(note)}</div>"
        )

    def _sync_speed_profile(self) -> None:
        mode = "crawl" if self._mode() == "crawl" else "biped"
        profile = (self.bundle.bundle_id, mode)
        if profile == self._speed_profile:
            return
        if self._speed_profile is not None:
            self._speed_profiles[self._speed_profile] = [(n.value, p.value) for n, p in self._limit_fields]
        ranges = self.bundle.twist_ranges[mode]
        fraction = self._gamepad_backend.mapping.fraction
        values = self._speed_profiles.get(profile, [(lo * fraction, hi * fraction) for lo, hi in ranges])
        for slider, (neg, pos), (lo, hi), (lower, upper) in zip(
            self._vel_sliders, self._limit_fields, ranges, values, strict=True
        ):
            slider.min, slider.max = lo, hi
            neg.min, pos.max = lo, hi
            neg.value, pos.value = round(lower, 3), round(upper, 3)
        self._speed_profile = profile

    def _mode(self) -> str:
        return self.safety.policy.active_mode

    def _blocked(self) -> bool:
        mode = self._mode()
        return (
            self.safety.monitor.latched
            or self._is_paused
            or mode.startswith("transition_")
            or self.safety.policy._pending_request is not None
        )

    def _zero_cmd(self) -> None:
        self._kb.clear()
        self._gamepad_backend.reset()
        self._cmd.fill(0.0)
        for slider in self._vel_sliders:
            slider.value = 0.0
        self._generation += 1

    def _clear_disturbances(self) -> None:
        self._active_drag = None
        self._drag_vis = None
        self._active_push = None
        self._push_vis = None
        with self._lock:
            self._pending_drag_update = None
        self.env.clear_external_wrench()
        if hasattr(self, "_push_status_html"):
            self._push_status_html.content = self._format_disturbance_status("Ready")
        if hasattr(self, "_drag_status_html"):
            self._drag_status_html.content = self._format_disturbance_status(
                "就绪 · 左键按住机器人部位拖动施力，空白处旋转视角"
                if self._mouse_drag_enabled
                else "已禁用鼠标拖拽施力"
            )

    def _apply_disturbances(self) -> None:
        self.env.clear_external_wrench()
        self._push_vis = None
        self._drag_vis = None
        d = self.env.data
        if self._active_push is not None:
            push = self._active_push
            if push.steps_left <= 0:
                self._active_push = None
            else:
                force_w = link_xy_vector_to_world_horizontal(
                    np.asarray(push.force_link, dtype=np.float64), d.xmat[self.env.root_body_id]
                )
                torque_w = np.asarray(push.torque_w, dtype=np.float64)
                self.env.add_external_wrench(push.body_id, force_w, torque_w)
                self._push_vis = (d.xipos[push.body_id].copy(), force_w, torque_w)
                push.steps_left -= 1
                if push.steps_left <= 0:
                    self._active_push = None
                    if hasattr(self, "_push_status_html"):
                        self._push_status_html.content = self._format_disturbance_status("Complete")
        if self._mouse_drag_enabled and self._active_drag is not None:
            drag = self._active_drag
            lin_v, ang_v = self.env.body_velocity_world(drag.body_id)
            force_w, torque_w, grab_w, target_w = compute_drag_wrench(
                drag.grab_local,
                drag.target_scene,
                self._scene_offset,
                d.xpos[drag.body_id],
                d.xmat[drag.body_id],
                d.xipos[drag.body_id],
                lin_v,
                ang_v,
                self._drag_tuning,
            )
            self.env.add_external_wrench(drag.body_id, force_w, torque_w)
            self._drag_vis = (grab_w, target_w, force_w)
            if hasattr(self, "_drag_status_html"):
                self._drag_status_html.content = self._format_disturbance_status(
                    f"<strong>拖拽中</strong> · {html.escape(drag.body_name)} · "
                    f"|F|={float(np.linalg.norm(force_w)):.1f} N"
                )

    def _switch_model_version(self, target_key: str) -> None:
        from dataclasses import replace as _dc_replace
        from .runner import StandaloneRunConfig, build_standalone_runtime

        bundle_path = BUNDLE_DIRS.get(target_key)
        if bundle_path is None or not (bundle_path / "policy_meta.yaml").is_file():
            self._last_error = f"未找到模型包: {target_key}"
            return
        prev_env = self.env
        prev_safety = self.safety
        prev_mu = float(prev_env.ground_friction)
        prev_solref = prev_env.ground_solref.copy()
        prev_solimp = prev_env.ground_solimp.copy()
        prev_safety_en = bool(prev_safety.enabled)
        base_cfg = self._run_cfg
        if base_cfg is None:
            new_cfg = StandaloneRunConfig(
                bundle=str(bundle_path),
                start_posture=prev_env.start_posture,
                viewer="viser",
                head_backlash=prev_env.head_backlash.enabled,
                head_backlash_deg=prev_env.head_backlash.gap_deg,
                head_yaw_lock=prev_safety.head_yaw_lock,
            )
        else:
            new_cfg = _dc_replace(
                base_cfg,
                bundle=str(bundle_path),
                start_posture=prev_env.start_posture,
                head_backlash=prev_env.head_backlash.enabled,
                head_backlash_deg=prev_env.head_backlash.gap_deg,
                head_yaw_lock=prev_safety.head_yaw_lock,
                transitions_yaml=None,
                safety_yaml=None,
            )
        self._zero_cmd()
        self._clear_disturbances()
        new_env, new_safety = build_standalone_runtime(new_cfg)
        new_env.set_ground_friction(prev_mu)
        new_env.set_ground_contact(solref=prev_solref, solimp=prev_solimp)
        new_safety.set_enabled(prev_safety_en)
        old_sig = tuple((gid, int(prev_env.model.geom_bodyid[gid])) for gid in sorted(self._geom_handles))
        new_sig = tuple(
            (gid, int(new_env.model.geom_bodyid[gid]))
            for gid in range(new_env.model.ngeom)
            if int(new_env.model.geom_type[gid]) != int(mujoco.mjtGeom.mjGEOM_PLANE)
            and int(new_env.model.geom_group[gid]) != 3
        )
        self.env = new_env
        self.safety = new_safety
        self._reset_chart_run()
        self.bundle = new_env.bundle
        self._run_cfg = new_cfg
        self._motors = _build_motor_meta(self.bundle.joint_names)
        body_id = int(mujoco.mj_name2id(self.env.model, mujoco.mjtObj.mjOBJ_BODY, "base_link"))
        self._tracked_body_id = body_id if body_id > 0 else (1 if self.env.model.nbody > 1 else 0)
        if old_sig != new_sig:
            for handle in self._geom_handles.values():
                try:
                    handle.remove()
                except Exception:
                    pass
            self._geom_handles.clear()
            self._geom_body_ids.clear()
            self._build_scene()
        self._state = self.env.get_state()
        self._target = self.env.last_target_q.copy()
        self._tracking_height = None
        self._sync_scene()
        self._last_error = ""
        if self._version_dd is not None:
            want_lbl = next(
                (lbl for lbl, k in self._version_options.items() if k == self.bundle.short_version),
                None,
            )
            if want_lbl is not None and self._version_dd.value != want_lbl:
                self._switching_version = True
                try:
                    self._version_dd.value = want_lbl
                finally:
                    self._switching_version = False
        for client in self.server.get_clients().values():
            self._apply_default_camera(client)

    def _do_reset(self) -> None:
        self._zero_cmd()
        self._clear_disturbances()
        self._state = self.env.reset()
        self._reset_chart_run()
        self._target = self.env.last_target_q.copy()
        self.safety.restart()
        self._tracking_height = None
        self._sync_scene()

    def _process_actions(self) -> None:
        with self._lock:
            pending = self._actions
            self._actions = []
            drag_upd = self._pending_drag_update
            self._pending_drag_update = None
        if drag_upd is not None and self._mouse_drag_enabled and self._active_drag is not None:
            if self._active_drag.client_id == drag_upd["client"]:
                self._active_drag.target_scene = np.asarray(drag_upd["end_pos"], dtype=np.float64)
        for p in pending:
            t = p["type"]
            if t == "zero":
                self._zero_cmd()
            elif t == "switch_version":
                self._switch_model_version(str(p["version"]))
            elif t == "ground_friction":
                self.env.set_ground_friction(p["value"])
            elif t == "contact_profile":
                self.env.set_contact_profile(str(p["name"]))
                self._sync_contact_controls()
            elif t == "contact_reset":
                self.env.reset_ground_contact()
                self._sync_contact_controls()
            elif t == "ground_contact":
                kwargs = {k: v for k, v in p.items() if k != "type"}
                self.env.set_ground_contact(**kwargs)
                self._sync_contact_controls(sliders=False)
            elif t == "speed":
                self._speed = max(0.25, min(2.0, float(p["value"])))
            elif t == "camera_tracking":
                enabled = bool(p["enabled"])
                prev_offset = self._scene_offset.copy()
                was_enabled = self._camera_tracking_enabled
                self._camera_tracking_enabled = enabled
                self._tracking_height = None
                self._sync_scene()
                if enabled != was_enabled:
                    if enabled:
                        for client in self.server.get_clients().values():
                            self._apply_default_camera(client)
                    else:
                        for client in self.server.get_clients().values():
                            try:
                                client.camera.position = (
                                    np.asarray(client.camera.position, dtype=np.float64) - prev_offset
                                )
                                client.camera.look_at = (
                                    np.asarray(client.camera.look_at, dtype=np.float64) - prev_offset
                                )
                            except Exception:
                                pass
            elif t == "lock_tracking_height":
                self._lock_tracking_height = bool(p["enabled"])
                self._tracking_height = None
                self._sync_scene()
            elif t == "camera_fov":
                self._camera_fov_deg = max(25.0, min(110.0, float(p["fov_deg"])))
                fov_rad = math.radians(self._camera_fov_deg)
                for client in self.server.get_clients().values():
                    try:
                        client.camera.fov = fov_rad
                    except Exception:
                        pass
            elif t == "reset_camera":
                for client in self.server.get_clients().values():
                    self._apply_default_camera(client)
            elif t == "drag_enable":
                self._set_mouse_drag_enabled(bool(p["enabled"]))
            elif t == "drag_tuning":
                if "stiffness" in p:
                    self._drag_tuning.stiffness = max(0.0, min(500.0, float(p["stiffness"])))
                if "damping" in p:
                    self._drag_tuning.damping = max(0.0, min(50.0, float(p["damping"])))
                if "max_force" in p:
                    self._drag_tuning.max_force = max(0.0, min(200.0, float(p["max_force"])))
            elif t == "drag_start" and self._mouse_drag_enabled:
                bid = int(p["body_id"])
                if 0 < bid < self.env.model.nbody:
                    d = self.env.data
                    start_scene = np.asarray(p["start_pos"], dtype=np.float64)
                    start_world = start_scene - self._scene_offset
                    rot = d.xmat[bid].reshape(3, 3)
                    grab_local = rot.T @ (start_world - d.xpos[bid])
                    bname = mujoco.mj_id2name(self.env.model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"body_{bid}"
                    self._active_drag = ActiveDrag(
                        client_id=int(p["client"]),
                        body_id=bid,
                        body_name=bname,
                        grab_local=grab_local,
                        target_scene=np.asarray(p["end_pos"], dtype=np.float64),
                    )
            elif t == "drag_end":
                if self._active_drag is not None and self._active_drag.client_id == int(p["client"]):
                    self._active_drag = None
                    self._drag_vis = None
                    with self._lock:
                        self._pending_drag_update = None
                    if hasattr(self, "_drag_status_html"):
                        self._drag_status_html.content = self._format_disturbance_status(
                            "就绪 · 左键按住机器人部位拖动施力，空白处旋转视角"
                        )
            elif t == "push":
                lv = PUSH_LEVELS_BY_NAME[str(p["level"])]
                lo, hi = lv.force_range_n
                force_n = min(max(float(p["force_n"]), lo), hi)
                self._push_force_sl.value = force_n
                duration_s = max(0.02, float(p["duration_s"]))
                force_link, torque_w = link_wrench_from_direction(
                    str(p["direction"]), force_n, float(p["yaw_torque_nm"])
                )
                body_name = str(p["body_name"])
                bid = self.env.body_id_by_name(body_name)
                total_steps = max(1, round(duration_s / float(self.bundle.step_dt)))
                self._active_push = ActivePush(
                    level=lv.name,
                    body_id=bid,
                    body_name=body_name,
                    force_link=force_link,
                    torque_w=torque_w,
                    duration_s=duration_s,
                    total_steps=total_steps,
                    steps_left=total_steps,
                )
                direction_s = str(p["direction"])
                yaw_t = float(p["yaw_torque_nm"])
                mag_txt = (
                    f"{yaw_t:g} N·m" if direction_s in ("+wZ", "-wZ") else f"{force_n:g} N"
                )
                self._push_status_html.content = self._format_disturbance_status(
                    f"<strong>Active {lv.name}</strong> · {html.escape(body_name)} · "
                    f"{mag_txt} ({html.escape(direction_s)}) · {duration_s:g} s"
                )
            elif t == "gamepad_tuning":
                m = self._gamepad_backend.update_tuning(
                    deadzone=p.get("deadzone"), filter_alpha=p.get("filter_alpha")
                )
                self._gp_cfg_status_html.content = self._format_gp_cfg_status(
                    f"已实时生效（未保存）· 死区 {m.deadzone:.2f} / α={m.filter_alpha:.2f}"
                )
            elif t == "gamepad_save_config":
                saved = self._gamepad_backend.save_config()
                self._gp_cfg_status_html.content = self._format_gp_cfg_status(
                    f"已保存到 {saved.name} ({time.strftime('%H:%M:%S')})"
                )
            elif t == "gamepad_reset_config":
                d = DriveMapping()
                self._gamepad_backend.update_tuning(
                    deadzone=d.deadzone, filter_alpha=d.filter_alpha
                )
                self._gp_deadzone_sl.value = round(d.deadzone, 2)
                self._gp_alpha_sl.value = round(d.filter_alpha, 2)
                self._gp_cfg_status_html.content = self._format_gp_cfg_status(
                    f"已恢复默认并生效（未保存）· 死区 {d.deadzone:.2f} / α={d.filter_alpha:.2f}"
                )
            elif t == "head_backlash":
                if "enabled" in p:
                    self.env.head_backlash.enabled = bool(p["enabled"])
                if "gap_deg" in p:
                    self.env.head_backlash.gap_deg = max(0.0, min(5.0, float(p["gap_deg"])))
            elif t == "head_yaw_lock":
                self.safety.set_head_yaw_lock(bool(p.get("enabled", False)))
            elif t == "safety_enable":
                self.safety.set_enabled(p["enabled"])
            elif t == "damping":
                self._zero_cmd()
                self.safety.request_manual_stop()
            elif t == "restart":
                self._do_reset()
            elif t == "posture":
                cancelling_brake = (
                    p["posture"] == "biped"
                    and self.safety.policy._pending_request == "quad"
                    and not self.safety.monitor.latched
                    and not self._is_paused
                )
                if not self._blocked() or cancelling_brake:
                    self._zero_cmd()
                    self.safety.policy.request_posture(p["posture"])
            elif t == "cancel":
                self.safety.policy.request_cancel()
            elif t == "disconnect":
                if self._kb.owner == p["client"]:
                    self._zero_cmd()
                if self._active_drag is not None and self._active_drag.client_id == int(p["client"]):
                    self._active_drag = None
                    self._drag_vis = None
                    with self._lock:
                        self._pending_drag_update = None
            elif t == "keys":
                if time.monotonic() - p["received"] <= 0.5 and not self._blocked():
                    ok = self._kb.accept(p["keys"], p["client"], p["received"], p.get("stop", False))
                    if ok and p.get("posture") == "toggle":
                        tgt = "biped" if self._mode() == "crawl" else "quad"
                        self._zero_cmd()
                        self.safety.policy.request_posture(tgt)
            elif t == "toggle_record":
                self._toggle_recording()
            elif t == "ui":
                self._handle_ui(p)

    def _handle_ui(self, p: dict[str, Any]) -> None:
        act = p["action"]
        if act == "hints" and type(p.get("values")) is bool:
            self.show_hints.value = p["values"]
        elif act == "safety_watch" and type(p.get("values")) is bool:
            self.show_safety.value = p["values"]
        elif act == "charts_watch" and type(p.get("values")) is bool:
            self.show_charts.value = p["values"]
        elif act == "gamepad_refresh":
            self._gamepad_backend.refresh()
        elif act == "pause":
            self._is_paused = not self._is_paused
            self._pause_btn.label = "Play" if self._is_paused else "Pause"
            self._pause_btn.icon = Icon.PLAYER_PLAY if self._is_paused else Icon.PLAYER_PAUSE
            if self._is_paused:
                self._zero_cmd()
        elif act == "step":
            self._single_step = True
        elif act == "reset":
            self._do_reset()
        elif act == "damping":
            self._zero_cmd()
            self.safety.request_manual_stop()
        elif act == "restart":
            self._do_reset()
        elif act == "zero":
            self._zero_cmd()

    def _toggle_recording(self) -> None:
        if self._csv_file is not None:
            self._csv_file.close()
            self._csv_file = None
            self._csv_writer = None
            self._rec_btn.label = "开始 CSV 遥测录制"
            print(f"[viewer] Saved CSV telemetry -> {self._csv_path}")
            return
        self.reports_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self._csv_path = self.reports_dir / f"viser_telemetry_{stamp}.csv"
        self._csv_file = self._csv_path.open("w", newline="", encoding="utf-8")
        self._csv_writer = csv.writer(self._csv_file)
        header = ["step", "time_s", "mode", "p_state", "base_z", "vx_cmd", "vy_cmd", "wz_cmd"]
        header += [f"q/{n}" for n in self.bundle.joint_names]
        header += [f"tgt/{n}" for n in self.bundle.joint_names]
        self._csv_writer.writerow(header)
        self._rec_btn.label = "停止 CSV 遥测录制"
        print(f"[viewer] Recording CSV telemetry -> {self._csv_path}")

    def _poll_inputs(self) -> GamepadCommand:
        self._sync_speed_profile()
        mode = self._mode()
        blocked = self._blocked()
        now = time.monotonic()
        dt = self.bundle.step_dt
        # Read normalized stick travel. Apply the configured fraction only once,
        # when selecting the initial limits shown in the panel.
        gp = self._gamepad_backend.poll_command(
            enabled=bool(self.gamepad_enabled.value),
            blocked=blocked,
            limits=((-1.0, 1.0),) * 3,
            dt=dt,
            now=now,
        )
        if gp.action == "stop":
            self._zero_cmd()
            self.safety.request_manual_stop()
        elif gp.action == "reset":
            self._do_reset()
        elif gp.action == "posture" and not blocked:
            tgt = "biped" if mode == "crawl" else "quad"
            self._zero_cmd()
            self.safety.policy.request_posture(tgt)
        elif blocked:
            if self._kb.held or self._cmd.any() or any(sl.value for sl in self._vel_sliders):
                self._zero_cmd()
        else:
            # An expired keyboard heartbeat releases only that input source.
            if self._kb.held and now - self._kb.received > 0.5:
                self._kb.clear()
            self._mix_velocity(gp, dt)
        return gp

    def _mix_velocity(self, gp: GamepadCommand, dt: float) -> None:
        # The sliders are user presets. Only the live command follows the controls.
        mapping = self._gamepad_backend.mapping
        axes = (mapping.forward_axis, mapping.lateral_axis, mapping.turn_axis)
        ranges = self.bundle.twist_ranges[self._speed_profile[1]]
        use_sliders = self._slider_en.value
        for i, (plus, minus) in enumerate(DRIVE_KEYS):
            low, high = ranges[i]
            neg, pos = self._limit_fields[i]
            lo = max(low, min(0.0, float(neg.value)))
            hi = min(high, max(0.0, float(pos.value)))
            if plus in self._kb.held or minus in self._kb.held:
                direction = int(plus in self._kb.held) - int(minus in self._kb.held)
                target = hi if direction > 0 else lo if direction < 0 else 0.0
            elif (
                gp.armed
                and gp.velocity_cmd is not None
                and abs(gp.snapshot.axes[axes[i]]) > mapping.deadzone
            ):
                travel = gp.velocity_cmd[i] / mapping.fraction
                target = travel * (hi if travel >= 0 else -lo)
            else:
                target = float(self._vel_sliders[i].value) if use_sliders else 0.0
                lo, hi = low, high
            # Ramp from the last actual command, even when the input source changes.
            current = float(self._cmd[i])
            step = max(-lo, hi) * dt / mapping.ramp_seconds
            value = current + max(-step, min(step, target - current))
            self._cmd[i] = max(lo, min(hi, value))

    def _format_contact_status(self) -> str:
        info = self.env.active_ground_contact_summary()
        ref = info["target_solref"]
        imp = info["target_solimp"]
        mu_applied = info["applied_friction"]
        mu_str = f"{info['target_friction']:.2f}" if mu_applied is None else f"{mu_applied:.2f}"
        prio_str = f"prio {info['ground_priority']}&gt;{info['max_robot_priority']}"
        if not info["priority_ok"]:
            badge = '<span style="color:#e03131;font-weight:600">优先级异常!</span>'
        elif info["matches_target"] is True:
            badge = f'<span style="color:#2b8a3e;font-weight:600">摩擦+刚度均已生效 ({info["n_contacts"]}点)</span>'
        elif info["matches_target"] is False:
            badge = '<span style="color:#e03131;font-weight:600">参数未命中接触点!</span>'
        else:
            badge = '<span style="color:#868e96">当前无地面接触</span>'
        warn = (
            f'<div style="color:#d9480f;margin-top:3px">⚠ τ={ref[0]*1000:.1f}ms &lt; 2·dt ({2*info["sim_dt_ms"]:.1f}ms)，建议改用更小 --sim-dt</div>'
            if info["timestep_warning"]
            else ""
        )
        return (
            '<div style="font-size:11px;line-height:1.5;opacity:0.92">'
            f'<div>状态：{badge} · {prio_str}</div>'
            f'<div>μ={mu_str} · 穿透 {info["max_penetration_mm"]:.2f} mm · dt={info["sim_dt_ms"]:.2g}ms</div>'
            f'<div><code>solref=({ref[0]:.4g}, {ref[1]:.3g})</code></div>'
            f'<div><code>solimp=({imp[0]:.3g}, {imp[1]:.3g}, {imp[2]*1000:.2g}mm)</code></div>'
            f"{warn}"
            "</div>"
        )

    def _sync_contact_controls(self, *, sliders: bool = True) -> None:
        self._syncing_contact_ui = True
        try:
            if self._contact_profile_dd is not None:
                want_lbl = _CONTACT_KEY_TO_LABEL.get(
                    self.env.contact_profile_name, _CONTACT_KEY_TO_LABEL["custom"]
                )
                if self._contact_profile_dd.value != want_lbl:
                    self._contact_profile_dd.value = want_lbl
            if sliders:
                if self._contact_tau_sl is not None:
                    self._contact_tau_sl.value = float(
                        np.clip(self.env.ground_solref[0] * 1000.0, 4.0, 60.0)
                    )
                if self._contact_zeta_sl is not None:
                    self._contact_zeta_sl.value = float(
                        np.clip(self.env.ground_solref[1], 0.3, 2.0)
                    )
                if self._contact_d0_sl is not None:
                    self._contact_d0_sl.value = float(
                        np.clip(self.env.ground_solimp[0], 0.02, 0.99)
                    )
                if self._contact_dw_sl is not None:
                    self._contact_dw_sl.value = float(
                        np.clip(self.env.ground_solimp[1], 0.02, 0.99)
                    )
                if self._contact_width_sl is not None:
                    self._contact_width_sl.value = float(
                        np.clip(self.env.ground_solimp[2] * 1000.0, 0.2, 10.0)
                    )
        finally:
            self._syncing_contact_ui = False
        if self._contact_status_html is not None:
            self._contact_status_html.content = self._format_contact_status()

    def _publish(self, gp: GamepadCommand) -> None:
        if self._contact_status_html is not None:
            self._contact_status_html.content = self._format_contact_status()
        pad = gp.snapshot
        mode = self._mode()
        label = (
            "阻尼锁存"
            if self.safety.monitor.latched
            else "准备趴下 · 正在刹停"
            if self.safety.policy._pending_request == "quad"
            else "切换中"
            if mode.startswith("transition_")
            else "四足"
            if mode == "crawl"
            else "双足"
        )
        ctrl_name = (
            "端点门控"
            if self.safety.policy.direction is None
            else f"transition_{self.safety.policy.direction}"
        )
        run_status = "阻尼锁存" if self.safety.monitor.latched else ("已暂停" if self._is_paused else "运行中")
        capped_tag = (
            ' <span style="color:#e03131;font-weight:600">[CAPPED]</span>'
            if self._was_capped
            else ""
        )
        step_budget_ms = self.bundle.step_dt * 1000.0
        bl_text = (
            f"ON ({self.env.head_backlash.gap_deg:.1f}°)"
            if self.env.head_backlash.enabled
            else "OFF"
        )
        model_rows = []
        for ctrl_key, ctrl_label in (
            ("biped", "双足 biped"),
            ("crawl", "四足 crawl"),
            ("transition_down", "趴下 down"),
            ("transition_up", "起立 up"),
        ):
            cm = self.bundle.controllers.get(ctrl_key)
            if cm is not None:
                model_rows.append(
                    f'<div style="display:flex;justify-content:space-between"><span>{html.escape(ctrl_label)}</span><b>{html.escape(cm.version_label())} · {cm.obs_dim}D</b></div>'
                )
        model_info_html = (
            '<div style="margin-top:6px;padding-top:6px;border-top:1px solid rgba(128,128,128,0.28);'
            'font-size:11px;line-height:1.55">'
            + "".join(model_rows)
            + "</div>"
            if model_rows
            else ""
        )
        yl_text = "ON (0°)" if self.safety.head_yaw_lock else "OFF"
        self._sim_info_html.content = (
            '<div class="pikachu-viewer-info" style="font-size:12px;line-height:1.65;font-variant-numeric:tabular-nums">'
            f'<div style="display:flex;justify-content:space-between"><span>状态</span><b>{html.escape(run_status)}{capped_tag}</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>步数 / 仿真时间</span><b>{self.env.step_index} / {float(self.env.data.time):.2f} s</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>倍速 · 目标 / 实际 RTF</span><b>{self._speed:.2f}x / {self._actual_rtf:.2f}x</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>单步耗时 / 渲染帧率</span><b>{self._step_ms:.2f} ms (预算 {step_budget_ms:.0f} ms) · {self._fps:.0f} Hz</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>姿态 / 头部背隙</span><b>{html.escape(label)} · {html.escape(bl_text)}</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>头部 Yaw 锁定</span><b>{html.escape(yl_text)}</b></div>'
            f'<div style="display:flex;justify-content:space-between"><span>模型</span><b>{html.escape(self.bundle.display_label)} · {self.bundle.total_mass_kg:.2f} kg</b></div>'
            f"{model_info_html}"
            "</div>"
        )
        self._posture_status_html.content = (
            '<div class="pikachu-posture-status">'
            f'<div class="row"><span>当前姿态</span><b>{html.escape(label)}</b></div>'
            f'<div class="row"><span>控制器</span><span>{html.escape(ctrl_name)}</span></div>'
            f'<div class="row"><span>机身高度</span><span>{float(self.env.data.qpos[2]):.3f} m</span></div>'
            f'<div class="note">{html.escape(self.safety.status_line())}</div></div>'
        )
        limits = self.bundle.twist_ranges["crawl" if mode == "crawl" else "biped"]
        snap = {
            "profile": self.bundle.bundle_id,
            "label": label,
            "paused": self._is_paused,
            "slider_enabled": bool(self._slider_en.value),
            "speed": f"{self._speed:.2f}x",
            "steps": self.env.step_index,
            "fps": round(self._fps),
            "rtf": round(self._actual_rtf, 2),
            "step_ms": round(self._step_ms, 2),
            "limits": [list(r) for r in limits],
            "latched": self.safety.monitor.latched,
            "safety_enabled": self.safety.enabled,
            "hints": bool(self.show_hints.value),
            "watch_safety": bool(self.show_safety.value),
            "watch_charts": bool(self.show_charts.value),
            "watch_fsm": False,
            "gamepad": {
                "connected": pad.connected,
                "name": pad.name,
                "path": Path(pad.path).resolve().name if pad.connected and pad.path else "",
                "axes_count": len(pad.axes),
                "buttons_count": len(pad.buttons),
                "axes": list(pad.axes),
                "buttons": list(pad.buttons),
                "battery": pad.battery_percent,
                "enabled": bool(self.gamepad_enabled.value),
                "armed": gp.armed,
                "active": gp.active,
                "deadzone": round(self._gamepad_backend.mapping.deadzone, 3),
                "filter_alpha": round(self._gamepad_backend.mapping.filter_alpha, 3),
                "error": pad.error,
            },
            "safety": self.safety.monitor_snapshot(),
            "reason": self.safety.monitor.reason,
            "error": self._last_error or None,
        }
        vx, vy, wz = (float(self._cmd[0]), float(self._cmd[1]), float(self._cmd[2]))
        self._speed_readout.content = (
            f"<small>当前指令 · {label}<br>vx {vx:+.3f} · vy {vy:+.3f} m/s · wz {wz:+.3f} rad/s</small>"
        )
        self.readout.content = (
            f'<div id="pikachu-keyboard-status" data-blocked="{int(self._blocked())}" '
            f'data-generation="{self._generation}" data-stamp="{time.monotonic():.6f}" '
            f'data-state="{html.escape(json.dumps(snap), quote=True)}" '
            f'data-mode="{html.escape(mode)}" data-vx="{vx:.3f}" data-vy="{vy:.3f}" data-wz="{wz:.3f}" '
            'style="font-size:12px;line-height:1.7;font-variant-numeric:tabular-nums">'
            f"<b>{label}</b> · 目标速度<br>vx {vx:+.2f} · vy {vy:+.2f} m/s<br>wz {wz:+.2f} rad/s</div>"
        )

    def _reset_chart_run(self) -> None:
        self._chart_run += 1
        self._chart_mode = None
        self._chart_mode_since = 0.0

    def _publish_telemetry(self, state, target: np.ndarray) -> None:
        clients = self.server.get_clients()
        if not clients:
            return
        rad2deg = 180.0 / math.pi
        payload = {
            "t": round(float(state.sim_time), 3),
            "run": self._chart_run,
            "version": self.bundle.short_version,
            "mode": self._chart_mode,
            "mode_since": round(self._chart_mode_since, 3),
            "rpy": _quat_wxyz_to_rpy_deg(state.imu_quat_w),
            "gyro": [round(float(v), 3) for v in state.imu_ang_vel_b],
            "acc": [round(float(v), 2) for v in state.imu_acc_b],
            "vel": [round(float(v), 3) for v in state.imu_lin_vel_b],
            "height": round(float(state.root_pos_w[2]), 4),
            "q": [round(float(v) * rad2deg, 2) for v in state.joint_pos],
            "q_des": [round(float(v) * rad2deg, 2) for v in target],
            "dq": [round(float(v), 2) for v in state.joint_vel],
            "tau": [round(float(v), 2) for v in state.joint_torque],
        }
        # A busy viewer can coalesce multiple GUI HTML updates into one frame.
        # Deliver each sample in order and let the browser batch only the drawing.
        data = json.dumps(payload, separators=(",", ":"))
        msg = _messages.RunJavascriptMessage(source=f"window.__pikachuSimTelemetry?.({data});")
        for client in clients.values():
            client._websock_connection.queue_message(msg)

    def run(self, num_steps: int | None = None) -> None:
        print(f"[04-sim2sim-onnx] Viser server running at http://localhost:{self.server.get_port()}")
        self._state = self.env.get_state()
        self._target = self.env.last_target_q.copy()
        last_pub = 0.0
        last_tel = 0.0
        next_tick = time.monotonic()
        self._stats_last_time = next_tick
        self._stats_steps = 0
        self._stats_frames = 0
        try:
            while num_steps is None or self.env.step_index < num_steps:
                t0 = time.monotonic()
                self._process_actions()
                gp = self._poll_inputs()
                do_step = (not self._is_paused) or self._single_step
                if do_step:
                    self._single_step = False
                    t_step = time.perf_counter()
                    target, kp_s, kd_s, zero_tw = self.safety.step(self._state, self._cmd)
                    # The gate can switch between UI updates. Record the start of
                    # the physics step that first applies the new controller.
                    mode = "damping" if self.safety.monitor.latched else self._mode()
                    if mode != self._chart_mode:
                        self._chart_mode = mode
                        self._chart_mode_since = self._state.sim_time
                        last_tel = 0.0
                    if zero_tw:
                        self._cmd[:] = 0.0
                    self._target = target
                    self._apply_disturbances()
                    self._state = self.env.step(target, kp_scale=kp_s, kd_scale=kd_s)
                    ms = (time.perf_counter() - t_step) * 1000.0
                    self._step_ms = ms if self._step_ms <= 0.0 else 0.85 * self._step_ms + 0.15 * ms
                    self._stats_steps += 1
                    if self._csv_writer is not None:
                        self._csv_writer.writerow(
                            [
                                self.env.step_index,
                                f"{self._state.sim_time:.3f}",
                                self._mode(),
                                f"{self.safety.policy.posture_state:.3f}",
                                f"{self._state.root_pos_w[2]:.4f}",
                                *self._cmd.tolist(),
                                *self._state.joint_pos.tolist(),
                                *self._target.tolist(),
                            ]
                        )
                    self._sync_scene()
                    self._stats_frames += 1
                now = time.monotonic()
                stats_dt = now - self._stats_last_time
                if stats_dt >= 0.5:
                    self._fps = self._stats_frames / stats_dt
                    self._actual_rtf = (self._stats_steps * self.bundle.step_dt) / stats_dt
                    self._was_capped = (
                        not self._is_paused
                        and self.env.step_index > 10
                        and self._actual_rtf < self._speed * 0.90
                    )
                    self._stats_steps = 0
                    self._stats_frames = 0
                    self._stats_last_time = now
                if t0 - last_tel >= 0.05:
                    self._publish_telemetry(self._state, self._target)
                    last_tel = t0
                if t0 - last_pub >= 0.08:
                    self._publish(gp)
                    last_pub = t0
                target_dt = self.bundle.step_dt / self._speed
                if self._is_paused:
                    next_tick = time.monotonic() + target_dt
                else:
                    next_tick += target_dt
                    if time.monotonic() - next_tick > 2.0 * target_dt:
                        next_tick = time.monotonic()
                remain = next_tick - time.monotonic()
                if remain > 0:
                    time.sleep(remain)
        except KeyboardInterrupt:
            pass
        finally:
            if self._csv_file is not None:
                self._csv_file.close()
            self._gamepad_backend.close()
            self.server.stop()
