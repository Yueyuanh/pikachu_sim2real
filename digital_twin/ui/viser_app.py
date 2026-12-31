"""Apple Liquid Glass Viser application for Pikachu V038 Unified Digital Twin."""

from __future__ import annotations

import copy
import json
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
import viser
from viser import _messages
import yaml

from mjlab.viewer.viser.scene import MjlabViserScene
from mjlab.viewer.viser.skybox import SkyboxControls

from .servo_panel import ServoPanel
from ..core.dspower import JOINTS, ds
from .hanging_rig import HangingRigVisual

from ..core.experiment_hooks import (
    HoldPoseExperiment,
    SafeChirpPreviewExperiment,
    SingleJointSineExperiment,
    discover_replay_files,
    load_replay_clip,
)
from ..core.hardware_bridge import BaseHardwareMirror, DualUSB2CANFDMirror, MockHardwareMirror
from ..core.imu_driver import BaseImuSource, HipnucSerialImuDriver, MockImuDriver
from ..core.mjlab_backend import MjlabDigitalTwinBackend
from ..core.pace_bridge_server import TwinPaceBridgeServer
from ..core.pd_tuner import (
    ACTUATOR_PD_LIMITS,
    JointPDCommand,
    PDBatchRunner,
    PDTestRecorder,
    pose_command_bounds_rad,
)
from ..core.state_bus import CANONICAL_MJCF_JOINTS, MJCF_TO_IDX, RobotStateSnapshot, TwinMode

UI_DIR = Path(__file__).resolve().parent
REPO_ROOT = UI_DIR.parent.parent


BODY_PARTS = {
    "leg_l": "左腿", "leg_r": "右腿", "arm_l": "左臂",
    "arm_r": "右臂", "head": "头部", "tail": "尾部",
}
SERVO_INDICES = {MJCF_TO_IDX[j["mjcf_name"]] for j in JOINTS.values()}


PART_BY_INDEX = {
    MJCF_TO_IDX[j["mjcf_name"]]: (
        j["name"].split("_")[0] if j["group"] == "servo" else j["group"]
    )
    for j in ds.TOPOLOGY["joints"]
}


def body_part(j):
    return PART_BY_INDEX[MJCF_TO_IDX[j.mjcf_name]]


def _short_joint_label(name: str) -> str:
    return (
        name.replace("left_", "L_")
        .replace("right_", "R_")
        .replace("_pitch", "_p")
        .replace("_roll", "_r")
        .replace("_yaw", "_y")
        .replace("hip_", "hip_")
        .replace("arm_", "arm_")
        .replace("head_", "hd_")
    )


def build_liquid_glass_script(motors_meta: list[dict[str, Any]] | None = None) -> str:
    assets = {
        "css": (UI_DIR / "liquid_glass.css").read_text(encoding="utf-8"),
        "html": (UI_DIR / "liquid_glass.html").read_text(encoding="utf-8"),
        "motors": motors_meta or [],
    }
    js_src = (UI_DIR / "liquid_glass.js").read_text(encoding="utf-8")
    return js_src.replace("__TWIN_LIQUID_GLASS_ASSETS__", json.dumps(assets, ensure_ascii=False))


def install_liquid_glass_ui(
    server: viser.ViserServer,
    *,
    motors_meta: list[dict[str, Any]] | None = None,
) -> str:
    """Configure Viser floating panel and inject Apple Liquid Glass CSS + Telemetry HUD."""
    server.gui.configure_theme(
        control_layout="floating",
        control_width="large",
        dark_mode=False,
        show_logo=False,
    )
    script = build_liquid_glass_script(motors_meta=motors_meta)

    @server.on_client_connect
    def _on_connect(client: viser.ClientHandle) -> None:
        client._websock_connection.queue_message(_messages.RunJavascriptMessage(source=script))

    for client in server.get_clients().values():
        _on_connect(client)
    return script


def push_plot_config(server: viser.ViserServer, cfg: dict[str, Any]) -> None:
    """Push plot visibility/selection config from right sidebar to bottom oscilloscope."""
    clients = list(server.get_clients().values())
    if not clients:
        return
    js = f"window.__pikachuTwinPlotConfig?.({json.dumps(cfg, ensure_ascii=False)});"
    msg = _messages.RunJavascriptMessage(source=js)
    for client in clients:
        try:
            client._websock_connection.queue_message(msg)
        except Exception:
            pass


def _resolve_skybox_root() -> Path | None:
    """Locate local mjlab photographic skybox library (never copied into git)."""
    candidates = [
        REPO_ROOT.parent / "pikachu_playground" / "skybox" / "field-skyboxes",
        REPO_ROOT.parent / "skybox" / "field-skyboxes",
        REPO_ROOT.parent / "skybox",
    ]
    for cand in candidates:
        if cand.is_dir():
            return cand
    return None


def push_hud_update(server: viser.ViserServer, payload: dict[str, Any]) -> None:
    """Push compact telemetry JSON to all connected browsers' Liquid Glass HUD."""
    clients = list(server.get_clients().values())
    if not clients:
        return
    js = f"window.__pikachuTwinUpdate?.({json.dumps(payload, ensure_ascii=False)});"
    msg = _messages.RunJavascriptMessage(source=js)
    for client in clients:
        try:
            client._websock_connection.queue_message(msg)
        except Exception:
            pass


def format_hud_payload(
    snap: RobotStateSnapshot,
    *,
    fps: float,
    pace_applied: bool,
    motor_indices: list[int] | None = None,
    drag_mode: bool = False,
    drag_bodies: list[list[float]] | None = None,
    plot_time_s: float | None = None,
    sim_paused: bool = False,
) -> dict[str, Any]:
    r_deg, p_deg, y_deg = (math.degrees(float(v)) for v in snap.imu.euler_rpy_rad)
    imu_label = (
        f"{snap.imu.source} ({snap.imu.rate_hz:.0f}Hz)"
        if snap.imu.connected
        else (snap.imu.error[:24] if snap.imu.error else "未连接")
    )
    if snap.safety_warnings:
        safety_text = " · ".join(snap.safety_warnings[:2])
    else:
        safety_text = (
            f"安全监看正常 · 接触={snap.contacts_count} · 23-DoF 无干涉"
            if snap.mode == TwinMode.ON_GROUND
            else "安全监看正常 · 23-DoF 无干涉 / 无故障"
        )
    idxs = motor_indices if motor_indices is not None else list(range(len(snap.joint_pos)))
    show_des = (
        snap.mode in (
            TwinMode.SIM_PD_TUNE,
            TwinMode.REAL_PD_TUNE,
            TwinMode.IN_AIR,
            TwinMode.REPLAY,
            TwinMode.PACE_REMOTE,
            TwinMode.DEPLOY_REMOTE,
        )
        or snap.active_experiment == "live_hardware_mirror(jog_armed)"
        or snap.active_experiment.startswith("live_hardware_mirror(pace_hw:")
    )
    t_plot = float(plot_time_s) if plot_time_s is not None else (
        float(snap.timestamp_s)
        if snap.mode in (TwinMode.SYNC_MIRROR, TwinMode.REAL_PD_TUNE, TwinMode.REPLAY)
        else float(snap.sim_time_s)
    )
    live = snap.mode in (TwinMode.SYNC_MIRROR, TwinMode.REAL_PD_TUNE)
    plot_sample = {
        "t": round(t_plot, 3), "sim_paused": bool(sim_paused),
        "show_des": show_des or live,
        "imu": [round(r_deg, 2), round(p_deg, 2), round(y_deg, 2)],
        "q": [], "q_des": [], "dq": [], "tau": [], "t_mos": [],
    }
    motor_rows = []
    for i in idxs:
        servo = i in SERVO_INDICES
        f = snap.servo_feedback.get(i, {})
        online = bool(snap.joint_online[i])
        err = int(snap.joint_err[i])
        fault = (err != 0 or bool(f.get("alarm"))) if servo else err >= 0x8
        st = "sim" if not live else ("off" if not online else ("err" if fault else "on"))
        valid = not live or (online and (not servo or f.get("calibrated") or f.get("preview")))
        q = round(math.degrees(float(snap.joint_pos[i])), 2) if valid else None
        des = (round(math.degrees(float(snap.joint_target[i])), 2)
               if valid and (show_des or (servo and live)) and (not live or not servo or (f.get("calibrated") and f.get("torque"))) else None)
        dq = round(float(snap.joint_vel[i]), 2) if valid else f.get("speed")
        tau = round(float(snap.joint_tau[i]), 2) if valid and not servo else None
        tm = round(float(snap.joint_temp_mos[i]), 1) if live and online else None
        rotor = round(float(snap.joint_temp_rotor[i]), 1) if tm is not None and not servo else None
        ticks = f.get("ticks") if live and online else None
        for key, value in (("q", q), ("q_des", des), ("dq", dq), ("tau", tau), ("t_mos", tm)):
            plot_sample[key].append(value)
        motor_rows.append([st, q, dq, tau, tm, rotor, err, ticks, f.get("alarm"), bool(live and f.get("preview"))])
    count = sum(bool(snap.joint_online[i]) for i in idxs)
    motor_summary = f"在线 {count}/{len(idxs)}" if live else f"仿真 · {snap.mode.label_zh}"
    groups = {key: [0, 0] for key in BODY_PARTS}
    for i, part in PART_BY_INDEX.items():
        groups[part][0] += int(snap.joint_online[i])
        groups[part][1] += 1
    payload: dict[str, Any] = {
        "mode_label": snap.mode.label_zh,
        "subtitle": f"实验: {snap.active_experiment} · t={snap.sim_time_s:.1f}s",
        "fps": int(round(fps)),
        "imu_src": imu_label,
        "roll": f"{r_deg:+5.1f}°",
        "pitch": f"{p_deg:+5.1f}°",
        "yaw": f"{y_deg:+5.1f}°",
        "tilt_deg": round(snap.imu.tilt_deg, 1),
        "hw_meta": f"{int(snap.joint_online.sum())}/{len(snap.joint_online)}",
        "channels": groups,
        "safety_tone": snap.safety_tone,
        "safety_text": safety_text,
        "pace_badge": "PACE: 已注入实测" if pace_applied else "PACE: 名义参数",
        "base_z": f"Z={snap.base_pos[2]:.2f}m",
        "motors": {"summary": motor_summary, "rows": motor_rows},
        "plot": plot_sample,
        "drag_mode": bool(drag_mode),
    }
    if drag_mode and drag_bodies is not None:
        payload["drag_bodies"] = drag_bodies
    return payload


class PikachuDigitalTwinApp:
    """Interactive Viser Digital Twin workbench with Apple Liquid Glass HUD."""

    def __init__(
        self,
        twin_cfg: dict[str, Any],
        *,
        host: str | None = None,
        port: int | None = None,
        start_mode: TwinMode | None = None,
        use_real_hw: bool = False,
        use_mock_hw: bool = False,
        use_real_imu: bool = False,
        use_mock_imu: bool = False,
        imu_port: str | None = None,
        imu_baud: int | None = None,
        replay_file: Path | None = None,
    ) -> None:
        self.deploy_only = start_mode == TwinMode.DEPLOY_REMOTE
        if self.deploy_only:
            use_mock_hw = use_mock_imu = True
        self._mock_hw = use_mock_hw
        self.twin_cfg = twin_cfg
        srv_cfg = twin_cfg.get("server", {})
        self.host = host or str(srv_cfg.get("host", "127.0.0.1"))
        self.port = int(port if port is not None else srv_cfg.get("port", 8082))
        self.target_fps = float(srv_cfg.get("target_fps", 60.0))

        # Construct hardware & IMU bridges (never enables motors!)
        hw_cfg = twin_cfg.get("hardware", {})
        cal_path = REPO_ROOT / str(hw_cfg.get("calibration_path", "02-real2sim-pace/configs/joint_calibration.yaml"))
        map_path = REPO_ROOT / str(hw_cfg.get("mapping_path", "digital_twin/configs/real2twin_mapping.yaml"))
        if use_mock_hw:
            self.hw_mirror: BaseHardwareMirror = MockHardwareMirror(
                calibration_path=cal_path,
                mapping_path=map_path,
            )
            self.hw_mirror.start()
        else:
            self.hw_mirror = DualUSB2CANFDMirror(
                calibration_path=cal_path,
                mapping_path=map_path,
                poll_hz=float(hw_cfg.get("poll_hz", 100.0)),
                wait_ms=float(hw_cfg.get("wait_ms", 1.5)),
                readonly_only=bool(hw_cfg.get("readonly_only", True)),
            )
            if use_real_hw or hw_cfg.get("auto_connect", False):
                self.hw_mirror.start()

        imu_cfg = twin_cfg.get("imu", {})
        mount_rpy = tuple(float(v) for v in imu_cfg.get("mount_rpy_deg", [0.0, 0.0, 0.0]))
        if use_mock_imu:
            self.imu_source: BaseImuSource = MockImuDriver(mount_rpy_deg=mount_rpy, animate=True)
            self.imu_source.start()
        else:
            self.imu_source = HipnucSerialImuDriver(
                port=imu_port or str(imu_cfg.get("port", "/dev/usb_imu")),
                baudrate=int(imu_baud or imu_cfg.get("baudrate", 115200)),
                mount_rpy_deg=mount_rpy,
                zero_yaw_on_connect=bool(imu_cfg.get("zero_yaw_on_connect", True)),
            )
            if use_real_imu or imu_cfg.get("auto_connect", False):
                self.imu_source.start()

        self.backend = MjlabDigitalTwinBackend(
            twin_cfg,
            hw_mirror=self.hw_mirror,
            imu_source=self.imu_source,
        )
        self.backend.servos.writable = (
            self.host in ("127.0.0.1", "localhost", "::1") and not use_mock_hw
            and not self.backend.servos.calibration_error
        )
        self.backend.deploy_only = self.deploy_only
        if start_mode is not None:
            self.backend.set_mode(start_mode)

        if replay_file is not None and replay_file.is_file():
            clip = load_replay_clip(replay_file, self.backend.pace_cfg)
            self.backend.set_replay_clip(clip)
            self.backend.set_mode(TwinMode.REPLAY)

        # Keep the physical joint order for the HUD and index snapshots by MJCF name.
        # Fixed unique signature color per joint so every joint always keeps its own curve color
        motor_colors = [
            "#38bdf8", "#60a5fa", "#818cf8", "#22d3ee", "#3b82f6",
            "#34d399", "#4ade80", "#2dd4bf", "#a3e635", "#10b981",
            "#fb923c", "#fbbf24", "#f59e0b", "#f97316",
            "#fb7185", "#e879f9", "#c084fc", "#f43f5e",
            "#facc15", "#f472b6", "#14b8a6", "#6d5dfc", "#db2777",
        ]
        self._dm_joints = [j for j in self.backend.pace_cfg.joints if j.is_dm_motor]
        self._display_joints = list(self.backend.pace_cfg.joints)
        self._display_indices = [MJCF_TO_IDX[j.mjcf_name] for j in self._display_joints]
        self._motors_meta = [
            {
                "id": j.id_label if j.is_dm_motor else f"S{j.servo_id}",
                "name": j.name,
                "mjcf_name": j.mjcf_name,
                "short": _short_joint_label(j.name),
                "port": f"{j.bus}/ch{j.channel}" if j.is_dm_motor else j.bus,
                "group": body_part(j),
                "servo": not j.is_dm_motor,
                "idx": MJCF_TO_IDX[j.mjcf_name],
                "color": motor_colors[k % len(motor_colors)],
            }
            for k, j in enumerate(self._display_joints)
        ]

        # Session-only multi-confirmation guard for motor 0xFE zero-setting (NEVER persisted!)
        self._zero_unlock_step: int = 0  # 0=locked, 1=step1 confirmed, 2=session unlocked

        # Viser server + mjlab/sim2sim exact 3D scene (configure_scene_appearance + infinite checker ground)
        self._requested_port = self.port
        self.server = viser.ViserServer(host=self.host, port=self.port, label="Pikachu V038 Digital Twin")
        actual_port = int(self.server.get_port())
        if actual_port > 0:
            self.port = actual_port
        self.server.scene.set_up_direction("+z")
        install_liquid_glass_ui(self.server, motors_meta=self._motors_meta)

        self.scene = MjlabViserScene(self.server, self.backend.mj_model, num_envs=1)
        # Keep fixed world frame (z=0 groundplane) so the floor, hoist wheels (z=0),
        # and suspended robot (z=0.65) stay 100% aligned with zero vertical drift.
        self.scene.camera_tracking_enabled = False
        self.show_hanging_rig_auto = True
        self.show_rear_support_rods = True
        self.hanging_rig = HangingRigVisual(
            self.server,
            visible=(self.backend.mode not in (TwinMode.ON_GROUND, TwinMode.DEPLOY_REMOTE)),
            rear_support_visible=self.show_rear_support_rods,
        )
        self.show_com_overlay = False
        self.show_base_axes = True
        self._slider_handles: dict[str, Any] = {}
        self._jog_btn_handles: dict[str, Any] = {}
        self._mirror_jog_active: bool = False
        self._mirror_jog_targets_rad: dict[str, float] = {}
        self._mirror_jog_step_deg: float = 5.0
        self._last_slider_mirror_sync: float = 0.0
        self._syncing_sliders = False
        self._syncing_pd_ui = False
        self._pd_drag_enabled = True
        self._pd_drag_stiffness = 120.0
        self._replay_paths: dict[str, Path] = {}
        self._last_hud_push = 0.0
        self._plot_elapsed_s = 0.0
        self._plot_last_wall = time.monotonic()
        self._last_top_bar_sig: tuple[Any, ...] = ()
        self.pd_recorder = PDTestRecorder()
        self.pd_batch = PDBatchRunner()
        self._pd_recorder_orig_dir = self.pd_recorder.out_dir

        self._setup_camera_on_connect()
        self._build_gui()
        if self.deploy_only:
            for handle in (self._mode_dd, self._btn_hw_conn, self._btn_sync_toggle,
                           self._btn_scan_motors, self.servo_panel.toggle):
                handle.disabled = True
            self._quick_status_md.content = "Deploy · 仅仿真与镜像。实机急停请使用物理开关和 Stage 05 工作台。"

        # Companion HTTP/1.1 PACE Motor Bridge (exposes exact real-motor MIT API for PACE Web platform)
        bridge_cfg = twin_cfg.get("pace_bridge", {})
        self.pace_bridge: TwinPaceBridgeServer | None = None
        self.pace_bridge_port: int = 0
        if bool(bridge_cfg.get("enabled", True)):
            b_port = 0 if (port == 0) else int(bridge_cfg.get("port", self.port + 1))
            b_host = str(bridge_cfg.get("host", "127.0.0.1"))
            if self.deploy_only:
                b_host = "127.0.0.1"
                b_port = self.port + 1 if self.port else 0
            self.pace_bridge = TwinPaceBridgeServer(
                self.backend,
                host=b_host,
                port=b_port,
                viser_port=self.port,
                on_mode_changed=self._on_pace_remote_mode_sync,
                on_estop=self.action_estop,
                write_discovery=(port != 0 and not self.deploy_only),
            )
            self.pace_bridge_port = self.pace_bridge.start()
        init_snap = self.backend.step(dt_wall=0.0, substeps=0)
        self._update_overlays(init_snap)
        self._refresh_top_bar_buttons()

    def _setup_camera_on_connect(self) -> None:
        @self.server.on_client_connect
        def _init_cam(client: viser.ClientHandle) -> None:
            try:
                client.camera.position = (1.65, -1.45, 1.18)
                client.camera.look_at = (-0.22, 0.0, 0.68)
            except Exception:
                pass

    def _sync_sliders_from_backend(self, q_rad: np.ndarray) -> None:
        self._syncing_sliders = True
        try:
            for mjcf_name, handle in self._slider_handles.items():
                idx = MJCF_TO_IDX[mjcf_name]
                handle.value = round(math.degrees(float(q_rad[idx])), 1)
        finally:
            self._syncing_sliders = False

    def _sync_manual_slider_bounds(self) -> None:
        """Sync all 23 manual joint slider bounds to active global limits (XML vs STL safe box)."""
        use_xml = bool(self.backend.use_xml_limits)
        self._syncing_sliders = True
        try:
            for mjcf_name, handle in self._slider_handles.items():
                j = self.backend.pace_cfg.by_mjcf[mjcf_name]
                lo_d, hi_d = j.xml_range_deg if use_xml else j.safe_range_deg
                lo_r = round(lo_d, 1)
                hi_r = round(hi_d, 1)
                handle.min = lo_r
                handle.max = hi_r
                handle.value = max(lo_r, min(hi_r, float(handle.value)))
        finally:
            self._syncing_sliders = False

    def action_set_global_xml_limits(self, enabled: bool) -> str:
        """Global toggle: synchronize all safety, clamp, slider, and PD limits to URDF/XML limits."""
        with self.backend._mj_lock:
            flag = bool(enabled)
            # Hardware safety: if mirror-jog is armed and tightening XML -> safe box, refuse while any motor is outside safe box
            if (not flag) and self._mirror_jog_active and self.hw_mirror.pd_active:
                for j in self._dm_joints:
                    q_t = self._mirror_jog_targets_rad.get(j.name)
                    if q_t is None:
                        continue
                    lo_s, hi_s = j.safe_range_rad
                    if q_t < lo_s - math.radians(0.5) or q_t > hi_s + math.radians(0.5):
                        self._syncing_pd_ui = True
                        try:
                            self._pd_xml_limits_cb.value = True
                        finally:
                            self._syncing_pd_ui = False
                        msg = (
                            f"[已拦截] 当前实机 `{j.name}` 保持角 `{math.degrees(q_t):+.1f}°` 超出安全防干涉限位 "
                            f"`[{j.safe_range_deg[0]:+.1f}°, {j.safe_range_deg[1]:+.1f}°]`，请先步进回安全范围或失能后再切回安全限位"
                        )
                        self._quick_status_md.content = msg
                        self._mirror_jog_status_md.content = msg
                        return msg
            self.backend.set_use_xml_limits(flag)
            if self._mirror_jog_active and self.hw_mirror.pd_active and self._mirror_jog_targets_rad:
                plan = self._build_mirror_jog_plan(self._mirror_jog_targets_rad)
                self.hw_mirror.update_pd_targets(plan, require_same_joints=True)
            self._sync_manual_slider_bounds()
            self._sync_pd_ui_from_tuner()
            msg = (
                "全局限位已切换：同步至 XML 真实机械限位（全模式/滑块/步进/PD/保护统一生效）"
                if flag
                else "全局限位已切换：使用 STL 安全防干涉限位（全模式/滑块/步进/PD/保护统一生效）"
            )
            self._quick_status_md.content = msg
            self._pd_status_md.content = msg
            if hasattr(self, "_mirror_jog_status_md"):
                self._mirror_jog_status_md.content = msg
            self._push_hud_now()
            return msg

    def _build_gui(self) -> None:
        gui = self.server.gui

        # === 0. Quick Actions & Emergency Stop (Always pinned at top with live stateful buttons) ===
        with gui.add_folder("快捷联调与紧急急停", expand_by_default=True):
            btn_estop = gui.add_button("紧急急停 (连发 3×0xFD 失能)", color="red")
            self._btn_hw_conn = gui.add_button("连接整机 (23 关节 + IMU)", color="blue")
            self._btn_sync_toggle = gui.add_button("同步状态 (当前未同步)", color="gray")
            self._btn_scan_motors = gui.add_button("关节在线检测 (未连接)", color="gray")
            quick_status_md = gui.add_markdown("就绪 · 点击上方按钮连接实机、同步状态或检测电机")
            self._quick_status_md = quick_status_md
            self._btn_clear_alert = gui.add_button("消除警报 (解除急停 / 告警)", color="orange", visible=False)

            @btn_estop.on_click
            def _on_estop(_) -> None:
                self.action_estop()

            @self._btn_clear_alert.on_click
            def _on_clear_alert(_) -> None:
                self.action_clear_alerts()

            @self._btn_hw_conn.on_click
            def _on_hw_conn(_) -> None:
                self.action_toggle_hw_connection()

            @self._btn_sync_toggle.on_click
            def _on_sync_toggle(_) -> None:
                self.action_toggle_sync_state()

            @self._btn_scan_motors.on_click
            def _on_scan_btn(_) -> None:
                self.action_scan_motors()

        # === 1. Mode & Posture Control ===
        with gui.add_folder("运行模式与姿态总控", expand_by_default=True):
            mode_dd = gui.add_dropdown(
                "运行模式",
                options=[
                    TwinMode.SYNC_MIRROR.value,
                    TwinMode.IN_AIR.value,
                    TwinMode.ON_GROUND.value,
                    TwinMode.REPLAY.value,
                    TwinMode.SIM_PD_TUNE.value,
                    TwinMode.REAL_PD_TUNE.value,
                    TwinMode.PACE_REMOTE.value,
                    TwinMode.DEPLOY_REMOTE.value,
                ],
                initial_value=self.backend.mode.value,
            )
            self._mode_dd = mode_dd

            @mode_dd.on_update
            def _on_mode(_) -> None:
                new_mode = TwinMode(mode_dd.value)
                if new_mode in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE):
                    self.action_pd_enter_mode(new_mode)
                    return
                self.backend.sync_paused = False
                self.backend.set_mode(new_mode)
                self._sync_rig_visibility()
                self._sync_pd_ui_from_tuner()
                self._sync_sliders_from_backend(self.backend.manual_target_q)
                self._refresh_top_bar_buttons()

            preset_grp = gui.add_button_group(
                "标准姿态",
                options=("悬空中性", "URDF 0°", "双足站立", "四足爬行"),
            )

            @preset_grp.on_click
            def _on_preset(_) -> None:
                mapping = {
                    "悬空中性": "hanging_neutral",
                    "URDF 0°": "urdf_zero",
                    "双足站立": "biped_stand",
                    "四足爬行": "quad_crawl",
                }
                if self.backend.mode in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE):
                    self.action_pd_toggle_pose(mapping[preset_grp.value])
                    return
                self.backend.clear_estop()
                self.backend.set_experiment(HoldPoseExperiment(self.backend.manual_target_q))
                self.backend.reset_pose(mapping[preset_grp.value])
                self._sync_sliders_from_backend(self.backend.manual_target_q)

            self._pd_xml_limits_cb = gui.add_checkbox(
                "安全限位同步至 XML 真实机械限位 (全局生效)",
                initial_value=bool(self.backend.use_xml_limits),
            )
            self._rear_support_cb = gui.add_checkbox(
                "显示后部支撑杆",
                initial_value=self.show_rear_support_rods,
            )

            @self._pd_xml_limits_cb.on_update
            def _on_global_xml_limits(_) -> None:
                if self._syncing_pd_ui:
                    return
                self.action_set_global_xml_limits(bool(self._pd_xml_limits_cb.value))

            @self._rear_support_cb.on_update
            def _on_rear_support_toggle(_) -> None:
                self.show_rear_support_rods = bool(self._rear_support_cb.value)
                self.hanging_rig.set_rear_support_visible(self.show_rear_support_rods)

            ctrl_grp = gui.add_button_group(
                "仿真控制",
                options=("暂停/继续", "重置当前", "前推扰动", "侧推扰动"),
            )

            @ctrl_grp.on_click
            def _on_ctrl(_) -> None:
                if ctrl_grp.value == "暂停/继续":
                    if self.backend.estop_active:
                        self.backend.clear_estop()
                    else:
                        self.backend.paused = not self.backend.paused
                        if self.backend.paused:
                            self.backend.servos.release()
                elif ctrl_grp.value == "重置当前":
                    if self.backend.mode in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE):
                        self._pd_status_md.content = "请使用整机慢速姿态按钮缓慢归位"
                        return
                    self.backend.clear_estop()
                    preset = "biped_stand" if self.backend.mode == TwinMode.ON_GROUND else "hanging_neutral"
                    self.backend.reset_pose(preset)
                    self._sync_sliders_from_backend(self.backend.manual_target_q)
                elif ctrl_grp.value == "前推扰动":
                    self.backend.apply_base_push(0.45, 0.0, 0.0)
                elif ctrl_grp.value == "侧推扰动":
                    self.backend.apply_base_push(0.0, 0.40, 0.0)

        # Hidden JS->Python wire for mjswan-style direct mouse drag on robot limbs
        self._pd_drag_wire = gui.add_text("__pd_drag_wire", initial_value="")

        @self._pd_drag_wire.on_update
        def _on_drag_wire(_) -> None:
            self._handle_drag_wire_payload(str(self._pd_drag_wire.value))

        # === 1.5 PD Controller Tuning Workbench (Simulation -> Real Hardware) ===
        with gui.add_folder("达妙电机 · PD 控制 (仿真 → 实机)", expand_by_default=False):
            pd_mode_btns = gui.add_button_group(
                "调试模式",
                options=("仿真 PD 调试", "实机 PD 调试"),
            )

            self._pd_joint_label_to_name: dict[str, str] = {}
            self._pd_joint_name_to_label: dict[str, str] = {}
            pd_joint_opts: list[str] = []
            for j in self._dm_joints:
                lbl = f"{j.id_label} {j.name} ({j.actuator})"
                self._pd_joint_label_to_name[lbl] = j.name
                self._pd_joint_name_to_label[j.name] = lbl
                pd_joint_opts.append(lbl)

            self._pd_joint_dd = gui.add_dropdown(
                "调试关节",
                options=pd_joint_opts,
                initial_value=self._pd_joint_name_to_label[self.backend.pd_tuner.active_joint],
            )
            self._pd_info_md = gui.add_markdown("正在初始化 PD 调试信息…")

            self._pd_kp_sl = gui.add_slider("Kp 刚度", min=0.0, max=60.0, step=0.2, initial_value=20.0)
            self._pd_kd_sl = gui.add_slider("Kd 阻尼", min=0.0, max=4.0, step=0.05, initial_value=1.2)
            self._pd_wave_label_to_key = {"保持目标": "hold", "阶跃响应": "step", "正弦追踪": "sine"}
            self._pd_wave_key_to_label = {v: k for k, v in self._pd_wave_label_to_key.items()}
            self._pd_wave_dd = gui.add_dropdown(
                "测试方式",
                options=["保持目标", "阶跃响应", "正弦追踪"],
                initial_value="保持目标",
            )
            self._pd_target_sl = gui.add_slider("目标位置 (°)", min=-150.0, max=150.0, step=0.5, initial_value=0.0)
            self._pd_amp_sl = gui.add_slider("阶跃/正弦幅值 (°)", min=0.0, max=30.0, step=0.5, initial_value=6.0)
            self._pd_sine_freq_sl = gui.add_slider("正弦频率 (Hz)", min=0.1, max=2.0, step=0.05, initial_value=0.5)
            pd_step_btns = gui.add_button_group(
                "手动阶跃",
                options=("+阶跃", "回目标", "-阶跃"),
            )

            self._pd_upstream_cb = gui.add_checkbox(
                "自动固定串联上游关节",
                initial_value=True,
            )
            self._pd_drag_cb = gui.add_checkbox(
                "鼠标直接拖动肢体施力 (仅仿真)",
                initial_value=self._pd_drag_enabled,
            )
            self._pd_disturb_btns = gui.add_button_group(
                "仿真扰动",
                options=("正向脉冲", "反向脉冲"),
            )

            pd_record_btns = gui.add_button_group(
                "记录与曲线",
                options=("记录测试范围", "展开调试曲线"),
            )
            self._pd_real_confirm_cb = gui.add_checkbox(
                "确认悬空安全、方向与零点无误，允许实机使能",
                initial_value=False,
            )
            self._pd_real_toggle_btn = gui.add_button("使能当前关节 (实机未使能)", color="blue")
            self._pd_rec_data_btn = gui.add_button("开始记录当前测试数据 (CSV)", color="blue")
            self._pd_mark_btn = gui.add_button("记录当前实机 PD 参数 (存为已整定)", color="blue")
            self._pd_batch_lower_btns = gui.add_button_group(
                "一键整组 Step+Sin (下肢)",
                options=("左腿 (5关节)", "右腿 (5关节)"),
            )
            self._pd_batch_upper_btns = gui.add_button_group(
                "一键整组 Step+Sin (上肢/头)",
                options=("左臂 (4关节)", "右臂 (4关节)", "头部 (2关节)"),
            )
            self._pd_batch_stop_btn = gui.add_button("停止自动录测序列 (立即 0xFD 失能)", color="red", visible=False)
            self._pd_pose_limit_cb = gui.add_checkbox(
                "整机姿态限位与干涉保护",
                initial_value=bool(self.twin_cfg.get("pd_tuning", {}).get("pose_limit_protection", False)),
            )
            self.backend.pd_tuner.pose_limit_protection = bool(self._pd_pose_limit_cb.value)
            self._pd_pose_buttons = {
                "urdf_zero": gui.add_button("启动整机归 0 位", color="blue"),
                "biped_stand": gui.add_button("启动整机直立姿态", color="blue"),
                "quad_crawl": gui.add_button("启动整机四足姿态", color="blue"),
            }
            self._pd_status_md = gui.add_markdown("提示：仿真与实机采用完全一致的「选关节 → 阶跃/正弦调 PD → 记录/保存」流程；20/20 调完解锁整机姿态（归0/直立/四足缓慢过渡）。")

            @self._pd_pose_limit_cb.on_update
            def _on_pd_pose_limit_toggle(_) -> None:
                with self.backend._mj_lock:
                    enabled = bool(self._pd_pose_limit_cb.value)
                    self.backend.pd_tuner.pose_limit_protection = enabled
                    msg = (
                        "整机姿态限位与干涉保护已开启"
                        if enabled
                        else "整机姿态限位与干涉保护已关闭（各关节仍按 ≤8°/s 缓慢过渡，保留过温/过流/超速/急停保护）"
                    )
                    self._pd_status_md.content = msg
                    self._refresh_pd_info_md()

            @pd_mode_btns.on_click
            def _on_pd_mode(_) -> None:
                if pd_mode_btns.value == "仿真 PD 调试":
                    self.action_pd_enter_mode(TwinMode.SIM_PD_TUNE)
                elif pd_mode_btns.value == "实机 PD 调试":
                    self.action_pd_enter_mode(TwinMode.REAL_PD_TUNE)

            @self._pd_pose_buttons["urdf_zero"].on_click
            def _on_pd_zero_pose(_) -> None:
                self.action_pd_toggle_pose("urdf_zero")

            @self._pd_pose_buttons["biped_stand"].on_click
            def _on_pd_stand_pose(_) -> None:
                self.action_pd_toggle_pose("biped_stand")

            @self._pd_pose_buttons["quad_crawl"].on_click
            def _on_pd_crawl_pose(_) -> None:
                self.action_pd_toggle_pose("quad_crawl")

            @self._pd_joint_dd.on_update
            def _on_pd_joint(_) -> None:
                if self._syncing_pd_ui:
                    return
                jname = self._pd_joint_label_to_name.get(str(self._pd_joint_dd.value))
                if jname:
                    self.action_pd_select_joint(jname)

            def _on_pd_param_change(_=None) -> None:
                with self.backend._mj_lock:
                    if self._syncing_pd_ui:
                        return
                    self._leave_whole_pose()
                    is_real = self.backend.mode == TwinMode.REAL_PD_TUNE
                    self.backend.pd_tuner.auto_lock_upstream = bool(self._pd_upstream_cb.value)
                    tgt = float(self._pd_target_sl.value)
                    amp = float(self._pd_amp_sl.value)
                    self.backend.pd_tuner.update_active_params(
                        is_real=is_real,
                        kp=float(self._pd_kp_sl.value),
                        kd=float(self._pd_kd_sl.value),
                        center_deg=tgt,
                        step_amp_deg=amp,
                        sine_amp_deg=amp,
                        sine_freq_hz=float(self._pd_sine_freq_sl.value),
                        hold_target_deg=tgt,
                    )
                    if is_real:
                        p_cur = self.backend.pd_tuner.profiles[self.backend.pd_tuner.active_joint]
                        if p_cur.real_tuned:
                            self._pd_mark_btn.label = f"更新实机 PD 参数 (Kp={p_cur.real_kp:.1f} Kd={p_cur.real_kd:.2f})"
                        else:
                            self._pd_mark_btn.label = f"记录当前实机 PD 参数 (Kp={p_cur.real_kp:.1f} Kd={p_cur.real_kd:.2f})"
                    self._refresh_pd_info_md()

            for _h in (
                self._pd_kp_sl,
                self._pd_kd_sl,
                self._pd_target_sl,
                self._pd_amp_sl,
                self._pd_sine_freq_sl,
                self._pd_upstream_cb,
            ):
                _h.on_update(_on_pd_param_change)

            @self._pd_wave_dd.on_update
            def _on_pd_wave(_) -> None:
                with self.backend._mj_lock:
                    if self._syncing_pd_ui:
                        return
                    now_t = (
                        time.monotonic()
                        if self.backend.mode == TwinMode.REAL_PD_TUNE
                        else float(self.backend.mj_data.time)
                    )
                    self._leave_whole_pose()
                    wkey = self._pd_wave_label_to_key.get(str(self._pd_wave_dd.value), "hold")
                    self.backend.pd_tuner.set_waveform(wkey, now_s=now_t)
                    self._sync_pd_ui_from_tuner()

            @pd_step_btns.on_click
            def _on_pd_step_trig(_) -> None:
                with self.backend._mj_lock:
                    self._leave_whole_pose()
                    if pd_step_btns.value == "+阶跃":
                        self.backend.pd_tuner.trigger_manual_step(+1)
                    elif pd_step_btns.value == "-阶跃":
                        self.backend.pd_tuner.trigger_manual_step(-1)
                    else:
                        self.backend.pd_tuner.trigger_manual_step(0)

            @self._pd_drag_cb.on_update
            def _on_pd_drag_cb(_) -> None:
                self._pd_drag_enabled = bool(self._pd_drag_cb.value)
                if not self._pd_drag_enabled:
                    self.backend.clear_drag_force()

            @self._pd_disturb_btns.on_click
            def _on_pd_disturb(_) -> None:
                jname = self.backend.pd_tuner.active_joint
                if self._pd_disturb_btns.value == "正向脉冲":
                    self.backend.apply_joint_pulse(jname, +1.8, duration_s=0.22)
                elif self._pd_disturb_btns.value == "反向脉冲":
                    self.backend.apply_joint_pulse(jname, -1.8, duration_s=0.22)

            @pd_record_btns.on_click
            def _on_pd_record(_) -> None:
                if pd_record_btns.value == "记录测试范围":
                    self.action_pd_record_sim_range()
                elif pd_record_btns.value == "展开调试曲线":
                    self._focus_plot_on_active_pd_joint(open_chart=True)

            @self._pd_real_toggle_btn.on_click
            def _on_pd_real_toggle(_) -> None:
                if self.hw_mirror.pd_active:
                    self.action_pd_disarm_real(reason="操作员点击停止失能")
                else:
                    self.action_pd_arm_real()

            @self._pd_rec_data_btn.on_click
            def _on_pd_rec_data(_) -> None:
                self.action_pd_toggle_record_data()

            @self._pd_mark_btn.on_click
            def _on_pd_mark(_) -> None:
                self.action_pd_mark_tuned()

            @self._pd_batch_lower_btns.on_click
            def _on_pd_batch_lower(_) -> None:
                gmap = {"左腿 (5关节)": "leg_l", "右腿 (5关节)": "leg_r"}
                gkey = gmap.get(str(self._pd_batch_lower_btns.value))
                if gkey:
                    self.action_pd_start_batch(gkey)

            @self._pd_batch_upper_btns.on_click
            def _on_pd_batch_upper(_) -> None:
                gmap = {"左臂 (4关节)": "arm_l", "右臂 (4关节)": "arm_r", "头部 (2关节)": "head"}
                gkey = gmap.get(str(self._pd_batch_upper_btns.value))
                if gkey:
                    self.action_pd_start_batch(gkey)

            @self._pd_batch_stop_btn.on_click
            def _on_pd_batch_stop(_) -> None:
                self.action_pd_stop_batch(reason="操作员手动停止自动录测")

            self._sync_pd_ui_from_tuner()

        self.servo_panel = ServoPanel(gui, self.backend, self._mode_dd)

        # === 2. Bottom Multi-Curve Parameter Selection ===
        with gui.add_folder("底部实时曲线参数勾选 (多选叠加)", expand_by_default=False):
            cb_plot_show = gui.add_checkbox("显示底部实时曲线面板", initial_value=False)
            cb_p_q = gui.add_checkbox("叠加：角度 q (°)", initial_value=True)
            cb_p_dq = gui.add_checkbox("叠加：速度 dq (rad/s)", initial_value=False)
            cb_p_tau = gui.add_checkbox("叠加：力矩 τ (N·m)", initial_value=False)
            cb_p_temp = gui.add_checkbox("叠加：温度 (°C)", initial_value=False)
            cb_p_imu = gui.add_checkbox("叠加：IMU 姿态 (Roll/Pitch/Yaw °)", initial_value=False)
            cb_p_norm = gui.add_checkbox("多单位归一化叠加 (0~100%)", initial_value=False)
            group_checks = {
                key: gui.add_checkbox(f"勾选组：{label}", initial_value=key == "leg_l")
                for key, label in BODY_PARTS.items()
            }
            gui.add_markdown("在左侧「23 关节实时状态」勾选任意关节，即可叠加曲线。")

            def _push_plot_from_sidebar(_=None) -> None:
                params = []
                if cb_p_q.value:
                    params.append("q")
                if cb_p_dq.value:
                    params.append("dq")
                if cb_p_tau.value:
                    params.append("tau")
                if cb_p_temp.value:
                    params.append("t_mos")
                if cb_p_imu.value:
                    params.append("imu")
                groups = [key for key, cb in group_checks.items() if cb.value]
                push_plot_config(
                    self.server,
                    {
                        "visible": bool(cb_plot_show.value),
                        "params": params,
                        "groups": groups,
                        "normalized": bool(cb_p_norm.value),
                    },
                )

            for _cb in (
                cb_plot_show,
                cb_p_q,
                cb_p_dq,
                cb_p_tau,
                cb_p_temp,
                cb_p_imu,
                cb_p_norm,
                *group_checks.values(),
            ):
                _cb.on_update(_push_plot_from_sidebar)

        # === 2.8 Session-Scoped Multi-Confirm One-Click Motor Zero-Set (0xFE) ===
        with gui.add_folder("达妙电机一键设零 (0xFE · 逐关节偏置零位)", expand_by_default=False):
            self._zero_status_md = gui.add_markdown(
                "**[已锁定]**（重启默认重新锁定）  \n"
                "完成下方 **3 步安全确认** 后，本会话内 20 颗电机均可一键写入内部零点（`0xFD`→`0xFE`），无需重复确认。"
            )
            self._zero_safety_cb = gui.add_checkbox(
                "1. 确认机器人安全悬空、电机无负载，允许写入 0xFE 零点",
                initial_value=False,
            )
            zero_guard_btns = gui.add_button_group(
                "权限解锁",
                options=("2. 第1次确认", "3. 最终解锁", "重新锁定"),
            )
            self._zero_mode_dd = gui.add_dropdown(
                "设零方式",
                options=["直接 0 位设零 (URDF 0°)", "偏置零位设零 (卡住限位)"],
                initial_value="直接 0 位设零 (URDF 0°)",
            )
            gui.add_markdown(
                "直接 0 位：每颗关节偏置锁定为 `0°` 不可改，摆到仿真 0° 位点设零。  \n"
                "偏置零位：每颗关节独立填自己的卡限位角（如 `left_hip_pitch` 填 `-45.0`），设零后自动持久化至映射表与 PACE 标定文件。"
            )
            self._zero_log_md = gui.add_markdown("最近设零记录：暂无")

            # Load per-joint saved offsets from real2twin_mapping.yaml (if present)
            self._zero_offset_cache_deg: dict[str, float] = {j.name: 0.0 for j in self._dm_joints}
            self._zero_offset_handles: dict[str, Any] = {}
            self._syncing_zero_ui = False
            try:
                mp = getattr(self.hw_mirror, "mapping_path", None)
                if mp is not None and Path(mp).is_file():
                    mdoc = yaml.safe_load(Path(mp).read_text(encoding="utf-8")) or {}
                    for jn, ent in (mdoc.get("joints") or {}).items():
                        if jn in self._zero_offset_cache_deg and isinstance(ent, dict):
                            self._zero_offset_cache_deg[jn] = float(ent.get("sim_zero_offset_deg", 0.0))
            except Exception:
                pass

            @self._zero_safety_cb.on_update
            def _on_zero_cb(_) -> None:
                if not self._zero_safety_cb.value and self._zero_unlock_step > 0:
                    self.action_zero_lock()

            @zero_guard_btns.on_click
            def _on_zero_guard(_) -> None:
                if zero_guard_btns.value == "2. 第1次确认":
                    self.action_zero_confirm_step1()
                elif zero_guard_btns.value == "3. 最终解锁":
                    self.action_zero_confirm_step2()
                elif zero_guard_btns.value == "重新锁定":
                    self.action_zero_lock()

            # 4 limb groups -> vertical rows: [Zero Button] + [Per-Joint Offset Angle (°)] side-by-side
            zero_limb_groups = [
                ("左腿 ch0 · 设零组", [j for j in self._dm_joints if j.group == "leg_l"]),
                ("右腿 ch1 · 设零组", [j for j in self._dm_joints if j.group == "leg_r"]),
                ("左臂 ch0 · 设零组", [j for j in self._dm_joints if j.group == "arm_l"]),
                ("右臂 · 设零组", [j for j in self._dm_joints if j.group == "arm_r"]),
                ("头部 · 设零组", [j for j in self._dm_joints if j.group == "head"]),
            ]

            def _compact_axis(name: str) -> str:
                return (
                    name.replace("left_", "")
                    .replace("right_", "")
                    .replace("_pitch", "_p")
                    .replace("_roll", "_r")
                    .replace("_yaw", "_y")
                )

            for grp_title, grp_joints in zero_limb_groups:
                with gui.add_folder(grp_title, expand_by_default=True):
                    for j in grp_joints:
                        btn = gui.add_button(f"{j.id_label} {_compact_axis(j.name)} 设零", color="gray")
                        num = gui.add_number(
                            "偏置°",
                            initial_value=0.0,
                            min=-180.0,
                            max=180.0,
                            step=0.5,
                            disabled=True,
                        )
                        self._zero_offset_handles[j.name] = num

                        def _make_single_cb(target_mjcf: str):
                            def _cb(_) -> None:
                                self.action_set_motor_zero(target_mjcf)
                            return _cb

                        def _make_off_cb(jname: str, handle: Any):
                            def _cb(_) -> None:
                                if not self._syncing_zero_ui and ("偏置" in str(self._zero_mode_dd.value)):
                                    self._zero_offset_cache_deg[jname] = float(handle.value)
                            return _cb

                        btn.on_click(_make_single_cb(j.mjcf_name))
                        num.on_update(_make_off_cb(j.name, num))

            @self._zero_mode_dd.on_update
            def _on_zero_mode(_) -> None:
                self.action_set_zero_mode(str(self._zero_mode_dd.value))

            self.action_set_zero_mode(str(self._zero_mode_dd.value))

        # === 3. Hardware CAN & HiPNUC IMU Connection ===
        with gui.add_folder("硬件镜像与 HiPNUC IMU 设置", expand_by_default=False):
            hw_status_md = gui.add_markdown("CAN 状态：待连接（只读/失能安全模式）")
            self._hw_status_md = hw_status_md

            hw_btns = gui.add_button_group("双路 CAN", options=("连接20电机", "断开CAN", "热重载标定"))

            @hw_btns.on_click
            def _on_hw(_) -> None:
                if hw_btns.value == "连接20电机":
                    ok = self.hw_mirror.start()
                    hw_status_md.content = "已连接：双路 USB2CANFD_D（无力矩只读）" if ok else f"连接失败：{self.hw_mirror.get_snapshot()['summary'].error}"
                elif hw_btns.value == "断开CAN":
                    self.hw_mirror.stop()
                    hw_status_md.content = "CAN 已断开"
                elif hw_btns.value == "热重载标定":
                    n = self.hw_mirror.reload_calibration()
                    self.backend.pace_cfg = self.hw_mirror.cfg
                    hw_status_md.content = f"已热重载映射参数表与标定档案（方向已对齐 {n}/23 关节）"
                self._refresh_top_bar_buttons()

            imu_btns = gui.add_button_group("HiPNUC IMU", options=("连接IMU", "断开IMU", "Yaw归零"))

            @imu_btns.on_click
            def _on_imu(_) -> None:
                if imu_btns.value == "连接IMU":
                    ok = self.imu_source.start()
                    hw_status_md.content = "已连接：HiPNUC IMU" if ok else f"IMU 连接失败：{self.imu_source.get_latest().error}"
                elif imu_btns.value == "断开IMU":
                    self.imu_source.stop()
                    hw_status_md.content = "IMU 已断开"
                elif imu_btns.value == "Yaw归零":
                    self.imu_source.zero_yaw()
                    hw_status_md.content = "已将当前 IMU 朝向设为相对 Yaw = 0°"
                self._refresh_top_bar_buttons()

            cb_imu_mirror = gui.add_checkbox("同步映射启用 IMU 姿态", initial_value=self.backend.use_imu_in_mirror)
            cb_imu_air = gui.add_checkbox("悬空 In-Air 跟随 IMU 旋转", initial_value=self.backend.use_imu_in_air)

            @cb_imu_mirror.on_update
            def _(_) -> None:
                self.backend.use_imu_in_mirror = bool(cb_imu_mirror.value)

            @cb_imu_air.on_update
            def _(_) -> None:
                self.backend.use_imu_in_air = bool(cb_imu_air.value)

            m_r, m_p, m_y = self.imu_source.get_mount_rpy_deg()
            sl_mr = gui.add_slider("IMU安装偏置 Roll (°)", min=-180.0, max=180.0, step=1.0, initial_value=m_r)
            sl_mp = gui.add_slider("IMU安装偏置 Pitch (°)", min=-180.0, max=180.0, step=1.0, initial_value=m_p)
            sl_my = gui.add_slider("IMU安装偏置 Yaw (°)", min=-180.0, max=180.0, step=1.0, initial_value=m_y)

            def _update_mount(_) -> None:
                self.imu_source.set_mount_rpy_deg(float(sl_mr.value), float(sl_mp.value), float(sl_my.value))

            sl_mr.on_update(_update_mount)
            sl_mp.on_update(_update_mount)
            sl_my.on_update(_update_mount)

        # === 3. Standard Experiments & Replay ===
        with gui.add_folder("实验预演与轨迹回放", expand_by_default=False):
            exp_dd = gui.add_dropdown(
                "预演实验插件",
                options=[
                    "hold_pose (保持手动/预设)",
                    "L2_single_sine (单关节正弦预演)",
                    "L4_legs_10_chirp (双腿10关节Chirp)",
                    "L4_arms_head_10_chirp (上半身10关节Chirp)",
                    "L5_all_23_chirp (全机23关节无干涉Chirp)",
                ],
                initial_value="hold_pose (保持手动/预设)",
            )
            single_j_dd = gui.add_dropdown(
                "L2 单关节选择",
                options=[j.name for j in self.backend.pace_cfg.joints],
                initial_value="left_knee",
            )
            amp_sl = gui.add_slider("激励幅值缩放", min=0.2, max=1.0, step=0.05, initial_value=0.7)
            cb_clamp = gui.add_checkbox("强制 STL 安全软限位钳位", initial_value=True)
            btn_run_exp = gui.add_button("▶ 启动所选预演实验", color="blue")

            @cb_clamp.on_update
            def _(_) -> None:
                self.backend.enforce_safe_clamp = bool(cb_clamp.value)

            @btn_run_exp.on_click
            def _(_) -> None:
                val = exp_dd.value
                scale = float(amp_sl.value)
                if val.startswith("hold_pose"):
                    self.backend.set_experiment(HoldPoseExperiment(self.backend.manual_target_q))
                elif val.startswith("L2_single_sine"):
                    self.backend.set_experiment(
                        SingleJointSineExperiment(
                            self.backend.pace_cfg, single_j_dd.value, amp_deg=15.0 * scale, freq_hz=0.6
                        )
                    )
                elif val.startswith("L4_legs_10"):
                    self.backend.set_experiment(
                        SafeChirpPreviewExperiment(self.backend.pace_cfg, group="legs_10", amp_scale=scale)
                    )
                elif val.startswith("L4_arms_head_10"):
                    self.backend.set_experiment(
                        SafeChirpPreviewExperiment(self.backend.pace_cfg, group="arms_head_10", amp_scale=scale)
                    )
                elif val.startswith("L5_all_23"):
                    self.backend.set_experiment(
                        SafeChirpPreviewExperiment(self.backend.pace_cfg, group="all_23", amp_scale=scale)
                    )

            # Replay loader
            replay_opts = self._scan_replays()
            replay_dd = gui.add_dropdown(
                "本地录包 (.npz/.pt)",
                options=replay_opts or ["(暂无本地录包)"],
                initial_value=(replay_opts[0] if replay_opts else "(暂无本地录包)"),
            )
            replay_btns = gui.add_button_group("回放操作", options=("刷新列表", "载入并回放"))
            replay_spd = gui.add_slider("回放倍速", min=0.1, max=2.0, step=0.1, initial_value=1.0)

            @replay_spd.on_update
            def _(_) -> None:
                self.backend.replay_speed = float(replay_spd.value)

            @replay_btns.on_click
            def _(_) -> None:
                if replay_btns.value == "刷新列表":
                    opts = self._scan_replays()
                    replay_dd.options = opts or ["(暂无本地录包)"]
                    if opts:
                        replay_dd.value = opts[0]
                elif replay_btns.value == "载入并回放":
                    p = self._replay_paths.get(replay_dd.value)
                    if p is not None and p.is_file():
                        clip = load_replay_clip(p, self.backend.pace_cfg)
                        self.backend.set_replay_clip(clip)
                        self.backend.set_mode(TwinMode.REPLAY)
                        mode_dd.value = TwinMode.REPLAY.value

        # === 4. Per-Limb 23-DoF Step Jog Control (Read-Only Sliders + ±5° Buttons; Supports Real Mirror Mode) ===
        with gui.add_folder("23 关节交互调试", expand_by_default=False):
            self._mirror_jog_confirm_cb = gui.add_checkbox(
                "确认机器人摆放/吊装位置安全、方向与零点无误，允许镜像模式实机使能",
                initial_value=False,
            )
            self._mirror_jog_arm_btn = gui.add_button(
                "使能全部 20 颗达妙电机 (镜像 ±5° 控制 · 未使能)",
                color="blue",
            )
            self._mirror_jog_status_md = gui.add_markdown(
                "滑块显示当前角度。±5° 按关节步进，头部偏航和尾部实机步进沿用对应关节的单次安全确认。"
            )

            @self._mirror_jog_arm_btn.on_click
            def _on_mirror_jog_arm(_) -> None:
                self.action_mirror_jog_toggle_arm()

            for gkey, label in BODY_PARTS.items():
                jlist = [j for j in self._display_joints if body_part(j) == gkey]
                with gui.add_folder(f"{label} {len(jlist)} DoF", expand_by_default=False):
                    for j in jlist:
                        lo_d, hi_d = j.xml_range_deg if self.backend.use_xml_limits else j.safe_range_deg
                        init_d = round(math.degrees(float(self.backend.manual_target_q[MJCF_TO_IDX[j.mjcf_name]])), 1)
                        sl = gui.add_slider(
                            f"{j.name} (°)",
                            min=round(lo_d, 1),
                            max=round(hi_d, 1),
                            step=0.5,
                            initial_value=max(round(lo_d, 1), min(round(hi_d, 1), init_d)),
                            disabled=True,
                        )
                        self._slider_handles[j.mjcf_name] = sl
                        jog_grp = gui.add_button_group(
                            f"{j.name} 步进",
                            options=("-5°", "+5°"),
                        )
                        self._jog_btn_handles[j.mjcf_name] = jog_grp

                        def _make_jog_cb(mjcf_nm: str, grp_h: Any):
                            def _cb(_) -> None:
                                if grp_h.value == "-5°":
                                    self.action_joint_jog_step(mjcf_nm, -self._mirror_jog_step_deg)
                                elif grp_h.value == "+5°":
                                    self.action_joint_jog_step(mjcf_nm, +self._mirror_jog_step_deg)
                            return _cb

                        jog_grp.on_click(_make_jog_cb(j.mjcf_name, jog_grp))

        # === 5. 3D Overlays, Hanging Rig & mjlab Skybox ===
        with gui.add_folder("3D 悬空工装与视觉叠加层", expand_by_default=False):
            cb_rig = gui.add_checkbox(
                "悬空模式自动显示移位机、吊绳与后支撑杆",
                initial_value=self.show_hanging_rig_auto,
            )
            cb_com = gui.add_checkbox("显示质心 COM 及地面投影", initial_value=self.show_com_overlay)
            cb_axes = gui.add_checkbox("显示机身 base_link 坐标系", initial_value=self.show_base_axes)

            @cb_rig.on_update
            def _(_) -> None:
                self.show_hanging_rig_auto = bool(cb_rig.value)
                self._sync_rig_visibility()

            @cb_com.on_update
            def _(_) -> None:
                self.show_com_overlay = bool(cb_com.value)

            @cb_axes.on_update
            def _(_) -> None:
                self.show_base_axes = bool(cb_axes.value)

        # Official mjlab/sim2sim SkyboxControls (supports pure black + local 360° skies + ground projection)
        ground_planes = {
            handle.name: (float(origin[0]), float(origin[1]), float(origin[2]))
            for handle, origin, rotation, step in self.scene._ground_planes
            if (step > 0).all() and abs(rotation[2, 2]) > 0.999
        }
        sky_root = _resolve_skybox_root()
        self.skybox = SkyboxControls(
            self.server,
            root=sky_root,
            ground_planes=ground_planes,
        )

    def _advance_plot_clock(self) -> tuple[float, bool]:
        """Monotonic plot clock across all 6 modes; freezes only when simulation is paused."""
        now_w = time.monotonic()
        dt_w = max(0.0, min(0.5, now_w - self._plot_last_wall))
        self._plot_last_wall = now_w
        sim_paused = bool(self.backend.paused) and self.backend.mode in (
            TwinMode.IN_AIR,
            TwinMode.ON_GROUND,
            TwinMode.SIM_PD_TUNE,
            TwinMode.REPLAY,
        )
        if not sim_paused:
            self._plot_elapsed_s += dt_w
        return self._plot_elapsed_s, sim_paused

    def _push_hud_now(self, fps: float = 60.0) -> None:
        snap = self.backend.get_latest_snapshot()
        if snap is None:
            return
        drag_on = (snap.mode == TwinMode.SIM_PD_TUNE) and self._pd_drag_enabled
        t_plot, sim_paused = self._advance_plot_clock()
        push_hud_update(
            self.server,
            format_hud_payload(
                snap,
                fps=fps,
                pace_applied=self.backend.pace_dynamics_applied,
                motor_indices=self._display_indices,
                drag_mode=drag_on,
                drag_bodies=self.backend.get_draggable_body_spheres() if drag_on else None,
                plot_time_s=t_plot,
                sim_paused=sim_paused,
            ),
        )

    @property
    def zero_set_unlocked(self) -> bool:
        """True only after multi-step confirmation in this process session (never persisted)."""
        return self._zero_unlock_step >= 2

    def action_zero_confirm_step1(self, *, safety_checked: bool | None = None) -> bool:
        """First confirmation step: requires safety checkbox checked."""
        if safety_checked is not None:
            self._zero_safety_cb.value = bool(safety_checked)
        if not bool(self._zero_safety_cb.value):
            self._zero_unlock_step = 0
            self._zero_status_md.content = (
                "**[未满足条件]** 请先勾选「1. 确认机器人安全悬空、电机无负载」复选框，再点击「2. 第1次确认」。"
            )
            return False
        self._zero_unlock_step = 1
        self._zero_status_md.content = (
            "**[待最终确认 1/2]** 请再次点击 **「3. 最终解锁」**，即可开启本会话 20 电机一键设零权限。"
        )
        return True

    def action_zero_confirm_step2(self) -> bool:
        """Final confirmation step: unlocks one-click zero-setting for the rest of this session."""
        if not bool(self._zero_safety_cb.value) or self._zero_unlock_step < 1:
            self._zero_status_md.content = (
                "**[未完成前置确认]** 请先依次完成「1. 勾选安全确认」→「2. 第1次确认」，再点击「3. 最终解锁」。"
            )
            return False
        self._zero_unlock_step = 2
        self._zero_status_md.content = (
            "**[本会话已解锁]** 点击下方任意电机按钮即可 **一键设零 (`0xFD`→`0xFE`)**，"
            "其余电机无需再确认；程序关闭重启后自动重新锁定。"
        )
        return True

    def action_zero_lock(self) -> None:
        """Manually re-lock motor zero-setting."""
        self._zero_unlock_step = 0
        self._zero_safety_cb.value = False
        self._zero_status_md.content = (
            "**[已重新锁定]** 需再次完成 1→2→3 多重确认后方可一键设零。"
        )

    def action_set_zero_mode(self, mode_label: str) -> None:
        """Toggle between direct 0° zero (all 20 offset boxes locked at 0.0) and per-joint offset zero."""
        if self._zero_mode_dd.value != mode_label:
            self._zero_mode_dd.value = mode_label
        is_offset = "偏置" in str(mode_label)
        self._syncing_zero_ui = True
        try:
            for jname, num_h in self._zero_offset_handles.items():
                if is_offset:
                    num_h.disabled = False
                    num_h.value = round(float(self._zero_offset_cache_deg.get(jname, 0.0)), 2)
                else:
                    num_h.value = 0.0
                    num_h.disabled = True
        finally:
            self._syncing_zero_ui = False

    def action_set_motor_zero(
        self,
        motor_key: str,
        *,
        zero_offset_deg: float | None = None,
        persist_files: bool | None = None,
    ) -> dict[str, Any]:
        """One-click zero-set (0xFE) for a single motor; uses that joint's own offset in offset mode."""
        if not self.zero_set_unlocked:
            step_hint = (
                "请先点击「3. 最终解锁」完成最后一次确认"
                if self._zero_unlock_step == 1
                else "请先依次完成 1.勾选安全确认 → 2.第1次确认 → 3.最终解锁"
            )
            res = {
                "ok": False,
                "blocked": True,
                "motor": motor_key,
                "message": f"[已拦截] 设零权限未解锁：{step_hint}",
            }
            self._zero_log_md.content = res["message"]
            self._quick_status_md.content = res["message"]
            return res

        j_rec = self.hw_mirror._resolve_dm_joint(motor_key)
        if zero_offset_deg is None:
            use_offset = "偏置" in str(self._zero_mode_dd.value)
            if use_offset and j_rec is not None and j_rec.name in self._zero_offset_handles:
                offset_deg = float(self._zero_offset_handles[j_rec.name].value)
            else:
                offset_deg = 0.0
        else:
            offset_deg = float(zero_offset_deg)

        kwargs: dict[str, Any] = {"zero_offset_deg": offset_deg}
        if persist_files is not None:
            kwargs["persist_files"] = bool(persist_files)
        res = self.hw_mirror.set_motor_zero(motor_key, **kwargs)
        if res.get("ok"):
            self.backend.pace_cfg = self.hw_mirror.cfg
            if j_rec is not None:
                self._zero_offset_cache_deg[j_rec.name] = offset_deg
        self._zero_log_md.content = res["message"]
        self._quick_status_md.content = res["message"]
        self._push_hud_now()
        return res

    def _refresh_top_bar_buttons(self) -> None:
        if self.deploy_only:
            self._btn_hw_conn.label = "Deploy · 硬件入口已隔离"
            self._btn_sync_toggle.visible = self._btn_scan_motors.visible = False
            self._btn_clear_alert.visible = self.backend.estop_active
            return
        """Sync pinned top-bar button labels & colors with live CAN/IMU/sync/PD state."""
        hw_sum = self.hw_mirror.get_snapshot()["summary"]
        imu_conn = bool(self.imu_source.get_latest().connected)
        hw_conn = bool(hw_sum.connected)
        servo_conn = self.backend.servos.connected
        total = hw_sum.online_total + sum(f.online for f in self.backend.servos.frames.values())
        any_conn = hw_conn or imu_conn or servo_conn
        in_sync = self.backend.mode == TwinMode.SYNC_MIRROR
        sync_paused = bool(self.backend.sync_paused)
        pd_armed = bool(self.hw_mirror.pd_active)
        last_snap = self.backend.get_latest_snapshot()
        has_alert = bool(
            self.backend.estop_active
            or self.hw_mirror.pd_trip_reason
            or (last_snap is not None and last_snap.safety_tone != "pass")
        )
        rec_on = bool(self.pd_recorder.recording)
        rec_n = self.pd_recorder.sample_count if rec_on else 0
        batch_on = bool(self.pd_batch.active)
        batch_tag = (self.pd_batch.joint_idx, self.pd_batch.current_phase_name) if batch_on else (-1, "")
        sig = (
            hw_conn,
            total,
            servo_conn,
            imu_conn,
            in_sync,
            sync_paused,
            pd_armed,
            has_alert,
            rec_on,
            rec_n // 15,
            batch_on,
            batch_tag,
            self.backend.pd_tuner.pose_name,
            int(self.backend.pd_tuner.pose_progress() * 100),
        )
        self._refresh_pose_buttons()
        if sig == self._last_top_bar_sig:
            return
        self._last_top_bar_sig = sig

        if hasattr(self, "_btn_clear_alert"):
            self._btn_clear_alert.visible = has_alert

        if hasattr(self, "_pd_batch_stop_btn"):
            self._pd_batch_stop_btn.visible = batch_on
            if batch_on:
                cj = self.pd_batch.current_joint or ""
                self._pd_batch_stop_btn.label = (
                    f"停止自动录测 [{self.pd_batch.joint_idx + 1}/{len(self.pd_batch.joints)} {cj}·{self.pd_batch.current_phase_name}]"
                )

        if hasattr(self, "_pd_rec_data_btn"):
            if rec_on:
                self._pd_rec_data_btn.label = f"录制测试数据中 ({rec_n} 帧) · 停止并保存 CSV"
                self._pd_rec_data_btn.color = "orange"
            else:
                self._pd_rec_data_btn.label = "开始记录当前测试数据 (CSV)"
                self._pd_rec_data_btn.color = "blue"

        # 1) Connection toggle button: 连接实机 / 断开连接
        if any_conn:
            imu_tag = "IMU" if imu_conn else "无IMU"
            self._btn_hw_conn.label = f"已连实机 ({total}/23 · {imu_tag}) · 断开连接"
            self._btn_hw_conn.color = "green"
        else:
            self._btn_hw_conn.label = "连接整机 (23 关节 + IMU)"
            self._btn_hw_conn.color = "blue"

        # 2) Sync toggle button: 同步状态 / 暂停同步 / 恢复同步
        if in_sync and not sync_paused:
            self._btn_sync_toggle.label = "同步映射中 · 暂停同步"
            self._btn_sync_toggle.color = "teal"
        elif in_sync and sync_paused:
            self._btn_sync_toggle.label = "同步已暂停 · 恢复同步"
            self._btn_sync_toggle.color = "orange"
        else:
            self._btn_sync_toggle.label = "开始同步状态 (未同步)"
            self._btn_sync_toggle.color = "blue" if any_conn else "gray"

        # 3) Motor online scan button
        if hw_conn or servo_conn:
            self._btn_scan_motors.label = f"关节在线检测 ({total}/23 在线)"
        else:
            self._btn_scan_motors.label = "关节在线检测 (未连接)"

        # 4) Real PD enable toggle button
        if hasattr(self, "_pd_real_toggle_btn"):
            if pd_armed:
                self._pd_real_toggle_btn.label = f"实机使能中 ({len(self.hw_mirror.pd_armed_joints)} 颗) · 点击停止失能 (0xFD)"
                self._pd_real_toggle_btn.color = "orange"
            else:
                self._pd_real_toggle_btn.label = "使能当前关节 (实机失能安全态)"
                self._pd_real_toggle_btn.color = "blue"

        # 5) Mirror-mode 20-motor jog enable toggle button
        if self._mirror_jog_active and not (in_sync and pd_armed):
            self._mirror_jog_active = False
            self._mirror_jog_targets_rad.clear()
        if hasattr(self, "_mirror_jog_arm_btn"):
            if self._mirror_jog_active and in_sync and pd_armed:
                self._mirror_jog_arm_btn.label = f"停止并失能全部 {len(self.hw_mirror.pd_armed_joints)} 颗达妙电机 (镜像步进使能中)"
                self._mirror_jog_arm_btn.color = "red"
            elif in_sync:
                self._mirror_jog_arm_btn.label = "使能全部 20 颗达妙电机 (镜像 ±5° 控制 · 未使能)"
                self._mirror_jog_arm_btn.color = "blue"
            else:
                self._mirror_jog_arm_btn.label = "使能全部 20 颗达妙电机 (需先切至实机镜像映射模式)"
                self._mirror_jog_arm_btn.color = "gray"

        if self.backend.pd_tuner.pose_name is not None:
            self._refresh_pd_info_md()

    def action_toggle_hw_connection(self) -> dict[str, Any]:
        """Toggle the whole robot connection."""
        hw_conn = bool(self.hw_mirror.get_snapshot()["summary"].connected)
        imu_conn = bool(self.imu_source.get_latest().connected)
        if hw_conn or imu_conn or self.backend.servos.connected:
            self.action_sync_disconnect()
            return {"connected": False}

        self.backend.clear_estop()
        hw_ok = self.hw_mirror.start()
        imu_ok = self.imu_source.start()
        if not self._mock_hw and not self.backend.servos.connected:
            self.servo_panel.connect()
        rep = self.hw_mirror.scan_all_motors(rounds=2, wait_ms=5.0) if hw_ok else {
            "ok": False,
            "error": self.hw_mirror.get_snapshot()["summary"].error,
            "online_total": 0,
            "expected_total": 20,
            "per_channel": self.hw_mirror.get_snapshot()["summary"].per_channel,
            "motors": [],
        }
        total = rep["online_total"] + sum(f.online for f in self.backend.servos.frames.values())
        joint_tag = f"关节 {total}/23 在线"
        imu_tag = "IMU 已连" if imu_ok else "IMU 未连"
        msg = f"实机连接完成 · {joint_tag} · {imu_tag}（点击「开始同步状态」即可实时镜像）"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._refresh_top_bar_buttons()
        self._push_hud_now()
        return {"connected": bool(hw_ok or imu_ok or self.backend.servos.connected), "hw_ok": hw_ok, "imu_ok": imu_ok, "scan": rep}

    def action_toggle_sync_state(self) -> dict[str, Any]:
        """Stateful top-bar button: start SYNC_MIRROR <-> pause sync <-> resume sync."""
        if self.backend.mode != TwinMode.SYNC_MIRROR:
            res = self.action_one_click_sync()
            return {"syncing": True, "paused": False, **res}

        if not self.backend.sync_paused:
            self.backend.sync_paused = True
            self.backend.servos.release()
            msg = "已暂停同步映射（CAN 与 IMU 仍保持在线，点击「恢复同步」即可继续）"
        else:
            self.backend.sync_paused = False
            msg = "已恢复 1:1 实时同步映射"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._refresh_top_bar_buttons()
        self._push_hud_now()
        return {"syncing": not self.backend.sync_paused, "paused": self.backend.sync_paused}

    def action_scan_motors(self) -> dict[str, Any]:
        """Combine a read-only CAN scan with the latest serial feedback."""
        rep = self.hw_mirror.scan_all_motors(rounds=3, wait_ms=6.0)
        online = {m["name"] for m in rep.get("motors", []) if m.get("online")}
        online.update(JOINTS[sid]["name"] for sid, f in self.backend.servos.frames.items() if f.online)
        counts = []
        for key, label in BODY_PARTS.items():
            names = [j.name for j in self._display_joints if body_part(j) == key]
            counts.append(f"{label} {sum(n in online for n in names)}/{len(names)}")
        msg = f"关节在线 **{len(online)}/23**  \n" + " · ".join(counts)
        if rep.get("error"):
            msg += f"  \n{rep['error']}"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._refresh_top_bar_buttons()
        self._push_hud_now()
        return rep

    def action_one_click_sync(self) -> dict[str, Any]:
        """Connect the robot and switch to SYNC_MIRROR."""
        self.backend.clear_estop()
        self.backend.sync_paused = False
        hw_ok = self.hw_mirror.start()
        imu_ok = self.imu_source.start()
        if not self._mock_hw and not self.backend.servos.connected:
            self.servo_panel.connect()
        rep = self.hw_mirror.scan_all_motors(rounds=2, wait_ms=5.0) if hw_ok else {
            "ok": False,
            "error": self.hw_mirror.get_snapshot()["summary"].error,
            "online_total": 0,
            "expected_total": 20,
            "per_channel": self.hw_mirror.get_snapshot()["summary"].per_channel,
            "motors": [],
        }
        self.backend.set_mode(TwinMode.SYNC_MIRROR)
        self._mode_dd.value = TwinMode.SYNC_MIRROR.value
        self._sync_rig_visibility()
        imu_tag = "IMU 已连" if imu_ok else f"IMU 未连({self.imu_source.get_latest().error or '离线'})"
        total = rep["online_total"] + sum(f.online for f in self.backend.servos.frames.values())
        joint_tag = f"关节 {total}/23 在线"
        msg = f"已进入同步映射模式 · {joint_tag} · {imu_tag}"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._refresh_top_bar_buttons()
        self._push_hud_now()
        return {"hw_ok": hw_ok, "imu_ok": imu_ok, "scan": rep}

    def action_sync_disconnect(self) -> None:
        """Disconnect all devices and return to IN_AIR."""
        self._mirror_jog_active = False
        self._mirror_jog_targets_rad.clear()
        self.backend.sync_paused = False
        self.hw_mirror.stop()
        self.imu_source.stop()
        self.servo_panel.disconnect()
        self.backend.set_mode(TwinMode.IN_AIR)
        self._mode_dd.value = TwinMode.IN_AIR.value
        self._sync_rig_visibility()
        msg = "已断开整机关节与 IMU 连接，安全切回悬空固定 (In-Air) 模式"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._refresh_top_bar_buttons()
        self._push_hud_now()

    def _handle_drag_wire_payload(self, raw: str) -> None:
        """Decode mjswan-style direct mouse-drag or HUD alert-clear wire payload from liquid_glass.js."""
        s = (raw or "").strip()
        if not s:
            return
        parts = s.split(",")
        cmd = parts[0]
        if cmd == "CLEAR_ALERT":
            self.action_clear_alerts()
            return
        if cmd == "0" or self.backend.mode != TwinMode.SIM_PD_TUNE or not self._pd_drag_enabled:
            self.backend.clear_drag_force()
            return
        if cmd in ("1", "2") and len(parts) >= 9:
            try:
                bid = int(parts[2])
                hit = np.array([float(parts[3]), float(parts[4]), float(parts[5])], dtype=np.float64)
                tgt = np.array([float(parts[6]), float(parts[7]), float(parts[8])], dtype=np.float64)
            except ValueError:
                return
            self.backend.set_direct_drag_force(
                hit,
                tgt,
                stiffness=self._pd_drag_stiffness,
                new_grab=(cmd == "2"),
                body_id=bid,
            )

    def _focus_plot_on_active_pd_joint(self, *, open_chart: bool = True) -> list[int]:
        """Show ONLY the currently tuned joint's curve (unless the user manually adds others on the left)."""
        tuner = self.backend.pd_tuner
        dm_name_to_plot_idx = {j.name: i for i, j in enumerate(self._display_joints)}
        idx = dm_name_to_plot_idx.get(tuner.active_joint)
        idxs = [idx] if idx is not None else []
        push_plot_config(
            self.server,
            {
                "visible": open_chart,
                "params": ["q"],
                "motor_indices": idxs,
            },
        )
        return idxs

    def _refresh_pd_info_md(self) -> None:
        tuner = self.backend.pd_tuner
        jname = tuner.active_joint
        p = tuner.profiles[jname]
        lo_d, hi_d = tuner.safe_bounds_deg(jname)
        if tuner.pose_name is not None:
            lo_d, hi_d = map(math.degrees, pose_command_bounds_rad(tuner.pace_cfg, jname, use_xml_limits=tuner.use_xml_limits))
        lim = tuner.limits_for(jname)
        is_real = self.backend.mode == TwinMode.REAL_PD_TUNE
        up = tuner.get_upstream_joints(jname) if tuner.auto_lock_upstream else []
        up_str = " → ".join(up) if up else "无"
        armed_str = (
            f"使能中 ({len(self.hw_mirror.pd_armed_joints)} 颗)"
            if self.hw_mirror.pd_active
            else "失能安全态"
        )
        kp_cap = lim["kp_max_real"] if is_real else lim["kp_max_sim"]
        kd_cap = lim["kd_max_real"] if is_real else lim["kd_max_sim"]
        preset_ok = tuner.all_real_tuned if is_real else (tuner.all_sim_recorded or tuner.all_real_tuned)
        for button in self._pd_pose_buttons.values():
            button.visible = preset_ok
        preset_str = "已解锁" if preset_ok else "未解锁 (需20/20)"
        if tuner.pose_name is not None:
            preset_str += f" · {tuner.pose_name} {100*tuner.pose_progress():.0f}%（完成后全机保持）"
        lim_mode_str = "真实机械限位(XML)" if tuner.use_xml_limits else "安全防干涉范围"
        self._pd_info_md.content = (
            f"**{jname}** (`{p.actuator}`) · {lim_mode_str} `[{lo_d:+.1f}°, {hi_d:+.1f}°]` · 上限 `Kp≤{kp_cap:.0f}, Kd≤{kd_cap:.1f}`  \n"
            f"进度: 仿真已录 **{tuner.sim_recorded_count}/20** · 实机已调 **{tuner.real_tuned_count}/20** · 整机姿态: **{preset_str}**  \n"
            f"上游保持: `{up_str}` · 干涉(仅查使能关节): **{self.backend.last_interference_msg}** · 实机: **{armed_str}**"
        )

    def _sync_pd_ui_from_tuner(self) -> None:
        tuner = self.backend.pd_tuner
        jname = tuner.active_joint
        p = tuner.profiles[jname]
        is_real = self.backend.mode == TwinMode.REAL_PD_TUNE
        is_sim = self.backend.mode == TwinMode.SIM_PD_TUNE
        lo_d, hi_d = tuner.safe_bounds_deg(jname)
        max_amp = tuner.max_safe_amp_deg(jname, p.center_deg)
        active_amp = p.sine_amp_deg if tuner.waveform == "sine" else p.step_amplitude(is_real=is_real)
        self._syncing_pd_ui = True
        try:
            self._pd_joint_dd.value = self._pd_joint_name_to_label[jname]
            self._pd_kp_sl.value = p.real_kp if is_real else p.sim_kp
            self._pd_kd_sl.value = p.real_kd if is_real else p.sim_kd
            self._pd_wave_dd.value = self._pd_wave_key_to_label.get(tuner.waveform, "保持目标")
            self._pd_target_sl.value = max(lo_d, min(hi_d, p.center_deg))
            self._pd_amp_sl.value = min(active_amp, max_amp)
            self._pd_sine_freq_sl.value = p.sine_freq_hz
            self._pd_upstream_cb.value = tuner.auto_lock_upstream
            self._pd_xml_limits_cb.value = tuner.use_xml_limits
            # Keep Sim and Real workflows 1:1 identical while showing only mode-relevant safety/drag extras
            self._pd_drag_cb.visible = is_sim or (not is_real)
            self._pd_disturb_btns.visible = is_sim or (not is_real)
            self._pd_real_confirm_cb.visible = is_real
            self._pd_real_toggle_btn.visible = is_real
            self._pd_mark_btn.visible = is_real
            if p.real_tuned:
                self._pd_mark_btn.label = f"已记录实机 PD (Kp={p.real_kp:.1f} Kd={p.real_kd:.2f}) · 重新覆盖保存"
                self._pd_mark_btn.color = "green"
            else:
                self._pd_mark_btn.label = f"记录当前实机 PD 参数 (Kp={p.real_kp:.1f} Kd={p.real_kd:.2f})"
                self._pd_mark_btn.color = "blue"
        finally:
            self._syncing_pd_ui = False
        self._refresh_pd_info_md()
        self._refresh_top_bar_buttons()

    def action_pd_enter_mode(self, target_mode: TwinMode) -> None:
        """Switch into SIM_PD_TUNE or REAL_PD_TUNE cleanly (disarms real motors & resets waveform to hold)."""
        with self.backend._mj_lock:
            if target_mode not in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE):
                return
            if self.hw_mirror.pd_active:
                self.hw_mirror.disarm_pd_control(reason="进入 PD 调试模式前停止当前输出")
            self.backend.clear_estop()
            self.backend.sync_paused = False
            if target_mode == TwinMode.REAL_PD_TUNE and not self.hw_mirror.get_snapshot()["summary"].connected:
                self.hw_mirror.start()
            self.backend.set_mode(target_mode)
            now_t = (
                time.monotonic()
                if target_mode == TwinMode.REAL_PD_TUNE
                else float(self.backend.mj_data.time)
            )
            self.backend.pd_tuner.set_waveform("hold", now_s=now_t)
            self._mode_dd.value = target_mode.value
            self._sync_rig_visibility()
            self._sync_pd_ui_from_tuner()
            self._focus_plot_on_active_pd_joint(open_chart=True)
            mode_zh = (
                "仿真 PD 调试模式（单关节专属色曲线，支持鼠标直拖肢体施力，与实机调试流程 1:1 一致）"
                if target_mode == TwinMode.SIM_PD_TUNE
                else "实机 PD 调试模式（已复载仿真验证幅值，默认失能，请勾选确认后点使能）"
            )
            self._pd_status_md.content = f"已进入：{mode_zh}"
            self._quick_status_md.content = self._pd_status_md.content
            self._refresh_top_bar_buttons()
            self._push_hud_now()

    def action_pd_select_joint(self, jname: str) -> None:
        """Select active joint for PD tuning (if real PD is armed, disarms first for safety)."""
        with self.backend._mj_lock:
            if self.hw_mirror.pd_active:
                self.hw_mirror.disarm_pd_control(reason="切换调试关节自动失能")
            now_t = (
                time.monotonic()
                if self.backend.mode == TwinMode.REAL_PD_TUNE
                else float(self.backend.mj_data.time)
            )
            self.backend.pd_tuner.set_active_joint(jname, now_s=now_t)
            self._sync_pd_ui_from_tuner()
            self._focus_plot_on_active_pd_joint(open_chart=(self.backend.mode in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE)))

    def _leave_whole_pose(self) -> None:
        """Stop whole-body output before switching back to per-joint controls."""
        with self.backend._mj_lock:
            if self.backend.pd_tuner.pose_name is not None:
                if self.hw_mirror.pd_active:
                    self.hw_mirror.disarm_pd_control(reason="离开整机姿态，回到单关节调试")
                self.backend.pd_tuner.cancel_pose()

    def _refresh_pose_buttons(self) -> None:
        names = {
            "urdf_zero": "整机归 0 位",
            "biped_stand": "整机直立姿态",
            "quad_crawl": "整机四足姿态",
        }
        tuner = self.backend.pd_tuner
        is_real = self.backend.mode == TwinMode.REAL_PD_TUNE
        active = tuner.pose_name if (not is_real or self.hw_mirror.pd_active) else None
        for key, button in self._pd_pose_buttons.items():
            if key == active:
                button.label = f"停止并失能 · {names[key]}" if is_real else f"停止姿态 · {names[key]}"
                button.color = "red"
            elif active is not None:
                button.label = f"切换至{names[key]}（保持使能）" if is_real else f"切换至{names[key]}"
                button.color = "teal"
            else:
                button.label = f"启动{names[key]}"
                button.color = "blue"

    def action_pd_toggle_pose(self, preset_name: str) -> tuple[bool, str]:
        """Active button explicitly stops; the other button requests a continuous pose switch."""
        with self.backend._mj_lock:
            if self.backend.pd_tuner.pose_name == preset_name:
                if self.backend.mode == TwinMode.REAL_PD_TUNE:
                    msg = self.action_pd_disarm_real(reason="操作员再次点击当前姿态：停止并失能")
                else:
                    self.backend.pd_tuner.cancel_pose()
                    self.backend.paused = True
                    msg = "已停止整机姿态"
                    self._pd_status_md.content = msg
                    self._quick_status_md.content = msg
                    self._refresh_pd_info_md()
                    self._refresh_top_bar_buttons()
                return True, msg
            return self.action_pd_apply_preset(preset_name)

    def action_pd_apply_preset(self, preset_name: str, *, require_all_tuned: bool = True) -> tuple[bool, str]:
        """Preflight the complete path, then slowly move all 20 DM motors from measured angles."""
        def reject(message: str) -> tuple[bool, str]:
            self._pd_status_md.content = message
            self._quick_status_md.content = message
            return False, message

        with self.backend._mj_lock:
            if preset_name not in ("urdf_zero", "biped_stand", "quad_crawl"):
                return reject("[已拦截] 整机慢速姿态仅支持归 0 位、直立姿态与四足姿态")
            is_real = self.backend.mode == TwinMode.REAL_PD_TUNE
            if self.backend.mode not in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE):
                return reject("[已拦截] 请先进入仿真 PD 或实机 PD 调试模式")
            if self.pd_batch.active or self.pd_recorder.recording:
                return reject("[已拦截] 请先停止自动录测和当前录制，再切换整机姿态")
            if self.backend.estop_active or self.backend.paused:
                return reject("[已拦截] 请先解除急停/暂停，再启动整机慢速姿态")
            tuner = self.backend.pd_tuner
            if is_real:
                if not bool(self._pd_real_confirm_cb.value):
                    return reject("[已拦截] 请先勾选吊装安全与实机使能确认")
                snap = self.hw_mirror.get_snapshot()
                indices = [MJCF_TO_IDX[j.mjcf_name] for j in tuner.dm_joints]
                if not snap["summary"].connected or not np.all(snap["joint_online"][indices]):
                    return reject("[已拦截] 整机姿态需要全部 20 颗达妙电机在线")
                q_start = self.backend.mj_data.qpos[self.backend._qpos_adrs].copy()
                q_start[indices] = snap["joint_pos"][indices]
                now = time.monotonic()
            else:
                q_start = self.backend.mj_data.qpos[self.backend._qpos_adrs].copy()
                now = float(self.backend.mj_data.time)
            expected = {j.name for j in tuner.dm_joints}
            old_commands = self.hw_mirror.get_pd_commands() if is_real else {}
            continuing = is_real and set(old_commands) == expected
            if is_real and tuner.pose_name is not None and not continuing:
                return reject("[已拦截] 原整机使能状态已变化，切换取消；请先处理失能或保护状态")
            if continuing:
                # Keep the current command, including its gravity-supporting PD error, continuous.
                for command in old_commands.values():
                    q_start[command.idx] = command.q_des_rad
            elif not is_real and tuner.pose_name is not None:
                old_plan = tuner.build_control_plan(now, is_real=False, advance_pose=False)
                for command in old_plan.values():
                    q_start[command.idx] = command.q_des_rad
            prepared = copy.copy(tuner)
            prepared.pose_limit_protection = bool(self._pd_pose_limit_cb.value)
            settle_s = 1.5 if is_real and not continuing else 0.0
            if continuing and tuner.pose_name is not None:
                settle_s = max(0.0, tuner._pose_settle_s - tuner._pose_elapsed_s)
            settings = self.twin_cfg.get("pd_tuning", {})
            ok, msg = prepared.apply_pose_preset(
                preset_name, self.backend.presets[preset_name][0],
                current_q_rad=q_start, now_s=now, is_real=is_real,
                require_all_tuned=require_all_tuned,
                min_duration_s=float(settings.get("pose_min_duration_s", 6.0)),
                max_speed_deg_s=float(settings.get("pose_max_speed_deg_s", 8.0)),
                settle_s=settle_s,
            )
            if not ok:
                return reject(msg)
            if prepared.pose_limit_protection:
                active = {j.mjcf_name for j in tuner.dm_joints}
                max_delta = float(np.max(np.abs(np.degrees(prepared.pose_goal_q - q_start))))
                for fraction in np.linspace(0.0, 1.0, max(2, int(math.ceil(max_delta)) + 1)):
                    safe, _, reason = self.backend.check_pose_interference(
                        prepared.pose_path_point(float(fraction)), active_mjcf_names=active,
                        use_xml_limits=bool(tuner.use_xml_limits), whole_pose=True,
                    )
                    if not safe:
                        return reject(f"[干涉拦截] 整机过渡路径不安全：{reason}；保持原控制状态")
            if is_real:
                plan = prepared.build_control_plan(now, is_real=True)
                if continuing:
                    if not self.hw_mirror.update_pd_targets(plan, require_same_joints=True):
                        return reject("[已拦截] 硬件使能状态发生变化，本次姿态切换已取消")
                    msg += "；保持全部 20 颗达妙使能，连续切换姿态"
                else:
                    armed, reason = self.hw_mirror.arm_pd_control(plan, ramp_s=1.5)
                    if not armed:
                        return reject(reason)
                    msg += "；已使能 20 颗达妙，先柔和接入 1.5s，随后缓慢过渡"
                prepared._pose_last_s = time.monotonic()
                prepared._pose_elapsed_s = 0.0
            tuner.adopt_pose(prepared)
            self.backend.paused = False
            self._sync_pd_ui_from_tuner()
            self._refresh_top_bar_buttons()
            self._pd_status_md.content = msg
            self._quick_status_md.content = msg
            return True, msg

    def action_pd_record_sim_range(self) -> dict[str, Any]:
        """Record simulation-verified test range (center, step/sine amp & freq) to pd_tuning_profile.yaml."""
        p = self.backend.pd_tuner.record_sim_range()
        self._refresh_pd_info_md()
        msg = (
            f"已记录 `{p.name}` 仿真测试范围并写入 `digital_twin/configs/pd_tuning_profile.yaml`："
            f"中心 `{p.center_deg:+.1f}°` · 阶跃 `±{p.step_amplitude(is_real=False):.1f}°` · 正弦 `±{p.sine_amp_deg:.1f}° @ {p.sine_freq_hz:.2f}Hz`"
        )
        self._pd_status_md.content = msg
        self._quick_status_md.content = msg
        return {"ok": True, "profile": p}

    def action_pd_arm_real(self, *, safety_confirmed: bool | None = None) -> tuple[bool, str]:
        """Safely enable ONLY active + locked upstream/tuned motors in REAL_PD_TUNE."""
        if safety_confirmed is not None:
            self._pd_real_confirm_cb.value = bool(safety_confirmed)
        if not bool(self._pd_real_confirm_cb.value):
            msg = "[已拦截] 请先勾选「确认吊机悬空安全、方向与零点已对齐、允许实机小幅使能」"
            self._pd_status_md.content = msg
            return False, msg
        if self.backend.mode != TwinMode.REAL_PD_TUNE:
            self.backend.set_mode(TwinMode.REAL_PD_TUNE)
            self._mode_dd.value = TwinMode.REAL_PD_TUNE.value
        self.backend.clear_estop()
        self.backend.paused = False

        plan = self.backend.pd_tuner.build_control_plan(time.monotonic(), is_real=True)
        active_mjcf = {cmd.mjcf_name for cmd in plan.values()}
        use_xml = bool(self.backend.pd_tuner.use_xml_limits)
        with self.backend._mj_lock:
            q_check = self.backend.mj_data.qpos[self.backend._qpos_adrs].copy()
            for cmd in plan.values():
                q_check[cmd.idx] = cmd.q_des_rad
            ok_int, _, msg_int = self.backend.check_pose_interference(
                q_check,
                active_mjcf_names=active_mjcf,
                use_xml_limits=use_xml,
            )
        if not ok_int:
            msg = f"[干涉拦截] 拒绝实机使能：{msg_int}"
            self._pd_status_md.content = msg
            self._quick_status_md.content = msg
            return False, msg

        ok, msg = self.hw_mirror.arm_pd_control(plan, ramp_s=1.5)
        self._pd_status_md.content = msg
        self._quick_status_md.content = msg
        self._refresh_pd_info_md()
        self._refresh_top_bar_buttons()
        if ok:
            self._focus_plot_on_active_pd_joint(open_chart=True)
        return ok, msg

    def action_pd_disarm_real(self, reason: str = "停止实机 PD 调试") -> str:
        """Immediately disarm real PD control and broadcast 3x 0xFD disable to all 20 motors."""
        with self.backend._mj_lock:
            self.backend.pd_tuner.cancel_pose()
            msg = self.hw_mirror.disarm_pd_control(reason=reason)
            self._pd_status_md.content = msg
            self._quick_status_md.content = msg
            self._refresh_pd_info_md()
            self._refresh_top_bar_buttons()
            return msg

    def action_clear_alerts(self) -> str:
        """Clear latched E-STOP & safety warning banners safely (NEVER enables any physical motor)."""
        self.backend.clear_estop()
        self.hw_mirror.clear_trip_reason()
        self.backend.step(dt_wall=0.0, substeps=0)
        msg = "警报已消除（电机仍保持安全失能态，可重新检测或使能）"
        self._quick_status_md.content = msg
        self._pd_status_md.content = msg
        self._refresh_pd_info_md()
        self._refresh_top_bar_buttons()
        self._push_hud_now()
        return msg

    def _record_pd_sample_if_active(self, snap: RobotStateSnapshot) -> None:
        if not self.pd_recorder.recording:
            return
        jname = str(self.pd_recorder.meta.get("joint", self.backend.pd_tuner.active_joint))
        jrec = self.backend.pace_cfg.by_name.get(jname)
        if jrec is None:
            return
        idx = MJCF_TO_IDX[jrec.mjcf_name]
        self.pd_recorder.append(
            q_des_deg=math.degrees(float(snap.joint_target[idx])),
            q_meas_deg=math.degrees(float(snap.joint_pos[idx])),
            dq_rad_s=float(snap.joint_vel[idx]),
            tau_nm=float(snap.joint_tau[idx]),
            t_mos_c=float(snap.joint_temp_mos[idx]),
            t_rotor_c=float(snap.joint_temp_rotor[idx]),
            err_code=int(snap.joint_err[idx]),
        )

    def action_pd_toggle_record_data(self) -> dict[str, Any]:
        """Toggle high-rate CSV+JSON response recording for active PD joint."""
        if self.pd_recorder.recording:
            res = self.pd_recorder.stop_and_save()
            self._pd_status_md.content = res["message"]
            self._quick_status_md.content = res["message"]
            self._refresh_top_bar_buttons()
            return res

        tuner = self.backend.pd_tuner
        jname = tuner.active_joint
        p = tuner.profiles[jname]
        is_real = self.backend.mode == TwinMode.REAL_PD_TUNE
        meta = {
            "joint": jname,
            "mjcf_name": p.mjcf_name,
            "actuator": p.actuator,
            "mode": self.backend.mode.value,
            "kp": p.real_kp if is_real else p.sim_kp,
            "kd": p.real_kd if is_real else p.sim_kd,
            "waveform": tuner.waveform,
            "center_deg": p.center_deg,
            "step_amp_deg": p.step_amplitude(is_real=is_real),
            "sine_amp_deg": p.sine_amp_deg,
            "sine_freq_hz": p.sine_freq_hz,
            "use_xml_limits": bool(tuner.use_xml_limits),
            "upstream_joints": tuner.get_upstream_joints(jname) if tuner.auto_lock_upstream else [],
        }
        self.pd_recorder.start(meta)
        msg = f"开始录制 `{jname}` 测试响应数据（Kp={meta['kp']:.2f}, Kd={meta['kd']:.2f}），完成后再次点击保存 CSV"
        self._pd_status_md.content = msg
        self._quick_status_md.content = msg
        self._refresh_top_bar_buttons()
        return {"ok": True, "recording": True, "meta": meta, "message": msg}

    def _start_batch_joint(self, now_wall: float) -> tuple[bool, str]:
        """Configure active joint, arm (if real), and begin phase 0 (smooth ramp) for current batch joint."""
        jname = self.pd_batch.current_joint
        if jname is None:
            return False, "批次关节索引越界"
        self.action_pd_select_joint(jname)
        is_real = self.pd_batch.is_real
        now_ctrl = time.monotonic() if is_real else float(self.backend.mj_data.time)
        self.backend.pd_tuner.set_waveform("hold", now_s=now_ctrl)
        self.backend.pd_tuner.trigger_manual_step(0)

        if is_real:
            ok_arm, msg_arm = self.action_pd_arm_real(safety_confirmed=True)
            if not ok_arm:
                return False, f"使能 `{jname}` 失败: {msg_arm}"

        self.pd_batch.phase_idx = 0
        self.pd_batch.phase_started_s = float(now_wall)
        self._apply_batch_phase(now_wall)
        return True, "ok"

    def _apply_batch_phase(self, now_wall: float) -> None:
        pname, _, waveform, step_sign, record_on = self.pd_batch.phases[self.pd_batch.phase_idx]
        is_real = self.pd_batch.is_real
        now_ctrl = time.monotonic() if is_real else float(self.backend.mj_data.time)
        self.backend.pd_tuner.set_waveform(waveform, now_s=now_ctrl)
        self.backend.pd_tuner.trigger_manual_step(step_sign)

        if record_on and not self.pd_recorder.recording:
            tuner = self.backend.pd_tuner
            jname = tuner.active_joint
            p = tuner.profiles[jname]
            self.pd_recorder.start(
                {
                    "joint": jname,
                    "mjcf_name": p.mjcf_name,
                    "actuator": p.actuator,
                    "mode": self.backend.mode.value,
                    "batch_group": self.pd_batch.group_key,
                    "kp": p.real_kp if is_real else p.sim_kp,
                    "kd": p.real_kd if is_real else p.sim_kd,
                    "waveform": "step+sine",
                    "center_deg": p.center_deg,
                    "step_amp_deg": p.step_amplitude(is_real=is_real),
                    "sine_amp_deg": p.sine_amp_deg,
                    "sine_freq_hz": p.sine_freq_hz,
                    "use_xml_limits": bool(tuner.use_xml_limits),
                    "upstream_joints": tuner.get_upstream_joints(jname) if tuner.auto_lock_upstream else [],
                }
            )
        cj = self.pd_batch.current_joint or ""
        msg = (
            f"自动录测 **{self.pd_batch.group_label}** · "
            f"[{self.pd_batch.joint_idx + 1}/{len(self.pd_batch.joints)}] `{cj}` · 阶段 `{pname}`"
        )
        self._pd_status_md.content = msg
        self._quick_status_md.content = msg
        self._sync_pd_ui_from_tuner()

    def action_pd_start_batch(
        self,
        group_key: str,
        *,
        safety_confirmed: bool | None = None,
        now_wall: float | None = None,
    ) -> dict[str, Any]:
        """One-click sequential Step + Sine automated test suite for a whole limb/head group."""
        with self.backend._mj_lock:
            if self.pd_batch.active:
                self.action_pd_stop_batch(reason="启动新自动序列前先中止旧序列")

            if self.backend.mode not in (TwinMode.SIM_PD_TUNE, TwinMode.REAL_PD_TUNE):
                msg = "[已拦截] 请先点击上方「仿真 PD 调试」或「实机 PD 调试」进入调试模式，再启动一键整组自动录测"
                self._pd_status_md.content = msg
                self._quick_status_md.content = msg
                return {"ok": False, "message": msg}

            is_real = self.backend.mode == TwinMode.REAL_PD_TUNE
            if is_real:
                if safety_confirmed is not None:
                    self._pd_real_confirm_cb.value = bool(safety_confirmed)
                if not bool(self._pd_real_confirm_cb.value):
                    msg = "[已拦截] 实机整组自动录测前，请先勾选「确认悬空安全、方向与零点无误，允许实机使能」"
                    self._pd_status_md.content = msg
                    self._quick_status_md.content = msg
                    return {"ok": False, "message": msg}

            t_now = float(time.monotonic() if now_wall is None else now_wall)
            run_dir = self.pd_batch.start(group_key, is_real=is_real, now_s=t_now)
            self._pd_recorder_orig_dir = self.pd_recorder.out_dir
            self.pd_recorder.out_dir = run_dir

            ok_j, msg_j = self._start_batch_joint(t_now)
            if not ok_j:
                fin = self.action_pd_stop_batch(reason=msg_j)
                return {"ok": False, "message": msg_j, **fin}

            self._refresh_top_bar_buttons()
            return {"ok": True, "run_dir": str(run_dir), "group": group_key, "joints": list(self.pd_batch.joints)}

    def action_pd_stop_batch(self, reason: str = "手动中止") -> dict[str, Any]:
        """Immediately halt active automated batch, save partial data, and disarm real motors."""
        with self.backend._mj_lock:
            if self.pd_batch.active and not self.pd_batch.stop_event:
                self.pd_batch.stop_event = {
                    "reason": reason,
                    "joint": self.pd_batch.current_joint,
                    "phase": self.pd_batch.current_phase_name,
                    "monotonic_s": time.monotonic(),
                }
            if self.pd_recorder.recording:
                res_p = self.pd_recorder.stop_and_save()
                if res_p.get("ok") and self.pd_batch.active:
                    res_p["status"] = "partial"
                    self.pd_batch.results.append(res_p)
            if self.hw_mirror.pd_active:
                self.hw_mirror.disarm_pd_control(reason=f"自动录测停止: {reason}")
            self.pd_recorder.out_dir = self._pd_recorder_orig_dir
            out = self.pd_batch.finish(aborted=True, reason=reason) if self.pd_batch.active else {
                "ok": False,
                "aborted": True,
                "reason": reason,
            }
            msg = f"自动录测已中止（{reason}），已完成 {out.get('completed', 0)}/{out.get('total', 0)} 关节，保存于 `{out.get('run_dir', '')}`"
            self._pd_status_md.content = msg
            self._quick_status_md.content = msg
            self._refresh_pd_info_md()
            self._refresh_top_bar_buttons()
            return out

    def _tick_pd_batch(self, now_wall: float) -> None:
        """Deterministic per-frame batch state machine tick (called ONLY on main loop thread)."""
        if not self.pd_batch.active:
            return
        if self.backend.estop_active:
            self.action_pd_stop_batch(reason=self.backend.estop_reason or self.hw_mirror.pd_trip_reason or "急停触发自动中止")
            return
        if self.pd_batch.is_real:
            if self.backend.mode != TwinMode.REAL_PD_TUNE or not self.hw_mirror.pd_active:
                self.action_pd_stop_batch(reason=self.hw_mirror.pd_trip_reason or "实机失能或切换模式")
                return
        elif self.backend.mode != TwinMode.SIM_PD_TUNE:
            self.action_pd_stop_batch(reason="离开仿真 PD 模式")
            return

        if self.pd_batch.phase_idx < 0 or self.pd_batch.phase_idx >= len(self.pd_batch.phases):
            return
        _, dur_s, _, _, _ = self.pd_batch.phases[self.pd_batch.phase_idx]
        if (now_wall - self.pd_batch.phase_started_s) < dur_s:
            return

        # Advance phase
        self.pd_batch.phase_idx += 1
        self.pd_batch.phase_started_s = float(now_wall)
        if self.pd_batch.phase_idx < len(self.pd_batch.phases):
            self._apply_batch_phase(now_wall)
            return

        # Joint finished -> save its CSV+JSON into the batch run_dir
        if self.pd_recorder.recording:
            res = self.pd_recorder.stop_and_save()
            if res.get("ok"):
                res["status"] = "completed"
                self.pd_batch.results.append(res)
        if self.pd_batch.is_real and self.hw_mirror.pd_active:
            self.hw_mirror.disarm_pd_control(reason=f"完成 {self.pd_batch.current_joint} 录测，安全失能换下一关节")

        self.pd_batch.joint_idx += 1
        if self.pd_batch.joint_idx < len(self.pd_batch.joints):
            ok_next, msg_next = self._start_batch_joint(now_wall)
            if not ok_next:
                self.action_pd_stop_batch(reason=msg_next)
            return

        # Entire group completed cleanly!
        self.pd_recorder.out_dir = self._pd_recorder_orig_dir
        fin = self.pd_batch.finish(aborted=False)
        msg = (
            f"整组自动录测{'完成' if fin['ok'] else '存在缺失记录'}：**{fin['group_label']}**（完整 {fin['completed']}/{fin['total']}）  \n"
            f"整组日志与汇总已保存至：`{fin['run_dir']}`"
        )
        self._pd_status_md.content = msg
        self._quick_status_md.content = msg
        self._refresh_pd_info_md()
        self._refresh_top_bar_buttons()

    def action_pd_mark_tuned(self) -> dict[str, Any]:
        """Record & persist current real-tuned Kp/Kd & hold_target_deg to pd_tuning_profile.yaml."""
        p = self.backend.pd_tuner.mark_real_tuned(lock_hold=True)
        self._sync_pd_ui_from_tuner()
        cnt = self.backend.pd_tuner.real_tuned_count
        msg = (
            f"已记录 `{p.name}` 实机 PD 参数至 `digital_twin/configs/pd_tuning_profile.yaml`："
            f"Kp={p.real_kp:.2f}, Kd={p.real_kd:.2f}, 目标角={p.hold_target_deg:+.1f}°（已整定 {cnt}/20，已自动锁定供串联保持）"
        )
        self._pd_status_md.content = msg
        self._quick_status_md.content = msg
        return {"ok": True, "profile": p}

    def _build_mirror_jog_plan(self, targets_rad: dict[str, float]) -> dict[str, JointPDCommand]:
        """Build 20-DM-motor real MIT PD hold plan for SYNC_MIRROR ±5° jog control."""
        tuner = self.backend.pd_tuner
        use_xml = bool(self.backend.use_xml_limits)
        plan: dict[str, JointPDCommand] = {}
        for j in self._dm_joints:
            p = tuner.profiles[j.name]
            kp, kd = tuner.clamp_gains(j.name, p.real_kp, p.real_kd, is_real=True)
            lim = ACTUATOR_PD_LIMITS.get(j.actuator, ACTUATOR_PD_LIMITS["DM4310"])
            plan[j.name] = JointPDCommand(
                name=j.name,
                mjcf_name=j.mjcf_name,
                idx=MJCF_TO_IDX[j.mjcf_name],
                role="mirror_jog",
                q_des_rad=float(targets_rad[j.name]),
                kp=kp,
                kd=kd,
                tau_trip_nm=lim["tau_trip_nm"],
                vel_trip_rad_s=lim["vel_trip_rad_s"],
                use_xml_limits=use_xml,
            )
        return plan

    def action_mirror_jog_toggle_arm(self, *, safety_confirmed: bool | None = None) -> tuple[bool, str]:
        """Toggle 20-DM-motor hardware enable for ±5° step control in SYNC_MIRROR mode."""
        def _reject(msg: str) -> tuple[bool, str]:
            self._mirror_jog_status_md.content = msg
            self._quick_status_md.content = msg
            self._refresh_top_bar_buttons()
            return False, msg

        with self.backend._mj_lock:
            if self.backend.servos.claimed:
                return _reject("请先在德晟舵机面板关闭已接管关节的扭矩")
            if safety_confirmed is not None:
                self._mirror_jog_confirm_cb.value = bool(safety_confirmed)

            if self._mirror_jog_active and self.hw_mirror.pd_active:
                msg = self.hw_mirror.disarm_pd_control(reason="镜像步进控制手动失能")
                self._mirror_jog_active = False
                self._mirror_jog_targets_rad.clear()
                self._mirror_jog_status_md.content = msg
                self._quick_status_md.content = msg
                self._refresh_top_bar_buttons()
                self._push_hud_now()
                return True, msg

            if self.backend.mode != TwinMode.SYNC_MIRROR:
                return _reject("[已拦截] 请先切至「实机镜像映射 (sync_mirror)」模式，再使能全部 20 颗电机进行实机控制")
            if self.backend.estop_active or self.backend.sync_paused:
                return _reject("[已拦截] 请先解除急停并保持同步映射处于运行状态")
            if self.pd_batch.active or self.pd_recorder.recording:
                return _reject("[已拦截] 请先停止当前自动录测/数据录制")
            if not bool(self._mirror_jog_confirm_cb.value):
                return _reject("[已拦截] 请先勾选「确认机器人摆放/吊装位置安全、方向与零点无误，允许镜像模式实机使能」")

            snap = self.hw_mirror.get_snapshot()
            indices = [MJCF_TO_IDX[j.mjcf_name] for j in self._dm_joints]
            if not snap["summary"].connected or not np.all(snap["joint_online"][indices]):
                return _reject("[已拦截] 镜像全机使能需要全部 20 颗达妙电机在线（请先连接实机并确认 20/20 在线）")

            use_xml = bool(self.backend.use_xml_limits)
            lim_label = "XML 真实机械限位" if use_xml else "安全防干涉限位"
            targets_rad: dict[str, float] = {}
            q_check = self.backend.mj_data.qpos[self.backend._qpos_adrs].copy()
            for j in self._dm_joints:
                idx = MJCF_TO_IDX[j.mjcf_name]
                q_now = float(snap["joint_pos"][idx])
                lo_r, hi_r = j.xml_range_rad if use_xml else j.safe_range_rad
                xlo_r, xhi_r = j.xml_range_rad
                if (
                    q_now < lo_r - math.radians(1.0)
                    or q_now > hi_r + math.radians(1.0)
                    or q_now < xlo_r - math.radians(1.0)
                    or q_now > xhi_r + math.radians(1.0)
                ):
                    return _reject(
                        f"[限位拦截] 关节 `{j.name}` 当前角度 `{math.degrees(q_now):+.1f}°` 超出当前全局限位"
                        f"（{lim_label} `[{math.degrees(lo_r):+.1f}°, {math.degrees(hi_r):+.1f}°]`），拒绝使能"
                    )
                q_hold = max(lo_r, min(hi_r, q_now))
                targets_rad[j.name] = q_hold
                q_check[idx] = q_hold

            active_mjcf = {j.mjcf_name for j in self._dm_joints}
            ok_int, _, msg_int = self.backend.check_pose_interference(
                q_check,
                active_mjcf_names=active_mjcf,
                use_xml_limits=use_xml,
            )
            if not ok_int:
                return _reject(f"[干涉拦截] 拒绝实机使能：{msg_int}")

            plan = self._build_mirror_jog_plan(targets_rad)
            ok, msg = self.hw_mirror.arm_pd_control(plan, ramp_s=1.5)
            if not ok:
                return _reject(msg)

            self._mirror_jog_active = True
            self._mirror_jog_targets_rad = targets_rad
            self._sync_sliders_from_backend(q_check)
            full_msg = f"镜像模式已使能全部 20 颗达妙电机（保持当前位置，按 {lim_label} 约束，每次 ±5° 安全步进）"
            self._mirror_jog_status_md.content = full_msg
            self._quick_status_md.content = full_msg
            self._refresh_top_bar_buttons()
            self._push_hud_now()
            return True, full_msg

    def action_joint_jog_step(self, mjcf_name: str, delta_deg: float) -> tuple[bool, str]:
        """Step a single joint by ±5° with strict global-limit & XML-limit rejection (never over-steps)."""
        def _reject(msg: str) -> tuple[bool, str]:
            self._mirror_jog_status_md.content = msg
            self._quick_status_md.content = msg
            return False, msg

        with self.backend._mj_lock:
            j = self.backend.pace_cfg.by_mjcf.get(mjcf_name)
            if j is None:
                return _reject(f"[错误] 未知关节: {mjcf_name}")
            idx = MJCF_TO_IDX[mjcf_name]
            use_xml = bool(self.backend.use_xml_limits)
            lo_deg, hi_deg = j.xml_range_deg if use_xml else j.safe_range_deg
            xlo_deg, xhi_deg = j.xml_range_deg
            lim_label = "XML 真实机械限位" if use_xml else "安全防干涉限位"

            if self.backend.mode == TwinMode.SYNC_MIRROR:
                if not j.is_dm_motor:
                    panel = next(item for item in self.servo_panel.joints if item.sid == j.servo_id)
                    try:
                        msg = panel.step(delta_deg)
                    except (ValueError, OSError) as error:
                        return _reject(f"[舵机] {j.name} · {error}")
                    self._mirror_jog_status_md.content = msg
                    return True, msg
                if not (self._mirror_jog_active and self.hw_mirror.pd_active):
                    self._mirror_jog_active = False
                    self._refresh_top_bar_buttons()
                    return _reject("[未使能] 镜像模式下请先勾选「摆放位置安全确认」并点击「使能全部 20 颗达妙电机」，再使用 -5° / +5° 步进")
                if self.backend.estop_active or self.backend.sync_paused:
                    return _reject("[已拦截] 当前处于急停或同步暂停状态，不允许调整实机目标角度")

                cur_rad = self._mirror_jog_targets_rad.get(j.name)
                if cur_rad is None:
                    cur_rad = float(self.hw_mirror.get_snapshot()["joint_pos"][idx])
                cur_deg = math.degrees(cur_rad)
                new_deg = round(cur_deg + float(delta_deg), 2)
                if (
                    new_deg < lo_deg - 1e-6
                    or new_deg > hi_deg + 1e-6
                    or new_deg < xlo_deg - 1e-6
                    or new_deg > xhi_deg + 1e-6
                ):
                    return _reject(
                        f"[限位拦截] `{j.name}` 目标 `{new_deg:+.1f}°` 超出当前全局限位"
                        f"（{lim_label} `[{lo_deg:+.1f}°, {hi_deg:+.1f}°]`），不允许设置"
                    )

                cand_targets = dict(self._mirror_jog_targets_rad)
                cand_targets[j.name] = math.radians(new_deg)
                q_cand = self.backend.mj_data.qpos[self.backend._qpos_adrs].copy()
                for dmj in self._dm_joints:
                    if dmj.name in cand_targets:
                        q_cand[MJCF_TO_IDX[dmj.mjcf_name]] = cand_targets[dmj.name]
                ok_int, _, msg_int = self.backend.check_pose_interference(
                    q_cand,
                    active_mjcf_names={dmj.mjcf_name for dmj in self._dm_joints},
                    use_xml_limits=use_xml,
                )
                if not ok_int:
                    return _reject(f"[干涉拦截] `{j.name}` 目标 `{new_deg:+.1f}°` 存在干涉风险：{msg_int}，不允许设置")

                plan = self._build_mirror_jog_plan(cand_targets)
                if not self.hw_mirror.update_pd_targets(plan, require_same_joints=True):
                    self._mirror_jog_active = False
                    self._mirror_jog_targets_rad.clear()
                    self._refresh_top_bar_buttons()
                    return _reject("[已拦截] 实机使能状态已变化，本次步进取消")

                self._mirror_jog_targets_rad = cand_targets
                if mjcf_name in self._slider_handles:
                    self._syncing_sliders = True
                    try:
                        self._slider_handles[mjcf_name].value = round(new_deg, 1)
                    finally:
                        self._syncing_sliders = False
                msg = (
                    f"实机步进 `{j.name}`: `{cur_deg:+.1f}°` → **`{new_deg:+.1f}°`** "
                    f"(`{delta_deg:+.0f}°` · {lim_label} `[{lo_deg:+.1f}°, {hi_deg:+.1f}°]`)"
                )
                self._mirror_jog_status_md.content = msg
                self._quick_status_md.content = msg
                return True, msg

            if self.backend.mode in (TwinMode.IN_AIR, TwinMode.ON_GROUND):
                cur_deg = math.degrees(float(self.backend.manual_target_q[idx]))
                new_deg = round(cur_deg + float(delta_deg), 2)
                if (
                    new_deg < lo_deg - 1e-6
                    or new_deg > hi_deg + 1e-6
                    or new_deg < xlo_deg - 1e-6
                    or new_deg > xhi_deg + 1e-6
                ):
                    return _reject(
                        f"[限位拦截] `{j.name}` 目标 `{new_deg:+.1f}°` 超出当前全局限位"
                        f"（{lim_label} `[{lo_deg:+.1f}°, {hi_deg:+.1f}°]`），不允许设置"
                    )
                self.backend.set_manual_joint(mjcf_name, math.radians(new_deg))
                if mjcf_name in self._slider_handles:
                    self._syncing_sliders = True
                    try:
                        self._slider_handles[mjcf_name].value = round(new_deg, 1)
                    finally:
                        self._syncing_sliders = False
                msg = f"仿真步进 `{j.name}`: `{cur_deg:+.1f}°` → **`{new_deg:+.1f}°`** (`{delta_deg:+.0f}°`)"
                self._mirror_jog_status_md.content = msg
                return True, msg

            return _reject("[提示] 当前处于 PD 调试/回放模式，请切换至「实机镜像映射」或「悬空/落地」模式使用 ±5° 步进")

    def _sync_mirror_sliders_if_needed(self, snap: RobotStateSnapshot, now: float) -> None:
        """Keep read-only disabled sliders displaying live feedback/target angles in SYNC_MIRROR (~5 Hz)."""
        if snap.mode != TwinMode.SYNC_MIRROR or (now - self._last_slider_mirror_sync) < 0.2:
            return
        self._last_slider_mirror_sync = now
        self._syncing_sliders = True
        try:
            for j in self.backend.pace_cfg.joints:
                h = self._slider_handles.get(j.mjcf_name)
                if h is None:
                    continue
                if self._mirror_jog_active and j.name in self._mirror_jog_targets_rad:
                    val = round(math.degrees(self._mirror_jog_targets_rad[j.name]), 1)
                else:
                    val = round(math.degrees(float(snap.joint_pos[MJCF_TO_IDX[j.mjcf_name]])), 1)
                lo_h, hi_h = float(h.min), float(h.max)
                val_c = max(lo_h, min(hi_h, val))
                if abs(float(h.value) - val_c) >= 0.2:
                    h.value = val_c
        finally:
            self._syncing_sliders = False

    def action_estop(self, reason: str = "UI 紧急急停按钮") -> str:
        """Button action: broadcast 3x 0xFD disable to all 20 DM motors and halt everything."""
        self._mirror_jog_active = False
        self._mirror_jog_targets_rad.clear()
        if self.pd_batch.active:
            self.action_pd_stop_batch(reason=reason)
        msg = self.backend.trigger_estop(reason=reason)
        self._quick_status_md.content = f"**{msg}**"
        self._hw_status_md.content = f"**{msg}**"
        self._pd_status_md.content = f"**{msg}**"
        if hasattr(self, "_mirror_jog_status_md"):
            self._mirror_jog_status_md.content = f"**{msg}**"
        self._refresh_pd_info_md()
        self._refresh_top_bar_buttons()
        self._push_hud_now()
        return msg

    def _scan_replays(self) -> list[str]:
        files = discover_replay_files([REPO_ROOT / "02-real2sim-pace" / "datasets"])
        self._replay_paths = {}
        labels: list[str] = []
        for p in files[:30]:
            try:
                lbl = str(p.relative_to(REPO_ROOT / "02-real2sim-pace" / "datasets"))
            except ValueError:
                lbl = p.name
            self._replay_paths[lbl] = p
            labels.append(lbl)
        return labels

    def _on_pace_remote_mode_sync(self) -> None:
        """Keep Viser GUI dropdown & rig synchronized when PACE Web connects remotely."""
        try:
            self._mode_dd.value = self.backend.mode.value
            self._sync_rig_visibility()
            if not self.backend.servos.connected and hasattr(self, "servo_panel"):
                self.servo_panel.toggle.label = "连接舵机"
            self._quick_status_md.content = (
                f"桥接端口 `{self.pace_bridge_port}` · 模式 `{self.backend.mode.value}` · 实时 3D 联动"
            )
            self._refresh_top_bar_buttons()
        except Exception:
            pass

    def _sync_rig_visibility(self) -> None:
        want = self.show_hanging_rig_auto and (self.backend.mode not in (TwinMode.ON_GROUND, TwinMode.DEPLOY_REMOTE))
        self.hanging_rig.set_visible(want)
        self.hanging_rig.set_rear_support_visible(self.show_rear_support_rods)

    def _update_overlays(self, snap: RobotStateSnapshot) -> None:
        self._sync_rig_visibility()
        bid = self.backend.mj_model.body("base_link").id
        origin = np.asarray(self.backend.mj_data.xpos[bid], dtype=np.float32)
        rot = np.asarray(self.backend.mj_data.xmat[bid], dtype=np.float32).reshape(3, 3)
        self.hanging_rig.update(origin, rot, scene_offset=self.scene._scene_offset)

        self.scene.clear_debug_all()
        if self.show_com_overlay:
            com = np.asarray(self.backend.mj_data.subtree_com[1], dtype=np.float32)
            proj = np.array([com[0], com[1], 0.004], dtype=np.float32)
            self.scene.add_cylinder(com, proj, 0.003, (0.98, 0.78, 0.16, 0.9))
            self.scene.add_sphere(com, 0.016, (0.16, 0.78, 0.45, 0.95))
            self.scene.add_sphere(proj, 0.014, (0.92, 0.22, 0.32, 0.9))

        if self.show_base_axes:
            axis_len = 0.18
            colors = ((0.95, 0.25, 0.25, 0.95), (0.20, 0.80, 0.35, 0.95), (0.20, 0.50, 0.98, 0.95))
            for k in range(3):
                tip = origin + rot[:, k] * axis_len
                self.scene.add_arrow(origin, tip, colors[k], width=0.008)

        # Draw direct mouse-drag force vector arrow & anchor sphere in SIM_PD_TUNE (no 3-axis gizmo)
        if (self.backend.mode == TwinMode.SIM_PD_TUNE) and self._pd_drag_enabled:
            arrow = self.backend.get_drag_arrow()
            if arrow is not None:
                p0, p1, _ = arrow
                self.scene.add_sphere(p0.astype(np.float32), 0.014, (1.0, 0.45, 0.12, 0.95))
                self.scene.add_arrow(p0.astype(np.float32), p1.astype(np.float32), (1.0, 0.42, 0.12, 0.95), width=0.011)

    def run_forever(self) -> None:
        """Main loop stepping backend, updating Viser 3D scene & pushing Liquid Glass HUD."""
        print("\n[DigitalTwin] Pikachu V038 数字孪生（Apple Liquid Glass Viser）已启动：")
        if self._requested_port and self.port != self._requested_port:
            print(f"   浏览器打开: http://127.0.0.1:{self.port}  (注: 默认端口 {self._requested_port} 已被其他进程占用，Viser 已自动顺延)")
        else:
            print(f"   浏览器打开: http://127.0.0.1:{self.port}")
        print(f"   初始模式  : {self.backend.mode.label_zh} | PACE动力学注入: {'已启用' if self.backend.pace_dynamics_applied else '名义参数'}")
        if self.pace_bridge is not None:
            print(f"   PACE 接口桥: http://{self.pace_bridge.host}:{self.pace_bridge_port} (PACE Web 填 {self.port} 自动发现)")
        print("   按 Ctrl+C 退出。启动不使能电机。\n")

        frame_period = 1.0 / max(self.target_fps, 10.0)
        substeps = max(1, int(round(frame_period / self.backend.dt)))
        fps_t0 = time.monotonic()
        fps_cnt = 0
        meas_fps = self.target_fps

        try:
            while True:
                t_start = time.monotonic()
                with self.backend._mj_lock:
                    snap = self.backend.step(dt_wall=frame_period, substeps=substeps)
                    self._record_pd_sample_if_active(snap)
                    self._tick_pd_batch(time.monotonic())
                    self._update_overlays(snap)
                    self.scene.update_from_mjdata(self.backend.mj_data)

                fps_cnt += 1
                now = time.monotonic()
                if now - fps_t0 >= 0.5:
                    meas_fps = fps_cnt / (now - fps_t0)
                    fps_t0 = now
                    fps_cnt = 0

                if now - self._last_hud_push >= 0.055:  # ~18 Hz smooth left HUD, 23-joint monitor & curves
                    self._last_hud_push = now
                    self._refresh_top_bar_buttons()
                    self.servo_panel.update(now)
                    self._sync_mirror_sliders_if_needed(snap, now)
                    drag_on = (snap.mode == TwinMode.SIM_PD_TUNE) and self._pd_drag_enabled
                    t_plot, sim_paused = self._advance_plot_clock()
                    push_hud_update(
                        self.server,
                        format_hud_payload(
                            snap,
                            fps=meas_fps,
                            pace_applied=self.backend.pace_dynamics_applied,
                            motor_indices=self._display_indices,
                            drag_mode=drag_on,
                            drag_bodies=self.backend.get_draggable_body_spheres() if drag_on else None,
                            plot_time_s=t_plot,
                            sim_paused=sim_paused,
                        ),
                    )

                rem = frame_period - (time.monotonic() - t_start)
                if rem > 0.0005:
                    time.sleep(rem)
        except KeyboardInterrupt:
            print("\n[DigitalTwin] 收到 Ctrl+C，正在安全关闭硬件/IMU 连接与 Viser 服务...")
        finally:
            self.close()

    def close(self) -> None:
        try:
            self.backend.servos.close()
        except OSError as error:
            print(f"舵机断开异常，请检查扭矩状态 {error}")
        try:
            if self.pace_bridge is not None:
                self.pace_bridge.stop()
        except Exception:
            pass
        try:
            self.backend.pace_remote_close()
        except Exception:
            pass
        try:
            if self.pd_batch.active:
                self.action_pd_stop_batch(reason="程序安全退出")
        except Exception:
            pass
        try:
            self.hw_mirror.stop()
        except Exception:
            pass
        try:
            self.imu_source.stop()
        except Exception:
            pass
        try:
            self.server.stop()
        except Exception:
            pass
