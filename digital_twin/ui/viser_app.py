"""Apple Liquid Glass Viser application for Pikachu V038 Unified Digital Twin."""

from __future__ import annotations

import json
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
import viser
from viser import _messages

from mjlab.viewer.viser.scene import MjlabViserScene
from mjlab.viewer.viser.skybox import SkyboxControls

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
from ..core.state_bus import CANONICAL_MJCF_JOINTS, MJCF_TO_IDX, RobotStateSnapshot, TwinMode

UI_DIR = Path(__file__).resolve().parent
REPO_ROOT = UI_DIR.parent.parent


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
) -> dict[str, Any]:
    r_deg, p_deg, y_deg = (math.degrees(float(v)) for v in snap.imu.euler_rpy_rad)
    hw = snap.hw_summary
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
    idxs = motor_indices if motor_indices is not None else list(range(min(20, len(snap.joint_pos))))
    plot_sample = {
        "t": round(float(snap.sim_time_s), 3),
        "q": [round(math.degrees(float(snap.joint_pos[i])), 2) for i in idxs],
        "dq": [round(float(snap.joint_vel[i]), 2) for i in idxs],
        "tau": [round(float(snap.joint_tau[i]), 2) for i in idxs],
        "t_mos": [round(float(snap.joint_temp_mos[i]), 1) for i in idxs],
        "imu": [round(r_deg, 2), round(p_deg, 2), round(y_deg, 2)],
    }
    motor_rows = []
    for i in idxs:
        err = int(snap.joint_err[i])
        if hw.connected:
            if not bool(snap.joint_online[i]):
                st = "off"
            elif err >= 0x8:
                st = "err"
            else:
                st = "on"
        else:
            st = "sim"
        motor_rows.append(
            [
                st,
                round(math.degrees(float(snap.joint_pos[i])), 1),
                round(float(snap.joint_vel[i]), 1),
                round(float(snap.joint_tau[i]), 2),
                round(float(snap.joint_temp_mos[i]), 0),
                round(float(snap.joint_temp_rotor[i]), 0),
                err,
            ]
        )
    motor_summary = (
        f"CAN {hw.online_total}/{hw.expected_total} · {hw.poll_hz:.0f}Hz"
        if hw.connected
        else f"仿真 · {snap.mode.value}"
    )
    return {
        "mode_label": snap.mode.label_zh,
        "subtitle": f"实验: {snap.active_experiment} · t={snap.sim_time_s:.1f}s",
        "fps": int(round(fps)),
        "imu_src": imu_label,
        "roll": f"{r_deg:+5.1f}°",
        "pitch": f"{p_deg:+5.1f}°",
        "yaw": f"{y_deg:+5.1f}°",
        "tilt_deg": round(snap.imu.tilt_deg, 1),
        "hw_meta": f"{hw.online_total}/{hw.expected_total} · {hw.max_mos_temp_c:.0f}°C",
        "channels": hw.per_channel,
        "safety_tone": snap.safety_tone,
        "safety_text": safety_text,
        "pace_badge": "PACE: 已注入实测" if pace_applied else "PACE: 名义参数",
        "base_z": f"Z={snap.base_pos[2]:.2f}m",
        "motors": {"summary": motor_summary, "rows": motor_rows},
        "plot": plot_sample,
    }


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
        self.twin_cfg = twin_cfg
        srv_cfg = twin_cfg.get("server", {})
        self.host = host or str(srv_cfg.get("host", "0.0.0.0"))
        self.port = int(port if port is not None else srv_cfg.get("port", 8080))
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
        if start_mode is not None:
            self.backend.set_mode(start_mode)

        if replay_file is not None and replay_file.is_file():
            clip = load_replay_clip(replay_file, self.backend.pace_cfg)
            self.backend.set_replay_clip(clip)
            self.backend.set_mode(TwinMode.REPLAY)

        # Canonical 20 DM motor metadata from SSOT (used by sidebar monitor, zero-set, and bottom oscilloscope)
        self._dm_joints = [j for j in self.backend.pace_cfg.joints if j.is_dm_motor]
        self._dm_canonical_indices = [MJCF_TO_IDX[j.mjcf_name] for j in self._dm_joints]
        self._motors_meta = [
            {
                "id": j.id_label,
                "name": j.name,
                "mjcf_name": j.mjcf_name,
                "short": _short_joint_label(j.name),
                "port": f"{'lower' if j.bus == 'can_lower' else 'upper'}/ch{j.channel}",
                "group": j.group,
                "idx": MJCF_TO_IDX[j.mjcf_name],
            }
            for j in self._dm_joints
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
        self.hanging_rig = HangingRigVisual(
            self.server,
            visible=(self.backend.mode != TwinMode.ON_GROUND),
        )
        self.show_com_overlay = False
        self.show_base_axes = True
        self._slider_handles: dict[str, Any] = {}
        self._syncing_sliders = False
        self._replay_paths: dict[str, Path] = {}
        self._last_hud_push = 0.0

        self._setup_camera_on_connect()
        self._build_gui()
        init_snap = self.backend.step(dt_wall=0.0, substeps=0)
        self._update_overlays(init_snap)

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

    def _build_gui(self) -> None:
        gui = self.server.gui

        # === 0. Quick Actions & Emergency Stop (Always visible on top) ===
        with gui.add_folder("快捷联调与紧急急停", expand_by_default=True):
            btn_estop = gui.add_button("紧急急停 (连发 3×0xFD 失能)", color="red")
            quick_btns = gui.add_button_group(
                "一键联调",
                options=("电机在线检测", "一键同步状态", "同步断连"),
            )
            quick_status_md = gui.add_markdown("就绪 · 点击「电机在线检测」或「一键同步状态」开始")
            self._quick_status_md = quick_status_md

            @btn_estop.on_click
            def _on_estop(_) -> None:
                self.action_estop()

            @quick_btns.on_click
            def _on_quick(_) -> None:
                if quick_btns.value == "电机在线检测":
                    self.action_scan_motors()
                elif quick_btns.value == "一键同步状态":
                    self.action_one_click_sync()
                elif quick_btns.value == "同步断连":
                    self.action_sync_disconnect()

        # === 1. Mode & Posture Control ===
        with gui.add_folder("运行模式与姿态总控", expand_by_default=True):
            mode_dd = gui.add_dropdown(
                "运行模式",
                options=[
                    TwinMode.SYNC_MIRROR.value,
                    TwinMode.IN_AIR.value,
                    TwinMode.ON_GROUND.value,
                    TwinMode.REPLAY.value,
                ],
                initial_value=self.backend.mode.value,
            )
            self._mode_dd = mode_dd

            @mode_dd.on_update
            def _on_mode(_) -> None:
                self.backend.set_mode(TwinMode(mode_dd.value))
                self._sync_rig_visibility()
                self._sync_sliders_from_backend(self.backend.manual_target_q)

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
                self.backend.clear_estop()
                self.backend.set_experiment(HoldPoseExperiment(self.backend.manual_target_q))
                self.backend.reset_pose(mapping[preset_grp.value])
                self._sync_sliders_from_backend(self.backend.manual_target_q)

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
                elif ctrl_grp.value == "重置当前":
                    self.backend.clear_estop()
                    preset = "biped_stand" if self.backend.mode == TwinMode.ON_GROUND else "hanging_neutral"
                    self.backend.reset_pose(preset)
                    self._sync_sliders_from_backend(self.backend.manual_target_q)
                elif ctrl_grp.value == "前推扰动":
                    self.backend.apply_base_push(0.45, 0.0, 0.0)
                elif ctrl_grp.value == "侧推扰动":
                    self.backend.apply_base_push(0.0, 0.40, 0.0)

        # === 2. Bottom Multi-Curve Parameter Selection ===
        with gui.add_folder("底部实时曲线参数勾选 (多选叠加)", expand_by_default=False):
            cb_plot_show = gui.add_checkbox("显示底部实时曲线面板", initial_value=False)
            cb_p_q = gui.add_checkbox("叠加：角度 q (°)", initial_value=True)
            cb_p_dq = gui.add_checkbox("叠加：速度 dq (rad/s)", initial_value=False)
            cb_p_tau = gui.add_checkbox("叠加：力矩 τ (N·m)", initial_value=False)
            cb_p_temp = gui.add_checkbox("叠加：MOS 温度 (°C)", initial_value=False)
            cb_p_imu = gui.add_checkbox("叠加：IMU 姿态 (Roll/Pitch/Yaw °)", initial_value=False)
            cb_p_norm = gui.add_checkbox("多单位归一化叠加 (0~100%)", initial_value=False)
            cb_g_ll = gui.add_checkbox("勾选组：左腿 (0x11~0x15)", initial_value=True)
            cb_g_lr = gui.add_checkbox("勾选组：右腿 (0x21~0x25)", initial_value=False)
            cb_g_al = gui.add_checkbox("勾选组：左臂 (0x31~0x34)", initial_value=False)
            cb_g_ur = gui.add_checkbox("勾选组：右臂+头 (0x41~0x52)", initial_value=False)
            gui.add_markdown("提示：直接在左侧 **「20 电机实时状态」** 表格中勾选任意多颗电机即可在底部曲线叠加。")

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
                groups = []
                if cb_g_ll.value:
                    groups.append("leg_l")
                if cb_g_lr.value:
                    groups.append("leg_r")
                if cb_g_al.value:
                    groups.append("arm_l")
                if cb_g_ur.value:
                    groups.append("upper_r")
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
                cb_g_ll,
                cb_g_lr,
                cb_g_al,
                cb_g_ur,
            ):
                _cb.on_update(_push_plot_from_sidebar)

        # === 2.8 Session-Scoped Multi-Confirm One-Click Motor Zero-Set (0xFE) ===
        with gui.add_folder("电机一键设零 (0xFE · 会话多重确认)", expand_by_default=False):
            self._zero_status_md = gui.add_markdown(
                "**[已锁定]**（重启默认重新锁定）  \n"
                "完成下方 **3 步安全确认** 后，本会话内所有 20 颗电机均可一键写入内部零点（`0xFD` 失能 → `0xFE` 存零），无需重复确认。"
            )
            self._zero_safety_cb = gui.add_checkbox(
                "1. 确认机器人安全悬空、电机无负载，允许写入 0xFE 零点",
                initial_value=False,
            )
            zero_guard_btns = gui.add_button_group(
                "权限解锁",
                options=("2. 第1次确认", "3. 最终解锁", "重新锁定"),
            )
            self._zero_log_md = gui.add_markdown("最近设零记录：暂无")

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

            # 4 limb groups -> 20 one-click zero buttons laid out cleanly in 2-column rows (no overflow)
            zero_limb_groups = [
                ("左腿 ch0", [j for j in self._dm_joints if j.group == "leg_l"]),
                ("右腿 ch1", [j for j in self._dm_joints if j.group == "leg_r"]),
                ("左臂 ch0", [j for j in self._dm_joints if j.group == "arm_l"]),
                ("右臂+头 ch1", [j for j in self._dm_joints if j.group in ("arm_r", "head")]),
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
                gui.add_markdown(f"**{grp_title}**（共 {len(grp_joints)} 颗）")
                # Chunk into rows of 2 buttons so every label has ample width and never clips
                rows = [grp_joints[k : k + 2] for k in range(0, len(grp_joints), 2)]
                for r_idx, row_joints in enumerate(rows, start=1):
                    if len(row_joints) == 1:
                        j = row_joints[0]
                        btn = gui.add_button(f"{j.id_label} {_compact_axis(j.name)} 设零")

                        def _make_single_cb(target_mjcf: str):
                            def _cb(_) -> None:
                                self.action_set_motor_zero(target_mjcf)
                            return _cb

                        btn.on_click(_make_single_cb(j.mjcf_name))
                    else:
                        lbl_to_mjcf: dict[str, str] = {}
                        opts: list[str] = []
                        for j in row_joints:
                            lbl = f"{j.id_label} {_compact_axis(j.name)}"
                            lbl_to_mjcf[lbl] = j.mjcf_name
                            opts.append(lbl)
                        zgrp = gui.add_button_group(f"{grp_title} {r_idx}/{len(rows)}", options=tuple(opts))

                        def _make_zero_cb(btn_handle: Any, mapping: dict[str, str]):
                            def _cb(_) -> None:
                                target = mapping.get(str(btn_handle.value))
                                if target:
                                    self.action_set_motor_zero(target)
                            return _cb

                        zgrp.on_click(_make_zero_cb(zgrp, lbl_to_mjcf))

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

        # === 4. Per-Limb 23-DoF Manual Sliders (STL Safe Range) ===
        limb_groups = [
            ("左腿 5 DoF (lower/ch0)", "leg_l"),
            ("右腿 5 DoF (lower/ch1)", "leg_r"),
            ("左臂 4 DoF (upper/ch0)", "arm_l"),
            ("右臂 4 DoF (upper/ch1)", "arm_r"),
            ("头部 & 尾部 5 DoF", "head_tail"),
        ]
        with gui.add_folder("23 关节交互调试 (STL安全框)", expand_by_default=False):
            for title, gkey in limb_groups:
                if gkey == "head_tail":
                    jlist = [
                        j for j in self.backend.pace_cfg.joints
                        if j.group in ("head", "servo")
                    ]
                else:
                    jlist = [j for j in self.backend.pace_cfg.joints if j.group == gkey]
                with gui.add_folder(title, expand_by_default=False):
                    for j in jlist:
                        lo_d, hi_d = j.safe_range_deg
                        init_d = round(math.degrees(float(self.backend.manual_target_q[MJCF_TO_IDX[j.mjcf_name]])), 1)
                        sl = gui.add_slider(
                            f"{j.name} (°)",
                            min=round(lo_d, 1),
                            max=round(hi_d, 1),
                            step=0.5,
                            initial_value=max(round(lo_d, 1), min(round(hi_d, 1), init_d)),
                        )
                        self._slider_handles[j.mjcf_name] = sl

                        def _make_cb(mjcf_nm: str, slider_h: Any):
                            def _cb(_) -> None:
                                if not self._syncing_sliders:
                                    self.backend.set_manual_joint(mjcf_nm, math.radians(float(slider_h.value)))
                            return _cb

                        sl.on_update(_make_cb(j.mjcf_name, sl))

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

    def _push_hud_now(self, fps: float = 60.0) -> None:
        snap = self.backend.get_latest_snapshot()
        if snap is None:
            return
        push_hud_update(
            self.server,
            format_hud_payload(
                snap,
                fps=fps,
                pace_applied=self.backend.pace_dynamics_applied,
                motor_indices=self._dm_canonical_indices,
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

    def action_set_motor_zero(self, motor_key: str) -> dict[str, Any]:
        """One-click zero-set (0xFE) for a single motor; strictly gated by session multi-confirmation."""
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

        res = self.hw_mirror.set_motor_zero(motor_key)
        self._zero_log_md.content = res["message"]
        self._quick_status_md.content = res["message"]
        self._push_hud_now()
        return res

    def action_scan_motors(self) -> dict[str, Any]:
        """Button action: scan all 20 DM motors across 4 channels (read-only, never enables)."""
        rep = self.hw_mirror.scan_all_motors(rounds=3, wait_ms=6.0)
        on, tot = rep["online_total"], rep["expected_total"]
        pc = rep.get("per_channel", {})
        ch_line = (
            f"左腿 `{pc.get('lower/ch0', (0, 5))[0]}/5` · "
            f"右腿 `{pc.get('lower/ch1', (0, 5))[0]}/5` · "
            f"左臂 `{pc.get('upper/ch0', (0, 4))[0]}/4` · "
            f"右臂+头 `{pc.get('upper/ch1', (0, 6))[0]}/6`"
        )
        if on == tot:
            msg = f"在线检测完成：整机 **{on}/{tot}** 颗电机全部在线（无力矩安全态）  \n{ch_line}"
        else:
            offline = [f"`{m['id']}`({m['name']})" for m in rep.get("motors", []) if not m.get("online")]
            off_txt = "、".join(offline[:8]) + (" 等" if len(offline) > 8 else "")
            if rep.get("error"):
                msg = f"在线检测：**{on}/{tot}** · {rep['error']}  \n{ch_line}"
            elif off_txt:
                msg = f"在线检测：**{on}/{tot}** 在线 · 离线：{off_txt}  \n{ch_line}"
            else:
                msg = f"在线检测：**{on}/{tot}** 在线，请查看左侧状态栏 20 电机明细  \n{ch_line}"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._push_hud_now()
        return rep

    def action_one_click_sync(self) -> dict[str, Any]:
        """Button action: connect 20-motor CAN + HiPNUC IMU and switch to SYNC_MIRROR."""
        self.backend.clear_estop()
        hw_ok = self.hw_mirror.start()
        imu_ok = self.imu_source.start()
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
        can_tag = f"CAN {rep['online_total']}/{rep['expected_total']} 在线" if hw_ok else "CAN 未连"
        msg = f"已进入同步映射模式 · {can_tag} · {imu_tag}"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._push_hud_now()
        return {"hw_ok": hw_ok, "imu_ok": imu_ok, "scan": rep}

    def action_sync_disconnect(self) -> None:
        """Button action: disconnect both 20-motor CAN and HiPNUC IMU, return safely to IN_AIR."""
        self.hw_mirror.stop()
        self.imu_source.stop()
        self.backend.set_mode(TwinMode.IN_AIR)
        self._mode_dd.value = TwinMode.IN_AIR.value
        self._sync_rig_visibility()
        msg = "已同步断开 CAN 与 IMU 连接，安全切回悬空固定 (In-Air) 模式"
        self._quick_status_md.content = msg
        self._hw_status_md.content = msg
        self._push_hud_now()

    def action_estop(self, reason: str = "UI 紧急急停按钮") -> str:
        """Button action: broadcast 3x 0xFD disable to all 20 DM motors and halt everything."""
        msg = self.backend.trigger_estop(reason=reason)
        self._quick_status_md.content = f"**{msg}**"
        self._hw_status_md.content = f"**{msg}**"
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

    def _sync_rig_visibility(self) -> None:
        want = self.show_hanging_rig_auto and (self.backend.mode != TwinMode.ON_GROUND)
        self.hanging_rig.set_visible(want)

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

    def run_forever(self) -> None:
        """Main loop stepping backend, updating Viser 3D scene & pushing Liquid Glass HUD."""
        print("\n[DigitalTwin] Pikachu V038 数字孪生（Apple Liquid Glass Viser）已启动：")
        if self._requested_port and self.port != self._requested_port:
            print(f"   浏览器打开: http://127.0.0.1:{self.port}  (注: 默认端口 {self._requested_port} 已被其他进程占用，Viser 已自动顺延)")
        else:
            print(f"   浏览器打开: http://127.0.0.1:{self.port}")
        print(f"   初始模式  : {self.backend.mode.label_zh} | PACE动力学注入: {'已启用' if self.backend.pace_dynamics_applied else '名义参数'}")
        print("   按 Ctrl+C 安全退出（硬件镜像全程保持无力矩只读）。\n")

        frame_period = 1.0 / max(self.target_fps, 10.0)
        substeps = max(1, int(round(frame_period / self.backend.dt)))
        fps_t0 = time.monotonic()
        fps_cnt = 0
        meas_fps = self.target_fps

        try:
            while True:
                t_start = time.monotonic()
                snap = self.backend.step(dt_wall=frame_period, substeps=substeps)
                self._update_overlays(snap)
                self.scene.update_from_mjdata(self.backend.mj_data)

                fps_cnt += 1
                now = time.monotonic()
                if now - fps_t0 >= 0.5:
                    meas_fps = fps_cnt / (now - fps_t0)
                    fps_t0 = now
                    fps_cnt = 0

                if now - self._last_hud_push >= 0.055:  # ~18 Hz smooth left HUD, 20-motor monitor & curves
                    self._last_hud_push = now
                    push_hud_update(
                        self.server,
                        format_hud_payload(
                            snap,
                            fps=meas_fps,
                            pace_applied=self.backend.pace_dynamics_applied,
                            motor_indices=self._dm_canonical_indices,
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
