"""Four-channel dual-USB2CANFD_D mirror and explicitly armed PD hardware bridge.

Mirroring sends status queries and optional disable frames. Torque output is enabled only
through arm_pd_control after the application checks operator confirmation and the pose path.
The background control loop enforces joint-specific watchdogs; MockHardwareMirror is offline.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
REAL2TWIN_MAPPING_PATH = REPO_ROOT / "digital_twin" / "configs" / "real2twin_mapping.yaml"
PACE_DIR = REPO_ROOT / "02-real2sim-pace"
MOTORS_DIR = REPO_ROOT / "01-motors"
DM_CTRL_DIR = MOTORS_DIR / "dm_control_python_v1"
for _p in (str(PACE_DIR), str(MOTORS_DIR), str(DM_CTRL_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from common.config import CALIBRATION_PATH, PaceWorkspaceConfig, load_pace_config  # noqa: E402
from common.kinematics_map import motor_to_robot, robot_to_motor  # noqa: E402
from common.safety_guard import is_hardware_fault  # noqa: E402
from dmcan_fd import DMCanFDAdapter, DMCanFDController  # noqa: E402
from DM_CAN import DM_Motor_Type, Motor  # noqa: E402

from .pd_tuner import ACTUATOR_PD_LIMITS, JointPDCommand, pose_command_bounds_rad  # noqa: E402
from .state_bus import HardwareBusSummary, MJCF_TO_IDX, NUM_DOF  # noqa: E402

_ACTUATOR_TO_DM_TYPE = {
    "DM4310": DM_Motor_Type.DM4310,
    "DM4310P": DM_Motor_Type.DM4310P,
    "DM3507": DM_Motor_Type.DM3507,
}


def apply_real2twin_mapping(
    cfg: PaceWorkspaceConfig,
    mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
) -> PaceWorkspaceConfig:
    """Apply `digital_twin/configs/real2twin_mapping.yaml` direction & zero overrides onto cfg."""
    if mapping_path is None or not Path(mapping_path).is_file():
        return cfg
    raw = yaml.safe_load(Path(mapping_path).read_text(encoding="utf-8")) or {}
    joints_map = raw.get("joints", {})
    if not isinstance(joints_map, dict):
        return cfg
    for j in cfg.joints:
        entry = joints_map.get(j.name) or joints_map.get(j.mjcf_name)
        if not isinstance(entry, dict):
            continue
        direction = int(entry.get("direction", j.calibration.direction))
        if direction not in (-1, 1):
            raise ValueError(f"real2twin_mapping.yaml 关节 {j.name} direction 必须为 +1 或 -1，收到 {direction}")
        motor_zero = float(entry.get("motor_zero_rad", j.calibration.motor_zero_rad))
        sim_off_rad = math.radians(float(entry.get("sim_zero_offset_deg", 0.0)))
        # q_sim = direction * (q_motor - motor_zero) / r + sim_off_rad
        #       = direction * (q_motor - (motor_zero - direction * sim_off_rad * r)) / r
        r = float(j.calibration.external_ratio)
        j.calibration.direction = direction
        j.calibration.motor_zero_rad = motor_zero - direction * sim_off_rad * r
        if "verified_direction" in entry:
            j.calibration.verified_direction = bool(entry["verified_direction"])
        if "verified_zero" in entry:
            j.calibration.verified_zero = bool(entry["verified_zero"])
        if "note" in entry:
            j.calibration.note = str(entry["note"])
    return cfg


class BaseHardwareMirror:
    """Thread-safe interface returning canonical 23-DoF hardware joint telemetry."""

    def __init__(
        self,
        calibration_path: Path = CALIBRATION_PATH,
        mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
    ) -> None:
        self.calibration_path = calibration_path
        self.mapping_path = mapping_path
        self._lock = threading.Lock()
        self.cfg: PaceWorkspaceConfig = apply_real2twin_mapping(
            load_pace_config(calibration_path=calibration_path),
            mapping_path=mapping_path,
        )
        self._q = np.zeros(NUM_DOF, dtype=np.float64)
        self._q_raw = np.zeros(NUM_DOF, dtype=np.float64)
        self._dq = np.zeros(NUM_DOF, dtype=np.float64)
        self._tau = np.zeros(NUM_DOF, dtype=np.float64)
        self._online = np.zeros(NUM_DOF, dtype=bool)
        self._t_mos = np.zeros(NUM_DOF, dtype=np.float64)
        self._t_rotor = np.zeros(NUM_DOF, dtype=np.float64)
        self._err = np.zeros(NUM_DOF, dtype=np.int32)
        self._summary = HardwareBusSummary()
        self._pd_active: bool = False
        self._pd_trip_reason: str = ""
        self._pd_armed_joints: list[str] = []
        self._pd_commands: dict[str, JointPDCommand] = {}

    @property
    def pd_active(self) -> bool:
        return self._pd_active

    @property
    def pd_trip_reason(self) -> str:
        return self._pd_trip_reason

    def clear_trip_reason(self) -> None:
        with self._lock:
            self._pd_trip_reason = ""
            self._summary.error = ""

    @property
    def pd_armed_joints(self) -> list[str]:
        return list(self._pd_armed_joints)

    def arm_pd_control(self, commands: dict[str, JointPDCommand], *, ramp_s: float = 1.5) -> tuple[bool, str]:
        """Safely enable ONLY the requested joints in MIT PD mode with smooth ramp-in."""
        raise NotImplementedError

    def update_pd_targets(self, commands: dict[str, JointPDCommand], *, require_same_joints: bool = False) -> bool:
        """Update target q_des / Kp / Kd for currently armed joints (never enables new motors)."""
        raise NotImplementedError

    def get_pd_commands(self) -> dict[str, JointPDCommand]:
        """Snapshot current commands so pose switches preserve holding torque and joint coverage."""
        with self._lock:
            return dict(self._pd_commands) if self._pd_active else {}

    def disarm_pd_control(self, reason: str = "") -> str:
        """Immediately disarm PD mode and broadcast 3x 0xFD disable to all 20 motors."""
        raise NotImplementedError

    def reload_calibration(self) -> int:
        """Hot-reload real2twin_mapping.yaml & joint_calibration.yaml without restarting Viser."""
        new_cfg = apply_real2twin_mapping(
            load_pace_config(calibration_path=self.calibration_path),
            mapping_path=self.mapping_path,
        )
        with self._lock:
            self.cfg = new_cfg
        return sum(1 for j in new_cfg.joints if j.calibration.verified_direction)

    def start(self) -> bool:
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def scan_all_motors(self, *, rounds: int = 3, wait_ms: float = 6.0) -> dict[str, Any]:
        """Actively probe all 20 DM motors (never enables!) and return per-motor online report."""
        raise NotImplementedError

    def emergency_stop_all(self, *, repeats: int = 3) -> tuple[int, str]:
        """Immediately send repeats x 0xFD disable frames to all 20 DM motors."""
        raise NotImplementedError

    def set_motor_zero(
        self,
        motor_key: str,
        *,
        zero_offset_deg: float = 0.0,
        persist_files: bool = True,
    ) -> dict[str, Any]:
        """Disable motor (0xFD), write motor zero (0xFE), and persist optional hard-stop offset.

        When `zero_offset_deg == 0.0` (direct 0-pose zero):
          q_motor = 0.0 corresponds to q_sim = 0.0 deg.
        When `zero_offset_deg != 0.0` (e.g. -45.0 deg hard-stop offset zero):
          The motor encoder is zeroed (0xFE) at the -45.0 deg physical stop, so
          `q_sim = direction * q_motor + (-45.0 deg)` and `q_motor_des = direction * (q_sim_des - (-45.0 deg))`.
          Equivalently `motor_zero_rad = -direction * radians(zero_offset_deg)`.
        """
        raise NotImplementedError

    def _apply_and_persist_zero_offset(
        self,
        jname: str,
        zero_offset_deg: float,
        *,
        persist_files: bool = True,
    ) -> float:
        """Update in-memory calibration and optionally persist offset into both SSOT YAML files."""
        j = self.cfg.by_name[jname]
        direction = int(j.calibration.direction)
        offset_rad = math.radians(float(zero_offset_deg))
        # Effective motor_zero_rad so motor_to_robot(0.0) == offset_rad and robot_to_motor(offset_rad) == 0.0
        r = float(j.calibration.external_ratio)
        eff_motor_zero = -float(direction) * offset_rad * r
        with self._lock:
            j.calibration.motor_zero_rad = eff_motor_zero
            j.calibration.ref_urdf_rad = offset_rad
            j.calibration.motor_at_ref_rad = 0.0
            j.calibration.hardware_zero_written = True
            j.calibration.verified_zero = True
            j.calibration.calibration_mode = (
                "hard_stop_offset" if abs(zero_offset_deg) > 1e-4 else "fixture_zero"
            )

        if not persist_files:
            return eff_motor_zero

        # 1. Persist to digital_twin/configs/real2twin_mapping.yaml
        if self.mapping_path is not None and Path(self.mapping_path).is_file():
            mp = Path(self.mapping_path)
            text = mp.read_text(encoding="utf-8")
            hdr = text[: text.index("metadata:")] if "metadata:" in text else ""
            doc = yaml.safe_load(text) or {}
            jmap = doc.setdefault("joints", {})
            if jname in jmap and isinstance(jmap[jname], dict):
                jmap[jname]["motor_zero_rad"] = 0.0
                jmap[jname]["sim_zero_offset_deg"] = round(float(zero_offset_deg), 3)
                jmap[jname]["verified_zero"] = True
                jmap[jname]["note"] = (
                    f"偏置零位设零 (0xFE @ {zero_offset_deg:+.2f}° 限位)"
                    if abs(zero_offset_deg) > 1e-4
                    else "0位直接设零 (0xFE @ URDF 0°)"
                )
                mp.write_text(
                    hdr + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True),
                    encoding="utf-8",
                )

        # 2. Persist to 02-real2sim-pace/configs/joint_calibration.yaml
        if self.calibration_path is not None and Path(self.calibration_path).is_file():
            cp = Path(self.calibration_path)
            text = cp.read_text(encoding="utf-8")
            hdr = text[: text.index("metadata:")] if "metadata:" in text else ""
            doc = yaml.safe_load(text) or {}
            jmap = doc.setdefault("joints", {})
            if jname in jmap and isinstance(jmap[jname], dict):
                jmap[jname]["direction"] = direction
                jmap[jname]["ref_urdf_rad"] = round(offset_rad, 6)
                jmap[jname]["motor_at_ref_rad"] = 0.0
                jmap[jname]["motor_zero_rad"] = round(eff_motor_zero, 6)
                jmap[jname]["hardware_zero_written"] = True
                jmap[jname]["verified_zero"] = True
                jmap[jname]["calibration_mode"] = (
                    "hard_stop_offset" if abs(zero_offset_deg) > 1e-4 else "fixture_zero"
                )
                cp.write_text(
                    hdr + yaml.safe_dump(doc, sort_keys=False, allow_unicode=True),
                    encoding="utf-8",
                )
        return eff_motor_zero

    def _resolve_dm_joint(self, motor_key: str):
        key = str(motor_key).strip()
        key_low = key.lower()
        for j in self.cfg.joints:
            if not j.is_dm_motor:
                continue
            if (
                j.mjcf_name == key
                or j.name == key
                or j.id_label.lower() == key_low
                or f"0x{int(j.tx_id or 0):02x}" == key_low
            ):
                return j
        return None

    def get_snapshot(self) -> dict[str, Any]:
        with self._lock:
            s = self._summary
            return {
                "joint_pos": self._q.copy(),
                "joint_pos_raw": self._q_raw.copy(),
                "joint_vel": self._dq.copy(),
                "joint_tau": self._tau.copy(),
                "joint_online": self._online.copy(),
                "joint_temp_mos": self._t_mos.copy(),
                "joint_temp_rotor": self._t_rotor.copy(),
                "joint_err": self._err.copy(),
                "summary": HardwareBusSummary(
                    connected=s.connected,
                    source=s.source,
                    poll_hz=s.poll_hz,
                    online_total=s.online_total,
                    expected_total=s.expected_total,
                    per_channel=dict(s.per_channel),
                    max_mos_temp_c=s.max_mos_temp_c,
                    max_rotor_temp_c=s.max_rotor_temp_c,
                    fault_joints=list(s.fault_joints),
                    error=s.error,
                ),
            }


class DualUSB2CANFDMirror(BaseHardwareMirror):
    """Live four-channel mirror with separately armed control of up to 20 DM motors."""

    def __init__(
        self,
        *,
        calibration_path: Path = CALIBRATION_PATH,
        mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
        poll_hz: float = 100.0,
        wait_ms: float = 1.5,
        readonly_only: bool = True,
    ) -> None:
        super().__init__(calibration_path=calibration_path, mapping_path=mapping_path)
        self.poll_hz = float(poll_hz)
        self.wait_ms = float(wait_ms)
        self.readonly_only = bool(readonly_only)
        self._stop_ev = threading.Event()
        self._bus_lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._controllers: dict[str, DMCanFDController] = {}
        self._motors_by_bus: dict[str, list[tuple[str, Motor]]] = {}
        self._pd_commands: dict[str, JointPDCommand] = {}
        self._pd_ramp_q0: dict[str, float] = {}
        self._pd_ramp_t0: float = 0.0
        self._pd_ramp_duration: float = 1.5
        self._pd_err_since: dict[str, float] = {}
        self._pd_tau_since: dict[str, float] = {}

    def start(self) -> bool:
        with self._bus_lock:
            if self._thread is not None and self._thread.is_alive():
                return True

            self._controllers.clear()
            self._motors_by_bus.clear()
            errors: list[str] = []

            for bus_name in ("can_lower", "can_upper"):
                bus_joints = [j for j in self.cfg.joints if j.is_dm_motor and j.bus == bus_name]
                if not bus_joints:
                    continue
                bcfg = self.cfg.buses[bus_name]
                channels = sorted({int(j.channel) for j in bus_joints})
                serial = str(bcfg.get("serial", "")).strip()
                try:
                    adapter = DMCanFDAdapter(
                        channels=channels,
                        serial=serial,
                        canfd=bool(bcfg.get("canfd", False)),
                        brs=bool(bcfg.get("brs", False)),
                        nominal_bitrate=int(bcfg.get("can_bitrate", 1_000_000)),
                        data_bitrate=int(bcfg.get("data_bitrate", 5_000_000)),
                        enable_termination=bool(bcfg.get("enable_termination", True)),
                        low_latency=True,
                    )
                    adapter.open()
                    ctrl = DMCanFDController(adapter)
                    reg_list: list[tuple[str, Motor]] = []
                    for j in bus_joints:
                        mtype = _ACTUATOR_TO_DM_TYPE[j.actuator]
                        m = Motor(mtype, int(j.tx_id or 0), int(j.rx_id or 0))
                        if j.mit_limits is not None:
                            ctrl.change_limit_param(
                                mtype, j.mit_limits.p_max, j.mit_limits.v_max, j.mit_limits.t_max
                            )
                        ctrl.addMotor(m, channel=int(j.channel))
                        reg_list.append((j.name, m))
                    self._controllers[bus_name] = ctrl
                    self._motors_by_bus[bus_name] = reg_list
                except Exception as exc:
                    errors.append(f"{bus_name}: {exc}")

            if not self._controllers:
                with self._lock:
                    self._summary = HardwareBusSummary(
                        connected=False,
                        source="dmcan_fd",
                        error="; ".join(errors) or "未打开任何 USB2CANFD_D 总线",
                    )
                return False

            # Optional safety disable frames before polling
            if not self.readonly_only:
                for bname, ctrl in self._controllers.items():
                    for _, m in self._motors_by_bus[bname]:
                        try:
                            ctrl.send_special(m, 0xFD, wait_s=0.0)
                        except Exception:
                            pass

            self._stop_ev.clear()
            with self._lock:
                self._summary.connected = True
                self._summary.source = "dmcan_fd"
                self._summary.error = "; ".join(errors)

            self._thread = threading.Thread(target=self._poll_loop, name="dmcan-mirror", daemon=True)
            self._thread.start()
            return True

    def stop(self) -> None:
        if self._pd_active:
            self.disarm_pd_control(reason="停止 CAN 连接")
        self._stop_ev.set()
        thr = self._thread
        if thr is not None:
            thr.join(timeout=2.0)
        with self._bus_lock:
            self._thread = None
            for ctrl in list(self._controllers.values()):
                try:
                    ctrl.close()
                except Exception:
                    pass
            self._controllers.clear()
            self._motors_by_bus.clear()
            with self._lock:
                self._summary.connected = False

    def arm_pd_control(self, commands: dict[str, JointPDCommand], *, ramp_s: float = 1.5) -> tuple[bool, str]:
        """Enable ONLY the requested joints in MIT PD mode with 1.5s cosine ramp-in & 8-layer watchdog."""
        if not commands:
            return False, "未指定任何需要使能的关节"
        if not self._controllers or not self._summary.connected:
            return False, "CAN 总线未连接，请先点击「一键同步状态」连接 20 电机"

        snap = self.get_snapshot()
        motor_lookup: dict[str, tuple[DMCanFDController, Motor]] = {}
        for bname, pairs in self._motors_by_bus.items():
            ctrl = self._controllers[bname]
            for jname, m in pairs:
                motor_lookup[jname] = (ctrl, m)

        # Pre-enable safety checks on every requested joint
        q0_map: dict[str, float] = {}
        safe_cmds: dict[str, JointPDCommand] = {}
        for jname, cmd in commands.items():
            if jname not in motor_lookup:
                return False, f"关节 {jname} 未在 CAN 总线上注册"
            j = self.cfg.by_name[jname]
            idx = MJCF_TO_IDX[j.mjcf_name]
            if not bool(snap["joint_online"][idx]):
                return False, f"关节 {j.id_label} {jname} 离线，拒绝使能"
            if not j.calibration.verified_direction:
                return False, f"关节 {j.id_label} {jname} 尚未完成方向对齐，拒绝使能"
            err = int(snap["joint_err"][idx])
            if is_hardware_fault(err):
                return False, f"关节 {j.id_label} {jname} 存在硬件故障码 0x{err:X}，拒绝使能"
            if float(snap["joint_temp_mos"][idx]) >= 65.0 or float(snap["joint_temp_rotor"][idx]) >= 75.0:
                return False, f"关节 {j.id_label} {jname} 温度过高，拒绝使能"

            # Enforce hard actuator-specific Kp/Kd ceilings
            lim = ACTUATOR_PD_LIMITS.get(j.actuator, ACTUATOR_PD_LIMITS["DM4310"])
            kp_c = max(0.0, min(lim["kp_max_real"], float(cmd.kp)))
            kd_min = lim["kd_min_real"] if kp_c > 0.0 else 0.0
            kd_c = max(kd_min, min(lim["kd_max_real"], float(cmd.kd)))
            q_meas = float(snap["joint_pos"][idx])
            if cmd.bypass_limits:
                q_des_c = float(cmd.q_des_rad)
            else:
                base_rng = j.xml_range_rad if cmd.use_xml_limits else j.safe_range_rad
                margin_r = math.radians(1.5 if cmd.use_xml_limits else 3.0)
                lo_r = float(base_rng[0]) + margin_r
                hi_r = float(base_rng[1]) - margin_r
                if cmd.role == "pose":
                    lo_r, hi_r = pose_command_bounds_rad(self.cfg, jname, use_xml_limits=cmd.use_xml_limits)
                    base_rng = (lo_r, hi_r)
                elif cmd.role == "mirror_jog":
                    lo_r, hi_r = float(base_rng[0]), float(base_rng[1])
                q_des_c = max(lo_r, min(hi_r, float(cmd.q_des_rad)))
                lim_tag = "真实机械限位" if cmd.use_xml_limits else "安全范围"
                if q_meas < float(base_rng[0]) - math.radians(4.0) or q_meas > float(base_rng[1]) + math.radians(4.0):
                    return False, f"关节 {j.id_label} {jname} 当前位置 ({math.degrees(q_meas):+.1f}°) 超出{lim_tag} [{math.degrees(base_rng[0]):.0f}°, {math.degrees(base_rng[1]):.0f}°]，拒绝使能"

            q0_map[jname] = q_meas
            safe_cmds[jname] = JointPDCommand(
                name=cmd.name,
                mjcf_name=cmd.mjcf_name,
                idx=cmd.idx,
                role=cmd.role,
                q_des_rad=q_des_c,
                kp=kp_c,
                kd=kd_c,
                tau_trip_nm=lim["tau_trip_nm"],
                vel_trip_rad_s=lim["vel_trip_rad_s"],
                use_xml_limits=bool(cmd.use_xml_limits),
                bypass_limits=bool(cmd.bypass_limits),
            )

        # Send 0xFC enable ONLY to authorized joints (all others remain disabled!)
        with self._bus_lock:
            for jname in safe_cmds:
                ctrl, m = motor_lookup[jname]
                try:
                    # Replace any cached MIT target with the current measured position before enable.
                    j = self.cfg.by_name[jname]
                    q_m, _, _ = robot_to_motor(q0_map[jname], 0.0, 0.0, j.calibration)
                    cmd = safe_cmds[jname]
                    # Digital Twin pd_tuning_profile real_kp/real_kd are tuned directly on the motor shaft.
                    ctrl.controlMIT(m, cmd.kp, cmd.kd, q_m, 0.0, 0.0)
                    ctrl.enable(m)
                except Exception as exc:
                    self.emergency_stop_all(repeats=3)
                    return False, f"使能 {jname} 失败并已全机失能: {exc}"

            with self._lock:
                self._pd_commands = safe_cmds
                self._pd_ramp_q0 = q0_map
                self._pd_ramp_t0 = time.monotonic()
                self._pd_ramp_duration = max(0.5, float(ramp_s))
                self._pd_err_since.clear()
                self._pd_tau_since.clear()
                self._pd_trip_reason = ""
                self._pd_armed_joints = list(safe_cmds.keys())
                self._pd_active = True

        names_str = ", ".join(f"{self.cfg.by_name[n].id_label}({n})" for n in safe_cmds)
        return True, f"实机 PD 已使能 ({len(safe_cmds)} 颗，1.5s 柔和斜坡接入): {names_str}"

    def update_pd_targets(self, commands: dict[str, JointPDCommand], *, require_same_joints: bool = False) -> bool:
        with self._lock:
            if not self._pd_active or (require_same_joints and set(commands) != set(self._pd_commands)):
                return False
            for jname in list(self._pd_commands.keys()):
                if jname not in commands:
                    continue
                cmd = commands[jname]
                j = self.cfg.by_name[jname]
                lim = ACTUATOR_PD_LIMITS.get(j.actuator, ACTUATOR_PD_LIMITS["DM4310"])
                kp_c = max(0.0, min(lim["kp_max_real"], float(cmd.kp)))
                kd_min = lim["kd_min_real"] if kp_c > 0.0 else 0.0
                kd_c = max(kd_min, min(lim["kd_max_real"], float(cmd.kd)))
                if cmd.bypass_limits:
                    q_des_c = float(cmd.q_des_rad)
                else:
                    base_rng = j.xml_range_rad if cmd.use_xml_limits else j.safe_range_rad
                    margin_r = math.radians(1.5 if cmd.use_xml_limits else 3.0)
                    lo_r = float(base_rng[0]) + margin_r
                    hi_r = float(base_rng[1]) - margin_r
                    if cmd.role == "pose":
                        lo_r, hi_r = pose_command_bounds_rad(self.cfg, jname, use_xml_limits=cmd.use_xml_limits)
                    elif cmd.role == "mirror_jog":
                        lo_r, hi_r = float(base_rng[0]), float(base_rng[1])
                    q_des_c = max(lo_r, min(hi_r, float(cmd.q_des_rad)))
                self._pd_commands[jname] = JointPDCommand(
                    name=cmd.name,
                    mjcf_name=cmd.mjcf_name,
                    idx=cmd.idx,
                    role=cmd.role,
                    q_des_rad=q_des_c,
                    kp=kp_c,
                    kd=kd_c,
                    tau_trip_nm=lim["tau_trip_nm"],
                    vel_trip_rad_s=lim["vel_trip_rad_s"],
                    use_xml_limits=bool(cmd.use_xml_limits),
                    bypass_limits=bool(cmd.bypass_limits),
                )
            return True

    def disarm_pd_control(self, reason: str = "") -> str:
        with self._lock:
            self._pd_active = False
            self._pd_commands.clear()
            self._pd_armed_joints = []
            self._pd_err_since.clear()
            self._pd_tau_since.clear()
            if reason:
                self._pd_trip_reason = reason
        _, hw_msg = self.emergency_stop_all(repeats=3)
        return f"{reason} · {hw_msg}" if reason else hw_msg

    def _poll_loop(self) -> None:
        period = 1.0 / max(self.poll_hz, 5.0)
        rate_t0 = time.monotonic()
        rate_n = 0
        meas_hz = 0.0

        while not self._stop_ev.is_set():
            t0 = time.monotonic()
            ramped_targets: dict[str, float] = {}
            with self._bus_lock:
                with self._lock:
                    pd_on = self._pd_active
                    pd_cmds = dict(self._pd_commands) if pd_on else {}
                    ramp_q0 = dict(self._pd_ramp_q0) if pd_on else {}
                    ramp_t0 = self._pd_ramp_t0
                    ramp_dur = self._pd_ramp_duration
                    cfg_snap = self.cfg

                alpha = 1.0
                if pd_on:
                    u = max(0.0, min(1.0, (t0 - ramp_t0) / max(ramp_dur, 0.1)))
                    alpha = 0.5 * (1.0 - math.cos(math.pi * u))

                for bname, ctrl in list(self._controllers.items()):
                    pairs = self._motors_by_bus.get(bname, [])
                    if not pd_on:
                        try:
                            ctrl.refresh_batch([m for _, m in pairs])
                        except Exception:
                            pass
                    else:
                        ro_motors = []
                        for jname, m in pairs:
                            if jname in pd_cmds:
                                cmd = pd_cmds[jname]
                                j = cfg_snap.by_name[jname]
                                q0 = ramp_q0.get(jname, cmd.q_des_rad)
                                q_ramped = q0 + alpha * (cmd.q_des_rad - q0)
                                ramped_targets[jname] = q_ramped
                                q_m_des, _, _ = robot_to_motor(q_ramped, 0.0, 0.0, j.calibration)
                                try:
                                    # Digital Twin pd_tuning_profile real_kp/real_kd are motor-side tuned gains.
                                    ctrl.controlMIT(m, cmd.kp, cmd.kd, q_m_des, 0.0, 0.0)
                                except Exception:
                                    pass
                            else:
                                ro_motors.append(m)
                        if ro_motors:
                            try:
                                ctrl.refresh_batch(ro_motors)
                            except Exception:
                                pass
            time.sleep(self.wait_ms / 1000.0)
            with self._bus_lock:
                for ctrl in list(self._controllers.values()):
                    try:
                        ctrl.recv()
                    except Exception:
                        pass

            now = time.monotonic()
            rate_n += 1
            if now - rate_t0 >= 0.5:
                meas_hz = rate_n / (now - rate_t0)
                rate_t0 = now
                rate_n = 0

            trip_reason = ""
            with self._lock:
                cfg = self.cfg
                per_ch = {
                    "lower/ch0": [0, 5],
                    "lower/ch1": [0, 5],
                    "upper/ch0": [0, 4],
                    "upper/ch1": [0, 6],
                }
                online_total = 0
                max_mos = 0.0
                max_rot = 0.0
                faults: list[str] = []

                for bname, pairs in self._motors_by_bus.items():
                    bshort = "lower" if bname == "can_lower" else "upper"
                    for jname, m in pairs:
                        j = cfg.by_name[jname]
                        idx = MJCF_TO_IDX[j.mjcf_name]
                        last_ts = float(getattr(m, "last_rx_time", 0.0))
                        age_s = now - last_ts
                        is_on = (m.rx_count > 0) and (age_s < 0.35)
                        self._online[idx] = is_on
                        ch_key = f"{bshort}/ch{j.channel}"
                        if is_on:
                            online_total += 1
                            if ch_key in per_ch:
                                per_ch[ch_key][0] += 1
                            q_raw = float(m.getPosition())
                            qr, dqr, taur = motor_to_robot(
                                q_raw,
                                float(m.getVelocity()),
                                float(m.getTorque()),
                                j.calibration,
                            )
                            self._q_raw[idx] = q_raw
                            self._q[idx] = qr
                            self._dq[idx] = dqr
                            self._tau[idx] = taur
                            tm = float(m.getTempMos())
                            tr = float(m.getTempRotor())
                            err = int(m.getError())
                            self._t_mos[idx] = tm
                            self._t_rotor[idx] = tr
                            self._err[idx] = err
                            max_mos = max(max_mos, tm)
                            max_rot = max(max_rot, tr)
                            if is_hardware_fault(err):
                                faults.append(f"{jname}(0x{err:X})")

                            # 8-layer real-time watchdog for armed PD joints
                            if pd_on and jname in pd_cmds and not trip_reason:
                                cmd = pd_cmds[jname]
                                guard_rng = (
                                    pose_command_bounds_rad(cfg, jname, use_xml_limits=cmd.use_xml_limits)
                                    if cmd.role == "pose" else (j.xml_range_rad if cmd.use_xml_limits else j.safe_range_rad)
                                )
                                if age_s > 0.12:
                                    trip_reason = f"PD 保护触发: {j.id_label} {jname} 通信超时 ({age_s*1000:.0f}ms)"
                                elif is_hardware_fault(err):
                                    trip_reason = f"PD 保护触发: {j.id_label} {jname} 硬件故障 0x{err:X}"
                                elif tm >= 65.0 or tr >= 75.0:
                                    trip_reason = f"PD 保护触发: {j.id_label} {jname} 过温 (MOS {tm:.0f}°C / 转子 {tr:.0f}°C)"
                                elif (not cmd.bypass_limits) and (qr < guard_rng[0] - math.radians(4.0) or qr > guard_rng[1] + math.radians(4.0)):
                                    lim_lbl = "真实机械限位" if cmd.use_xml_limits else "安全限位"
                                    trip_reason = f"PD 保护触发: {j.id_label} {jname} 越过{lim_lbl} ({math.degrees(qr):+.1f}°)"
                                elif abs(dqr) > cmd.vel_trip_rad_s:
                                    trip_reason = f"PD 保护触发: {j.id_label} {jname} 失控超速 ({dqr:+.2f} / 限值 ±{cmd.vel_trip_rad_s:.1f} rad/s)"
                                else:
                                    q_ref = ramped_targets.get(jname, cmd.q_des_rad)
                                    if abs(q_ref - qr) > math.radians(25.0):
                                        since = self._pd_err_since.setdefault(jname, now)
                                        if now - since > 0.35:
                                            trip_reason = f"PD 保护触发: {j.id_label} {jname} 跟踪偏差过大/疑似卡限位 ({math.degrees(abs(q_ref - qr)):.1f}°)"
                                    else:
                                        self._pd_err_since.pop(jname, None)

                                    if abs(taur) > cmd.tau_trip_nm:
                                        tsince = self._pd_tau_since.setdefault(jname, now)
                                        if now - tsince > 0.20:
                                            trip_reason = f"PD 保护触发: {j.id_label} {jname} 力矩堵转超限 ({taur:+.2f} Nm)"
                                    else:
                                        self._pd_tau_since.pop(jname, None)
                        elif pd_on and jname in pd_cmds and not trip_reason:
                            trip_reason = f"PD 保护触发: {j.id_label} {jname} 掉线失联"

                self._summary = HardwareBusSummary(
                    connected=True,
                    source="dmcan_fd",
                    poll_hz=meas_hz,
                    online_total=online_total,
                    expected_total=20,
                    per_channel={k: (v[0], v[1]) for k, v in per_ch.items()},
                    max_mos_temp_c=max_mos,
                    max_rotor_temp_c=max_rot,
                    fault_joints=faults,
                    error=self._summary.error,
                )

            if trip_reason:
                self.disarm_pd_control(reason=trip_reason)

            rem = period - (time.monotonic() - t0)
            if rem > 0.0005:
                time.sleep(rem)

    def scan_all_motors(self, *, rounds: int = 3, wait_ms: float = 6.0) -> dict[str, Any]:
        """Probe all 20 DM motors across both USB2CANFD_D adapters (4 channels), read-only."""
        started_here = False
        if not self._controllers:
            ok = self.start()
            started_here = ok
            if not ok:
                snap = self.get_snapshot()
                return {
                    "ok": False,
                    "error": snap["summary"].error,
                    "online_total": 0,
                    "expected_total": 20,
                    "per_channel": snap["summary"].per_channel,
                    "motors": [],
                }

        # Active burst refresh rounds (no 0xFC enable ever sent)
        for _ in range(max(1, rounds)):
            with self._bus_lock:
                for bname, ctrl in list(self._controllers.items()):
                    try:
                        ctrl.refresh_batch([m for _, m in self._motors_by_bus[bname]])
                    except Exception:
                        pass
            time.sleep(wait_ms / 1000.0)
            with self._bus_lock:
                for ctrl in list(self._controllers.values()):
                    try:
                        ctrl.recv()
                    except Exception:
                        pass

        # Give poll thread one tick to fold latest state or read directly
        if started_here:
            time.sleep(0.03)
        snap = self.get_snapshot()
        return self._format_scan_report(snap)

    def emergency_stop_all(self, *, repeats: int = 3) -> tuple[int, str]:
        """Immediately broadcast repeats x 0xFD hardware disable frames to every DM motor."""
        sent_motors = 0
        opened_temp: list[DMCanFDController] = []
        target_ctrls = dict(self._controllers)
        target_motors = dict(self._motors_by_bus)

        # If not currently connected, try opening adapters briefly to guarantee hardware 0xFD reaches motors
        if not target_ctrls:
            for bus_name in ("can_lower", "can_upper"):
                bus_joints = [j for j in self.cfg.joints if j.is_dm_motor and j.bus == bus_name]
                if not bus_joints:
                    continue
                bcfg = self.cfg.buses[bus_name]
                try:
                    adapter = DMCanFDAdapter(
                        channels=sorted({int(j.channel) for j in bus_joints}),
                        serial=str(bcfg.get("serial", "")).strip(),
                        canfd=bool(bcfg.get("canfd", False)),
                        brs=bool(bcfg.get("brs", False)),
                        nominal_bitrate=int(bcfg.get("can_bitrate", 1_000_000)),
                        data_bitrate=int(bcfg.get("data_bitrate", 5_000_000)),
                        enable_termination=bool(bcfg.get("enable_termination", True)),
                        low_latency=True,
                        settle_ms=300,
                    )
                    adapter.open()
                    ctrl = DMCanFDController(adapter)
                    pairs = []
                    for j in bus_joints:
                        m = Motor(_ACTUATOR_TO_DM_TYPE[j.actuator], int(j.tx_id or 0), int(j.rx_id or 0))
                        ctrl.addMotor(m, channel=int(j.channel))
                        pairs.append((j.name, m))
                    target_ctrls[bus_name] = ctrl
                    target_motors[bus_name] = pairs
                    opened_temp.append(ctrl)
                except Exception:
                    continue

        try:
            for _ in range(max(1, repeats)):
                with self._bus_lock:
                    for bname, ctrl in target_ctrls.items():
                        for _, m in target_motors.get(bname, []):
                            try:
                                ctrl.send_special(m, 0xFD, wait_s=0.0)
                                sent_motors += 1
                            except Exception:
                                pass
                time.sleep(0.006)
        finally:
            for ctrl in opened_temp:
                try:
                    ctrl.close()
                except Exception:
                    pass

        n_unique = sum(len(v) for v in target_motors.values())
        if n_unique == 0:
            return 0, "未检测到在线 CAN 适配器，已停止全部数字孪生仿真动作"
        return n_unique, f"已向 {n_unique} 颗达妙电机连发 {repeats}×0xFD 硬件失能指令"

    def set_motor_zero(
        self,
        motor_key: str,
        *,
        zero_offset_deg: float = 0.0,
        persist_files: bool = True,
    ) -> dict[str, Any]:
        """Safely disable a single motor (2x 0xFD), send 0xFE save-zero, persist offset & verify."""
        j = self._resolve_dm_joint(motor_key)
        if j is None:
            return {"ok": False, "message": f"未找到达妙电机: {motor_key}"}

        if not self._controllers or j.bus not in self._controllers:
            return {
                "ok": False,
                "motor": j.name,
                "id": j.id_label,
                "message": f"总线 {j.bus} 未连接，请先点击「一键同步状态」或「电机在线检测」建立 CAN 连接",
            }

        ctrl = self._controllers[j.bus]
        target_motor: Motor | None = None
        for jname, m in self._motors_by_bus.get(j.bus, []):
            if jname == j.name:
                target_motor = m
                break
        if target_motor is None:
            return {"ok": False, "motor": j.name, "id": j.id_label, "message": f"未在总线注册表中找到 {j.name}"}

        idx = MJCF_TO_IDX[j.mjcf_name]
        with self._bus_lock:
            try:
                ctrl.refresh_motor_status(target_motor)
                time.sleep(0.006)
                ctrl.recv()
            except Exception:
                pass
            q_before_raw = float(target_motor.getPosition())

            try:
                ctrl.send_special(target_motor, 0xFD, wait_s=0.01)
                ctrl.send_special(target_motor, 0xFD, wait_s=0.01)
                ctrl.set_zero_position(target_motor)
                time.sleep(0.05)
                for _ in range(3):
                    ctrl.refresh_motor_status(target_motor)
                    time.sleep(0.008)
                    ctrl.recv()
            except Exception as exc:
                return {
                    "ok": False,
                    "motor": j.name,
                    "id": j.id_label,
                    "message": f"{j.id_label} {j.name} 设零通信异常: {exc}",
                }

            self._apply_and_persist_zero_offset(
                j.name,
                zero_offset_deg,
                persist_files=persist_files,
            )
            q_after_raw = float(target_motor.getPosition())
            qr, dqr, taur = motor_to_robot(
                q_after_raw,
                float(target_motor.getVelocity()),
                float(target_motor.getTorque()),
                j.calibration,
            )
            with self._lock:
                self._q_raw[idx] = q_after_raw
                self._q[idx] = qr
                self._dq[idx] = dqr
                self._tau[idx] = taur

        qb_deg = math.degrees(q_before_raw)
        qa_raw_deg = math.degrees(q_after_raw)
        qa_sim_deg = math.degrees(qr)
        mode_txt = (
            f"偏置零位 ({zero_offset_deg:+.2f}°)" if abs(zero_offset_deg) > 1e-4 else "直接 0 位"
        )
        return {
            "ok": True,
            "motor": j.name,
            "mjcf_name": j.mjcf_name,
            "id": j.id_label,
            "zero_offset_deg": round(float(zero_offset_deg), 2),
            "q_before_deg": round(qb_deg, 2),
            "q_after_raw_deg": round(qa_raw_deg, 2),
            "q_after_deg": round(qa_sim_deg, 2),
            "message": (
                f"已设零 [{mode_txt}]：{j.id_label} `{j.name}` (0xFE) "
                f"电机原始角 `{qb_deg:+.2f}°` → `{qa_raw_deg:+.2f}°` · 机器人角度 `{qa_sim_deg:+.2f}°`（已写入映射表）"
            ),
        }

    def _format_scan_report(self, snap: dict[str, Any]) -> dict[str, Any]:
        motors_out: list[dict[str, Any]] = []
        with self._lock:
            cfg = self.cfg
        for j in cfg.joints:
            if not j.is_dm_motor:
                continue
            idx = MJCF_TO_IDX[j.mjcf_name]
            bshort = "lower" if j.bus == "can_lower" else "upper"
            motors_out.append(
                {
                    "port": f"{bshort}/ch{j.channel}",
                    "group": j.group,
                    "name": j.name,
                    "id": j.id_label,
                    "actuator": j.actuator,
                    "online": bool(snap["joint_online"][idx]),
                    "q_deg": round(math.degrees(float(snap["joint_pos"][idx])), 2),
                    "t_mos": round(float(snap["joint_temp_mos"][idx]), 0),
                    "t_rotor": round(float(snap["joint_temp_rotor"][idx]), 0),
                    "err": int(snap["joint_err"][idx]),
                }
            )
        summary = snap["summary"]
        return {
            "ok": summary.connected,
            "error": summary.error,
            "online_total": summary.online_total,
            "expected_total": summary.expected_total,
            "per_channel": dict(summary.per_channel),
            "motors": motors_out,
        }


class MockHardwareMirror(BaseHardwareMirror):
    """Offline synthetic 20-motor mirror for testing SYNC_MIRROR without hardware."""

    def __init__(
        self,
        *,
        calibration_path: Path = CALIBRATION_PATH,
        mapping_path: Path | None = REAL2TWIN_MAPPING_PATH,
    ) -> None:
        super().__init__(calibration_path=calibration_path, mapping_path=mapping_path)
        self._running = False
        self._t0 = time.monotonic()
        self._last_sim_t = self._t0
        self._mock_zero_offsets: dict[str, float] = {}
        self._pd_commands: dict[str, JointPDCommand] = {}
        self._pd_ramp_q0: dict[str, float] = {}
        self._pd_ramp_t0: float = 0.0
        self._pd_ramp_duration: float = 1.5
        self._mock_q_pd = np.zeros(NUM_DOF, dtype=np.float64)
        self._mock_dq_pd = np.zeros(NUM_DOF, dtype=np.float64)

    def start(self) -> bool:
        self._t0 = time.monotonic()
        self._running = True
        return True

    def stop(self) -> None:
        self._running = False

    def scan_all_motors(self, *, rounds: int = 3, wait_ms: float = 6.0) -> dict[str, Any]:
        if not self._running:
            self.start()
        snap = self.get_snapshot()
        motors_out: list[dict[str, Any]] = []
        for j in self.cfg.joints:
            if not j.is_dm_motor:
                continue
            idx = MJCF_TO_IDX[j.mjcf_name]
            bshort = "lower" if j.bus == "can_lower" else "upper"
            motors_out.append(
                {
                    "port": f"{bshort}/ch{j.channel}",
                    "group": j.group,
                    "name": j.name,
                    "id": j.id_label,
                    "actuator": j.actuator,
                    "online": bool(snap["joint_online"][idx]),
                    "q_deg": round(math.degrees(float(snap["joint_pos"][idx])), 2),
                    "t_mos": round(float(snap["joint_temp_mos"][idx]), 0),
                    "t_rotor": round(float(snap["joint_temp_rotor"][idx]), 0),
                    "err": int(snap["joint_err"][idx]),
                }
            )
        summary = snap["summary"]
        return {
            "ok": True,
            "error": "",
            "online_total": summary.online_total,
            "expected_total": summary.expected_total,
            "per_channel": dict(summary.per_channel),
            "motors": motors_out,
        }

    def emergency_stop_all(self, *, repeats: int = 3) -> tuple[int, str]:
        with self._lock:
            self._pd_active = False
            self._pd_commands.clear()
            self._pd_armed_joints = []
        return 20, f"[Mock] 已向 20 颗模拟电机连发 {repeats}×0xFD 硬件失能指令"

    def arm_pd_control(self, commands: dict[str, JointPDCommand], *, ramp_s: float = 1.5) -> tuple[bool, str]:
        if not commands:
            return False, "[Mock] 未指定任何关节"
        if not self._running:
            self.start()
        snap = self.get_snapshot()
        with self._lock:
            self._pd_commands = dict(commands)
            self._pd_ramp_q0 = {
                jname: float(snap["joint_pos"][MJCF_TO_IDX[self.cfg.by_name[jname].mjcf_name]])
                for jname in commands
            }
            for j in self.cfg.joints:
                idx = MJCF_TO_IDX[j.mjcf_name]
                self._mock_q_pd[idx] = float(snap["joint_pos"][idx])
                self._mock_dq_pd[idx] = 0.0
            self._pd_ramp_t0 = time.monotonic()
            self._pd_ramp_duration = max(0.2, float(ramp_s))
            self._last_sim_t = self._pd_ramp_t0
            self._pd_trip_reason = ""
            self._pd_armed_joints = list(commands.keys())
            self._pd_active = True
        return True, f"[Mock] 实机 PD 已使能 ({len(commands)} 颗)"

    def update_pd_targets(self, commands: dict[str, JointPDCommand], *, require_same_joints: bool = False) -> bool:
        with self._lock:
            if not self._pd_active or (require_same_joints and set(commands) != set(self._pd_commands)):
                return False
            for jname in list(self._pd_commands.keys()):
                if jname in commands:
                    self._pd_commands[jname] = commands[jname]
            return True

    def disarm_pd_control(self, reason: str = "") -> str:
        with self._lock:
            self._pd_active = False
            self._pd_commands.clear()
            self._pd_armed_joints = []
            if reason:
                self._pd_trip_reason = reason
        _, msg = self.emergency_stop_all(repeats=3)
        return f"{reason} · {msg}" if reason else msg

    def set_motor_zero(
        self,
        motor_key: str,
        *,
        zero_offset_deg: float = 0.0,
        persist_files: bool = False,
    ) -> dict[str, Any]:
        j = self._resolve_dm_joint(motor_key)
        if j is None:
            return {"ok": False, "message": f"[Mock] 未找到达妙电机: {motor_key}"}
        if not self._running:
            return {
                "ok": False,
                "motor": j.name,
                "id": j.id_label,
                "message": "[Mock] CAN 未连接，请先点击「一键同步状态」或「电机在线检测」",
            }
        snap = self.get_snapshot()
        idx = MJCF_TO_IDX[j.mjcf_name]
        q_before_raw = float(snap["joint_pos_raw"][idx])
        self._apply_and_persist_zero_offset(j.name, zero_offset_deg, persist_files=persist_files)
        qr, _, _ = motor_to_robot(0.0, 0.0, 0.0, j.calibration)
        with self._lock:
            self._mock_zero_offsets[j.mjcf_name] = self._mock_zero_offsets.get(j.mjcf_name, 0.0) + q_before_raw
            self._q_raw[idx] = 0.0
            self._q[idx] = qr
        qb_deg = math.degrees(q_before_raw)
        qa_sim_deg = math.degrees(qr)
        mode_txt = (
            f"偏置零位 ({zero_offset_deg:+.2f}°)" if abs(zero_offset_deg) > 1e-4 else "直接 0 位"
        )
        return {
            "ok": True,
            "motor": j.name,
            "mjcf_name": j.mjcf_name,
            "id": j.id_label,
            "zero_offset_deg": round(float(zero_offset_deg), 2),
            "q_before_deg": round(qb_deg, 2),
            "q_after_raw_deg": 0.0,
            "q_after_deg": round(qa_sim_deg, 2),
            "message": f"已设零 [{mode_txt}]：[Mock] {j.id_label} `{j.name}` (0xFE) 电机角 `{qb_deg:+.2f}°` → `+0.00°` · 机器人角 `{qa_sim_deg:+.2f}°`",
        }

    def get_snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        t = now - self._t0
        with self._lock:
            dt = max(0.001, min(0.05, now - self._last_sim_t))
            self._last_sim_t = now
            alpha = 1.0
            if self._pd_active:
                u = max(0.0, min(1.0, (now - self._pd_ramp_t0) / max(self._pd_ramp_duration, 0.1)))
                alpha = 0.5 * (1.0 - math.cos(math.pi * u))
            for j in self.cfg.joints:
                idx = MJCF_TO_IDX[j.mjcf_name]
                if j.is_dm_motor:
                    if self._pd_active and j.name in self._pd_commands:
                        cmd = self._pd_commands[j.name]
                        q0 = self._pd_ramp_q0.get(j.name, cmd.q_des_rad)
                        q_ref = q0 + alpha * (cmd.q_des_rad - q0)
                        # Simple 2nd-order rotor + link dynamics for realistic offline PD response
                        j_eff = 0.012 if j.actuator != "DM3507" else 0.004
                        b_visc = 0.08
                        tau = cmd.kp * (q_ref - self._mock_q_pd[idx]) - cmd.kd * self._mock_dq_pd[idx]
                        tau = max(-cmd.tau_trip_nm, min(cmd.tau_trip_nm, tau))
                        ddq = (tau - b_visc * self._mock_dq_pd[idx]) / j_eff
                        self._mock_dq_pd[idx] += ddq * dt
                        self._mock_q_pd[idx] += self._mock_dq_pd[idx] * dt
                        self._q_raw[idx] = self._mock_q_pd[idx]
                        self._q[idx] = self._mock_q_pd[idx]
                        self._dq[idx] = self._mock_dq_pd[idx]
                        self._tau[idx] = tau
                    elif self._pd_active:
                        # Non-controlled motors stay stationary while disabled
                        self._q_raw[idx] = self._mock_q_pd[idx]
                        self._q[idx] = self._mock_q_pd[idx]
                        self._dq[idx] = 0.0
                        self._tau[idx] = 0.0
                    else:
                        amp = min(j.chirp_amp_rad * 0.35, 0.25)
                        sign = -1.0 if j.name.startswith("right_") else 1.0
                        phase = 0.9 * t + 0.35 * idx
                        q_val = j.chirp_center_rad + sign * amp * math.sin(phase) - self._mock_zero_offsets.get(
                            j.mjcf_name, 0.0
                        )
                        self._q_raw[idx] = q_val
                        self._q[idx] = q_val
                        self._dq[idx] = sign * amp * 0.9 * math.cos(phase)
                        self._tau[idx] = 0.25 * math.sin(phase)
                    self._online[idx] = self._running
                    self._t_mos[idx] = 29.0 + (idx % 4)
                    self._t_rotor[idx] = 27.0 + (idx % 3)
                    self._err[idx] = 0
                else:
                    self._q[idx] = j.chirp_center_rad
                    self._online[idx] = False
            self._summary = HardwareBusSummary(
                connected=self._running,
                source="mock_hw",
                poll_hz=200.0 if self._running else 0.0,
                online_total=20 if self._running else 0,
                expected_total=20,
                per_channel={
                    "lower/ch0": (5 if self._running else 0, 5),
                    "lower/ch1": (5 if self._running else 0, 5),
                    "upper/ch0": (4 if self._running else 0, 4),
                    "upper/ch1": (6 if self._running else 0, 6),
                },
                max_mos_temp_c=32.0 if self._running else 0.0,
                max_rotor_temp_c=29.0 if self._running else 0.0,
                fault_joints=[],
                error="",
            )
        return super().get_snapshot()
