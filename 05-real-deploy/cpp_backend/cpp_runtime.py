"""Drop-in DeployRuntime-compatible facade backed by C++ `libpikachu_rt_deploy.so`.

When launched via `python3 05-real-deploy/launch_web.py --rootc`:
  - On `real` hardware: 200-500 Hz control loop, 50 Hz AVX2 MLP inference, libdmcan.so CAN,
    HiPNUC IMU, DSPower Servo, Linux Gamepad, FSM, SafetyArbiter, and 100 Hz Watchdog
    all execute 100% natively in C++ with ZERO Python GIL interference.
  - On `sim` / `twin`: the exact same C++ inference/FSM/Arbiter/Watchdog engine drives
    LocalSimTransport or TwinDeployTransport cleanly for offline validation.
  - The Python Web Workbench, 3D renders, and Blackbox `.npz`/`.json` logging remain
    100% identical to the original Python deployment path.
"""

from __future__ import annotations

import atexit
import ctypes
from dataclasses import replace
import json
import math
from pathlib import Path
import signal
import subprocess
import threading
import time
from typing import Any, Callable, Sequence

import numpy as np

from runtime._paths import bootstrap_paths

bootstrap_paths()

from policy_core.bundle import load_bundle  # noqa: E402
from policy_core.gamepad import DEFAULT_GAMEPAD_CONFIG_PATH, load_drive_mapping  # noqa: E402

from fsm.state_machine import DeployState  # noqa: E402
from runtime.config import (  # noqa: E402
    DeployConfig,
    PostureVelocityLimits,
    VALID_DEPLOY_MODE_KEYS,
    clamp_posture_velocity_limits,
    default_gamepad_velocity_limits,
    get_deploy_mode_capabilities,
    load_deploy_config,
    save_gamepad_velocity_limits,
)
from runtime.field_validation import firmware_timeout_error  # noqa: E402
from runtime.hardware_io import (  # noqa: E402
    DmMotorState,
    HardwareSnapshot,
    ImuState,
    LocalSimTransport,
    RobotHardwareInterface,
    ServoState,
    TwinDeployTransport,
    push_twin_mirror_frame,
)
from runtime.shadow_report import summarize_shadow  # noqa: E402
from telemetry.blackbox import BlackboxRecorder  # noqa: E402

from .onnx_extractor import build_bundle_meta_payload, extract_mlp_from_onnx

_CPP_DIR = Path(__file__).resolve().parent
_LIB_PATH = _CPP_DIR / "build" / "libpikachu_rt_deploy.so"
_LIB_CACHE: ctypes.CDLL | None = None
_LIB_LOCK = threading.Lock()

# C callback types matching include/pikachu_rt/c_api.h
_SimReadCb = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.POINTER(ctypes.c_char_p))
_SimReqCb = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_char_p))


class _PikachuSimCallbacks(ctypes.Structure):
    _fields_ = [
        ("user_data", ctypes.c_void_p),
        ("read_snapshot", _SimReadCb),
        ("send_mit_batch", _SimReqCb),
        ("enable_motors", _SimReqCb),
        ("disable_all", _SimReqCb),
        ("set_servo_torque", _SimReqCb),
        ("reset_sim", _SimReqCb),
    ]


def _cpp_sources_newer_than(lib_path: Path) -> bool:
    if not lib_path.is_file():
        return True
    lib_mtime = lib_path.stat().st_mtime_ns
    candidates = [
        _CPP_DIR / "CMakeLists.txt",
        *(_CPP_DIR / "include").rglob("*.h"),
        *(_CPP_DIR / "include").rglob("*.hpp"),
        *(_CPP_DIR / "src").rglob("*.cpp"),
    ]
    return any(p.is_file() and p.stat().st_mtime_ns > lib_mtime for p in candidates)


def ensure_cpp_library_built(*, verbose: bool = True) -> Path:
    if _cpp_sources_newer_than(_LIB_PATH):
        build_sh = _CPP_DIR / "build.sh"
        if verbose:
            print("[cpp_backend] 检测到 C++ 实时库缺失或源码已更新，正在自动编译 libpikachu_rt_deploy.so ...")
        subprocess.run(["bash", str(build_sh)], check=True)
    return _LIB_PATH


def load_rt_library() -> ctypes.CDLL:
    global _LIB_CACHE
    with _LIB_LOCK:
        if _LIB_CACHE is not None:
            return _LIB_CACHE
        lib_path = ensure_cpp_library_built()
        lib = ctypes.CDLL(str(lib_path))

        c_vp = ctypes.c_void_p
        c_cp = ctypes.c_char_p
        c_int = ctypes.c_int
        c_flt = ctypes.c_float
        c_dbl = ctypes.c_double
        c_fp = ctypes.POINTER(c_flt)
        c_dp = ctypes.POINTER(c_dbl)

        lib.pikachu_rt_last_error.argtypes = []
        lib.pikachu_rt_last_error.restype = c_cp

        lib.pikachu_rt_free_string.argtypes = [c_vp]
        lib.pikachu_rt_free_string.restype = None

        lib.pikachu_bundle_create.argtypes = [c_cp]
        lib.pikachu_bundle_create.restype = c_vp

        lib.pikachu_bundle_destroy.argtypes = [c_vp]
        lib.pikachu_bundle_destroy.restype = None

        lib.pikachu_bundle_set_model_header.argtypes = [c_vp, c_cp, c_int, c_int, c_fp, c_fp]
        lib.pikachu_bundle_set_model_header.restype = c_int

        lib.pikachu_bundle_add_model_layer.argtypes = [c_vp, c_cp, c_int, c_int, c_fp, c_fp, c_int, c_flt]
        lib.pikachu_bundle_add_model_layer.restype = c_int

        lib.pikachu_bundle_finalize_model.argtypes = [c_vp, c_cp]
        lib.pikachu_bundle_finalize_model.restype = c_int

        lib.pikachu_bundle_set_motion_clip.argtypes = [
            c_vp, c_cp, c_int, c_int, c_int,
            c_fp, c_fp, c_dp, c_dp, c_dp, c_dp,
        ]
        lib.pikachu_bundle_set_motion_clip.restype = c_int

        lib.pikachu_bundle_infer_model.argtypes = [c_vp, c_cp, c_fp, c_int, c_fp, c_int, c_dp]
        lib.pikachu_bundle_infer_model.restype = c_int

        lib.pikachu_engine_create.argtypes = [c_cp, c_vp, ctypes.POINTER(_PikachuSimCallbacks)]
        lib.pikachu_engine_create.restype = c_vp

        lib.pikachu_engine_destroy.argtypes = [c_vp]
        lib.pikachu_engine_destroy.restype = None

        lib.pikachu_engine_open.argtypes = [c_vp]
        lib.pikachu_engine_open.restype = c_int

        lib.pikachu_engine_start_loops.argtypes = [c_vp]
        lib.pikachu_engine_start_loops.restype = c_int

        lib.pikachu_engine_stop.argtypes = [c_vp]
        lib.pikachu_engine_stop.restype = c_int

        lib.pikachu_engine_command.argtypes = [c_vp, c_cp]
        lib.pikachu_engine_command.restype = c_vp

        lib.pikachu_engine_operator_heartbeat.argtypes = [c_vp]
        lib.pikachu_engine_operator_heartbeat.restype = None

        lib.pikachu_engine_set_blackbox_healthy.argtypes = [c_vp, c_int]
        lib.pikachu_engine_set_blackbox_healthy.restype = None

        lib.pikachu_engine_emergency_stop.argtypes = [c_vp, c_cp]
        lib.pikachu_engine_emergency_stop.restype = c_dbl

        lib.pikachu_engine_get_telemetry_json.argtypes = [c_vp]
        lib.pikachu_engine_get_telemetry_json.restype = c_vp

        lib.pikachu_engine_get_snapshot_json.argtypes = [c_vp]
        lib.pikachu_engine_get_snapshot_json.restype = c_vp

        lib.pikachu_engine_drain_blackbox_json.argtypes = [c_vp, c_int]
        lib.pikachu_engine_drain_blackbox_json.restype = c_vp

        lib.pikachu_engine_drain_logs_json.argtypes = [c_vp, c_int]
        lib.pikachu_engine_drain_logs_json.restype = c_vp

        lib.pikachu_engine_step_control_once.argtypes = [c_vp, c_int, c_int]
        lib.pikachu_engine_step_control_once.restype = c_int

        lib.pikachu_engine_step_policy_once.argtypes = [c_vp, c_fp, c_fp, c_fp]
        lib.pikachu_engine_step_policy_once.restype = c_int

        _LIB_CACHE = lib
        return lib


def _last_err(lib: ctypes.CDLL) -> str:
    raw = lib.pikachu_rt_last_error()
    return raw.decode("utf-8", "replace") if raw else "unknown C++ error"


def _take_c_json(lib: ctypes.CDLL, ptr: int | None) -> Any:
    if not ptr:
        raise RuntimeError(_last_err(lib))
    try:
        raw = ctypes.cast(ptr, ctypes.c_char_p).value
        return json.loads(raw.decode("utf-8")) if raw else {}
    finally:
        lib.pikachu_rt_free_string(ptr)


def build_cpp_bundle(lib: ctypes.CDLL, cfg: DeployConfig, bundle) -> int:
    """Create and populate a C++ PikachuBundleHandle with all ONNX weights & motion clips."""
    meta_payload = build_bundle_meta_payload(cfg, bundle)
    h = lib.pikachu_bundle_create(json.dumps(meta_payload, ensure_ascii=False).encode("utf-8"))
    if not h:
        raise RuntimeError(f"pikachu_bundle_create failed: {_last_err(lib)}")

    def _upload_model(key: str, onnx_path: Path) -> None:
        mlp = extract_mlp_from_onnx(onnx_path)
        mean_ptr = (
            mlp.norm_mean.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
            if mlp.norm_mean is not None
            else None
        )
        invs_ptr = (
            mlp.norm_inv_std.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
            if mlp.norm_inv_std is not None
            else None
        )
        rc = lib.pikachu_bundle_set_model_header(
            h, key.encode("utf-8"), mlp.obs_dim, mlp.action_dim, mean_ptr, invs_ptr
        )
        if rc != 0:
            raise RuntimeError(f"set_model_header({key}) failed: {_last_err(lib)}")
        for layer in mlp.layers:
            w_ptr = layer.weight.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
            b_ptr = layer.bias.ctypes.data_as(ctypes.POINTER(ctypes.c_float))
            rc = lib.pikachu_bundle_add_model_layer(
                h, key.encode("utf-8"), layer.in_dim, layer.out_dim,
                w_ptr, b_ptr, layer.act_type, ctypes.c_float(layer.act_alpha),
            )
            if rc != 0:
                raise RuntimeError(f"add_model_layer({key}) failed: {_last_err(lib)}")
        rc = lib.pikachu_bundle_finalize_model(h, key.encode("utf-8"))
        if rc != 0:
            raise RuntimeError(f"finalize_model({key}) failed: {_last_err(lib)}")

    try:
        for name, meta in bundle.controllers.items():
            _upload_model(name, meta.onnx_path)
        for name, meta in (bundle.extended_controllers or {}).items():
            if meta.onnx_path.is_file():
                _upload_model(name, meta.onnx_path)

        for clip_key in ("down", "up"):
            info = bundle.motions[clip_key]
            data = np.load(Path(info["motion_path"]))
            anchor_idx = tuple(info["body_names"]).index(str(info["anchor_body_name"]))
            jp = np.ascontiguousarray(data["joint_pos"], dtype=np.float32)
            jv = np.ascontiguousarray(data["joint_vel"], dtype=np.float32)
            bp = np.ascontiguousarray(data["body_pos_w"], dtype=np.float64)
            bq = np.ascontiguousarray(data["body_quat_w"], dtype=np.float64)
            blv = np.ascontiguousarray(data["body_lin_vel_w"], dtype=np.float64)
            bav = np.ascontiguousarray(data["body_ang_vel_w"], dtype=np.float64)
            rc = lib.pikachu_bundle_set_motion_clip(
                h, clip_key.encode("utf-8"),
                int(jp.shape[0]), int(bp.shape[1]), int(anchor_idx),
                jp.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                jv.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
                bp.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                bq.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                blv.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                bav.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            )
            if rc != 0:
                raise RuntimeError(f"set_motion_clip({clip_key}) failed: {_last_err(lib)}")
    except Exception:
        lib.pikachu_bundle_destroy(h)
        raise

    return h


def _safe_num(v: float) -> float | None:
    f = float(v)
    return f if math.isfinite(f) else None


def _snapshot_to_bridge_json(cfg: DeployConfig, snap: HardwareSnapshot) -> bytes:
    dm = {}
    for name, m in snap.dm_motors.items():
        dm[name] = {
            "q": _safe_num(m.q), "dq": _safe_num(m.dq), "tau": _safe_num(m.tau),
            "t_mos": _safe_num(m.t_mos), "t_rotor": _safe_num(m.t_rotor),
            "err": int(m.err), "online": bool(m.online), "enabled": bool(m.enabled),
            "age_ms": _safe_num(m.age_ms),
        }
    sv = {}
    for name, s in snap.servos.items():
        sv[name] = {
            "id": int(s.servo_id), "q": _safe_num(s.q), "dq": _safe_num(s.dq),
            "raw_ticks": int(s.raw_ticks), "voltage": _safe_num(s.voltage),
            "temp": _safe_num(s.temp), "status": int(s.status),
            "torque_enabled": bool(s.torque_enabled), "online": bool(s.online),
            "age_ms": _safe_num(s.age_ms), "calibrated": bool(s.calibrated), "error": str(s.error),
        }
    doc = {
        "timestamp_s": float(snap.timestamp_s),
        "sim_time_s": float(snap.sim_time_s),
        "source": str(snap.source),
        "contacts_count": int(snap.contacts_count),
        "base_pos_w": [_safe_num(v) for v in snap.base_pos_w] if snap.base_pos_w is not None else None,
        "dm_motors": dm,
        "servos": sv,
        "imu": {
            "quat_wxyz": [_safe_num(v) for v in snap.imu.quat_wxyz],
            "gyro_rad_s": [_safe_num(v) for v in snap.imu.gyro_rad_s],
            "acc_m_s2": [_safe_num(v) for v in snap.imu.acc_m_s2],
            "rate_hz": _safe_num(snap.imu.rate_hz),
            "online": bool(snap.imu.online),
            "age_ms": _safe_num(snap.imu.age_ms),
        },
    }
    return json.dumps(doc, ensure_ascii=False, allow_nan=False).encode("utf-8")


def _to_float_or_nan(v: Any, default: float = 0.0) -> float:
    if v is None:
        return float("nan")
    return float(v)


def _snapshot_from_cpp_json(cfg: DeployConfig, doc: dict[str, Any]) -> HardwareSnapshot:
    dm_arr = doc.get("dm_by_policy", [])
    sv_arr = doc.get("servo_by_policy", [])
    dm_map: dict[str, DmMotorState] = {}
    sv_map: dict[str, ServoState] = {}
    for j in cfg.joints:
        p = j.policy_idx
        if j.is_dm_motor:
            e = dm_arr[p] if p < len(dm_arr) else {}
            dm_map[j.name] = DmMotorState(
                name=j.name,
                q=_to_float_or_nan(e.get("q", 0.0)),
                dq=_to_float_or_nan(e.get("dq", 0.0)),
                tau=_to_float_or_nan(e.get("tau", 0.0)),
                t_mos=_to_float_or_nan(e.get("t_mos", 0.0)),
                t_rotor=_to_float_or_nan(e.get("t_rotor", 0.0)),
                err=int(e.get("err", 0)),
                online=bool(e.get("online", False)),
                enabled=bool(e.get("enabled", False)),
                age_ms=_to_float_or_nan(e.get("age_ms", 9999.0)),
            )
        else:
            e = sv_arr[p] if p < len(sv_arr) else {}
            sv_map[j.name] = ServoState(
                name=j.name,
                servo_id=int(e.get("id", j.servo_id or 0)),
                q=_to_float_or_nan(e.get("q", 0.0)),
                dq=_to_float_or_nan(e.get("dq", 0.0)),
                raw_ticks=int(e.get("raw_ticks", 2048)),
                voltage=_to_float_or_nan(e.get("voltage", 0.0)),
                temp=_to_float_or_nan(e.get("temp", 0.0)),
                status=int(e.get("status", 0)),
                torque_enabled=bool(e.get("torque_enabled", False)),
                online=bool(e.get("online", False)),
                age_ms=_to_float_or_nan(e.get("age_ms", 9999.0)),
                calibrated=bool(e.get("calibrated", True)),
                error=str(e.get("error", "")),
            )
    im = doc.get("imu", {})
    imu = ImuState(
        quat_wxyz=np.asarray([_to_float_or_nan(v) for v in im.get("quat_wxyz", [1.0, 0.0, 0.0, 0.0])], dtype=np.float64),
        gyro_rad_s=np.asarray([_to_float_or_nan(v) for v in im.get("gyro_rad_s", [0.0, 0.0, 0.0])], dtype=np.float64),
        acc_m_s2=np.asarray([_to_float_or_nan(v) for v in im.get("acc_m_s2", [0.0, 0.0, 9.81])], dtype=np.float64),
        rate_hz=_to_float_or_nan(im.get("rate_hz", 0.0)),
        online=bool(im.get("online", False)),
        age_ms=_to_float_or_nan(im.get("age_ms", 9999.0)),
    )
    bp = doc.get("base_pos_w")
    return HardwareSnapshot(
        timestamp_s=float(doc.get("timestamp_s", time.monotonic())),
        sim_time_s=float(doc.get("sim_time_s", 0.0)),
        q_policy=np.asarray([_to_float_or_nan(v) for v in doc.get("q_policy", [0.0] * 23)], dtype=np.float32),
        dq_policy=np.asarray([_to_float_or_nan(v) for v in doc.get("dq_policy", [0.0] * 23)], dtype=np.float32),
        tau_policy=np.asarray([_to_float_or_nan(v) for v in doc.get("tau_policy", [0.0] * 23)], dtype=np.float32),
        t_mos_policy=np.asarray([_to_float_or_nan(v) for v in doc.get("t_mos_policy", [0.0] * 23)], dtype=np.float32),
        t_rotor_policy=np.asarray([_to_float_or_nan(v) for v in doc.get("t_rotor_policy", [0.0] * 23)], dtype=np.float32),
        err_policy=np.asarray(doc.get("err_policy", [0] * 23), dtype=np.int32),
        online_policy=np.asarray(doc.get("online_policy", [0] * 23), dtype=bool),
        dm_motors=dm_map,
        servos=sv_map,
        imu=imu,
        base_pos_w=np.asarray([_to_float_or_nan(v) for v in bp], dtype=np.float64) if bp is not None else None,
        contacts_count=int(doc.get("contacts_count", 0)),
        source=str(doc.get("source", "cpp")),
    )


class _CppFsmProxy:
    """Read-only proxy matching DeployStateMachine attributes expected by RealDeployWorkbench."""

    def __init__(self, rt: "CppDeployRuntime") -> None:
        self._rt = rt

    def _fsm_dict(self) -> dict[str, Any]:
        return self._rt._get_raw_telemetry().get("fsm", {})

    @property
    def state(self) -> DeployState:
        return DeployState(self._fsm_dict().get("state", "IDLE"))

    @property
    def pose_name(self) -> str:
        return str(self._fsm_dict().get("pose_name", "biped"))

    @property
    def stand_progress(self) -> float:
        return float(self._fsm_dict().get("stand_progress", 0.0))

    @property
    def pose_max_err_rad(self) -> float:
        return math.radians(float(self._fsm_dict().get("pose_max_err_deg", 0.0)))

    @property
    def pose_tol_rad(self) -> float:
        return math.radians(float(self._fsm_dict().get("pose_tol_deg", 5.0)))

    @property
    def micro_step(self) -> Any:
        return self._fsm_dict().get("micro_step")

    @property
    def reason(self) -> str:
        return str(self._fsm_dict().get("reason", ""))


class _CppTransportProxy(RobotHardwareInterface):
    """Transport adapter exposing read-only & diagnostic hooks over the C++ engine."""

    def __init__(self, rt: "CppDeployRuntime", *, is_real: bool, sim_transport: RobotHardwareInterface | None) -> None:
        super().__init__(rt.cfg)
        self._rt = rt
        self.is_real_hardware = is_real
        self.backend_name = "cpp_real_hardware" if is_real else (sim_transport.backend_name if sim_transport else "cpp_sim")
        self._sim = sim_transport

    @property
    def is_open(self) -> bool:
        return self._rt._opened

    def open(self) -> None:
        self._rt.open()

    def close(self) -> None:
        self._rt.stop()

    def read_snapshot(self) -> HardwareSnapshot:
        snap = self._rt.latest_snapshot
        if snap is not None:
            return snap
        return self._rt.open()

    def read_motor_registers(self, joint_name: str) -> dict[str, Any]:
        if self._sim is not None:
            return self._sim.read_motor_registers(joint_name)
        res = self._rt._cmd({"op": "read_registers", "joint": joint_name})
        return dict(res.get("registers", {}))

    def set_servo_torque(self, servo_ids: Sequence[int] | None, enabled: bool) -> dict[int, bool]:
        del servo_ids
        self._rt._cmd({"op": "set_servo_torque", "enabled": bool(enabled)})
        return {int(j.servo_id or 0): bool(enabled) for j in self.cfg.servo_joints}

    def set_imu_mount_rpy_deg(self, roll_deg: float, pitch_deg: float, yaw_deg: float) -> None:
        self._rt._cmd({"op": "set_imu_mount", "roll_deg": float(roll_deg), "pitch_deg": float(pitch_deg), "yaw_deg": float(yaw_deg)})

    def zero_imu_yaw(self) -> None:
        self._rt._cmd({"op": "zero_imu_yaw"})


class CppDeployRuntime:
    """Drop-in replacement for `DeployRuntime` powered by C++ `libpikachu_rt_deploy.so`."""

    backend_name: str = "cpp"

    def __init__(
        self,
        cfg: DeployConfig | None = None,
        *,
        transport: RobotHardwareInterface | None = None,
        target: str = "sim",
        twin_target: str | int = 8082,
        deploy_mode: str | None = None,
        servo_mode: str | None = None,
        torque_scale: float | None = None,
        enable_gamepad: bool = True,
        install_process_hooks: bool = True,
        mirror_twin: bool = False,
        head_backlash: bool = True,
        simulate_real_limits: bool = False,
        authorize_real: Callable[[str], None] | None = None,
    ) -> None:
        self.cfg = cfg or load_deploy_config()
        self.target = str(target)
        self.simulate_real_limits = simulate_real_limits and self.target != "real"
        self.twin_target = twin_target
        self.deploy_mode = str(deploy_mode or self.cfg.default_mode)
        self.servo_mode = str(servo_mode or self.cfg.default_servo_mode)
        init_scale = self.cfg.safety.initial_torque_scale if torque_scale is None else float(torque_scale)
        if self.target not in ("real", "sim", "twin") or init_scale != 1.0:
            raise ValueError("部署目标无效或策略缩放非 1.0，低刚度仅用于静态测试")
        self.torque_scale = init_scale
        self._authorize_real = authorize_real
        self.mirror_twin = bool(mirror_twin)
        self.mirror_ok = False
        self.enable_gamepad = bool(enable_gamepad)
        self.install_process_hooks = bool(install_process_hooks)
        self.real_limits = (self.target == "real") or self.simulate_real_limits
        self.sim_suspended = False
        self._opened = False
        self._started = False
        self._closed = False
        self._hooks_installed = False
        self._prev_sig_handlers: dict[int, Any] = {}
        self._lock = threading.RLock()

        if self.servo_mode not in ("readonly", "hold_zero", "full") or self.deploy_mode not in VALID_DEPLOY_MODE_KEYS:
            raise ValueError("部署模式或舵机模式无效")

        # Load bundle metadata & build C++ MLP bundle
        self.bundle = load_bundle(self.cfg.bundle_dir)
        self._lib = load_rt_library()
        self._bundle_handle = build_cpp_bundle(self._lib, self.cfg, self.bundle)

        self.gamepad_velocity_limits: dict[str, PostureVelocityLimits] = (
            dict(self.cfg.gamepad_velocity_limits)
            if self.cfg.gamepad_velocity_limits
            else default_gamepad_velocity_limits(
                {k: tuple((float(a), float(b)) for a, b in v) for k, v in self.bundle.twist_ranges.items()},  # type: ignore[misc]
                biped_reverse_mps=self.cfg.biped_reverse_mps,
            )
        )

        # For sim/twin targets, attach LocalSimTransport or TwinDeployTransport via C callback bridge
        self._sim_transport: RobotHardwareInterface | None = None
        self._cb_refs: list[Any] = []
        self._cb_last_buf: bytes = b""
        sim_cbs_ptr = None
        if self.target != "real":
            if transport is not None:
                self._sim_transport = transport
            elif self.target == "twin":
                self._sim_transport = TwinDeployTransport(
                    self.cfg, twin_target=self.twin_target, head_backlash=head_backlash
                )
            else:
                self._sim_transport = LocalSimTransport(self.cfg, head_backlash=head_backlash)
            self._sim_callbacks = self._make_sim_callbacks(self._sim_transport)
            sim_cbs_ptr = ctypes.byref(self._sim_callbacks)

        self._mask_tail = (self.target != "real") and isinstance(
            self._sim_transport, (LocalSimTransport, TwinDeployTransport)
        )

        eng_cfg = self._build_engine_config_dict()
        self._engine_handle = self._lib.pikachu_engine_create(
            json.dumps(eng_cfg, ensure_ascii=False).encode("utf-8"),
            self._bundle_handle,
            sim_cbs_ptr,
        )
        if not self._engine_handle:
            self._lib.pikachu_bundle_destroy(self._bundle_handle)
            self._bundle_handle = None
            raise RuntimeError(f"pikachu_engine_create failed: {_last_err(self._lib)}")

        self.transport = _CppTransportProxy(self, is_real=(self.target == "real"), sim_transport=self._sim_transport)
        self.fsm = _CppFsmProxy(self)
        self.blackbox = BlackboxRecorder(
            self.cfg.recordings_dir,
            joint_names=self.bundle.joint_names,
            max_frames=self.cfg.ring_buffer_frames,
        )
        self._pump_stop = threading.Event()
        self._pump_thread: threading.Thread | None = None
        self._mirror_thread: threading.Thread | None = None

    def _make_sim_callbacks(self, tr: RobotHardwareInterface) -> _PikachuSimCallbacks:
        def _keep_bytes(b: bytes, out_ptr) -> int:
            self._cb_last_buf = b
            out_ptr[0] = ctypes.c_char_p(self._cb_last_buf)
            return 0

        def cb_read(_ud, out_ptr):
            try:
                if not tr.is_open:
                    tr.open()
                snap = tr.read_snapshot()
                return _keep_bytes(_snapshot_to_bridge_json(self.cfg, snap), out_ptr)
            except Exception:
                return -1

        def cb_step(_ud, req_c, out_ptr):
            try:
                req = json.loads(req_c.decode("utf-8"))
                snap = tr.send_mit_batch(
                    req.get("dm_commands", {}),
                    servo_targets=req.get("servo_targets", {}),
                    servo_mode=str(req.get("servo_mode", "hold_zero")),
                    servo_runtime_ms=int(req.get("servo_runtime_ms", 25)),
                    torque_scale=1.0,
                    substeps=int(req.get("substeps", 1)),
                )
                return _keep_bytes(_snapshot_to_bridge_json(self.cfg, snap), out_ptr)
            except Exception:
                return -1

        def cb_enable(_ud, req_c, out_ptr):
            try:
                req = json.loads(req_c.decode("utf-8"))
                names = req.get("joint_names") or None
                tr.enable_motors(names)
                return _keep_bytes(b"{}", out_ptr)
            except Exception:
                return -1

        def cb_disable(_ud, req_c, out_ptr):
            try:
                req = json.loads(req_c.decode("utf-8"))
                snap = tr.disable_all(repeats=int(req.get("repeats", 3)))
                return _keep_bytes(_snapshot_to_bridge_json(self.cfg, snap), out_ptr)
            except Exception:
                return -1

        def cb_servo_tq(_ud, req_c, out_ptr):
            try:
                req = json.loads(req_c.decode("utf-8"))
                tr.set_servo_torque(None, bool(req.get("enabled", False)))
                return _keep_bytes(b"{}", out_ptr)
            except Exception:
                return -1

        def cb_reset(_ud, req_c, out_ptr):
            try:
                req = json.loads(req_c.decode("utf-8"))
                snap = tr.reset_sim(str(req.get("posture", "biped")))
                return _keep_bytes(_snapshot_to_bridge_json(self.cfg, snap), out_ptr)
            except Exception:
                return -1

        f_read = _SimReadCb(cb_read)
        f_step = _SimReqCb(cb_step)
        f_en = _SimReqCb(cb_enable)
        f_dis = _SimReqCb(cb_disable)
        f_sv = _SimReqCb(cb_servo_tq)
        f_rst = _SimReqCb(cb_reset)
        self._cb_refs = [f_read, f_step, f_en, f_dis, f_sv, f_rst]
        return _PikachuSimCallbacks(
            user_data=None,
            read_snapshot=f_read,
            send_mit_batch=f_step,
            enable_motors=f_en,
            disable_all=f_dis,
            set_servo_torque=f_sv,
            reset_sim=f_rst,
        )

    def _build_engine_config_dict(self) -> dict[str, Any]:
        base_map, _ = load_drive_mapping(DEFAULT_GAMEPAD_CONFIG_PATH)
        joints_arr = []
        for j in self.cfg.joints:
            cal = self.cfg.dspower_cal.get(j.name, {}) if j.is_servo else {}
            anchor = cal.get("anchor_ticks")
            offset = cal.get("offset_deg")
            cal_ok = bool(
                j.is_servo
                and cal.get("id") == j.servo_id
                and isinstance(anchor, (int, float))
                and 0 <= anchor <= 4095
                and offset is not None
                and math.isfinite(float(offset))
            )
            ml = None
            if j.mit_limits is not None:
                ml = {
                    "p_max": float(j.mit_limits.p_max),
                    "v_max": float(j.mit_limits.v_max),
                    "t_max": float(j.mit_limits.t_max),
                    "kp_min": float(j.mit_limits.kp_min),
                    "kp_max": float(j.mit_limits.kp_max),
                    "kd_min": float(j.mit_limits.kd_min),
                    "kd_max": float(j.mit_limits.kd_max),
                }
            joints_arr.append({
                "real_idx": int(j.real_idx),
                "policy_idx": int(j.policy_idx),
                "name": j.name,
                "mjcf_name": j.mjcf_name,
                "zh_name": j.zh_name,
                "group": j.group,
                "bus": j.bus,
                "channel": int(j.channel or 0),
                "actuator": j.actuator,
                "is_dm_motor": bool(j.is_dm_motor),
                "is_servo": bool(j.is_servo),
                "tx_id": int(j.tx_id or 0),
                "rx_id": int(j.rx_id or 0),
                "servo_id": int(j.servo_id or 0),
                "direction": int(j.direction),
                "motor_zero_rad": float(j.motor_zero_rad),
                "external_ratio": float(j.external_ratio),
                "counts_per_turn": float(j.counts_per_turn),
                "verified_direction": bool(j.verified_direction),
                "verified_zero": bool(j.verified_zero),
                "mit_limits": ml,
                "soft_limit_rad": [float(j.soft_limit_rad[0]), float(j.soft_limit_rad[1])],
                "jnt_range_rad": [float(j.jnt_range_rad[0]), float(j.jnt_range_rad[1])],
                "default_pos_biped": float(j.default_pos_biped),
                "default_pos_crawl": float(j.default_pos_crawl),
                "default_pos_prone": float(j.default_pos_prone),
                "kp_nom": float(j.kp_nom),
                "kd_nom": float(j.kd_nom),
                "effort_limit_nm": float(j.effort_limit_nm),
                "damping_kd": float(j.damping_kd),
                "urdf_axis": [float(v) for v in j.urdf_axis],
                "servo_cal_valid": cal_ok,
                "servo_anchor_ticks": float(anchor) if cal_ok else 2048.0,
                "servo_offset_deg": float(offset) if cal_ok else 0.0,
            })

        buses_arr = []
        for bname, bcfg in self.cfg.buses.items():
            if bname == "servo_bus":
                continue
            buses_arr.append({
                "name": bname,
                "serial": str(bcfg.get("serial", "")).strip(),
                "device_index": int(bcfg.get("device_index", 0)),
                "channels": [int(c) for c in bcfg.get("channels", [0, 1])],
                "canfd": bool(bcfg.get("canfd", False)),
                "brs": bool(bcfg.get("brs", False)),
                "can_bitrate": int(bcfg.get("can_bitrate", 1_000_000)),
                "data_bitrate": int(bcfg.get("data_bitrate", 5_000_000)),
                "enable_termination": bool(bcfg.get("enable_termination", True)),
                "low_latency": bool(bcfg.get("low_latency", True)),
            })

        sbus = self.cfg.buses.get("servo_bus", {})
        saf = self.cfg.safety
        return {
            "target": self.target,
            "real_limits": self.real_limits,
            "enable_gamepad": self.enable_gamepad,
            "mask_tail": self._mask_tail,
            "policy_freq_hz": float(self.cfg.policy_freq_hz),
            "low_level_freq_hz": float(self.cfg.low_level_freq_hz),
            "servo_freq_hz": float(self.cfg.servo_freq_hz),
            "deploy_mode": self.deploy_mode,
            "servo_mode": self.servo_mode,
            "torque_scale": float(self.torque_scale),
            "biped_reverse_mps": float(self.cfg.biped_reverse_mps),
            "auto_flush_on_estop": bool(self.cfg.auto_flush_on_estop),
            "joints": joints_arr,
            "buses": buses_arr,
            "imu": {
                "port": str(self.cfg.imu_cfg.get("port", "/dev/usb_imu")),
                "baudrate": int(self.cfg.imu_cfg.get("baudrate", 921600)),
                "mount_rpy_deg": [float(v) for v in self.cfg.imu_cfg.get("mount_rpy_deg", [0.0, 0.0, 0.0])],
            },
            "servo_bus": {
                "port": str(sbus.get("port", "/dev/ds_ttl")),
                "baudrate": int(sbus.get("baudrate", 115200)),
                "freq_hz": float(self.cfg.servo_freq_hz),
            },
            "safety": {k: getattr(saf, k) for k in saf.__dataclass_fields__},
            "vel_biped": self.gamepad_velocity_limits["biped"].to_dict(),
            "vel_crawl": self.gamepad_velocity_limits["crawl"].to_dict(),
            "motion_bindings": self.cfg.gamepad_motion_bindings.to_dict(),
            "gamepad_mapping": {
                "forward_axis": int(base_map.forward_axis),
                "lateral_axis": int(base_map.lateral_axis),
                "turn_axis": int(base_map.turn_axis),
                "deadzone": float(base_map.deadzone),
                "filter_alpha": 1.0,
                "ramp_seconds": float(self.gamepad_velocity_limits["biped"].ramp_seconds),
            },
        }

    # ------------------------------------------------------------------
    # Internal C ABI helpers
    # ------------------------------------------------------------------
    def _cmd(self, payload: dict[str, Any]) -> dict[str, Any]:
        if not self._engine_handle:
            raise RuntimeError("C++ 引擎已关闭")
        ptr = self._lib.pikachu_engine_command(
            self._engine_handle, json.dumps(payload, ensure_ascii=False).encode("utf-8")
        )
        return _take_c_json(self._lib, ptr)

    def _get_raw_telemetry(self) -> dict[str, Any]:
        if not self._engine_handle:
            return {}
        ptr = self._lib.pikachu_engine_get_telemetry_json(self._engine_handle)
        return _take_c_json(self._lib, ptr)

    # ------------------------------------------------------------------
    # Process safety hooks & Blackbox pump
    # ------------------------------------------------------------------
    def _install_hooks(self) -> None:
        if self._hooks_installed or not self.install_process_hooks:
            return
        self._hooks_installed = True
        atexit.register(self._atexit_estop)
        if threading.current_thread() is threading.main_thread():
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                try:
                    self._prev_sig_handlers[sig] = signal.getsignal(sig)

                    def _h(signum, frame, _s=sig):
                        try:
                            if self._engine_handle:
                                self._lib.pikachu_engine_emergency_stop(
                                    self._engine_handle, f"收到系统信号 signal={signum}，立即关闭电机使能".encode("utf-8")
                                )
                        except Exception:
                            pass
                        prev = self._prev_sig_handlers.get(_s)
                        if callable(prev):
                            prev(signum, frame)
                        elif prev == signal.SIG_DFL:
                            signal.signal(_s, signal.SIG_DFL)
                            signal.raise_signal(_s)

                    signal.signal(sig, _h)
                except (ValueError, OSError):
                    pass

    def _uninstall_hooks(self) -> None:
        if not self._hooks_installed:
            return
        self._hooks_installed = False
        try:
            atexit.unregister(self._atexit_estop)
        except Exception:
            pass
        if threading.current_thread() is threading.main_thread():
            for sig, prev in self._prev_sig_handlers.items():
                try:
                    signal.signal(sig, prev)
                except Exception:
                    pass
        self._prev_sig_handlers.clear()

    def _atexit_estop(self) -> None:
        if self._engine_handle:
            try:
                self._lib.pikachu_engine_emergency_stop(
                    self._engine_handle, "进程退出 (atexit)，自动关闭电机使能".encode("utf-8")
                )
            except Exception:
                pass

    def _pump_loop(self) -> None:
        """Drain C++ blackbox ring buffer & structured logs at ~20 Hz off the RT loop."""
        while not self._pump_stop.is_set():
            try:
                self._drain_once()
            except Exception:
                pass
            self._pump_stop.wait(0.05)

    def _drain_once(self) -> None:
        if not self._engine_handle:
            return
        self._lib.pikachu_engine_set_blackbox_healthy(self._engine_handle, 1 if self.blackbox.healthy else 0)
        # Drain logs
        lptr = self._lib.pikachu_engine_drain_logs_json(self._engine_handle, 128)
        if lptr:
            evs = _take_c_json(self._lib, lptr)
            for ev in evs:
                self.blackbox.log_event(ev.get("level", "INFO"), ev.get("source", "cpp"), ev.get("message", ""))
        # Drain blackbox frames
        fptr = self._lib.pikachu_engine_drain_blackbox_json(self._engine_handle, 512)
        if fptr:
            frames = _take_c_json(self._lib, fptr)
            for f in frames:
                self.blackbox.record_frame(
                    t_s=float(f["t_s"]),
                    fsm_state=str(f["fsm_state"]),
                    active_policy=str(f["active_policy"]),
                    q_policy=np.asarray(f["q"], dtype=np.float32),
                    dq_policy=np.asarray(f["dq"], dtype=np.float32),
                    tau_policy=np.asarray(f["tau"], dtype=np.float32),
                    q_target_policy=np.asarray(f["q_target"], dtype=np.float32),
                    imu_quat_wxyz=np.asarray(f["imu_quat_wxyz"], dtype=np.float64),
                    imu_gyro_b=np.asarray(f["imu_gyro_b"], dtype=np.float64),
                    imu_acc_b=np.asarray(f["imu_acc_b"], dtype=np.float64),
                    cmd_vel=np.asarray(f["cmd_vel"], dtype=np.float32),
                    t_mos_policy=np.asarray(f["t_mos"], dtype=np.float32),
                    t_rotor_policy=np.asarray(f["t_rotor"], dtype=np.float32),
                    err_policy=np.asarray(f["err"], dtype=np.int32),
                    estop_active=bool(f["estop_active"]),
                    reason=str(f["reason"]),
                    kp_policy=np.asarray(f["kp"], dtype=np.float32),
                    kd_policy=np.asarray(f["kd"], dtype=np.float32),
                    dq_target_policy=np.asarray(f["dq_target"], dtype=np.float32),
                    tau_ff_policy=np.asarray(f["tau_ff"], dtype=np.float32),
                    data_age_ms=np.asarray(f["data_age_ms"], dtype=np.float32),
                    imu_age_ms=float(f["imu_age_ms"]),
                    servo_ticks=tuple(int(x) for x in f["servo_ticks"]),
                    servo_torque=tuple(bool(x) for x in f["servo_torque"]),
                    servo_passive=bool(f["servo_passive"]),
                )

    def _mirror_loop(self) -> None:
        dt = 1.0 / max(self.cfg.mirror_twin_hz, 5.0)
        while not self._pump_stop.is_set():
            if self.mirror_twin and self.target != "twin":
                snap = self.latest_snapshot
                tel = self._get_raw_telemetry()
                if snap is not None and tel.get("joints"):
                    q_tgt = [math.radians(j["q_des_deg"]) for j in sorted(tel["joints"], key=lambda x: x["policy_idx"])]
                    self.mirror_ok = push_twin_mirror_frame(
                        self.twin_target,
                        {
                            "label": f"cpp_{self.target}_{tel.get('fsm', {}).get('state', 'IDLE')}",
                            "base_pos_w": [0.0, 0.0, 0.45] if snap.base_pos_w is None else [float(v) for v in snap.base_pos_w],
                            "quat_wxyz": [float(v) for v in snap.imu.quat_wxyz],
                            "q_policy": [float(v) for v in snap.q_policy],
                            "dq_policy": [float(v) for v in snap.dq_policy],
                            "tau_policy": [float(v) for v in snap.tau_policy],
                            "q_target_policy": q_tgt,
                        },
                    )
            self._pump_stop.wait(dt)

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def open(self) -> HardwareSnapshot:
        if self._sim_transport is not None and not self._sim_transport.is_open:
            self._sim_transport.open()
        rc = self._lib.pikachu_engine_open(self._engine_handle)
        if rc != 0:
            raise RuntimeError(_last_err(self._lib))
        self._opened = True
        return self.latest_snapshot  # type: ignore[return-value]

    def start_loops(self) -> None:
        if self._started:
            return
        self.open()
        self._install_hooks()
        rc = self._lib.pikachu_engine_start_loops(self._engine_handle)
        if rc != 0:
            raise RuntimeError(_last_err(self._lib))
        self._started = True
        self._pump_stop.clear()
        self._pump_thread = threading.Thread(target=self._pump_loop, name="cpp-bb-pump", daemon=True)
        self._pump_thread.start()
        if self.mirror_twin:
            self._ensure_mirror_thread()

    def _ensure_mirror_thread(self) -> None:
        if self._mirror_thread is not None and self._mirror_thread.is_alive():
            return
        self._mirror_thread = threading.Thread(target=self._mirror_loop, name="cpp-twin-mirror", daemon=True)
        self._mirror_thread.start()

    def stop(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._pump_stop.set()
        if self._engine_handle:
            try:
                self._lib.pikachu_engine_stop(self._engine_handle)
            except Exception:
                pass
        for thr in (self._pump_thread, self._mirror_thread):
            if thr is not None:
                thr.join(timeout=1.5)
        self._pump_thread = None
        self._mirror_thread = None
        try:
            self._drain_once()
        except Exception:
            pass
        self._started = False
        self._opened = False
        self._uninstall_hooks()
        try:
            self.blackbox.stop_and_flush(flush_reason="runtime_stop")
        finally:
            if self._sim_transport is not None:
                try:
                    self._sim_transport.close()
                except Exception:
                    pass
            if self._engine_handle:
                self._lib.pikachu_engine_destroy(self._engine_handle)
                self._engine_handle = None
            if self._bundle_handle:
                self._lib.pikachu_bundle_destroy(self._bundle_handle)
                self._bundle_handle = None

    # ------------------------------------------------------------------
    # Properties & safety checks
    # ------------------------------------------------------------------
    @property
    def latest_snapshot(self) -> HardwareSnapshot | None:
        if not self._engine_handle:
            return None
        ptr = self._lib.pikachu_engine_get_snapshot_json(self._engine_handle)
        if not ptr:
            return None
        doc = _take_c_json(self._lib, ptr)
        return _snapshot_from_cpp_json(self.cfg, doc)

    @property
    def disable_error(self) -> str:
        return str(self._get_raw_telemetry().get("disable_error", ""))

    @property
    def micro_passed(self) -> set[str]:
        return set(self._get_raw_telemetry().get("micro_passed", []))

    def clear_micro_passed(self) -> None:
        if self._engine_handle:
            self._cmd({"op": "clear_micro_passed"})

    def operator_heartbeat(self) -> None:
        if self._engine_handle:
            self._lib.pikachu_engine_operator_heartbeat(self._engine_handle)

    def emergency_stop(self, reason: str = "操作员触发紧急急停") -> float:
        if not self._engine_handle:
            return 0.0
        lat = float(self._lib.pikachu_engine_emergency_stop(self._engine_handle, reason.encode("utf-8")))
        self._drain_once()
        if self.cfg.auto_flush_on_estop:
            try:
                self.blackbox.request_flush(flush_reason=f"estop: {reason[:40]}")
            except Exception:
                pass
        self.blackbox.flush_software_log_async()
        return lat

    def clear_estop(self) -> None:
        self._cmd({"op": "clear_estop"})

    def validate_feedback(self, snap: HardwareSnapshot | None, *, require_disabled: bool = False) -> None:
        if snap is None:
            raise RuntimeError("未收到传感器反馈")
        saf = self.cfg.safety
        elapsed = (time.monotonic() - snap.timestamp_s) * 1000.0
        if not 0 <= elapsed <= saf.can_timeout_ms or snap.dm_online_count != len(self.cfg.dm_joints):
            raise RuntimeError("电机反馈缺失或过期")
        if require_disabled and any(m.enabled for m in snap.dm_motors.values()):
            raise RuntimeError("电机尚未全部确认失能")

    def _check_real_auth_and_firmware(self, action: str, names: list[str] | None = None) -> None:
        if self.target != "real":
            return
        if self._authorize_real is None:
            raise RuntimeError("实机运动仅允许在现场工作台逐级确认")
        self._authorize_real(action)
        if action in ("damping", "stand_up", "static_test", "micro_step") and not self.fsm.state.is_armed:
            targets = [j.name for j in self.cfg.dm_joints] if names is None else names
            for name in targets:
                regs = self.transport.read_motor_registers(name)
                err = firmware_timeout_error(self.cfg, name, regs, real=True)
                if err:
                    raise RuntimeError(f"{name}: {err}")

    # ------------------------------------------------------------------
    # Operator controls
    # ------------------------------------------------------------------
    def set_deploy_mode(self, mode: str) -> str:
        self._cmd({"op": "set_deploy_mode", "mode": mode})
        self.deploy_mode = mode
        return self.deploy_mode

    def set_servo_mode(self, mode: str) -> str:
        self._cmd({"op": "set_servo_mode", "mode": mode})
        self.servo_mode = mode
        return self.servo_mode

    def set_mirror_twin(self, enabled: bool) -> bool:
        self.mirror_twin = bool(enabled)
        if self.mirror_twin and self._started:
            self._ensure_mirror_thread()
        return self.mirror_twin

    def set_bypass_policy_guard(self, enabled: bool) -> bool:
        self._cmd({"op": "set_bypass_policy_guard", "enabled": bool(enabled)})
        return bool(enabled)

    def enter_damping(self) -> None:
        self._check_real_auth_and_firmware("damping")
        self._lib.pikachu_engine_set_blackbox_healthy(self._engine_handle, 1 if self.blackbox.healthy else 0)
        self._cmd({"op": "enter_damping"})

    def enter_stand_up(
        self,
        *,
        pose_name: str = "biped",
        duration_s: float | None = None,
        auto_enter_rl: bool = False,
        pose_tol_deg: float = 5.0,
        static_test: bool = False,
        slow_pd_mode: bool = False,
    ) -> dict[str, Any]:
        self._check_real_auth_and_firmware("static_test" if static_test else "stand_up")
        self._lib.pikachu_engine_set_blackbox_healthy(self._engine_handle, 1 if self.blackbox.healthy else 0)
        overflows: list[dict[str, Any]] = []
        if pose_name in ("crawl", "crawl_clamped", "crawl_raw"):
            _, overflows = self.cfg.compute_crawl_pose()
        elif pose_name == "prone":
            _, overflows = self.cfg.compute_prone_pose()
        res = self._cmd({
            "op": "enter_stand_up",
            "pose_name": pose_name,
            "duration_s": float(duration_s or 0.0),
            "auto_enter_rl": bool(auto_enter_rl),
            "pose_tol_deg": float(pose_tol_deg),
            "static_test": bool(static_test),
            "slow_pd_mode": bool(slow_pd_mode),
        })
        return {
            "pose_name": res["pose_name"],
            "duration_s": res["duration_s"],
            "auto_enter_rl": bool(res["auto_enter_rl"]),
            "overflows": overflows,
        }

    def enter_rl_policy(self, *, require_static_pose: bool = True, posture: str | None = None) -> dict[str, Any]:
        self._check_real_auth_and_firmware("rl_policy")
        self._lib.pikachu_engine_set_blackbox_healthy(self._engine_handle, 1 if self.blackbox.healthy else 0)
        res = self._cmd({
            "op": "enter_rl_policy",
            "require_static_pose": bool(require_static_pose),
            "posture": str(posture or ""),
        })
        return {"start_posture": res["start_posture"]}

    def start_micro_step(self, joint_name: str) -> dict[str, Any]:
        self._check_real_auth_and_firmware("micro_step", [joint_name])
        res = self._cmd({"op": "start_micro_step", "joint": joint_name})
        return {"joint_name": res["joint_name"], "amp_deg": res["amp_deg"], "duration_s": res["duration_s"]}

    def reset_simulation(self, posture: str = "biped") -> HardwareSnapshot:
        self._cmd({"op": "reset_sim", "posture": posture})
        self.sim_suspended = posture.endswith("_suspended")
        return self.latest_snapshot  # type: ignore[return-value]

    def set_manual_cmd_vel(self, vx: float, vy: float, wz: float) -> None:
        self._cmd({"op": "set_manual_cmd_vel", "vx": float(vx), "vy": float(vy), "wz": float(wz)})

    def walk_briefly(self, *, reverse: bool = False) -> None:
        self._cmd({"op": "walk_briefly", "reverse": bool(reverse)})

    def request_posture_switch(self, posture: str) -> None:
        self._cmd({"op": "request_posture", "posture": posture})

    def toggle_posture_switch(self) -> str:
        return str(self._cmd({"op": "toggle_posture"})["target"])

    def trigger_motion(self, skill_spec: str, *, source: str = "上位机") -> dict[str, Any]:
        res = self._cmd({"op": "trigger_motion", "skill": skill_spec, "source": source})
        return {"code": res["code"], "name": res["name"], "label_zh": res["label_zh"], "group": res["group"]}

    def stop_motion(self, *, source: str = "上位机") -> bool:
        return bool(self._cmd({"op": "stop_motion", "source": source})["stopped"])

    def trigger_power(self, command: str = "toggle", *, source: str = "B键") -> dict[str, Any]:
        res = self._cmd({"op": "trigger_power", "command": command, "source": source})
        return {"command": command, "phase": res["phase"]}

    def trigger_recovery(self, *, source: str = "上位机") -> dict[str, Any]:
        res = self._cmd({"op": "trigger_recovery", "source": source})
        return {"phase": res["phase"]}

    def refresh_gamepad(self) -> dict[str, Any]:
        res = self._cmd({"op": "gamepad_refresh"})
        return {"connected": bool(res.get("connected")), "name": str(res.get("name", "")), "error": str(res.get("error", ""))}

    def update_gamepad_tuning(
        self,
        *,
        deadzone: float | None = None,
        filter_alpha: float | None = None,
        ramp_seconds: float | None = None,
    ) -> dict[str, Any]:
        self._cmd({
            "op": "gamepad_tuning",
            "deadzone": -1.0 if deadzone is None else float(deadzone),
            "filter_alpha": -1.0 if filter_alpha is None else float(filter_alpha),
            "ramp_seconds": -1.0 if ramp_seconds is None else float(ramp_seconds),
        })
        gp = self._get_raw_telemetry().get("gamepad", {})
        return {"deadzone": gp.get("deadzone", 0.12), "filter_alpha": gp.get("filter_alpha", 1.0), "ramp_seconds": gp.get("ramp_seconds", 0.8)}

    def get_gamepad_velocity_limits_dict(self) -> dict[str, Any]:
        tr = self.cfg.twist_ranges or {
            k: tuple((float(a), float(b)) for a, b in v) for k, v in self.bundle.twist_ranges.items()
        }
        return {
            "biped": self.gamepad_velocity_limits["biped"].to_dict(),
            "crawl": self.gamepad_velocity_limits["crawl"].to_dict(),
            "model_max": {
                k: {
                    "vx_fwd": round(float(tr[k][0][1]), 3),
                    "vx_rev": round(abs(float(tr[k][0][0])), 3),
                    "vy_max": round(min(abs(float(tr[k][1][0])), float(tr[k][1][1])), 3),
                    "wz_max": round(min(abs(float(tr[k][2][0])), float(tr[k][2][1])), 3),
                }
                for k in ("biped", "crawl")
            },
            "profile": "trapezoid",
            "config_path": str(self.cfg.gamepad_velocity_path),
        }

    def update_gamepad_velocity_limits(
        self,
        payload: dict[str, Any],
        *,
        save: bool = False,
        reset_defaults: bool = False,
    ) -> dict[str, Any]:
        tr = self.cfg.twist_ranges or {
            k: tuple((float(a), float(b)) for a, b in v) for k, v in self.bundle.twist_ranges.items()
        }
        if reset_defaults:
            updated = default_gamepad_velocity_limits(tr, biped_reverse_mps=self.cfg.biped_reverse_mps)
        else:
            updated = dict(self.gamepad_velocity_limits)
            for posture in ("biped", "crawl"):
                if posture in payload and isinstance(payload[posture], dict):
                    updated[posture] = clamp_posture_velocity_limits(posture, payload[posture], tr, updated[posture])
        saved_path = None
        if save:
            updated, saved_path = save_gamepad_velocity_limits(
                updated, tr, path=self.cfg.gamepad_velocity_path, biped_reverse_mps=self.cfg.biped_reverse_mps
            )
        self._cmd({
            "op": "set_velocity_limits",
            "biped": updated["biped"].to_dict(),
            "crawl": updated["crawl"].to_dict(),
        })
        self.gamepad_velocity_limits = updated
        self.cfg.gamepad_velocity_limits = dict(updated)
        out = self.get_gamepad_velocity_limits_dict()
        out["saved"] = bool(save)
        if saved_path is not None:
            out["saved_path"] = str(saved_path)
        return out

    def run_shadow_inference_eval(
        self,
        *,
        posture: str = "biped",
        duration_s: float = 2.0,
        sample_hz: float = 50.0,
    ) -> dict[str, Any]:
        """Run isolated open-loop shadow inference using an isolated C++ PolicyStack on live snapshots."""
        if posture not in ("biped", "crawl", "quad", "getup", "prone"):
            raise ValueError("请选择开机(Getup)、四足或双足姿态")
        posture_norm = "getup" if posture in ("getup", "prone") else ("crawl" if posture in ("crawl", "quad") else "biped")
        if posture_norm == "getup" and not (self.bundle.has_extended("getup_getdown") or self.bundle.has_extended("getup")):
            raise RuntimeError("当前模型包未包含开机起身模型")
        initial_state = self.fsm.state
        if initial_state not in (DeployState.IDLE, DeployState.DAMPING, DeployState.STAND_UP) or self.fsm.micro_step:
            raise RuntimeError("仅在只读、纯阻尼或静态保持时可评估")
        n_frames = max(10, min(500, int(round(float(duration_s) * float(sample_hz)))))
        dt = 1.0 / max(10.0, float(sample_hz))

        # Reuse isolated Python policy_core for shadow eval (read-only offline audit, never touches live RT loop)
        from policy_core.extended_orchestrator import ExtendedPolicyOrchestrator
        from policy_core.gating import GateConfig, GatedController
        from policy_core.math_utils import projected_gravity
        from policy_core.safety import SafetyPolicy
        from runtime.obs_adapter import ObsAdapter

        start_posture = "quad" if posture_norm in ("crawl", "getup") else "biped"
        shadow_base = GatedController(
            self.bundle, GateConfig(match_reference_duration=True, handoff_blend_steps=15),
            start_posture=start_posture, transitions_yaml=self.bundle.default_transitions_yaml,
        )
        shadow_gated: Any = ExtendedPolicyOrchestrator(shadow_base, self.bundle) if posture_norm == "getup" else shadow_base
        shadow_safety = SafetyPolicy(
            shadow_gated, joint_names=self.bundle.joint_names, effort_limits=self.cfg.effort_limits_policy,
            dt=self.bundle.step_dt, safety_yaml=self.bundle.default_safety_yaml,
            head_yaw_lock=(self.servo_mode == "hold_zero"),
        )
        shadow_safety.restart()
        obs_adapter = ObsAdapter(self.cfg)
        cmd_zero = np.zeros(3, dtype=np.float64)

        q_real_arr, dq_real_arr, q_tgt_arr, imu_q_arr, imu_g_arr, imu_a_arr, t_arr, protected, torque_arr = (
            [], [], [], [], [], [], [], [], []
        )
        safety_reasons: list[str] = []
        imu_online_cnt = 0
        dm_online_cnt = 0
        shadow_getup_armed = False
        t0 = time.monotonic()

        for i in range(n_frames):
            if self.fsm.state != initial_state:
                raise RuntimeError("状态变化，已中止影子采样")
            snap = self.latest_snapshot
            if snap is None:
                raise RuntimeError("等待实时反馈")
            if posture_norm == "getup" and not shadow_getup_armed:
                shadow_gated.request_startup(allow_recovery=False, source="影子评估", seed_q=snap.q_policy, force_from_prone=True)
                shadow_getup_armed = True
            mode = shadow_gated.active_mode
            active_default = (
                self.bundle.controllers["biped"].default_joint_pos if mode == "biped"
                else self.bundle.controllers["crawl"].default_joint_pos
            )
            rstate = obs_adapter.build_robot_state(
                snap, step_index=i, servo_mode=self.servo_mode,
                active_default_pos=active_default, mask_unmounted_tail=self._mask_tail,
            )
            target_q, kp_s, _kd_s, _zt = shadow_safety.step(rstate, cmd_zero)
            protected.append(bool(shadow_safety.monitor.latched or kp_s == 0.0))
            if protected[-1] and (i == 0 or not protected[-2]):
                safety_reasons.append(f"第 {i + 1} 帧 {shadow_safety.monitor.reason or '阻尼保护'}")
            torque_arr.append(snap.tau_policy.copy())
            if snap.imu.online:
                imu_online_cnt += 1
            if snap.dm_online_count == len(self.cfg.dm_joints):
                dm_online_cnt += 1
            q_real_arr.append(snap.q_policy.astype(np.float32).copy())
            dq_real_arr.append(snap.dq_policy.astype(np.float32).copy())
            q_tgt_arr.append(np.asarray(target_q, dtype=np.float32).copy())
            imu_q_arr.append(np.asarray(snap.imu.quat_wxyz, dtype=np.float32).copy())
            imu_g_arr.append(np.asarray(snap.imu.gyro_rad_s, dtype=np.float32).copy())
            imu_a_arr.append(np.asarray(snap.imu.acc_m_s2, dtype=np.float32).copy())
            t_arr.append(time.monotonic() - t0)
            rem = (t0 + (i + 1) * dt) - time.monotonic()
            if rem > 0.001:
                time.sleep(min(rem, dt))

        q_real_m = np.stack(q_real_arr, axis=0)
        q_tgt_m = np.stack(q_tgt_arr, axis=0)
        imu_q_m = np.stack(imu_q_arr, axis=0)
        expected = (
            projected_gravity(np.asarray(self.bundle.init_states["prone"]["rot_wxyz"], dtype=np.float64))
            if posture_norm == "getup" and "prone" in self.bundle.init_states
            else shadow_gated.reference_gravity()
        )
        rec_dir = self.cfg.recordings_dir
        rec_dir.mkdir(parents=True, exist_ok=True)
        fname = f"shadow_cpp_{posture_norm}_{time.strftime('%Y%m%d_%H%M%S')}_{time.time_ns() % 1_000_000_000:09d}.npz"
        np.savez_compressed(
            rec_dir / fname,
            t_s=np.asarray(t_arr, dtype=np.float64),
            q_policy=q_real_m,
            dq_policy=np.stack(dq_real_arr, axis=0),
            q_target_shadow=q_tgt_m,
            tau_policy=np.stack(torque_arr),
            joint_names=self.bundle.joint_names,
            protected=np.array(protected),
            expected_gravity=expected,
            servo_mode=self.servo_mode,
            source=snap.source,
            safety_reasons=np.asarray(safety_reasons, dtype=str),
            imu_quat_wxyz=imu_q_m,
            imu_gyro_b=np.stack(imu_g_arr, axis=0),
            imu_acc_b=np.stack(imu_a_arr, axis=0),
            posture=posture_norm,
        )
        return summarize_shadow(
            self.cfg, posture=posture_norm, q=q_real_m, targets=q_tgt_m, quat=imu_q_m,
            expected=expected, protected=np.array(protected), reasons=safety_reasons,
            imu_online=imu_online_cnt, dm_online=dm_online_cnt, duration=t_arr[-1],
            filename=fname, stale_frames=0,
        )

    # ------------------------------------------------------------------
    # Deterministic single-step (for headless tests)
    # ------------------------------------------------------------------
    def step_control_once(self, *, substeps: int = 1, sync_policy: bool = True) -> HardwareSnapshot:
        rc = self._lib.pikachu_engine_step_control_once(
            self._engine_handle, int(substeps), 1 if sync_policy else 0
        )
        if rc != 0:
            raise RuntimeError(_last_err(self._lib))
        return self.latest_snapshot  # type: ignore[return-value]

    def step_policy_once(self) -> tuple[np.ndarray, float, float]:
        q_out = np.zeros(23, dtype=np.float32)
        kp_s = ctypes.c_float(1.0)
        kd_s = ctypes.c_float(1.0)
        rc = self._lib.pikachu_engine_step_policy_once(
            self._engine_handle,
            q_out.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            ctypes.byref(kp_s),
            ctypes.byref(kd_s),
        )
        if rc != 0:
            raise RuntimeError(_last_err(self._lib))
        return q_out, float(kp_s.value), float(kd_s.value)

    # ------------------------------------------------------------------
    # Unified telemetry dict (100% Web UI compatible + C++ RT timing metrics)
    # ------------------------------------------------------------------
    def telemetry_dict(self) -> dict[str, Any]:
        doc = self._get_raw_telemetry()
        doc["mirror_twin"] = self.mirror_twin
        doc["mirror_ok"] = self.mirror_ok
        doc["blackbox"] = self.blackbox.status_dict()
        gp = doc.setdefault("gamepad", {})
        gp["motion_bindings"] = self.cfg.gamepad_motion_bindings.to_dict()
        gp["velocity_limits"] = self.get_gamepad_velocity_limits_dict()
        return doc
