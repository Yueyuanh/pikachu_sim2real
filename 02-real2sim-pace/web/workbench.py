"""Thread-safe controller backing the standalone Visual PACE Web Workbench.

Supports two seamless operating modes sharing the EXACT same `BaseRigInterface`,
trajectory schedule, 8-layer `SafetyGuard`, 200 Hz resampler, CMA-ES fitter,
held-out cross-gain validator, and guarded exporter:
  1. `twin_remote`: connects to the running Pikachu Digital Twin (`:8082` -> bridge `:8083`)
     using real-equivalent MIT motor contracts & live 3D animation.
  2. `hardware`: connects to the real dual USB2CANFD_D robot (`DMCanFDRig`), enforcing
     the on-site 7-item operator safety checklist, verified direction/zero calibration,
     and firmware register checks. STL preflight is a separate manual action.
"""

from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import shutil
import sys
import threading
import time
from typing import Any

import numpy as np
import yaml

PACE_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = PACE_DIR.parent
for _p in (str(REPO_ROOT), str(PACE_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from common.config import CALIBRATION_PATH, IDENTIFIED_PACE_PATH, load_pace_config  # noqa: E402
from common.experiment_contract import MAPPING_PATH, PROFILE_PATH, experiment_joints  # noqa: E402
from common.geometry_preflight import check_schedule_geometry  # noqa: E402
from common.hardware_io import DMCanFDRig  # noqa: E402
from common.operator_gate import REQUIRED_CHECKS, validate_operator_record  # noqa: E402
from common.trajectory import build_full_excitation_schedule  # noqa: E402
from common.twin_remote_rig import (  # noqa: E402
    TwinRemotePaceRig,
    post_twin_bridge,
    query_twin_bridge_status,
)
from evaluation.evaluate_run import evaluate_pace_run  # noqa: E402
from excitation.run_excitation import chirp_duration, run_excitation_session  # noqa: E402
from export_to_mjlab.export_identified import export_pace_results  # noqa: E402
from pace_fit.mujoco_fit import fit_dataset, validate_fit  # noqa: E402

OPERATOR_SAFETY_LOCAL_PATH = PACE_DIR / "configs" / "operator_safety.local.yaml"
DEFAULT_DATASETS_ROOT = PACE_DIR / "datasets" / "runs"
DEFAULT_FIT_ROOT = PACE_DIR / "pace_fit" / "runs"
SIM_EXPORT_DIR = REPO_ROOT / "digital_twin" / "logs" / "pace"

SIM_GROUND_TRUTH_PRESETS: dict[str, dict[str, Any]] = {
    "nominal": {
        "label": "名义参数 (轻阻尼/低摩擦/0延迟)",
        "armature_scale": 1.0,
        "damping": 0.04,
        "friction": 0.04,
        "bias": 0.0,
        "delay_steps": 0,
    },
    "realistic_real": {
        "label": "贴近实机 (中等摩擦/阻尼 + 10ms 延迟 · 推荐验证)",
        "armature_scale": 1.35,
        "damping": 0.28,
        "friction": 0.16,
        "bias": 0.012,
        "delay_steps": 2,
    },
    "heavy_challenge": {
        "label": "高阻尼高摩擦挑战 (含 20ms 延迟与 1.5° 零偏)",
        "armature_scale": 1.80,
        "damping": 0.55,
        "friction": 0.28,
        "bias": -0.026,
        "delay_steps": 4,
    },
}

OPERATOR_CHECK_LABELS: dict[str, str] = {
    "torso_rigidly_supported": "躯干已通过移位机/双后撑杆刚性悬空固定且离地 > 25 cm",
    "passive_joints_fixed_at_chirp_centers": "本次未参与测试的其余关节已固定在 PACE 中性角，不会晃动干涉",
    "physical_estop_tested": "现场实体急停拍钮触手可及，且已确认可立即切断电机供电",
    "motor_watchdog_tested": "已核对电机 TIMEOUT 停发看门狗非零并完成断链保护测试",
    "normal_disable_supported": "已确认正常失能 (0xFD) 后工装能稳定承重，不会砸地或撞击",
    "workspace_and_cables_clear": "周边工作空间与 CAN/电源线束已理顺，运动全程无拉扯或障碍物",
    "digital_twin_acceptance_reviewed": "已在 8082 数字孪生仿真模式完整预演动作与曲线，确认无干涉无异常",
}

ALLOWED_GROUPS: tuple[tuple[str, str, list[str]], ...] = (
    ("leg_l", "左腿 5 关节 (lower/ch0)", ["left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee", "left_ankle_pitch"]),
    ("leg_r", "右腿 5 关节 (lower/ch1)", ["right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee", "right_ankle_pitch"]),
    ("arm_l", "左臂 4 关节 (upper/ch0)", ["left_arm_pitch", "left_arm_roll", "left_arm_yaw", "left_elbow"]),
    ("arm_r", "右臂 4 关节 (upper/ch1)", ["right_arm_pitch", "right_arm_roll", "right_arm_yaw", "right_elbow"]),
    ("head_dm", "头部 2 关节 (upper/ch1)", ["head_pitch", "head_roll"]),
    ("legs_10", "双腿 10 关节 (下半身)", ["left_hip_pitch", "left_hip_roll", "left_hip_yaw", "left_knee", "left_ankle_pitch", "right_hip_pitch", "right_hip_roll", "right_hip_yaw", "right_knee", "right_ankle_pitch"]),
    ("arms_8", "双臂 8 关节 (上半身不含头)", ["left_arm_pitch", "left_arm_roll", "left_arm_yaw", "left_elbow", "right_arm_pitch", "right_arm_roll", "right_arm_yaw", "right_elbow"]),
    ("arms_head_10", "双臂+头部 10 关节 (上半身)", ["left_arm_pitch", "left_arm_roll", "left_arm_yaw", "left_elbow", "right_arm_pitch", "right_arm_roll", "right_arm_yaw", "right_elbow", "head_pitch", "head_roll"]),
)


class PaceWebWorkbench:
    """Visual PACE Workbench orchestrator shared by the HTTP server and automated tests."""

    def __init__(
        self,
        *,
        twin_target: str | int = 8082,
        datasets_root: Path = DEFAULT_DATASETS_ROOT,
        fit_root: Path = DEFAULT_FIT_ROOT,
        sim_export_dir: Path = SIM_EXPORT_DIR,
        safety_record_path: Path = OPERATOR_SAFETY_LOCAL_PATH,
    ) -> None:
        self._lock = threading.RLock()
        self._validation_lock = threading.Lock()
        self.mode: str = "twin_remote"  # "twin_remote" | "hardware"
        self.twin_target: str = str(twin_target)
        self.datasets_root = Path(datasets_root)
        self.fit_root = Path(fit_root)
        self.sim_export_dir = Path(sim_export_dir)
        self.safety_record_path = Path(safety_record_path)

        self.sim_params: dict[str, Any] = dict(SIM_GROUND_TRUTH_PRESETS["realistic_real"])
        self._active_rig: Any = None
        self._stop_event = threading.Event()
        self._worker_thread: threading.Thread | None = None

        self._job: dict[str, Any] = {
            "id": 0,
            "running": False,
            "kind": "idle",  # "idle" | "collect" | "fit"
            "title": "就绪",
            "phase": "idle",
            "progress": 0.0,
            "message": "请选择目标模式并按步骤 1 -> 6 依次操作",
            "started_at": None,
            "finished_at": None,
            "ok": True,
            "error": "",
            "result": None,
            "live_trace": [],
            "fit_history_deg": [],
            "fit_best_params": None,
        }
        self._logs: deque[dict[str, str]] = deque(maxlen=120)
        self._last_preflight: dict[str, Any] | None = None
        self._last_validation: dict[str, Any] | None = None
        self._last_export: dict[str, Any] | None = None
        self._last_hw_check: dict[str, Any] | None = None
        self._job_seq: int = 0
        self._fit_eval_cache: dict[str, tuple[tuple[float, ...], dict[str, Any] | None]] = {}
        self._dataset_meta_cache: dict[str, tuple[float, dict[str, Any]]] = {}
        self._nominal_replay_cache: dict[str, np.ndarray] = {}
        self._last_state_snapshot: dict[str, Any] | None = None
        self._log("PACE 可视化辨识工作台已启动（默认模式：数字孪生 8082 仿真联调）。")

    def _log(self, msg: str, level: str = "info") -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        with self._lock:
            self._logs.append({"ts": ts, "level": level, "msg": msg})

    def _is_busy(self) -> bool:
        with self._lock:
            return bool(self._job["running"])

    # ------------------------------------------------------------------
    # Mode & Connection Management
    # ------------------------------------------------------------------
    def set_mode(self, mode: str, twin_target: str | int | None = None) -> dict[str, Any]:
        if mode not in ("twin_remote", "hardware"):
            raise ValueError(f"无效运行模式: {mode}（仅支持 twin_remote / hardware）")
        if self._is_busy():
            raise RuntimeError("当前有采集或拟合任务正在运行，请先等待完成或点击急停中止后再切换模式")
        with self._lock:
            if self.mode != mode:
                self._last_preflight = None
            self.mode = mode
            if twin_target is not None and str(twin_target).strip():
                self.twin_target = str(twin_target).strip()
        mode_zh = f"数字孪生仿真联调 (目标 {self.twin_target})" if mode == "twin_remote" else "实机硬件模式 (双 USB2CANFD_D)"
        self._log(f"已切换运行模式 -> {mode_zh}")
        return self.check_connection()

    def bam_preview(self, data):
        from . import bam_pipeline
        action = data["action"]
        if action in ("history", "load", "fit", "validate", "export", "delete"):
            return bam_pipeline.process(data)
        if action not in ("info", "status", "drive", "start", "stop", "head_lock", "clear_alarm"):
            raise ValueError("未知 BAM 操作")
        if action in ("start", "drive", "head_lock", "clear_alarm"):
            if self._is_busy():
                raise ValueError("请先结束当前 PACE 任务后再执行 BAM 操作")
        res = post_twin_bridge("/api/pace/bam", data, twin_target=self.twin_target)
        if action == "status":
            bam_pipeline.save(res)
        return res

    def check_connection(self) -> dict[str, Any]:
        if self.mode == "twin_remote":
            st = query_twin_bridge_status(self.twin_target)
            if st.get("connected"):
                self._log(
                    f"已连通数字孪生 PACE 接口桥：{st['bridge_host']}:{st['bridge_port']}（Viser 3D 端口 {st['viser_port']}）",
                    "ok",
                )
            else:
                self._log(st.get("error") or "未连通数字孪生", "warn")
            return {"mode": "twin_remote", **st}

        # Real hardware mode: read-only USB2CANFD device enumeration + 8082 Twin SYNC_MIRROR bridge check
        twin_st = query_twin_bridge_status(self.twin_target)
        twin_relay = bool(twin_st.get("connected"))
        try:
            dmcan_dir = REPO_ROOT / "01-motors"
            if str(dmcan_dir) not in sys.path:
                sys.path.insert(0, str(dmcan_dir))
            from dmcan_fd import enumerate_dmcan_devices

            devs = enumerate_dmcan_devices()
            cfg = load_pace_config()
            expected_sns = {
                bname: str(bcfg.get("serial", "")).strip().upper()
                for bname, bcfg in cfg.buses.items()
                if bname in ("can_lower", "can_upper")
            }
            found_devs = []
            found_sns: set[str] = set()
            for d in devs:
                sn = (d.get("serial", "") if isinstance(d, dict) else getattr(d, "serial", "")).strip().upper()
                acc = (d.get("access", "可用") if isinstance(d, dict) else getattr(d, "access", "可用"))
                found_sns.add(sn)
                found_devs.append({"serial": sn, "access": acc})

            def _is_access_ok(val: Any) -> bool:
                if isinstance(val, bool):
                    return val
                s = str(val or "").strip().lower()
                return s in ("可用", "ok", "true", "yes", "1", "rw")

            matched = {b: (sn in found_sns if sn else len(devs) > 0) for b, sn in expected_sns.items()}
            access_ok = all(_is_access_ok(item["access"]) for item in found_devs) if found_devs else False
            ok = all(matched.values()) and len(devs) > 0 and access_ok
            relay_note = (
                f" · 已联动 {twin_st.get('viser_port', 8082)} 数字孪生（实机采集将通过孪生在同步镜像模式下执行并实时 3D 显示）"
                if twin_relay
                else " · 未检测到 8082 数字孪生（将由本平台直连 USB2CANFD_D；如需 3D 同步镜像请先启动数字孪生）"
            )
            if ok:
                msg = f"检测到 {len(devs)} 台 USB2CANFD_D（can_lower ✓ / can_upper ✓，权限正常，只读未使能）{relay_note}"
            else:
                msg = (
                    f"已枚举 {len(devs)} 台设备，序列号匹配: {matched}，访问权限: {[i['access'] for i in found_devs]}"
                    f"（请核对双路 USB2CANFD_D 序列号与 udev 权限）{relay_note}"
                )
            self._log(msg, "ok" if ok else "warn")
            res = {
                "mode": "hardware",
                "ok": ok,
                "connected": ok,
                "twin_relay_connected": twin_relay,
                "twin_viser_port": twin_st.get("viser_port", 8082) if twin_relay else None,
                "device_count": len(devs),
                "matched_buses": matched,
                "devices": found_devs,
                "message": msg,
                "error": "" if ok else msg,
            }
            with self._lock:
                self._last_hw_check = res
            return res
        except Exception as exc:
            msg = f"实机 USB2CANFD_D 只读检测失败: {exc}"
            self._log(msg, "warn")
            res = {
                "mode": "hardware",
                "ok": False,
                "connected": False,
                "twin_relay_connected": twin_relay,
                "error": msg,
                "message": msg,
            }
            with self._lock:
                self._last_hw_check = res
            return res

    def set_twin_sim_params(self, params: dict[str, Any]) -> dict[str, Any]:
        preset_key = params.get("preset")
        if preset_key and preset_key in SIM_GROUND_TRUTH_PRESETS:
            new_p = dict(SIM_GROUND_TRUTH_PRESETS[preset_key])
        else:
            new_p = {
                "label": str(params.get("label", "自定义仿真真值")),
                "armature_scale": max(0.5, min(5.0, float(params.get("armature_scale", 1.35)))),
                "damping": max(0.0, min(1.4, float(params.get("damping", 0.28)))),
                "friction": max(0.0, min(0.7, float(params.get("friction", 0.16)))),
                "bias": max(-0.07, min(0.07, float(params.get("bias", 0.012)))),
                "delay_steps": max(0, min(10, int(params.get("delay_steps", 2)))),
            }
        with self._lock:
            self.sim_params = new_p
        pushed = False
        if self.mode == "twin_remote":
            try:
                post_twin_bridge("/api/pace/set_sim_params", {"sim_params": new_p}, twin_target=self.twin_target)
                pushed = True
            except Exception:
                pushed = False
        self._log(
            f"已设置数字孪生仿真真值：惯量×{new_p['armature_scale']:.2f} · 阻尼={new_p['damping']:.3f} · "
            f"摩擦={new_p['friction']:.3f} · 零偏={math.degrees(new_p['bias']):+.2f}° · 延迟={new_p['delay_steps']}帧"
            + ("（已实时推送至 8082 孪生）" if pushed else "（将在下次采集打开会话时自动注入）"),
            "ok",
        )
        return {"ok": True, "sim_params": new_p, "pushed_live": pushed}

    # ------------------------------------------------------------------
    # Step 1: Calibration & Gain Table Inspection / Sync
    # ------------------------------------------------------------------
    def inspect_calibration(self) -> dict[str, Any]:
        cfg = load_pace_config()
        mapping = yaml.safe_load(MAPPING_PATH.read_text(encoding="utf-8"))["joints"]
        profiles = yaml.safe_load(PROFILE_PATH.read_text(encoding="utf-8"))["joints"]
        rows: list[dict[str, Any]] = []
        mismatches = 0
        unverified_cnt = 0
        for j in cfg.joints:
            if not j.is_dm_motor:
                continue
            m = mapping.get(j.name, {})
            p = profiles.get(j.name, {})
            eff_zero = float(m.get("motor_zero_rad", 0.0)) - int(m.get("direction", 1)) * math.radians(
                float(m.get("sim_zero_offset_deg", 0.0))
            )
            aligned = (
                int(m.get("direction", 1)) == j.calibration.direction
                and math.isclose(eff_zero, j.calibration.motor_zero_rad, abs_tol=2e-6)
            )
            if not aligned:
                mismatches += 1
            if not j.calibration.is_verified:
                unverified_cnt += 1
            rows.append(
                {
                    "name": j.name,
                    "mjcf_name": j.mjcf_name,
                    "group": j.group,
                    "id": j.id_label,
                    "actuator": j.actuator,
                    "direction": j.calibration.direction,
                    "motor_zero_deg": round(math.degrees(j.calibration.motor_zero_rad), 2),
                    "verified_direction": bool(j.calibration.verified_direction),
                    "verified_zero": bool(j.calibration.verified_zero),
                    "mapping_aligned": bool(aligned),
                    "sim_kp": float(p["sim_kp"]),
                    "sim_kd": float(p["sim_kd"]),
                    "real_kp": float(p.get("real_kp", j.test_kp)),
                    "real_kd": float(p.get("real_kd", j.test_kd)),
                    "real_tuned": bool(p.get("real_tuned", False)),
                    "max_freq_hz": j.chirp_freq_hz[1],
                    "chirp_center_deg": round(j.chirp_center_deg, 1),
                    "effective_amp_deg": round(j.chirp_amp_deg, 1),
                    "twin_l3_amp_deg": round(math.degrees(j.twin_l3_amp_rad), 1),
                    "safe_range_deg": [round(j.safe_range_deg[0], 1), round(j.safe_range_deg[1], 1)],
                    "xml_range_deg": [round(j.xml_range_deg[0], 1), round(j.xml_range_deg[1], 1)],
                    "mit_limits": {
                        "p_max": j.mit_limits.p_max if j.mit_limits else 12.5,
                        "v_max": j.mit_limits.v_max if j.mit_limits else 30.0,
                        "t_max": j.mit_limits.t_max if j.mit_limits else 10.0,
                    },
                }
            )
        return {
            "ok": True,
            "total_dm_joints": len(rows),
            "total_limb_joints": len(rows),
            "mismatches": mismatches,
            "unverified_zero_count": unverified_cnt,
            "rows": rows,
        }

    def sync_calibration_from_twin_mapping(self, *, mark_zero_verified: bool = False) -> dict[str, Any]:
        """Synchronize direction & effective zero between `real2twin_mapping.yaml` and `joint_calibration.yaml`."""
        map_doc = yaml.safe_load(MAPPING_PATH.read_text(encoding="utf-8"))
        cal_doc = yaml.safe_load(CALIBRATION_PATH.read_text(encoding="utf-8"))
        synced = 0
        for name, m in (map_doc.get("joints") or {}).items():
            if name not in (cal_doc.get("joints") or {}):
                continue
            d = int(m.get("direction", 1))
            j_rec = self.cfg.by_name.get(name)
            r = float(j_rec.calibration.external_ratio) if j_rec is not None else 1.0
            eff_zero = float(m.get("motor_zero_rad", 0.0)) - d * math.radians(float(m.get("sim_zero_offset_deg", 0.0))) * r
            c = cal_doc["joints"][name]
            c["direction"] = d
            c["motor_zero_rad"] = round(eff_zero, 6)
            c["verified_direction"] = bool(m.get("verified_direction", c.get("verified_direction", False)))
            if mark_zero_verified:
                c["verified_zero"] = True
                m["verified_zero"] = True
            synced += 1
        CALIBRATION_PATH.write_text(yaml.safe_dump(cal_doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
        if mark_zero_verified:
            MAPPING_PATH.write_text(yaml.safe_dump(map_doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
        self._log(
            f"已将数字孪生方向与零点偏置同步至 PACE 标定档案（{synced} 关节"
            + ("，并已确认零点验证标志" if mark_zero_verified else "")
            + "）。",
            "ok",
        )
        return self.inspect_calibration()

    # ------------------------------------------------------------------
    # Step 2: Operator On-Site Safety Record & Geometry Preflight
    # ------------------------------------------------------------------
    def get_operator_safety_state(self) -> dict[str, Any]:
        valid = False
        err = ""
        record: dict[str, Any] = {
            "operator": "",
            "checked_at": "",
            **{k: False for k in REQUIRED_CHECKS},
        }
        if self.safety_record_path.is_file():
            try:
                raw = yaml.safe_load(self.safety_record_path.read_text(encoding="utf-8")) or {}
                record.update(raw)
                validate_operator_record(self.safety_record_path)
                valid = True
            except Exception as exc:
                err = str(exc)
        return {
            "path": str(self.safety_record_path),
            "valid": valid,
            "error": err,
            "record": record,
            "labels": OPERATOR_CHECK_LABELS,
        }

    def save_operator_safety_record(self, operator: str, checks: dict[str, bool]) -> dict[str, Any]:
        op = str(operator or "").strip()
        if not op:
            raise ValueError("请填写现场操作人姓名")
        doc: dict[str, Any] = {
            "operator": op,
            "checked_at": datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds"),
        }
        for key in REQUIRED_CHECKS:
            doc[key] = bool(checks.get(key, False))
        self.safety_record_path.parent.mkdir(parents=True, exist_ok=True)
        self.safety_record_path.write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False), encoding="utf-8")
        validate_operator_record(self.safety_record_path)
        self._log(f"已签发 24 小时有效的现场安全检查记录（操作人：{op}）。", "ok")
        return self.get_operator_safety_state()

    def _resolve_experiment_joints(self, payload: dict[str, Any], stage: str, mode: str):
        group = payload.get("group") or None
        joints = payload.get("joints") or None
        twin_l3 = payload.get("twin_l3") is True
        if twin_l3 and (mode != "twin_remote" or stage != "L3_limb"):
            raise ValueError("扩大幅度仅开放给数字孪生 L3")
        cfg = load_pace_config()
        raw_joints = cfg.resolve_joints(
            group=group if (group and not joints) else None,
            joints=joints if joints else None,
            dm_only=True,
        )
        exp_joints = experiment_joints(raw_joints, twin_l3=twin_l3, simulation=mode == "twin_remote")
        label = group if (group and not joints) else ("_".join(j.name for j in exp_joints[:2]) if len(exp_joints) <= 2 else f"custom_{len(exp_joints)}")
        return cfg, exp_joints, label

    def run_geometry_preflight(self, payload: dict[str, Any]) -> dict[str, Any]:
        stage = str(payload.get("stage", "L3_limb"))
        mode_now = self.mode
        cfg, exp_joints, label = self._resolve_experiment_joints(payload, stage, mode_now)
        stage_cfg = cfg.stages[stage]
        if len(exp_joints) > int(stage_cfg.get("max_active_joints", len(exp_joints))):
            raise ValueError(
                f"阶段 {stage} 最多允许 {stage_cfg['max_active_joints']} 个关节，当前选了 {len(exp_joints)} 个"
            )
        dt = float(cfg.runtime["pace_dt_s"])
        dur = chirp_duration(stage_cfg, payload.get("duration_s", 5.0 if stage == "L2_single" else None))
        amp_scale = min(float(payload.get("amp_scale", stage_cfg.get("amp_scale", 0.7))), float(stage_cfg.get("amp_scale", 1.0)))
        max_freq = min(float(payload.get("max_freq", stage_cfg.get("max_freq_hz", 2.0))), float(stage_cfg.get("max_freq_hz", 2.5)))
        q_init = [j.chirp_center_rad for j in exp_joints]
        schedule = build_full_excitation_schedule(
            exp_joints,
            q_init,
            dt=dt,
            chirp_duration_s=dur,
            amp_scale=amp_scale,
            max_frequency=max_freq,
            goto_duration_s=float(cfg.runtime["goto_neutral_duration_s"]),
            goto_max_vel_rad_s=float(cfg.runtime["goto_neutral_max_vel_rad_s"]),
            hold_duration_s=0.5,
            chirp_ramp_s=float(cfg.runtime["chirp_ramp_s"]),
            return_duration_s=float(cfg.runtime["return_neutral_duration_s"]),
        )
        rep = check_schedule_geometry(cfg, exp_joints, schedule)
        res = {
            "ok": True,
            "stage": stage,
            "group_label": label,
            "mode": mode_now,
            "twin_l3": payload.get("twin_l3") is True,
            "chirp_ranges_deg": schedule.chirp_ranges_deg,
            "joints": [j.name for j in exp_joints],
            "total_duration_s": round(schedule.total_duration_s, 1),
            "chirp_duration_s": round(dur, 1),
            "amp_scale": round(amp_scale, 2),
            "max_freq": round(max_freq, 2),
            **rep,
        }
        with self._lock:
            self._last_preflight = res
        self._log(
            f"STL 几何防干涉预检通过：{label}（抽样 {rep.get('sampled_steps', 0)} 姿态，最小净空 {rep['min_clearance_mm']:.2f} mm >= 5.0 mm）",
            "ok",
        )
        return res

    # ------------------------------------------------------------------
    # Step 3: Start Staged Acquisition (Twin Remote 8082 OR Real Hardware)
    # ------------------------------------------------------------------
    def start_collection(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self._is_busy():
            raise RuntimeError("当前已有任务正在运行，请等待完成或先点击急停")

        stage = str(payload.get("stage", "L3_limb"))
        round_kind = str(payload.get("round_kind", "train"))  # "train" | "cross_gain_val"
        real_time = bool(payload.get("real_time", True))
        allow_zero_timeout = bool(payload.get("allow_zero_timeout", False))
        mode_now = self.mode
        cfg, exp_joints, label = self._resolve_experiment_joints(payload, stage, mode_now)
        stage_cfg = cfg.stages[stage]
        if len(exp_joints) > int(stage_cfg.get("max_active_joints", len(exp_joints))):
            raise ValueError(
                f"阶段 {stage} 最多允许 {stage_cfg['max_active_joints']} 个活动关节，当前选择了 {len(exp_joints)} 个"
            )

        amp_scale = float(payload.get("amp_scale", stage_cfg.get("amp_scale", 0.7)))
        kp_scale = float(payload.get("kp_scale", stage_cfg["kp_scale"]))
        kd_scale = float(payload.get("kd_scale", stage_cfg.get("kd_scale", 1.0)))
        duration_s = chirp_duration(stage_cfg, payload.get("duration_s", 5.0 if stage == "L2_single" else None))
        max_freq = float(payload.get("max_freq", stage_cfg.get("max_freq_hz", 2.0)))

        if round_kind not in ("train", "cross_gain_val"):
            raise ValueError("未知录制类型")
        if round_kind == "cross_gain_val":
            if stage == "L2_single":
                kp_scale = round(max(0.45, kp_scale * 0.72), 2)
            else:
                kp_scale = float(payload.get("validation_kp_scale", 0.70))
                if kp_scale not in (0.70, 0.85):
                    raise ValueError("验证 Kp 档位须为 0.70 或 0.85")
            amp_scale = round(max(0.40, amp_scale * 0.88), 2)
            max_freq = round(max(0.8, max_freq * 0.80), 2)
            label = f"{label}_val"

        if not 0 < kp_scale <= stage_cfg["kp_scale"]:
            raise ValueError("Kp 缩放超出阶段范围")
        if mode_now == "hardware":
            # Mandatory on-site safety gate & explicit UI confirmation before touching USB/CAN
            if not bool(payload.get("confirm_enable", False)):
                raise RuntimeError("实机采集前必须勾选「确认现场安全并允许电机上电使能」")
            validate_operator_record(self.safety_record_path)
            unverified = [j.name for j in exp_joints if not j.calibration.is_verified]
            if unverified:
                raise RuntimeError(f"标定门禁拦截：以下关节尚未完成方向/零点验证：{unverified}")
        else:
            st = query_twin_bridge_status(self.twin_target)
            if not st.get("connected"):
                raise RuntimeError(st.get("error") or f"未检测到数字孪生接口 ({self.twin_target})")

        self._stop_event.clear()
        title = (
            f"{'跨增益验证集' if round_kind == 'cross_gain_val' else '训练集'}采集 · {label} "
            f"({'数字孪生 8082' if mode_now == 'twin_remote' else '实机硬件'})"
        )
        with self._lock:
            self._job_seq += 1
            self._job = {
                "id": self._job_seq,
                "running": True,
                "kind": "collect",
                "round_kind": round_kind,
                "group_label": label,
                "mode": mode_now,
                "title": title,
                "phase": "connecting",
                "progress": 0.01,
                "message": f"正在启动 {title}…",
                "started_at": datetime.now().strftime("%H:%M:%S"),
                "finished_at": None,
                "ok": True,
                "error": "",
                "result": None,
                "live_trace": [],
                "fit_history_deg": [],
                "fit_best_params": None,
            }
        self._log(f"开始任务：{title}（Kp×{kp_scale:.2f}, 幅值×{amp_scale:.2f}, {duration_s:.1f}s, ≤{max_freq:.2f}Hz）")

        def _worker() -> None:
            rig = None
            try:
                if mode_now == "twin_remote":
                    rig = TwinRemotePaceRig(
                        exp_joints,
                        twin_target=self.twin_target,
                        remote_backend="twin_sim",
                        dt=float(cfg.runtime["pace_dt_s"]),
                        sim_params=self.sim_params,
                        real_time=real_time,
                        label=label,
                    )
                    is_mock = True
                    req_regs = True
                else:
                    # Prefer relaying through 8082 Digital Twin in SYNC_MIRROR mode (zero USB conflict + live 3D mirror!)
                    twin_live = query_twin_bridge_status(self.twin_target)
                    if twin_live.get("connected"):
                        rig = TwinRemotePaceRig(
                            exp_joints,
                            twin_target=self.twin_target,
                            remote_backend="hardware",
                            dt=float(cfg.runtime["pace_dt_s"]),
                            real_time=False,
                            label=label,
                        )
                    else:
                        rig = DMCanFDRig(cfg, exp_joints)
                    is_mock = False
                    req_regs = True

                with self._lock:
                    self._active_rig = rig

                def _on_prog(ev: dict[str, Any]) -> None:
                    with self._lock:
                        self._job["phase"] = ev.get("phase", "")
                        self._job["progress"] = float(ev.get("progress", 0.0))
                        if ev.get("stage_msg"):
                            self._job["message"] = str(ev["stage_msg"])
                            return
                        phase = ev.get("phase", "")
                        if phase == "goto_neutral":
                            phase = "所选关节慢速移至扫频中性位"
                        self._job["message"] = (
                            f"阶段：{phase} · 步数 {ev.get('step', 0)}/{ev.get('total_steps', 0)} "
                            f"· 最高 MOS {ev['max_mos_c']:.0f}°C"
                        )
                        trace = self._job["live_trace"]
                        trace.append(
                            {
                                "t": ev.get("t_s", 0.0),
                                "q_des": ev.get("q_des_deg", []),
                                "q_meas": ev.get("q_meas_deg", []),
                                "joints": ev.get("joint_names", []),
                            }
                        )
                        if len(trace) > 260:
                            del trace[:-260]

                with self._lock:
                    self._job["message"] = (
                        f"正在打开{'数字孪生接口桥' if mode_now == 'twin_remote' else '实机 CAN 通道并切换 8082 同步受控'}…"
                    )
                with rig:
                    meta = run_excitation_session(
                        cfg,
                        exp_joints,
                        rig,
                        stage=stage,
                        group_label=label,
                        duration_s=duration_s,
                        amp_scale_override=amp_scale,
                        kp_scale_override=kp_scale,
                        kd_scale_override=kd_scale,
                        max_freq_override=max_freq,
                        output_root=self.datasets_root,
                        is_mock=is_mock,
                        auto_confirm=True,
                        allow_unverified_mock=is_mock,
                        stop_event=self._stop_event,
                        progress_callback=_on_prog,
                        require_register_check=req_regs,
                        allow_zero_timeout=allow_zero_timeout,
                        check_geometry=False,  # Web STL scans run only via the step 2 button.
                    )
                qc = meta.get("resample_qc") or {}
                ok = (not meta.get("aborted")) and bool(qc.get("passed"))
                msg = (
                    f"采集完成（QC PASS）：{Path(meta['run_dir']).name} · "
                    f"{qc['measured_rate_hz']:.1f} Hz · 最小峰峰值 {qc['min_joint_ptp_deg']:.1f}° · "
                    f"最大误差 {qc.get('max_tracking_err_deg', 0):.1f}°"
                    if ok
                    else f"采集中止或 QC 未通过：{meta.get('abort_reason') or qc.get('reasons')}"
                )
                with self._lock:
                    self._job.update(
                        running=False,
                        phase="done" if ok else "failed",
                        progress=1.0,
                        ok=ok,
                        message=msg,
                        error="" if ok else msg,
                        result=meta,
                        finished_at=datetime.now().strftime("%H:%M:%S"),
                    )
                self._log(msg, "ok" if ok else "err")
            except Exception as exc:
                err_msg = f"采集失败：{exc}"
                with self._lock:
                    self._job.update(
                        running=False,
                        phase="error",
                        ok=False,
                        message=err_msg,
                        error=str(exc),
                        finished_at=datetime.now().strftime("%H:%M:%S"),
                    )
                self._log(err_msg, "err")
            finally:
                with self._lock:
                    self._active_rig = None

        self._worker_thread = threading.Thread(target=_worker, name="pace-web-collect", daemon=True)
        self._worker_thread.start()
        return {"ok": True, "started": True, "title": title}

    # ------------------------------------------------------------------
    # Step 4: CMA-ES PACE Identification Fitting
    # ------------------------------------------------------------------
    def start_fit(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self._is_busy():
            raise RuntimeError("当前已有任务正在运行，请等待完成或先点击急停")

        dataset_dir = Path(str(payload.get("dataset_dir", ""))).expanduser().resolve()
        if not dataset_dir.is_dir() or not (dataset_dir / "pace_meta.json").is_file():
            raise ValueError(f"无效的数据集目录：{dataset_dir}")

        population = int(payload.get("population", 16))
        iterations = int(payload.get("iterations", 30))
        max_delay = int(payload.get("max_delay", 6))
        sigma = float(payload.get("sigma", 0.4))

        self._stop_event.clear()
        title = f"PACE 参数辨识拟合 · {dataset_dir.name}"
        with self._lock:
            self._job_seq += 1
            self._job = {
                "id": self._job_seq,
                "running": True,
                "kind": "fit",
                "dataset_dir": str(dataset_dir),
                "title": title,
                "phase": "cma_es",
                "progress": 0.01,
                "message": f"正在运行 CMA-ES 优化（种群 {population} × {iterations} 轮）…",
                "started_at": datetime.now().strftime("%H:%M:%S"),
                "finished_at": None,
                "ok": True,
                "error": "",
                "result": None,
                "live_trace": [],
                "fit_history_deg": [],
                "fit_best_params": None,
            }
        self._log(f"开始 PACE 拟合：{dataset_dir.name}（种群={population}, 迭代={iterations}, 最大延迟={max_delay}帧）")

        def _worker() -> None:
            try:
                def _on_iter(ev: dict[str, Any]) -> None:
                    with self._lock:
                        self._job["progress"] = float(ev["progress"])
                        self._job["message"] = (
                            f"CMA-ES 迭代 {ev['iteration']}/{ev['total_iterations']} · "
                            f"当前最优 RMSE = {ev['best_rms_rad']:.5f} rad ({ev['best_rms_deg']:.2f}°) · "
                            f"延迟 = {ev['best_params']['delay_steps']} 帧"
                        )
                        self._job["fit_history_deg"] = list(ev["history_rms_deg"])
                        self._job["fit_best_params"] = ev["best_params"]

                res = fit_dataset(
                    dataset_dir,
                    log_dir=self.fit_root,
                    population=population,
                    iterations=iterations,
                    max_delay=max_delay,
                    sigma=sigma,
                    progress_callback=_on_iter,
                    stop_event=self._stop_event,
                )
                msg = (
                    f"PACE 拟合完成：{Path(res['run_dir']).name} · "
                    f"训练 RMSE = {res['best_joint_rms_rad']:.5f} rad ({math.degrees(res['best_joint_rms_rad']):.2f}°) · "
                    f"延迟 = {res['best_params']['delay_steps']} 帧 ({res['best_params']['delay_steps'] * res['dt'] * 1000:.0f} ms)"
                )
                with self._lock:
                    self._job.update(
                        running=False,
                        phase="done",
                        progress=1.0,
                        ok=True,
                        message=msg,
                        error="",
                        result=res,
                        finished_at=datetime.now().strftime("%H:%M:%S"),
                    )
                self._log(msg, "ok")
            except Exception as exc:
                err_msg = f"PACE 拟合失败：{exc}"
                with self._lock:
                    self._job.update(
                        running=False,
                        phase="error",
                        ok=False,
                        message=err_msg,
                        error=str(exc),
                        finished_at=datetime.now().strftime("%H:%M:%S"),
                    )
                self._log(err_msg, "err")

        self._worker_thread = threading.Thread(target=_worker, name="pace-web-fit", daemon=True)
        self._worker_thread.start()
        return {"ok": True, "started": True, "title": title}

    # ------------------------------------------------------------------
    # Step 5: Held-out Cross-Gain Validation & Acceptance Gate
    # ------------------------------------------------------------------
    def run_validation(self, payload: dict[str, Any]) -> dict[str, Any]:
        run_dir = Path(str(payload.get("run_dir", ""))).expanduser().resolve()
        selected = payload.get("validation_dataset_dirs", [payload.get("validation_dataset_dir")])
        if not isinstance(selected, list) or not 1 <= len(selected) <= 2 or not all(selected):
            raise ValueError("请选择一至两份验证录包")
        paths = [Path(p).expanduser().resolve() for p in selected]
        if any(not p.is_dir() for p in paths):
            raise ValueError("验证录包目录不存在")
        threshold = float(payload.get("threshold_rad", 0.035))
        if not 0 < threshold <= 0.035:
            raise ValueError("验证阈值须在 (0, 0.035] rad 内")
        with self._validation_lock:
            val_rep = validate_fit(run_dir, paths, threshold=threshold)
            eval_rep = evaluate_pace_run(run_dir, max_joint_rms_rad=threshold)
        out = {
            "ok": True,
            "run_dir": str(run_dir),
            "validation_dataset_dir": val_rep["dataset"],
            "validation_dataset_dirs": [str(p) for p in paths],
            "validation": val_rep,
            "evaluation": eval_rep,
            "passed": bool(eval_rep["passed"]),
            "preview": self.get_fit_preview(str(run_dir), use_held_out=True),
        }
        with self._lock:
            self._last_validation = out
        self._log(
            f"独立验证完成（{'PASS 通过' if eval_rep['passed'] else 'FAIL 未通过'}）："
            f"跨增益={val_rep['cross_gain']} · 最大误差={math.degrees(val_rep['max_error_rad']):.2f}°",
            "ok" if eval_rep["passed"] else "warn",
        )
        return out

    # ------------------------------------------------------------------
    # Step 6: Export & Replay / Preview Helpers
    # ------------------------------------------------------------------
    def export_results(self, payload: dict[str, Any]) -> dict[str, Any]:
        raw_dirs = payload.get("run_dirs") or []
        if isinstance(raw_dirs, str):
            raw_dirs = [raw_dirs]
        run_dirs = [Path(d).expanduser().resolve() for d in raw_dirs if str(d).strip()]
        target = str(payload.get("target", "demo"))  # "demo" | "official"

        if target == "official":
            out_yaml = IDENTIFIED_PACE_PATH
            out_json = PACE_DIR / "export_to_mjlab" / "v038_pace_export.json"
        else:
            self.sim_export_dir.mkdir(parents=True, exist_ok=True)
            out_yaml = self.sim_export_dir / "identified_sim_demo.yaml"
            out_json = self.sim_export_dir / "v038_pace_sim_demo.json"

        res = export_pace_results(run_dirs, identified_yaml_path=out_yaml, mjlab_export_json=out_json)
        res["target"] = target
        with self._lock:
            self._last_export = res
        self._log(
            f"已导出 {res['exported_joint_count']} 关节 PACE 参数（{'正式实机真源' if target == 'official' else '仿真演练目录'}）-> {res['identified_yaml']}",
            "ok",
        )
        return {"ok": True, **res}

    def emergency_stop(self) -> dict[str, Any]:
        self._stop_event.set()
        details: list[str] = []
        with self._lock:
            rig = self._active_rig
        if rig is not None:
            try:
                rig.disable_all(repeats=3)
                details.append("已向当前活动采集接口发送 3×0xFD 失能")
            except Exception as exc:
                details.append(f"本地失能回执异常: {exc}")
        try:
            post_twin_bridge("/api/pace/estop", {"reason": "PACE Web 平台紧急急停"}, twin_target=self.twin_target)
            details.append(f"已通知数字孪生 ({self.twin_target}) 急停失能")
        except Exception:
            pass
        msg = "紧急急停已触发：" + (" · ".join(details) if details else "已中止所有后台采集与拟合任务")
        self._log(msg, "err")
        return {"ok": True, "message": msg}

    def delete_dataset(self, dataset_dir: str) -> dict[str, Any]:
        if self._is_busy():
            raise RuntimeError("当前有采集或拟合任务正在运行，请等待完成后再删除录包")
        raw = str(dataset_dir or "").strip()
        if not raw:
            raise ValueError("缺少待删除的录包路径")
        root = self.datasets_root.resolve()
        target = Path(raw).expanduser().resolve()
        if target.parent != root or not target.is_dir():
            raise ValueError("仅允许删除 datasets/runs 目录下的单次录包文件夹")
        shutil.rmtree(target)
        with self._lock:
            self._dataset_meta_cache.pop(str(target / "metadata.json"), None)
            self._nominal_replay_cache.pop(str(target), None)
            self._last_state_snapshot = None
        self._log(f"已删除录包：{target.name}", "warn")
        return {"ok": True, "deleted": target.name}

    def get_identified_pace_snapshot(self) -> dict[str, Any]:
        if not IDENTIFIED_PACE_PATH.is_file():
            return {"exists": False, "path": str(IDENTIFIED_PACE_PATH), "metadata": {}, "timing": {}, "joints": {}}
        try:
            doc = yaml.safe_load(IDENTIFIED_PACE_PATH.read_text(encoding="utf-8")) or {}
            return {
                "exists": True,
                "path": str(IDENTIFIED_PACE_PATH),
                "metadata": dict(doc.get("metadata") or {}),
                "timing": dict(doc.get("timing") or {}),
                "joints": dict(doc.get("joints") or {}),
            }
        except Exception as exc:
            return {"exists": False, "path": str(IDENTIFIED_PACE_PATH), "error": str(exc), "metadata": {}, "timing": {}, "joints": {}}

    # ------------------------------------------------------------------
    # Dataset & Fit Run Listing + Waveform Previews
    # ------------------------------------------------------------------
    def list_datasets(self) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        if not self.datasets_root.is_dir():
            return out
        for d in sorted(self.datasets_root.iterdir(), reverse=True):
            if not d.is_dir():
                continue
            p_meta = d / "pace_meta.json"
            m_meta = d / "metadata.json"
            if not p_meta.is_file() and not m_meta.is_file():
                continue
            try:
                pm = json.loads(p_meta.read_text(encoding="utf-8")) if p_meta.is_file() else {}
                mm = json.loads(m_meta.read_text(encoding="utf-8")) if m_meta.is_file() else {}
                ctrl = pm.get("controller") or {}
                group = str(mm.get("group") or mm.get("group_label") or "")
                out.append(
                    {
                        "name": d.name,
                        "path": str(d.resolve()),
                        "source_backend": pm.get("source_backend") or mm.get("source_backend") or mm.get("backend") or "unknown",
                        "stage": mm.get("stage", ""),
                        "group": group,
                        "base_group": group[:-4] if group.endswith("_val") else group,
                        "round_kind": "cross_gain_val" if group.endswith("_val") or d.name.endswith("_val") else "train",
                        "timestamp": str(mm.get("timestamp", "")),
                        "kp_scale": mm.get("kp_scale"),
                        "amp_scale": mm.get("amp_scale"),
                        "max_freq_hz": mm.get("max_freq_hz"),
                        "max_mos_temp_c": mm.get("max_mos_temp_c"),
                        "joint_names": pm.get("joint_names") or mm.get("joint_names") or [],
                        "passed": bool(pm.get("passed", False)),
                        "aborted": bool(mm.get("aborted", False)),
                        "sample_rate_hz": round(float(pm.get("measured_rate_hz", 0.0)), 1),
                        "min_amp_deg": round(float(pm.get("min_joint_ptp_deg", 0.0)), 2),
                        "max_tracking_err_deg": round(float(pm.get("max_tracking_err_deg", 0.0)), 2),
                        "kp": ctrl.get("kp") or [],
                        "kd": ctrl.get("kd") or [],
                        "schema_version": pm.get("schema_version", 1),
                    }
                )
            except Exception:
                continue
        return out

    def list_fit_runs(self) -> list[dict[str, Any]]:
        out: list[dict[str, Any]] = []
        if not self.fit_root.is_dir():
            return out
        for d in sorted(self.fit_root.iterdir(), reverse=True):
            if not d.is_dir() or not (d / "summary.json").is_file():
                continue
            try:
                raw = json.loads((d / "summary.json").read_text(encoding="utf-8"))
                val_p = d / "held_out_validation.json"
                val = json.loads(val_p.read_text(encoding="utf-8")) if val_p.is_file() else None
                ev = self._cached_fit_evaluation(d, val_p)
                ds_path = Path(str(raw.get("dataset", "")))
                ds_meta = self._cached_dataset_meta(ds_path)
                group = str(ds_meta.get("group") or ds_meta.get("group_label") or "")
                out.append(
                    {
                        "name": d.name,
                        "path": str(d.resolve()),
                        "source_backend": raw.get("source_backend", "unknown"),
                        "dataset_name": ds_path.name,
                        "dataset_path": str(ds_path),
                        "controller": raw.get("controller", {}),
                        "kp_scale": ds_meta.get("kp_scale"),
                        "group": group,
                        "stage": ds_meta.get("stage", ""),
                        "validation_dataset": Path(str((val or {}).get("dataset", "") or "")).name if val else "",
                        "validation_passed": bool((val or {}).get("passed", False)),
                        "validation_cross_gain": bool((val or {}).get("cross_gain", False)),
                        "joint_order": raw.get("joint_order", []),
                        "best_rms_rad": round(float(raw.get("best_joint_rms_rad", 0.0)), 5),
                        "best_rms_deg": round(math.degrees(float(raw.get("best_joint_rms_rad", 0.0))), 2),
                        "delay_steps": int(raw.get("best_params", {}).get("delay_steps", 0)),
                        "delay_ms": round(int(raw.get("best_params", {}).get("delay_steps", 0)) * float(raw.get("dt", 0.005)) * 1000.0, 1),
                        "iterations": int(raw.get("iterations", 0)),
                        "best_params": raw.get("best_params", {}),
                        "validation": val,
                        "eval_passed": bool(ev["passed"]) if ev else False,
                        "eval_failures": ev.get("failures", []) if ev else [],
                        "eval_warnings": ev.get("warnings", []) if ev else [],
                    }
                )
            except Exception:
                continue
            if len(out) >= 30:
                break
        return out

    def _cached_fit_evaluation(self, run_dir: Path, val_path: Path) -> dict[str, Any] | None:
        """Evaluate a fit run, cached on the mtimes of its inputs (avoids re-evaluating on every UI poll)."""
        sig = tuple(
            p.stat().st_mtime if p.is_file() else 0.0
            for p in (run_dir / "summary.json", val_path)
        )
        key = str(run_dir)
        cached = self._fit_eval_cache.get(key)
        if cached is not None and cached[0] == sig:
            return cached[1]
        try:
            ev: dict[str, Any] | None = evaluate_pace_run(run_dir)
        except Exception:
            ev = None
        self._fit_eval_cache[key] = (sig, ev)
        return ev

    def _cached_dataset_meta(self, dataset_dir: Path) -> dict[str, Any]:
        p = dataset_dir / "metadata.json"
        try:
            mtime = p.stat().st_mtime
        except OSError:
            return {}
        key = str(p)
        cached = self._dataset_meta_cache.get(key)
        if cached is not None and cached[0] == mtime:
            return cached[1]
        try:
            meta = json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            meta = {}
        self._dataset_meta_cache[key] = (mtime, meta)
        return meta

    def get_dataset_preview(self, dataset_dir: str, max_points: int = 320) -> dict[str, Any]:
        d = Path(dataset_dir).expanduser().resolve()
        npz_path = d / "chirp_data_200hz.npz"
        if not npz_path.is_file():
            raise FileNotFoundError(f"未找到 {npz_path}")
        with np.load(npz_path, allow_pickle=False) as arr:
            t = arr["time"]
            des = np.degrees(arr["des_dof_pos"])
            meas = np.degrees(arr["dof_pos"])
            names = [str(x) for x in arr["joint_names"].tolist()]
        stride = max(1, len(t) // max_points)
        return {
            "ok": True,
            "name": d.name,
            "joint_names": names,
            "time": [round(float(x), 3) for x in t[::stride]],
            "des_deg": [[round(float(v), 2) for v in row] for row in des[::stride]],
            "meas_deg": [[round(float(v), 2) for v in row] for row in meas[::stride]],
        }

    def _get_nominal_replay_deg(self, dataset_dir_str: str) -> np.ndarray | None:
        """Compute (and cache) the pre-PACE nominal MuJoCo replay in degrees for before/after phase comparison."""
        if not dataset_dir_str:
            return None
        ds_path = Path(dataset_dir_str).expanduser().resolve()
        key = str(ds_path)
        cached = self._nominal_replay_cache.get(key)
        if cached is not None:
            return cached
        if not (ds_path / "pace_meta.json").is_file() or not (ds_path / "chirp_data_200hz.npz").is_file():
            return None
        try:
            from pace_fit.mujoco_fit import load_dataset, replay as pace_replay
            from digital_twin.core.pace_rig import MujocoPaceRig

            cfg, exp_joints, data, meta = load_dataset(ds_path)
            rig = MujocoPaceRig(cfg, exp_joints, dt=float(meta["dt_s"]))
            nom_params = {
                "armature": [float(rig.model.dof_armature[v]) for v in rig.vadr],
                "damping": [float(rig.model.dof_damping[v]) for v in rig.vadr],
                "friction": [float(rig.model.dof_frictionloss[v]) for v in rig.vadr],
                "bias": [0.0] * len(exp_joints),
                "delay_steps": 0,
            }
            nom_deg = np.degrees(pace_replay(rig, data, nom_params))
            self._nominal_replay_cache[key] = nom_deg
            return nom_deg
        except Exception:
            return None

    def get_fit_preview(self, run_dir: str, *, use_held_out: bool = False, max_points: int = 320, validation_index: int | None = None) -> dict[str, Any]:
        d = Path(run_dir).expanduser().resolve()
        raw = json.loads((d / "summary.json").read_text(encoding="utf-8"))
        is_held_out = bool(use_held_out and (d / "held_out_replay.npz").is_file())
        prefix = "held_out" if is_held_out else "best"
        ds_str = raw.get("dataset", "")
        if is_held_out:
            summary = json.loads((d / "held_out_validation.json").read_text())
            reports = summary.get("datasets", [summary])
            default_index = summary.get("preview_index", 0)
            index = default_index if validation_index is None else validation_index
            if not 0 <= index < len(reports):
                raise ValueError("验证录包序号无效")
            if index != default_index:
                prefix = f"held_out_{index}"
            ds_str = reports[index]["dataset"]
        npz_path = d / f"{prefix}_replay.npz"
        if not npz_path.is_file():
            raise FileNotFoundError(f"未找到 {npz_path}")
        with np.load(npz_path, allow_pickle=False) as arr:
            t = np.asarray(arr["time"], dtype=np.float64)
            meas = np.degrees(np.asarray(arr["measured"], dtype=np.float64))
            pred = np.degrees(np.asarray(arr["predicted"], dtype=np.float64))
        dt = float(raw.get("dt", 0.005))
        if len(t) > 1:
            dt = float(np.median(np.diff(t))) or dt

        # Compute full-rate (200 Hz) position & velocity residuals for the PACE error phase portrait
        dq_meas = np.gradient(meas, dt, axis=0) if len(t) >= 2 else np.zeros_like(meas)
        dq_pred = np.gradient(pred, dt, axis=0) if len(t) >= 2 else np.zeros_like(pred)
        err_q = pred - meas
        err_dq = dq_pred - dq_meas

        # Nominal (pre-PACE) baseline replay on the matching dataset
        nom_deg = self._get_nominal_replay_deg(ds_str)
        has_nom = nom_deg is not None and nom_deg.shape == meas.shape
        if has_nom:
            dq_nom = np.gradient(nom_deg, dt, axis=0) if len(t) >= 2 else np.zeros_like(nom_deg)
            nom_err_q = nom_deg - meas
            nom_err_dq = dq_nom - dq_meas
            nom_rmse_deg = [round(float(v), 3) for v in np.sqrt(np.mean(nom_err_q ** 2, axis=0))]
        else:
            nom_err_q = None
            nom_err_dq = None
            nom_rmse_deg = []

        fit_rmse_deg = [round(float(v), 3) for v in np.sqrt(np.mean(err_q ** 2, axis=0))]
        stride = max(1, len(t) // max_points)
        p_stride = max(1, len(t) // 520)  # denser cloud for phase scatter
        joints = [str(x) for x in raw.get("joint_order", [])]
        hist = [
            round(math.degrees(math.sqrt(max(0.0, float(s)) / max(1, len(joints)))), 3)
            for s in (raw.get("history") or [])
        ]
        out: dict[str, Any] = {
            "ok": True,
            "name": d.name,
            "kind": "held_out" if is_held_out else "train",
            "joint_names": joints,
            "time": [round(float(x), 3) for x in t[::stride]],
            "meas_deg": [[round(float(v), 2) for v in row] for row in meas[::stride]],
            "pred_deg": [[round(float(v), 2) for v in row] for row in pred[::stride]],
            "phase": {
                "err_q_deg": [[round(float(v), 3) for v in row] for row in err_q[::p_stride]],
                "err_dq_deg_s": [[round(float(v), 2) for v in row] for row in err_dq[::p_stride]],
                "nom_err_q_deg": (
                    [[round(float(v), 3) for v in row] for row in nom_err_q[::p_stride]]
                    if nom_err_q is not None else None
                ),
                "nom_err_dq_deg_s": (
                    [[round(float(v), 2) for v in row] for row in nom_err_dq[::p_stride]]
                    if nom_err_dq is not None else None
                ),
                "fit_rmse_deg": fit_rmse_deg,
                "nom_rmse_deg": nom_rmse_deg,
            },
            "history_rms_deg": hist,
            "best_params": raw.get("best_params", {}),
            "dt": float(raw.get("dt", 0.005)),
        }
        return out

    # ------------------------------------------------------------------
    # Full Dashboard Snapshot for Frontend Polling
    # ------------------------------------------------------------------
    def get_state(self) -> dict[str, Any]:
        with self._lock:
            job_copy = dict(self._job)
            logs_copy = list(self._logs)
            sim_params_copy = dict(self.sim_params)
            preflight_copy = self._last_preflight
            validation_copy = self._last_validation
            export_copy = self._last_export
            hw_check_copy = self._last_hw_check
            cached_snap = self._last_state_snapshot

        # CRITICAL for 200 Hz real-time hardware acquisition:
        # While a job is actively running, NEVER parse YAML configs, scan datasets,
        # or probe TCP sockets inside get_state() (doing so holds the Python GIL for
        # ~100 ms per 700 ms poll and injects 20-25 ms CAN frame jitter).
        if job_copy.get("running") and cached_snap is not None:
            fast = dict(cached_snap)
            fast["mode"] = self.mode
            fast["twin_target"] = self.twin_target
            fast["hw_status"] = hw_check_copy
            fast["sim_params"] = sim_params_copy
            fast["job"] = job_copy
            fast["preflight"] = preflight_copy
            fast["last_validation"] = validation_copy
            fast["last_export"] = export_copy
            fast["logs"] = logs_copy[-40:]
            return fast

        cfg = load_pace_config()
        stages = [
            {
                "key": k,
                "label": v["label"],
                "max_active_joints": int(v.get("max_active_joints", 18)),
                "amp_scale": float(v.get("amp_scale", 0.7)),
                "kp_scale": float(v["kp_scale"]),
                "kd_scale": float(v.get("kd_scale", 1.0)),
                "max_duration_s": float(v.get("max_duration_s", 20.0)),
                "min_duration_s": float(v.get("min_duration_s", 2.0)),
                "default_duration_s": 5.0 if k == "L2_single" else chirp_duration(v, None),
                "max_freq_hz": float(v.get("max_freq_hz", 2.0)),
            }
            for k, v in cfg.stages.items()
            if k in ("L2_single", "L3_limb", "L4_half")
        ]
        twin_status = query_twin_bridge_status(self.twin_target)
        snap = {
            "ok": True,
            "mode": self.mode,
            "twin_target": self.twin_target,
            "twin_status": twin_status,
            "hw_status": hw_check_copy,
            "sim_params": sim_params_copy,
            "sim_presets": SIM_GROUND_TRUTH_PRESETS,
            "stages": stages,
            "groups": [{"key": k, "label": lbl, "joints": js} for k, lbl, js in ALLOWED_GROUPS],
            "calibration": self.inspect_calibration(),
            "operator_safety": self.get_operator_safety_state(),
            "job": job_copy,
            "preflight": preflight_copy,
            "last_validation": validation_copy,
            "last_export": export_copy,
            "datasets": self.list_datasets(),
            "fit_runs": self.list_fit_runs(),
            "identified_pace": self.get_identified_pace_snapshot(),
            "logs": logs_copy[-40:],
        }
        with self._lock:
            self._last_state_snapshot = snap
        return snap
