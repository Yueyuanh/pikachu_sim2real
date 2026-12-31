"""Stateful workbench controller backing the `real-deploy` web UI (L0 -> L4)."""

from __future__ import annotations

import http.client
import json
import threading
import time
from typing import Any

from runtime._paths import bootstrap_paths

bootstrap_paths()

from policy_core.extended_orchestrator import skills_catalog_dict  # noqa: E402
from preflight.check_align_interactive import JointAlignmentWizard  # noqa: E402
from preflight.check_hw_readonly import ImuAlignmentSession, _quat_to_rpy_deg, run_l1_health_scan  # noqa: E402
from preflight.check_static_pose import build_static_pose_summary, compute_pose_table  # noqa: E402
from preflight.check_static_ssot import run_l0_audit  # noqa: E402
from preflight.rehearsal import run_rehearsal  # noqa: E402
from preflight.stamp import verify_stamp, write_stamp  # noqa: E402
from runtime.config import (  # noqa: E402
    DeployConfig,
    clamp_posture_velocity_limits,
    default_gamepad_velocity_limits,
    list_deploy_bundles,
    list_incremental_deploy_modes,
    load_deploy_config,
    resolve_deploy_bundle_dir,
    save_gamepad_velocity_limits,
)
from runtime.control_loop import DeployRuntime  # noqa: E402
from runtime.hardware_io import RealHardwareTransport, push_twin_mirror_frame, resolve_deploy_bridge  # noqa: E402
from telemetry.replay_compare import summarize_recording  # noqa: E402


class RealDeployWorkbench:
    """Thread-safe orchestrator for L0-L4 verification & deployment in the browser."""

    def __init__(
        self,
        cfg: DeployConfig | None = None,
        *,
        twin_port: int = 8082,
        enable_gamepad: bool = True,
        install_process_hooks: bool = True,
        run_initial_l0: bool = True,
        allow_real: bool = False,
        preselect_real: bool = False,
        root: bool = False,
        backend: str = "python",
    ) -> None:
        if backend not in ("python", "cpp"):
            raise ValueError(f"Unsupported backend: {backend!r}")
        self.cfg = cfg or load_deploy_config()
        self.backend = backend
        self.twin_port = int(twin_port)
        self.enable_gamepad = bool(enable_gamepad)
        self.install_process_hooks = bool(install_process_hooks)
        self._lock = threading.RLock()
        self.root = root
        self.allow_real = allow_real or root
        self.preselect_real = root or (preselect_real and self.allow_real)

        self.active_stage: str = "L4" if root else "L0"
        self.runtime: DeployRuntime | None = None
        self.l0_result: dict[str, Any] | None = None
        self.rehearsal: dict[str, Any] | None = None
        self.l1_scan: dict[str, Any] | None = None
        self.imu_align = ImuAlignmentSession()
        self.joint_align = JointAlignmentWizard(self.cfg)
        self.l3_safety_confirmed: bool = False
        self.l3_estop_test_ms: float | None = None
        self.last_shadow_eval: dict[str, Any] | None = None
        self.last_message: str = "就绪 · 请先查看 L0 静态审计并连接数字孪生 deploy 仿真"
        self.last_error: str = ""
        self._last_stamp_check: tuple[bool, dict[str, Any]] | None = None
        self._twin_status: dict[str, Any] = {"reachable": None, "viser_port": self.twin_port, "error": ""}
        self._twin_probe_at = 0.0
        self._twin_probe_busy = False

        if root:
            self.last_message = (
                "直达 L4（C++ RT 后端）· 请手动选择并连接目标"
                if self.backend == "cpp"
                else "直达 L4 · 请手动选择并连接目标"
            )
        elif run_initial_l0:
            try:
                self.l0_result = run_l0_audit(self.cfg, run_contract_script=False)
            except Exception as exc:
                self.last_error = f"L0 初始化失败: {exc}"

    # ------------------------------------------------------------------
    # Lifecycle & global E-STOP
    # ------------------------------------------------------------------
    def _reset_checks(self) -> None:
        self.l1_scan = None
        self.last_shadow_eval = None
        self.imu_align.reset()
        self.joint_align = JointAlignmentWizard(self.cfg)
        self.l3_safety_confirmed = False
        self.l3_estop_test_ms = None
        self._last_stamp_check = None
        if self.runtime:
            if hasattr(self.runtime, "clear_micro_passed"):
                self.runtime.clear_micro_passed()
            else:
                self.runtime.micro_passed.clear()

    def _check_l0(self) -> None:
        res = self.l0_result or {}
        if not res.get("passed") or not any(c["category"] == "contract" and c["status"] == "pass"
                                           for c in res.get("checks", [])):
            raise RuntimeError("请先完成 L0 完整契约审计")
        if not any(c["category"] == "udev" and c["status"] == "pass" for c in res["checks"]):
            raise RuntimeError("请先核对设备节点和 udev 规则，再重跑 L0")

    def _check_before_motion(self) -> None:
        self._check_l0()
        if not self.rehearsal or not self.rehearsal["passed"]:
            raise RuntimeError("请先在 L0 通过吊装与全增益地面演练")
        if not self.l1_scan:
            raise RuntimeError("设备状态读取失败，请重新连接")
        self._check_live_devices(self.l1_scan)
        # Unmeasured joints are optional. Never silently waive a detected fault.
        failed = self.joint_align.failed_measurements()
        if failed:
            raise RuntimeError("L2 已测出异常，请先复测 " + "、".join(failed))

    @staticmethod
    def _check_live_devices(scan: dict[str, Any]) -> None:
        if not (scan["dm_ok"] and scan["servo_ok"] and scan["imu"]["ok"]):
            issues = scan["dm_issues"] + scan["servo_issues"]
            if not scan["imu"]["ok"]:
                issues.append("IMU 未就绪，请保持水平静止")
            raise RuntimeError("设备异常，保持失能 · " + " · ".join(issues[:3]))

    def _authorize_real(self, action: str) -> None:
        rt = self._require_runtime()
        if not self.allow_real or not rt.transport.is_real_hardware or self.active_stage not in ("L3", "L4"):
            raise RuntimeError("实机仅在 L3/L4 允许现场操作")
        if self.root and self.active_stage == "L4":
            if action not in ("damping", "stand_up", "rl_policy") or not self.l3_safety_confirmed:
                raise RuntimeError("直达模式请先确认现场防护，仅开放阻尼、静态和手动接管")
            if not self.l1_scan:
                raise RuntimeError("请重新连接实机读取设备状态")
            self._check_live_devices(self.l1_scan)
            return
        self._check_before_motion()
        if self.active_stage == "L4" and not (self._last_stamp_check and self._last_stamp_check[0]):
            raise RuntimeError("请先在本次连接中完成 L3 静态验收")
        if not self.l3_safety_confirmed:
            raise RuntimeError("请先确认吊装和物理急停")
        if (action == "stand_up" and self.active_stage == "L3") or (action == "static_test" and self.active_stage != "L3"):
            raise RuntimeError("请按当前阶段选择站姿增益")
        if action == "micro_step" and self.active_stage != "L3":
            raise RuntimeError("请在 L3 执行单轴微动")
        if action == "rl_policy" and self.active_stage != "L4":
            raise RuntimeError("实机策略仅在 L4 手动接入")
        if (action == "damping" and self.l3_estop_test_ms is not None and self.l3_estop_test_ms < 20
                and len(rt.micro_passed) != len(self.cfg.dm_joints)):
            raise RuntimeError("急停测试已通过，请从 IDLE 逐轴微动")
        if action != "damping":
            if self.l3_estop_test_ms is None or self.l3_estop_test_ms >= 20:
                raise RuntimeError("请在 L3 纯阻尼下测急停，失能反馈需小于 20 ms")
            if action != "micro_step" and len(rt.micro_passed) != len(self.cfg.dm_joints):
                raise RuntimeError("请先完成 L3 全部电机单轴微动")

    def close(self) -> None:
        with self._lock:
            rt = self.runtime
            if rt is not None:
                rt.stop()
            self.runtime = None
            self.active_stage = "L4" if self.root else "L0"
            self._reset_checks()
            if rt and rt.disable_error:
                raise RuntimeError(rt.disable_error)

    def connect_runtime(
        self,
        *,
        target: str = "sim",
        twin_port: int | None = None,
        deploy_mode: str | None = None,
        servo_mode: str | None = None,
        torque_scale: float = 1.0,
        mirror_twin: bool = False,
        start_loops: bool = True,
    ) -> dict[str, Any]:
        deploy_mode = str(deploy_mode or self.cfg.default_mode)
        servo_mode = str(servo_mode or self.cfg.default_servo_mode)
        strict_twin = target == "twin-limits"
        if strict_twin:
            target = "twin"
        if target not in ("twin", "sim", "real"):
            raise ValueError(f"Unsupported target: {target!r}")
        if self.runtime is not None:
            raise RuntimeError("请先断开当前目标")
        if target == "real":
            if not self.allow_real:
                raise RuntimeError("离线工作台，实机入口已锁定")
            if not self.root:
                self._check_l0()
            if not start_loops:
                raise RuntimeError("实机必须开启看门狗")
        if twin_port is not None:
            self.twin_port = int(twin_port)
        self._reset_checks()

        if self.backend == "cpp":
            from cpp_backend.cpp_runtime import CppDeployRuntime

            runtime_cls: Any = CppDeployRuntime
        else:
            runtime_cls = DeployRuntime

        rt = runtime_cls(
            self.cfg,
            target=target,
            twin_target=self.twin_port,
            deploy_mode=deploy_mode,
            servo_mode=servo_mode,
            torque_scale=torque_scale,
            enable_gamepad=self.enable_gamepad,
            install_process_hooks=self.install_process_hooks,
            mirror_twin=mirror_twin,
            simulate_real_limits=strict_twin,
            authorize_real=self._authorize_real if target == "real" else None,
        )
        try:
            rt.open()
            scan = run_l1_health_scan(self.cfg, rt.transport, read_registers=True)
            if target == "real" and self.root and scan["hardware_issues"]:
                raise RuntimeError("设备异常，保持失能 · " + " · ".join(scan["hardware_issues"][:3]))
            self.l1_scan = scan
            if start_loops:
                rt.start_loops()
        except Exception as exc:
            self.l1_scan = None
            rt.stop()
            self.last_error = f"连接 {target} 失败: {exc}"
            raise

        with self._lock:
            self.runtime = rt
            if self.root:
                self.active_stage = "L4"
            elif target == "real":
                self.active_stage = "L2" if self.active_stage == "L2" else "L1"
            else:
                self.active_stage = "L0"
            self.last_error = ""
            self.last_message = f"已连接 {target} · 请检查设备反馈与当前状态"
        return {"ok": True, "target": target, "twin_port": self.twin_port}

    def disconnect_runtime(self) -> dict[str, Any]:
        self.close()
        self.last_message = "已安全断开并发送失能指令"
        return {"ok": True}

    def select_bundle(self, bundle_spec: str) -> dict[str, Any]:
        """Switch active policy bundle while disconnected/disarmed (resets L0/rehearsal)."""
        with self._lock:
            if self.runtime is not None:
                raise RuntimeError("请先断开当前连接（确保电机失能）再切换策略模型")
            bdir = resolve_deploy_bundle_dir(bundle_spec)
            if not (bdir / "policy_meta.yaml").is_file():
                raise ValueError(f"未找到模型包: {bundle_spec}")
            self.cfg = load_deploy_config(bundle_dir=bdir)
            self.l0_result = None
            self.rehearsal = None
            self._reset_checks()
            if not self.root:
                try:
                    self.l0_result = run_l0_audit(self.cfg, run_contract_script=False)
                except Exception as exc:
                    self.last_error = f"L0 初始化失败: {exc}"
            self.last_error = ""
            self.last_message = f"已切换策略模型为 {self.cfg.bundle_id}（连接后生效）"
            return {"ok": True, "bundle_id": self.cfg.bundle_id}

    def emergency_stop(self, reason: str = "Web 界面触发紧急急停") -> dict[str, Any]:
        rt = self._require_runtime()
        testing = (self.active_stage == "L3" and rt.transport.is_real_hardware
                   and rt.fsm.state.value == "DAMPING" and rt.fsm.micro_step is None
                   and self.l3_safety_confirmed)
        self.l3_safety_confirmed = False
        self.last_shadow_eval = None
        self._last_stamp_check = None
        lat_ms = rt.emergency_stop(reason)
        if rt.disable_error:
            self.l3_estop_test_ms = None
            raise RuntimeError(rt.disable_error)
        if testing and self.runtime is rt:
            self.l3_estop_test_ms = lat_ms
        self.last_message = f"急停锁存 · {lat_ms:.2f} ms · 确认现场安全后再解除"
        return {"ok": True, "latency_ms": round(lat_ms, 2), "reason": reason}

    def clear_estop(self) -> dict[str, Any]:
        rt = self._require_runtime()
        rt.clear_estop()
        self._last_stamp_check = None
        if rt.transport.is_real_hardware and self.active_stage == "L4" and not self.root:
            self.active_stage = "L3"
        self.l3_safety_confirmed = False
        self.last_message = "已解除急停锁存，回到只读 IDLE"
        return {"ok": True}

    def _require_runtime(self) -> DeployRuntime:
        if self.runtime is None:
            raise RuntimeError("尚未连接运行目标，请先点击「连接 Twin Deploy / Local Sim / 实机」")
        return self.runtime

    def set_stage(self, stage: str) -> dict[str, Any]:
        if stage not in ("L0", "L1", "L2", "L3", "L4"):
            raise ValueError(f"Unknown stage: {stage}")
        rt = self.runtime
        if stage != self.active_stage and rt:
            if rt.transport.is_real_hardware:
                if self.root:
                    raise RuntimeError("管理员实机连接仅开放 L4，切换向导请先断开")
                if stage == "L3":
                    self._check_before_motion()
                if stage == "L4" and not (self._last_stamp_check and self._last_stamp_check[0]):
                    raise RuntimeError("请先完成本次连接的 L3 静态验收")
                if stage == "L0":
                    raise RuntimeError("请先断开实机再进行 L0 演练")
            if rt.fsm.state.is_armed and (stage in ("L1", "L2") or rt.transport.is_real_hardware):
                if not (self.active_stage == "L3" and stage == "L4" and rt.fsm.state.value == "STAND_UP"):
                    self.emergency_stop(f"切换至 {stage} 自动失能")
            if (not rt.transport.is_real_hardware and "L3" in (stage, self.active_stage)
                    and rt.fsm.state.value not in ("E_STOP", "DAMPING_LATCHED")):
                rt.reset_simulation("biped_suspended" if stage == "L3" else "biped")
            if self.active_stage == "L1":
                self.imu_align.restart_hold()
            if stage in ("L1", "L2"):
                self._last_stamp_check = None
                self.l3_safety_confirmed = False
                self.l3_estop_test_ms = None
                if hasattr(rt, "clear_micro_passed"):
                    rt.clear_micro_passed()
                else:
                    rt.micro_passed.clear()
        if self.active_stage != stage:
            self.last_shadow_eval = None
        self.active_stage = stage
        return {"ok": True, "stage": stage}

    # ------------------------------------------------------------------
    # L0 actions
    # ------------------------------------------------------------------
    def rehearse(self) -> dict[str, Any]:
        if self.runtime:
            raise RuntimeError("请先断开目标，演练使用独立的本机仿真")
        self.rehearsal = None
        self.rehearsal = run_rehearsal(self.cfg)
        self.last_message = "吊装与全增益地面演练通过" if self.rehearsal["passed"] else self.rehearsal["reason"]
        return self.rehearsal

    def run_l0(self, *, run_contract_script: bool = True) -> dict[str, Any]:
        if self.runtime:
            raise RuntimeError("请先断开目标")
        self.l0_result = None
        self.rehearsal = None
        res = run_l0_audit(self.cfg, run_contract_script=run_contract_script)
        self.l0_result = res
        if run_contract_script:
            self.rehearse()
        self.last_message = f"L0 审计完成：PASS {res['pass_count']} / WARN {res['warn_count']} / FAIL {res['fail_count']}"
        return res

    # ------------------------------------------------------------------
    # L1 actions (read-only health + servo hold_zero + 3-axis IMU align)
    # ------------------------------------------------------------------
    def _readonly(self, stage: str) -> DeployRuntime:
        rt = self._require_runtime()
        if rt.transport.is_real_hardware and self.active_stage != stage:
            raise RuntimeError(f"请先进入 {stage}")
        if rt.fsm.state.is_armed:
            raise RuntimeError("请先急停并确认已失能")
        return rt

    def run_l1_scan(self) -> dict[str, Any]:
        rt = self._readonly("L4" if self.root else "L1")
        self.l1_scan = None
        res = run_l1_health_scan(self.cfg, rt.transport, read_registers=True)
        self.l1_scan = res
        self.last_message = (
            f"设备状态已更新 · DM {res['dm_online']}/{res['dm_total']} · "
            f"舵机 {res['servo_online']}/{res['servo_total']} · IMU {'OK' if res['imu']['ok'] else 'WARN'}"
        )
        return res

    def disable_and_zero_servos(self) -> dict[str, Any]:
        rt = self._readonly("L1")
        if rt.transport.is_real_hardware:
            rt.transport.set_servo_torque(None, False)
        else:
            rt.set_servo_mode("hold_zero")
        self.run_l1_scan()
        return {"ok": True, "servo_mode": "hold_zero"}

    def imu_align_action(self, payload: dict[str, Any]) -> dict[str, Any]:
        rt = self._readonly("L1")
        act = str(payload.get("action", "status"))
        if act == "reset":
            self.imu_align.reset()
            return {"ok": True, "imu_align": self.imu_align.status_dict()}
        if act == "zero_yaw":
            rt = self._require_runtime()
            rt.transport.zero_imu_yaw()
            self.imu_align.reset()
            return {"ok": True, "imu_align": self.imu_align.status_dict()}
        if act == "set_mount":
            rt = self._require_runtime()
            r = float(payload.get("roll_deg", 0.0))
            p = float(payload.get("pitch_deg", 0.0))
            y = float(payload.get("yaw_deg", 0.0))
            rt.transport.set_imu_mount_rpy_deg(r, p, y)
            self.imu_align.reset()
            self.run_l1_scan()
            return {"ok": True, "mount_rpy_deg": [r, p, y]}
        if act == "observe":
            snap = rt.latest_snapshot
            try:
                if snap is None or not snap.imu.online or not 0 <= snap.imu.age_ms <= self.cfg.safety.imu_timeout_ms:
                    raise RuntimeError("IMU 反馈过期")
                if rt.transport.is_real_hardware:
                    rt.validate_feedback(snap, require_disabled=True)
                if payload.get("step_id") == self.imu_align.current_step()["id"]:
                    self.imu_align.observe(snap)
            except Exception:
                self.imu_align.restart_hold()
                raise
            return {"ok": True, "imu_align": self.imu_align.status_dict()}
        raise ValueError(f"Unknown imu_align action: {act}")

    # ------------------------------------------------------------------
    # L2 actions (torque-free 23-joint direction / limit / servo scale)
    # ------------------------------------------------------------------
    def l2_action(self, payload: dict[str, Any]) -> dict[str, Any]:
        act = str(payload.get("action", "status"))
        rt = self._readonly("L2")
        name = str(payload.get("joint", self.joint_align.active_joint))
        if act == "select":
            detail = self.joint_align.select_joint(name)
            return {"ok": True, "detail": detail, "l2": self.joint_align.status_dict()}
        if act == "next":
            detail = self.joint_align.next_joint()
            return {"ok": True, "detail": detail, "l2": self.joint_align.status_dict()}
        if act == "confirm":
            if rt.transport.is_real_hardware:
                rt.validate_feedback(rt.latest_snapshot, require_disabled=True)
            detail = self.joint_align.confirm_manual(
                name, payload.get("passed") is True, str(payload.get("note", ""))
            )
            return {"ok": True, "detail": detail}

        snap = rt.latest_snapshot
        if snap is None:
            raise RuntimeError("未收到反馈")
        if rt.transport.is_real_hardware:
            rt.validate_feedback(snap, require_disabled=True)
        if act == "baseline":
            detail = self.joint_align.capture_baseline(name, snap)
        elif act == "zero":
            detail = self.joint_align.capture_zero(name, snap)
        elif act == "verify_direction":
            detail = self.joint_align.verify_direction(name, snap)
        elif act in ("stop_low", "stop_high"):
            which = "low" if act == "stop_low" else "high"
            detail = self.joint_align.capture_stop(name, which, snap)
        elif act == "servo_scale_point":
            angle_deg = float(payload.get("known_angle_deg", 0.0))
            ticks = snap.servos[name].raw_ticks
            if not rt.transport.is_real_hardware:
                ticks = int(payload.get("ticks", ticks))
            detail = self.joint_align.record_servo_scale_point(name, angle_deg, ticks)
        else:
            raise ValueError(f"Unknown L2 action: {act}")
        return {"ok": True, "detail": detail}

    # ------------------------------------------------------------------
    # L3 / L4 runtime control actions
    # ------------------------------------------------------------------
    def runtime_action(self, payload: dict[str, Any]) -> dict[str, Any]:
        act = str(payload.get("action", ""))
        rt = self._require_runtime()
        if self.active_stage in ("L1", "L2") and act in ("damping", "stand_up", "micro_step", "rl_policy"):
            raise RuntimeError("当前是无力矩检查阶段")

        if act == "set_safety_confirm":
            if rt.transport.is_real_hardware:
                if self.active_stage not in ("L3", "L4") or rt.fsm.state.value == "E_STOP":
                    raise RuntimeError("请先解除急停并进入 L3/L4")
                if not self.root:
                    self._check_before_motion()
            self.l3_safety_confirmed = payload.get("confirmed") is True
            if not self.l3_safety_confirmed and rt.fsm.state.is_armed:
                self.emergency_stop("取消现场安全确认")
            return {"ok": True, "l3_safety_confirmed": self.l3_safety_confirmed}
        if act == "heartbeat":
            rt.operator_heartbeat()
            return {"ok": True}
        if rt.transport.is_real_hardware and act in ("damping", "stand_up", "micro_step", "rl_policy"):
            if self.active_stage == "L3":
                self._last_stamp_check = None
            if act == "rl_policy" and self.active_stage != "L4":
                raise RuntimeError("实机策略仅在 L4 手动接入")
        if act in ("damping", "stand_up", "shadow_eval", "micro_step", "rl_policy") or (
                act == "set_options" and ("servo_mode" in payload or "deploy_mode" in payload)):
            self.last_shadow_eval = None
        if act == "set_options":
            if rt.fsm.state.is_armed and any(k in payload for k in ("torque_scale","servo_mode","deploy_mode")):
                raise RuntimeError("请先失能再修改参数")
            if "deploy_mode" in payload:
                rt.set_deploy_mode(str(payload["deploy_mode"]))
            if "servo_mode" in payload:
                rt.set_servo_mode(str(payload["servo_mode"]))
            if "torque_scale" in payload:
                raise ValueError("策略固定全增益，静态测试自动使用低刚度")
            if "mirror_twin" in payload:
                rt.set_mirror_twin(bool(payload["mirror_twin"]))
            if "bypass_policy_guard" in payload:
                rt.set_bypass_policy_guard(bool(payload["bypass_policy_guard"]))
            return {"ok": True}
        if act == "damping":
            if rt.transport.is_real_hardware and not self.l3_safety_confirmed:
                raise RuntimeError("请先勾选现场吊装安全确认后再使能阻尼")
            rt.enter_damping()
            self.last_message = "已进入 DAMPING 纯阻尼安全港"
            return {"ok": True}
        if act == "stand_up":
            if rt.transport.is_real_hardware and not self.l3_safety_confirmed:
                raise RuntimeError("请先勾选现场吊装安全确认后再执行姿态站立")
            pose = str(payload.get("pose_name", "biped"))
            dur = float(payload["duration_s"]) if payload.get("duration_s") else None
            auto_rl = bool(payload.get("auto_enter_rl", False))
            tol_deg = float(payload.get("pose_tol_deg", 5.0))
            slow_pd = bool(payload.get("slow_pd_mode", False))
            should_auto_rec = self.cfg.auto_record_in_l4 and (auto_rl or slow_pd or pose.startswith("crawl") or pose == "prone")
            started_here = False
            if should_auto_rec and not rt.blackbox.is_recording:
                tag = (
                    "l4_auto" if auto_rl
                    else ("l4_prone_hold" if pose == "prone" else ("l4_crawl_hold" if pose.startswith("crawl") else ("l4_biped_hold" if slow_pd else "l4_stand")))
                )
                rt.blackbox.start(target=rt.target, mode=rt.deploy_mode, servo_mode=rt.servo_mode, tag=tag)
                started_here = True
            try:
                res = rt.enter_stand_up(
                    pose_name=pose,
                    duration_s=dur,
                    auto_enter_rl=auto_rl,
                    pose_tol_deg=tol_deg,
                    static_test=self.active_stage == "L3",
                    slow_pd_mode=slow_pd,
                )
            except Exception:
                if started_here:
                    rt.blackbox.request_flush(flush_reason="stand_up_aborted")
                raise
            self.last_message = (
                f"正在缓慢进入 {res['pose_name']} ({res.get('duration_s', '--')}s)，到位(±{tol_deg:.0f}°)后将自动切入 RL 控制"
                if auto_rl
                else f"正在缓慢过渡至静态姿态: {res['pose_name']} ({res.get('duration_s', '--')}s，≤8°/s)"
            )
            return {"ok": True, **res}
        if act == "shadow_eval":
            posture = str(payload.get("posture", "biped"))
            dur_s = float(payload.get("duration_s", 2.0))
            res_sh = rt.run_shadow_inference_eval(posture=posture, duration_s=dur_s)
            if self.runtime is not rt or rt.fsm.state.value in ("E_STOP", "DAMPING_LATCHED"):
                raise RuntimeError("状态变化，已丢弃过期的评估结果")
            self.last_shadow_eval = res_sh
            self.last_message = f"开环影子推理 [{res_sh['verdict']}]：{res_sh['headline']}"
            return {"ok": True, "shadow_eval": res_sh}
        if act == "micro_step":
            if rt.transport.is_real_hardware and not self.l3_safety_confirmed:
                raise RuntimeError("请先勾选现场吊装安全确认后再执行单轴微动")
            jname = str(payload["joint"])
            res = rt.start_micro_step(jname)
            self.last_message = f"L3 单轴微动测试: {jname} (±{res['amp_deg']:.1f}°)"
            return {"ok": True, **res}
        if act == "rl_policy":
            if self.cfg.auto_record_in_l4 and not rt.blackbox.is_recording:
                rt.blackbox.start(target=rt.target, mode=rt.deploy_mode, servo_mode=rt.servo_mode, tag="l4_auto")
            res_rl = rt.enter_rl_policy(require_static_pose=True, posture=payload.get("posture"))
            self.last_message = f"RL 策略已接管 (posture={res_rl['start_posture']}, mode={rt.deploy_mode}, servo={rt.servo_mode}, scale={rt.torque_scale})"
            return {"ok": True, **res_rl}
        if act in ("gamepad_refresh", "gamepad_tuning") and rt.transport.is_real_hardware and rt.fsm.state.value == "RL_POLICY":
            raise RuntimeError("策略运行时禁止更改手柄设置")
        if act == "gamepad_refresh":
            res_gp = rt.refresh_gamepad()
            self.last_message = f"手柄重扫：{'已连接 ' + res_gp.get('name', '') if res_gp.get('connected') else res_gp.get('error', '未检测到')}"
            return {"ok": True, **res_gp}
        if act == "gamepad_tuning":
            res_gt = rt.update_gamepad_tuning(
                deadzone=float(payload["deadzone"]) if "deadzone" in payload else None,
                filter_alpha=float(payload["filter_alpha"]) if "filter_alpha" in payload else None,
                ramp_seconds=float(payload["ramp_seconds"]) if "ramp_seconds" in payload else None,
            )
            return {"ok": True, **res_gt}
        if act == "gamepad_velocity":
            return self.update_gamepad_velocity(payload)
        if act == "walk_briefly":
            rt.walk_briefly(reverse=payload.get("reverse") is True)
            return {"ok": True}
        if act == "cmd_vel":
            rt.set_manual_cmd_vel(
                float(payload.get("vx", 0.0)),
                float(payload.get("vy", 0.0)),
                float(payload.get("wz", 0.0)),
            )
            return {"ok": True}
        if act == "posture":
            rt.request_posture_switch(str(payload.get("posture", "biped")))
            return {"ok": True}
        if act == "toggle_posture":
            target_posture = rt.toggle_posture_switch()
            self.last_message = f"已请求切换姿态 -> {'四足' if target_posture == 'quad' else '双足'}"
            return {"ok": True, "target": target_posture}
        if act == "trigger_motion":
            res_m = rt.trigger_motion(str(payload.get("skill", "")), source="上位机")
            self.last_message = f"已触发表演动作：{res_m['code']} {res_m['label_zh']}"
            return {"ok": True, "motion": res_m}
        if act == "stop_motion":
            stopped = rt.stop_motion(source="上位机")
            self.last_message = "已中止表演动作，恢复稳态" if stopped else "当前无正在播放的表演动作"
            return {"ok": True, "stopped": stopped}
        if act in ("power", "power_toggle"):
            cmd = "toggle" if act == "power_toggle" else str(payload.get("command", "toggle"))
            if (
                self.cfg.auto_record_in_l4
                and rt.fsm.state.value == "STAND_UP"
                and rt.fsm.pose_name == "prone"
                and not rt.blackbox.is_recording
            ):
                rt.blackbox.start(target=rt.target, mode=rt.deploy_mode, servo_mode=rt.servo_mode, tag="l4_auto")
            res_p = rt.trigger_power(cmd, source="上位机")
            self.last_message = f"已触发开关机动作 ({cmd}) -> {res_p['phase']}"
            return {"ok": True, "power": res_p}
        if act == "recovery":
            res_r = rt.trigger_recovery(source="上位机")
            self.last_message = f"已触发倒地恢复 -> {res_r['phase']}"
            return {"ok": True, "recovery": res_r}
        if act == "reset_sim":
            posture = str(payload.get("posture", "biped"))
            rt.reset_simulation(posture)
            self.last_message = f"仿真已重置为 {posture}"
            return {"ok": True}
        if act == "record_start":
            tag = str(payload.get("tag", self.active_stage.lower()))
            name = rt.blackbox.start(target=rt.target, mode=rt.deploy_mode, servo_mode=rt.servo_mode, tag=tag)
            self.last_message = f"已开始记录日志: {name}"
            return {"ok": True, "recording": name}
        if act == "record_stop":
            if rt.transport.is_real_hardware and rt.fsm.state.value == "RL_POLICY":
                raise RuntimeError("策略运行时必须持续记录日志")
            p = rt.blackbox.stop_and_flush(flush_reason="operator_stop")
            self.last_message = f"日志已保存: {p.name if p else '无帧'}"
            return {"ok": True, "path": str(p) if p else None, "summary": rt.blackbox.last_saved_summary}
        raise ValueError(f"Unknown runtime action: {act}")

    # ------------------------------------------------------------------
    # Stamp & recordings
    # ------------------------------------------------------------------
    def generate_stamp(self, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        payload = payload or {}
        rt = self._require_runtime()
        if not rt.transport.is_real_hardware or self.active_stage != "L3":
            raise RuntimeError("仿真仅供演练，签章须在实机 L3 完成")
        self._authorize_real("static_test")
        rt.validate_feedback(rt.latest_snapshot)
        tel = rt.telemetry_dict()
        if (rt.fsm.state.value != "STAND_UP" or rt.fsm.pose_name != "biped" or rt.fsm.stand_progress < 1
                or rt.fsm.pose_max_err_rad > rt.fsm.pose_tol_rad or not build_static_pose_summary(self.cfg, tel)["ok"]
                or not all(m.enabled for m in rt.latest_snapshot.dm_motors.values())):
            raise RuntimeError("双足静态未到位或反馈异常")
        now = time.strftime("%Y-%m-%d %H:%M:%S")
        stages = {stage: {"passed": True, "checked_at": now} for stage in ("L0", "L3")}
        for stage, passed in self._optional_stages().items():
            stages[stage] = {"passed": passed, "skipped": not passed}
            if passed:
                stages[stage]["checked_at"] = now
        stages["L3"].update(estop_latency_ms=self.l3_estop_test_ms, micro_passed=sorted(rt.micro_passed))
        doc = write_stamp(self.cfg, stages=stages, notes=str(payload.get("notes", "")))
        self._last_stamp_check = verify_stamp(self.cfg)
        if not self._last_stamp_check[0]:
            raise RuntimeError(self._last_stamp_check[1]["reason"])
        self.last_message = f"已生成 preflight_pass.json（all_required_passed={doc['all_required_passed']}）"
        return {"ok": True, "stamp": doc}

    def list_recordings(self) -> list[dict[str, Any]]:
        if self.runtime is not None:
            return self.runtime.blackbox.list_recordings()
        from telemetry.blackbox import BlackboxRecorder

        return BlackboxRecorder(self.cfg.recordings_dir, joint_names=tuple(j.mjcf_name for j in self.cfg.policy_joints)).list_recordings()

    def replay_recording_to_twin(self, filename: str) -> dict[str, Any]:
        if self.runtime and (self.runtime.target == "twin" or self.runtime.mirror_twin):
            raise RuntimeError("请先断开孪生或关闭实时镜像")
        path = (self.cfg.recordings_dir / filename).resolve()
        if not path.is_file() or self.cfg.recordings_dir.resolve() not in path.parents:
            raise ValueError("日志文件不存在")
        summary = summarize_recording(path)
        import numpy as np

        data = np.load(path, allow_pickle=False)
        q_last = data["q"][-1]
        quat_last = data["quat_wxyz"][-1]
        pushed = push_twin_mirror_frame(
            self.twin_port,
            {
                "label": f"replay:{filename}",
                "dq_policy": data["dq"][-1].tolist(),
                "tau_policy": data["tau"][-1].tolist(),
                "quat_wxyz": [float(v) for v in quat_last],
                "q_policy": [float(v) for v in q_last],
                "q_target_policy": [float(v) for v in data["q_des"][-1]],
            },
        )
        return {"ok": True, "summary": summary, "twin_pushed": pushed}

    def get_gamepad_velocity_state(self) -> dict[str, Any]:
        if self.runtime is not None:
            return self.runtime.get_gamepad_velocity_limits_dict()
        tr = self.cfg.twist_ranges
        lims = self.cfg.gamepad_velocity_limits or default_gamepad_velocity_limits(
            tr, biped_reverse_mps=self.cfg.biped_reverse_mps
        )
        return {
            "biped": lims["biped"].to_dict(),
            "crawl": lims["crawl"].to_dict(),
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

    def update_gamepad_velocity(self, payload: dict[str, Any]) -> dict[str, Any]:
        save = bool(payload.get("save", False))
        reset_defaults = bool(payload.get("reset_defaults", False))
        rt = self.runtime
        if rt is not None:
            res = rt.update_gamepad_velocity_limits(payload, save=save, reset_defaults=reset_defaults)
        else:
            tr = self.cfg.twist_ranges
            if reset_defaults:
                updated = default_gamepad_velocity_limits(tr, biped_reverse_mps=self.cfg.biped_reverse_mps)
            else:
                updated = dict(
                    self.cfg.gamepad_velocity_limits
                    or default_gamepad_velocity_limits(tr, biped_reverse_mps=self.cfg.biped_reverse_mps)
                )
                for posture in ("biped", "crawl"):
                    if posture in payload and isinstance(payload[posture], dict):
                        updated[posture] = clamp_posture_velocity_limits(
                            posture, payload[posture], tr, updated[posture]
                        )
            saved_path = None
            if save:
                updated, saved_path = save_gamepad_velocity_limits(
                    updated,
                    tr,
                    path=self.cfg.gamepad_velocity_path,
                    biped_reverse_mps=self.cfg.biped_reverse_mps,
                )
            self.cfg.gamepad_velocity_limits = dict(updated)
            res = self.get_gamepad_velocity_state()
            res["saved"] = save
            if saved_path is not None:
                res["saved_path"] = str(saved_path)
        bi = res["biped"]
        cr = res["crawl"]
        tag = "并保存为默认配置" if save else "（当前会话生效）"
        self.last_message = (
            f"遥控器梯形速度范围已更新{tag} · "
            f"双足 vx[{bi['vx_rev']:.2f}/{bi['vx_fwd']:.2f}] vy±{bi['vy_max']:.2f} wz±{bi['wz_max']:.2f} · "
            f"四足 vx[{cr['vx_rev']:.2f}/{cr['vx_fwd']:.2f}] vy±{cr['vy_max']:.2f} wz±{cr['wz_max']:.2f}"
        )
        return {"ok": True, "gamepad_velocity": res}

    # ------------------------------------------------------------------
    # Unified polled state snapshot
    # ------------------------------------------------------------------
    def _twin_status_snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        if not self._twin_probe_busy and now - self._twin_probe_at > 1.5:
            self._twin_probe_busy = True
            self._twin_probe_at = now
            threading.Thread(target=self._probe_twin, name="twin-probe", daemon=True).start()
        return dict(self._twin_status)

    def _probe_twin(self) -> None:
        port = self.twin_port
        try:
            try:
                b_host, b_port, v_port = resolve_deploy_bridge(port)
                conn = http.client.HTTPConnection(b_host, b_port, timeout=0.5)
                try:
                    conn.request("GET", "/api/deploy/status")
                    resp = conn.getresponse()
                    doc = json.loads(resp.read().decode("utf-8") or "{}")
                finally:
                    conn.close()
                ok = resp.status == 200 and isinstance(doc, dict) and doc.get("ok") is True
                st: dict[str, Any] = {
                    "reachable": ok,
                    "mode": doc.get("mode"),
                    "mode_label": doc.get("mode_label"),
                    "deploy_sim_open": bool(doc.get("deploy_sim_open")),
                    "mirror_active": bool(doc.get("mirror_active")),
                    "label": doc.get("label", ""),
                    "estop_active": bool(doc.get("estop_active")),
                    "estop_reason": doc.get("estop_reason", ""),
                    "viser_port": int(doc.get("viser_port", v_port)),
                    "bridge_port": int(doc.get("bridge_port", b_port)),
                    "error": "" if ok else f"HTTP {resp.status}",
                }
            except Exception as exc:
                st = {
                    "reachable": False,
                    "viser_port": port,
                    "bridge_port": None,
                    "error": str(exc)[:160],
                }
            st["checked_at"] = time.time()
            self._twin_status = st
        finally:
            self._twin_probe_busy = False

    def _optional_stages(self) -> dict[str, bool]:
        return {"L1": self.imu_align.status_dict()["all_confirmed"],
                "L2": self.joint_align.status_dict()["all_passed"]}

    def get_state(self) -> dict[str, Any]:
        stamp_ok, stamp_info = self._last_stamp_check or (False, {"reason": "本次尚未完成实机验收"})
        rt = self.runtime
        tel = rt.telemetry_dict() if rt else None
        l3_summary = build_static_pose_summary(self.cfg, tel) if tel else None
        l2_snap = rt.latest_snapshot if rt and self.active_stage == "L2" else None

        if tel and self.active_stage == "L1" and tel["imu"]["online"]:
            tel["imu"]["relative_deg"] = _quat_to_rpy_deg(self.imu_align.relative_quat(tel["imu"]["quat_wxyz"]))
        _, crawl_overflows = self.cfg.compute_crawl_pose()
        return {
            "stage": self.active_stage,
            "connected": rt is not None,
            "backend": self.backend,
            "allow_real": self.allow_real,
            "preselect_real": self.preselect_real,
            "root": self.root,
            "static_kp_scale": self.cfg.safety.static_kp_scale,
            "twin_port": self.twin_port,
            "twin": self._twin_status_snapshot(),
            "message": self.last_message,
            "error": self.last_error or (tel.get("last_error", "") if tel else ""),
            "bundle_id": self.cfg.bundle_id,
            "available_bundles": list_deploy_bundles(),
            "deploy_modes": list_incremental_deploy_modes(),
            "skills_catalog": skills_catalog_dict(),
            "gamepad_motion_bindings": self.cfg.gamepad_motion_bindings.to_dict(),
            "gamepad_motions_path": str(self.cfg.gamepad_motions_path),
            "pace_version": self.cfg.pace_version,
            "low_level_freq_hz": self.cfg.low_level_freq_hz,
            "servo_stop_wait_ms": round(1000 * RealHardwareTransport.SERVO_WRITE_ACK_WAIT_S * len(self.cfg.servo_joints), 2),
            "policy_freq_hz": self.cfg.policy_freq_hz,
            "stamp": {"ok": stamp_ok, "reason": stamp_info.get("reason", "")},
            "l0": self.l0_result,
            "rehearsal": self.rehearsal,
            "l1": self.l1_scan,
            "imu_align": self.imu_align.status_dict(),
            "l2": self.joint_align.status_dict(l2_snap),
            "l3": {
                "safety_confirmed": self.l3_safety_confirmed,
                "estop_test_ms": self.l3_estop_test_ms,
                "summary": l3_summary,
                "biped_table": compute_pose_table(self.cfg, "biped"),
                "crawl_clamped_table": compute_pose_table(self.cfg, "crawl_clamped"),
                "crawl_overflows": crawl_overflows,
            },
            "telemetry": tel,
            "gamepad_velocity": self.get_gamepad_velocity_state(),
            "shadow_eval": self.last_shadow_eval,
            "recordings": self.list_recordings()[:15],
        }
