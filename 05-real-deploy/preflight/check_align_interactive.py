"""L2 Torque-Free 23-Joint Direction, Cross-Talk, Limit/Stroke & DSPower Scale Wizard."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from runtime.config import DeployConfig, JointDeploySpec
from runtime.hardware_io import HardwareSnapshot

# Human-readable anatomical positive-direction hints matching V038 scene.xml <axis>.
POSITIVE_DIRECTION_HINTS: dict[str, str] = {
    "left_hip_pitch": "左大腿向前摆（+Y 轴，正向屈髋）",
    "left_hip_roll": "左大腿向外侧抬（+X 轴，左外展）",
    "left_hip_yaw": "左腿脚尖向外/左扭（+Z 轴）",
    "left_knee": "左小腿向后屈膝（+ 屈膝，与右膝镜像相反）",
    "left_ankle_pitch": "左脚尖向上勾起（背屈为 -，下压为 +，请观察箭头）",
    "right_hip_pitch": "右大腿向后摆（与左髋俯仰镜像相反）",
    "right_hip_roll": "右大腿向内收（与左髋横滚镜像相反）",
    "right_hip_yaw": "右腿脚尖向左/内扭（与左髋偏航镜像相反）",
    "right_knee": "右小腿向前伸/反向屈（- 屈膝，与左膝镜像相反）",
    "right_ankle_pitch": "右脚尖反向摆动（与左踝镜像相反）",
    "left_arm_pitch": "左臂向后/向上摆动（按箭头方向）",
    "left_arm_roll": "左臂向上/内抬（URDF 0°为侧平举）",
    "left_arm_yaw": "左大臂绕轴旋转（DM3507，按箭头方向）",
    "left_elbow": "左小臂向正向弯折（全机唯一 direction=+1）",
    "right_arm_pitch": "右臂按箭头方向摆动（与左臂镜像相反）",
    "right_arm_roll": "右臂向外/下压（URDF 0°为侧平举）",
    "right_arm_yaw": "右大臂绕轴旋转（DM3507，按箭头方向）",
    "right_elbow": "右小臂向正向弯折（按箭头方向）",
    "head_pitch": "低头方向（+10° 低头限位，-45° 抬头）",
    "head_roll": "头向右歪（+12° 限位，-10° 左歪）",
    "head_yaw": "头向左转（DSPower ID=1，待 BUG-077 比例核实）",
    "tail_pitch": "尾向下压（DSPower ID=2，待 BUG-077 比例核实）",
    "tail_yaw": "尾向左摆（DSPower ID=3，待 BUG-077 比例核实）",
}


class JointAlignmentWizard:
    """Tracks L2 torque-free alignment checks across all 23 joints."""

    def __init__(self, cfg: DeployConfig) -> None:
        self.cfg = cfg
        self.active_joint: str = cfg.joints[0].name
        self.baselines: dict[str, np.ndarray] = {}
        self.records: dict[str, dict[str, Any]] = {}
        self.servo_scale_points: dict[str, list[dict[str, float]]] = {}

    def select_joint(self, name: str) -> dict[str, Any]:
        if name not in self.cfg.by_name:
            raise ValueError(f"Unknown joint: {name}")
        self.active_joint = name
        return self.joint_detail(name)

    def next_joint(self) -> dict[str, Any]:
        names = [j.name for j in self.cfg.joints]
        idx = names.index(self.active_joint)
        self.active_joint = names[(idx + 1) % len(names)]
        return self.joint_detail(self.active_joint)

    def capture_baseline(self, name: str, snap: HardwareSnapshot) -> dict[str, Any]:
        if name not in self.cfg.by_name:
            raise ValueError(f"Unknown joint: {name}")
        self.records[name] = {}
        self.servo_scale_points.pop(name, None)
        self.baselines[name] = snap.q_policy.astype(np.float64).copy()
        rec = self.records.setdefault(name, {})
        rec["baseline_deg"] = round(math.degrees(float(snap.q_policy[self.cfg.by_name[name].policy_idx])), 2)
        return self.joint_detail(name, snap)

    def capture_zero(self, name: str, snap: HardwareSnapshot) -> dict[str, Any]:
        rec = self.records.setdefault(name, {})
        rec.pop("manual_confirmed", None)
        q = float(snap.q_policy[self.cfg.by_name[name].policy_idx])
        rec["zero_deg"] = round(math.degrees(q), 2)
        rec["zero_passed"] = abs(q) <= 0.03
        return self.joint_detail(name, snap)

    def verify_direction(
        self,
        name: str,
        snap: HardwareSnapshot,
        *,
        min_delta_deg: float = 8.0,
        max_crosstalk_deg: float = 1.5,
    ) -> dict[str, Any]:
        j: JointDeploySpec = self.cfg.by_name[name]
        base = self.baselines.get(name)
        if base is None:
            raise RuntimeError("请先点击「记录当前基准位」，再沿正方向手掰该关节至少 8°")
        deltas_deg = np.degrees(snap.q_policy.astype(np.float64) - base)
        target_delta = float(deltas_deg[j.policy_idx])

        crosstalk: list[dict[str, Any]] = []
        for other in self.cfg.joints:
            if other.name == name:
                continue
            d = float(deltas_deg[other.policy_idx])
            if abs(d) >= max_crosstalk_deg:
                crosstalk.append({"name": other.name, "zh_name": other.zh_name, "delta_deg": round(d, 2)})

        dir_ok = target_delta >= min_delta_deg
        ct_ok = len(crosstalk) == 0
        passed = dir_ok and ct_ok
        note = (
            f"正方向核验通过 Δ={target_delta:+.1f}° · 无串号"
            if passed
            else (
                f"检测到串号/耦合联动: {', '.join(c['name']+'('+str(c['delta_deg'])+'°)' for c in crosstalk[:3])}"
                if not ct_ok
                else f"方向或幅值不足: Δ={target_delta:+.1f}°（期望 ≥ +{min_delta_deg:.0f}°）"
            )
        )
        rec = self.records.setdefault(name, {})
        rec.pop("manual_confirmed", None)
        rec.update(
            {
                "direction_delta_deg": round(target_delta, 2),
                "crosstalk": crosstalk,
                "direction_passed": passed,
                "direction_note": note,
            }
        )
        return self.joint_detail(name, snap)

    def capture_stop(self, name: str, which: str, snap: HardwareSnapshot) -> dict[str, Any]:
        if which not in ("low", "high"):
            raise ValueError("which must be 'low' or 'high'")
        j = self.cfg.by_name[name]
        q_deg = math.degrees(float(snap.q_policy[j.policy_idx]))
        rec = self.records.setdefault(name, {})
        rec.pop("manual_confirmed", None)
        rec[f"meas_{which}_deg"] = q_deg

        if "meas_low_deg" in rec and "meas_high_deg" in rec:
            lo_m = float(rec["meas_low_deg"])
            hi_m = float(rec["meas_high_deg"])
            span_meas = abs(hi_m - lo_m)
            soft_lo, soft_hi = math.degrees(j.soft_limit_rad[0]), math.degrees(j.soft_limit_rad[1])
            xml_lo, xml_hi = math.degrees(j.jnt_range_rad[0]), math.degrees(j.jnt_range_rad[1])
            span_sim = xml_hi - xml_lo
            # Require an outward margin for hand measurement uncertainty.
            margin = 0.5
            covers_soft = (math.isfinite(lo_m) and math.isfinite(hi_m)
                           and lo_m + margin <= soft_lo and hi_m - margin >= soft_hi)
            rec["span_meas_deg"] = round(span_meas, 2)
            rec["span_sim_deg"] = round(span_sim, 2)
            rec["span_err_deg"] = round(span_meas - span_sim, 2)
            rec["limits_passed"] = covers_soft
            rec["limits_note"] = (
                f"行程覆盖软限位及 0.5° 测量余量 · 跨度差 {rec['span_err_deg']:+.1f}°"
                if covers_soft
                else f"实测行程 [{min(lo_m,hi_m):.1f}°, {max(lo_m,hi_m):.1f}°] 未完整覆盖软限位 [{soft_lo:.1f}°, {soft_hi:.1f}°]"
            )
        return self.joint_detail(name, snap)

    def confirm_manual(self, name: str, passed: bool, note: str = "") -> dict[str, Any]:
        rec = self.records.setdefault(name, {})
        if passed and not self._measured_ok(name):
            raise RuntimeError("请先通过零位、方向、串号及软限位检查，舵机还需实测比例与方向")
        rec["manual_confirmed"] = bool(passed)
        if note:
            rec["manual_note"] = note
        return self.joint_detail(name)

    def record_servo_scale_point(self, name: str, known_angle_deg: float, ticks: int) -> dict[str, Any]:
        j = self.cfg.by_name.get(name)
        if j is None or not j.is_servo:
            raise ValueError(f"Not a DSPower servo joint: {name}")
        pts = self.servo_scale_points.setdefault(name, [])
        pts.append({"angle_deg": float(known_angle_deg), "ticks": int(ticks)})
        pts = pts[-6:]
        self.servo_scale_points[name] = pts

        rec = self.records.setdefault(name, {})
        rec.pop("manual_confirmed", None)
        rec.pop("servo_scale", None)
        if len(pts) >= 2:
            p0, p1 = pts[0], pts[-1]
            da = p1["angle_deg"] - p0["angle_deg"]
            dt = p1["ticks"] - p0["ticks"]
            if abs(da) >= 5.0 and dt != 0:
                cpd = abs(dt / da)
                err_360 = abs(cpd - 4096.0 / 360.0)
                err_270 = abs(cpd - 4096.0 / 270.0)
                best = "270°/4096 (DS-R003E)" if err_270 < err_360 else "360°/4096"
                rec["servo_scale"] = {
                    "counts_per_deg": round(cpd, 3),
                    "ref_360": round(4096.0 / 360.0, 3),
                    "ref_270": round(4096.0 / 270.0, 3),
                    "best_match": best,
                    "measured_direction": 1 if (dt / da) > 0 else -1,
                    "points": pts,
                }
        return self.joint_detail(name)

    def failed_measurements(self) -> list[str]:
        failures = []
        for name, rec in self.records.items():
            if (any(rec.get(k) is False for k in ("zero_passed", "direction_passed", "limits_passed", "manual_confirmed"))
                    or ("servo_scale" in rec and not self._servo_scale_ok(name))):
                failures.append(self.cfg.by_name[name].zh_name)
        return failures

    def _measured_ok(self, name: str) -> bool:
        j = self.cfg.by_name[name]
        rec = self.records.get(name, {})
        if not (rec.get("zero_passed") and rec.get("direction_passed") and rec.get("limits_passed")):
            return False
        if not j.is_servo:
            return True
        return self._servo_scale_ok(name)

    def _servo_scale_ok(self, name: str) -> bool:
        j = self.cfg.by_name[name]
        scale = self.records[name].get("servo_scale", {})
        return (scale.get("measured_direction") == j.direction
                and math.isclose(scale["counts_per_deg"], j.counts_per_turn / 360, rel_tol=0.05))

    def joint_detail(self, name: str, snap: HardwareSnapshot | None = None) -> dict[str, Any]:
        j = self.cfg.by_name[name]
        rec = self.records.get(name, {})
        q_deg = math.degrees(float(snap.q_policy[j.policy_idx])) if snap is not None else 0.0
        ticks = snap.servos[name].raw_ticks if (snap is not None and j.is_servo and name in snap.servos) else None
        return {
            "name": j.name,
            "zh_name": j.zh_name,
            "group": j.group,
            "actuator": j.actuator,
            "id_label": f"S{j.servo_id}" if j.is_servo else f"0x{j.tx_id:02X}",
            "is_servo": j.is_servo,
            "direction": j.direction,
            "urdf_axis": list(j.urdf_axis),
            "hint": POSITIVE_DIRECTION_HINTS.get(j.name, "按箭头方向缓慢旋转"),
            "soft_limit_deg": [round(math.degrees(j.soft_limit_rad[0]), 1), round(math.degrees(j.soft_limit_rad[1]), 1)],
            "jnt_range_deg": [round(math.degrees(j.jnt_range_rad[0]), 1), round(math.degrees(j.jnt_range_rad[1]), 1)],
            "q_deg": q_deg,
            "servo_ticks": ticks,
            "calibrated": (snap.servos[name].calibrated if snap is not None and j.is_servo else True),
            "record": rec,
            "measured_ok": self._measured_ok(name),
            "passed": bool(rec.get("manual_confirmed") and self._measured_ok(name)),
        }

    def status_dict(self, snap: HardwareSnapshot | None = None) -> dict[str, Any]:
        rows = [self.joint_detail(j.name, snap) for j in self.cfg.joints]
        passed_count = sum(1 for r in rows if r["passed"])
        return {
            "active_joint": self.active_joint,
            "active_detail": self.joint_detail(self.active_joint, snap),
            "passed_count": passed_count,
            "total_count": len(rows),
            "all_passed": passed_count == len(rows),
            "joints": rows,
        }
