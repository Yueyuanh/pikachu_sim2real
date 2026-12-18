#!/usr/bin/env python3
"""评估一次 PACE 拟合结果是否通过验收门禁（Sim vs Real 残差、参数边界饱和检测、延迟合理性）。

示例：
  python3 02-real2sim-pace/evaluation/evaluate_run.py --run-dir 02-real2sim-pace/pace_fit/runs/<run_id>
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import load_pace_config  # noqa: E402


def evaluate_pace_run(
    run_dir: Path,
    *,
    max_joint_rms_rad: float = 0.035,
    max_bias_abs_rad: float = 0.08,
    max_delay_ms: float = 40.0,
) -> dict:
    """Inspect a PACE run directory (`summary.json` / `fit_result.json`) and judge acceptance."""
    summary_path = run_dir / "summary.json"
    fit_res_path = run_dir / "fit_result.json"
    if summary_path.exists():
        raw = json.loads(summary_path.read_text(encoding="utf-8"))
    elif fit_res_path.exists():
        raw = json.loads(fit_res_path.read_text(encoding="utf-8"))
    else:
        raise FileNotFoundError(f"未在 {run_dir} 中找到 summary.json 或 fit_result.json")

    best = raw.get("best_params") or raw
    joint_order = list(raw.get("joint_order") or best.get("joint_order") or [])
    if not joint_order:
        raise ValueError("拟合摘要中缺少 joint_order")

    dt_s = float(raw.get("dt", 0.005))
    if "best_score" not in raw:
        raise ValueError("拟合摘要缺少实测 best_score")
    best_score = float(raw["best_score"])
    joint_rms = float(
        raw.get("best_joint_rms_rad", math.sqrt(max(0.0, best_score) / max(1, len(joint_order))))
    )
    delay_steps = int(round(float(best.get("delay_steps", 0))))
    delay_ms = delay_steps * dt_s * 1000.0

    armature = [float(x) for x in best["armature"]]
    damping = [float(x) for x in best["damping"]]
    friction = [float(x) for x in best["friction"]]
    bias = [float(x) for x in best["bias"]]

    arrays = [armature, damping, friction, bias]
    if any(len(a) != len(joint_order) or not np.isfinite(a).all() for a in arrays) or not math.isfinite(best_score) or not math.isfinite(joint_rms) or best_score < 0 or dt_s <= 0:
        raise ValueError("拟合结果长度或数值无效")
    if any(v < 0 for a in arrays[:3] for v in a) or delay_steps < 0:
        raise ValueError("物理参数或延迟为负数")
    warnings: list[str] = []
    failures: list[str] = []

    if joint_rms > max_joint_rms_rad:
        failures.append(
            f"平均关节拟合 RMSE = {joint_rms:.4f} rad ({math.degrees(joint_rms):.2f}°) "
            f"> 门禁上限 {max_joint_rms_rad:.4f} rad ({math.degrees(max_joint_rms_rad):.2f}°)"
        )
    if delay_ms > max_delay_ms:
        failures.append(f"辨识延迟 {delay_ms:.1f} ms > 上限 {max_delay_ms:.1f} ms（请核对时间戳同步与 CAN 带宽）")

    validation_path = run_dir / "held_out_validation.json"
    validation = json.loads(validation_path.read_text()) if validation_path.exists() else {}
    if raw.get("schema_version") != 2:
        failures.append("缺少 v2 完整实验控制契约")
    if not validation.get("passed"):
        failures.append("尚未通过独立录包验证")
    if not validation.get("cross_gain"):
        failures.append("尚未通过另一组增益的独立验证")
    if validation and validation.get("source_backend") != raw.get("source_backend"):
        failures.append("验证来源与拟合来源不一致")
    cfg = load_pace_config()
    per_joint: list[dict] = []
    for i, mjcf_name in enumerate(joint_order):
        rec = cfg.by_mjcf.get(mjcf_name)
        is_small = rec is not None and (rec.actuator == "DM3507" or not rec.is_dm_motor)
        arm_hi = 0.015 if is_small else 0.05
        damp_hi = 0.6 if is_small else 1.5
        fric_hi = 0.4 if is_small else 0.8

        flags: list[str] = []
        if abs(bias[i]) > max_bias_abs_rad:
            flags.append(f"bias过大({math.degrees(bias[i]):+.2f}°)")
            warnings.append(
                f"{mjcf_name}: 辨识零偏 {math.degrees(bias[i]):+.2f}° 偏大，建议复查该关节机械零点标定"
            )
        if armature[i] >= arm_hi * 0.96:
            flags.append("armature贴上界")
            warnings.append(f"{mjcf_name}: armature={armature[i]:.5f} 贴近搜索上界 {arm_hi}")
        if damping[i] >= damp_hi * 0.96:
            flags.append("damping贴上界")
            warnings.append(f"{mjcf_name}: damping={damping[i]:.4f} 贴近搜索上界 {damp_hi}")
        if friction[i] >= fric_hi * 0.96:
            flags.append("friction贴上界")
            warnings.append(f"{mjcf_name}: friction={friction[i]:.4f} 贴近搜索上界 {fric_hi}")

        per_joint.append({
            "mjcf_name": mjcf_name,
            "short_name": rec.name if rec else mjcf_name,
            "armature_kgm2": round(armature[i], 6),
            "damping_nms": round(damping[i], 5),
            "friction_nm": round(friction[i], 5),
            "bias_rad": round(bias[i], 5),
            "bias_deg": round(math.degrees(bias[i]), 3),
            "flags": flags,
        })

    report = {
        "source_backend": raw.get("source_backend", "unknown"),
        "held_out_validation": validation,
        "run_dir": str(run_dir),
        "passed": len(failures) == 0,
        "best_joint_rms_rad": round(joint_rms, 6),
        "best_joint_rms_deg": round(math.degrees(joint_rms), 3),
        "delay_steps": delay_steps,
        "delay_ms": round(delay_ms, 2),
        "dt_s": dt_s,
        "failures": failures,
        "warnings": warnings,
        "per_joint": per_joint,
    }
    (run_dir / "evaluation_report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return report


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pikachu V038 PACE 拟合结果验收评估")
    p.add_argument("--run-dir", type=Path, required=True, help="PACE 拟合输出目录")
    p.add_argument("--max-rms-rad", type=float, default=0.035, help="验收 RMSE 阈值 [rad] (默认 0.035 ≈ 2.0°)")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    rep = evaluate_pace_run(args.run_dir, max_joint_rms_rad=args.max_rms_rad)
    status = "✅ PASS" if rep["passed"] else "❌ FAIL"
    print(
        f"\n=== PACE 验收评估：{status} ===\n"
        f"  平均拟合 RMSE : {rep['best_joint_rms_rad']:.5f} rad ({rep['best_joint_rms_deg']:.2f}°)\n"
        f"  辨识延迟      : {rep['delay_steps']} 步 ({rep['delay_ms']:.1f} ms @ dt={rep['dt_s']*1000:.1f} ms)\n"
    )
    for row in rep["per_joint"]:
        flag_s = ("  ⚠️ " + ", ".join(row["flags"])) if row["flags"] else ""
        print(
            f"  {row['short_name']:18s} Ja={row['armature_kgm2']:.5f}  "
            f"d={row['damping_nms']:.4f}  fc={row['friction_nm']:.4f}  "
            f"bias={row['bias_deg']:+6.2f}°{flag_s}"
        )
    if rep["warnings"]:
        print("\n告警：")
        for w in rep["warnings"]:
            print(f"  - {w}")
    if rep["failures"]:
        print("\n失败项（未通过验收）：")
        for f in rep["failures"]:
            print(f"  - {f}")
    return 0 if rep["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
