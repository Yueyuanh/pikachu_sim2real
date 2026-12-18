#!/usr/bin/env python3
"""将验收通过的 PACE 辨识参数回灌写入：
  1. configs/actuators/identified_pace.yaml（本仓 Stage 02 -> Stage 04/05 唯一真源）
  2. 02-real2sim-pace/export_to_mjlab/v038_pace_export.json（以 V038 MJCF 关节名为键，供 mjlab_pikachu 重训直接消费）

支持同时传入多个分组拟合目录（例如先拟合 legs_10，再拟合 arms_head_10，合并一次导出）。

示例：
  python3 02-real2sim-pace/export_to_mjlab/export_identified.py \
    --run-dirs 02-real2sim-pace/pace_fit/runs/<legs_run> 02-real2sim-pace/pace_fit/runs/<upper_run>
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
from typing import Sequence

import yaml

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import IDENTIFIED_PACE_PATH, load_pace_config  # noqa: E402
from evaluation.evaluate_run import evaluate_pace_run  # noqa: E402


def export_pace_results(
    run_dirs: Sequence[Path],
    *,
    identified_yaml_path: Path = IDENTIFIED_PACE_PATH,
    mjlab_export_json: Path = _PACE_DIR / "export_to_mjlab" / "v038_pace_export.json",
) -> dict:
    """Merge one or more evaluated PACE run directories and export YAML + mjlab JSON."""
    if not run_dirs:
        raise ValueError("请选择至少一个通过独立验证的拟合结果")
    cfg = load_pace_config()
    evaluated = [(rdir, evaluate_pace_run(rdir)) for rdir in run_dirs]
    simulated = any(rep["source_backend"] != "hardware" for _, rep in evaluated)
    if simulated and identified_yaml_path.resolve() == IDENTIFIED_PACE_PATH.resolve():
        raise RuntimeError("仿真或未知来源参数仅可导出到演练目录，禁止覆盖实机 identified_pace.yaml")
    if identified_yaml_path.exists():
        doc = yaml.safe_load(identified_yaml_path.read_text(encoding="utf-8")) or {}
    else:
        doc = {}

    joints_yaml = dict(doc.get("joints") or {})
    # Migrate legacy servo_joint_1..3 placeholders if present
    for old_key in ("servo_joint_1", "servo_joint_2", "servo_joint_3"):
        joints_yaml.pop(old_key, None)
    for j in cfg.joints:
        joints_yaml.setdefault(
            j.name,
            {"armature_kgm2": 0.0024, "damping_nms": 0.1, "friction_nm": 0.1, "bias_rad": 0.0},
        )

    timing = dict(doc.get("timing") or {})
    mjlab_by_joint: dict[str, dict] = {}
    dataset_ids: list[str] = []
    rms_values: list[float] = []

    for rdir, rep in evaluated:
        if not rep["passed"]:
            raise RuntimeError(
                f"拟合目录 {rdir} 未通过验收门禁 ({rep['failures']})，拒绝导出！(请先补齐独立验证)"
            )
        dataset_ids.append(rdir.name)
        rms_values.append(float(rep["best_joint_rms_rad"]))

        buses_seen: set[str] = set()
        for row in rep["per_joint"]:
            sname = row["short_name"]
            mjcf_name = row["mjcf_name"]
            entry = {
                "armature_kgm2": round(float(row["armature_kgm2"]), 6),
                "damping_nms": round(float(row["damping_nms"]), 5),
                "friction_nm": round(float(row["friction_nm"]), 5),
                "bias_rad": round(float(row["bias_rad"]), 5),
            }
            joints_yaml[sname] = entry
            mjlab_by_joint[mjcf_name] = {
                **entry,
                "delay_steps": int(rep["delay_steps"]),
                "delay_s": round(float(rep["delay_ms"]) / 1000.0, 4),
            }
            if sname in cfg.by_name:
                buses_seen.add(cfg.by_name[sname].bus)

        delay_s = round(float(rep["delay_ms"]) / 1000.0, 4)
        if "can_lower" in buses_seen:
            timing["can_lower_delay_s"] = delay_s
        if "can_upper" in buses_seen:
            timing["can_upper_delay_s"] = delay_s
        if "servo_bus" in buses_seen:
            timing["servo_bus_delay_s"] = delay_s

    now_str = datetime.now(timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S %z")
    out_doc = {
        "metadata": {
            "status": "SIMULATED" if simulated else "IDENTIFIED",
            "dataset_id": ", ".join(dataset_ids),
            "excitation_signal": "v038_collision_free_chirp_0.2_to_2.5_hz",
            "identified_date": now_str,
            "validation_phase_rmse_rad": round(max(rms_values), 6) if rms_values else None,
        },
        "timing": timing,
        "joints": joints_yaml,
    }
    header = (
        "# =============================================================================\n"
        "# PACE Real2Sim 辨识产物（由 02-real2sim-pace/export_to_mjlab 自动导出）\n"
        "# =============================================================================\n\n"
    )
    identified_yaml_path.parent.mkdir(parents=True, exist_ok=True)
    identified_yaml_path.write_text(
        header + yaml.safe_dump(out_doc, allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )

    mjlab_payload = {
        "robot_model": "pikachu_v038",
        "exported_at": now_str,
        "source_runs": dataset_ids,
        "timing": timing,
        "joints": mjlab_by_joint,
    }
    mjlab_export_json.parent.mkdir(parents=True, exist_ok=True)
    mjlab_export_json.write_text(
        json.dumps(mjlab_payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    return {
        "identified_yaml": str(identified_yaml_path),
        "mjlab_export_json": str(mjlab_export_json),
        "exported_joint_count": len(mjlab_by_joint),
    }


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="将验收通过的 PACE 辨识参数导出到 configs/ 与 mjlab_pikachu")
    p.add_argument("--run-dirs", type=Path, nargs="+", required=True, help="一个或多个 PACE 拟合结果目录")
    p.add_argument("--out-yaml", type=Path, default=IDENTIFIED_PACE_PATH)
    p.add_argument("--out-json", type=Path, default=_PACE_DIR / "export_to_mjlab" / "v038_pace_export.json")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    res = export_pace_results(
        args.run_dirs,
        identified_yaml_path=args.out_yaml,
        mjlab_export_json=args.out_json,
    )
    print(json.dumps(res, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
