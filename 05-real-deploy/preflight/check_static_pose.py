"""L3 Active Static Standing & Safety Check helpers (biped / quad initial poses & E-stop latency)."""

from __future__ import annotations

import math
from typing import Any

from runtime.config import DeployConfig


def build_static_pose_summary(cfg: DeployConfig, telemetry: dict[str, Any]) -> dict[str, Any]:
    """Summarize joint tracking error, torque ratio, limit margin, and tilt stability."""
    joints = telemetry.get("joints", [])
    if not joints:
        return {"ok": False, "max_err_deg": 0.0, "max_effort_pct": 0.0, "min_margin_deg": 0.0, "tilt_deg": 0.0}

    dm_err = max(abs(float(j["err_deg"])) for j in joints if not j["is_servo"])
    servo_err = max(abs(float(j["err_deg"])) for j in joints if j["is_servo"])
    max_err = max(dm_err, servo_err)
    max_eff = max(float(j["effort_pct"]) for j in joints)
    min_margin = min(float(j["margin_deg"]) for j in joints)
    tilt = float(telemetry.get("imu", {}).get("tilt_deg", 0.0))
    ok = max_err < 12.0 and tilt < 15.0 and min_margin > -2.0
    _, overflows = cfg.compute_crawl_pose(clamped=True)
    return {
        "ok": ok,
        "pose_name": telemetry.get("fsm", {}).get("pose_name", ""),
        "fsm_state": telemetry.get("fsm", {}).get("state", "IDLE"),
        "max_err_deg": round(max_err, 2),
        "dm_err_deg": round(dm_err, 2),
        "servo_err_deg": round(servo_err, 2),
        "max_effort_pct": round(max_eff, 1),
        "min_margin_deg": round(min_margin, 2),
        "tilt_deg": round(tilt, 2),
        "base_z_m": telemetry.get("base_z_m"),
        "crawl_overflows": overflows,
        "estop_latency_ms": telemetry.get("last_estop_latency_ms"),
    }


def compute_pose_table(cfg: DeployConfig, pose_name: str) -> list[dict[str, Any]]:
    """Return expected target angles for `biped`, `crawl_clamped`, or `crawl_raw`."""
    if pose_name == "biped":
        vec = cfg.default_biped_policy
    elif pose_name == "crawl_clamped":
        vec, _ = cfg.compute_crawl_pose(clamped=True)
    else:
        vec, _ = cfg.compute_crawl_pose(clamped=False)
    rows: list[dict[str, Any]] = []
    for j in cfg.joints:
        t_deg = math.degrees(float(vec[j.policy_idx]))
        s_lo, s_hi = math.degrees(j.soft_limit_rad[0]), math.degrees(j.soft_limit_rad[1])
        rows.append(
            {
                "name": j.name,
                "zh_name": j.zh_name,
                "target_deg": round(t_deg, 2),
                "soft_limit_deg": [round(s_lo, 1), round(s_hi, 1)],
                "in_soft_limit": (s_lo - 0.1) <= t_deg <= (s_hi + 0.1),
            }
        )
    return rows
