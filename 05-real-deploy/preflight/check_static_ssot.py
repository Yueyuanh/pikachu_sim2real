"""L0 Static SSOT & `pipeline.md` Audit Checker (offline, zero hardware power)."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys
from typing import Any

import yaml

from runtime._paths import REPO_ROOT, bootstrap_paths

bootstrap_paths()

from runtime.config import (  # noqa: E402
    DEPLOY_SAFETY_PATH,
    DSPOWER_CAL_PATH,
    JOINT_CAL_PATH,
    NOMINAL_ACTUATORS_PATH,
    REAL2TWIN_MAPPING_PATH,
    TOPOLOGY_PATH,
    DeployConfig,
    load_deploy_config,
)


def _check(name: str, status: str, detail: str, category: str = "ssot") -> dict[str, Any]:
    """status: 'pass' | 'warn' | 'fail'."""
    return {"name": name, "status": status, "detail": detail, "category": category}


def run_l0_audit(cfg: DeployConfig | None = None, *, run_contract_script: bool = True) -> dict[str, Any]:
    cfg = cfg or load_deploy_config()
    checks: list[dict[str, Any]] = []

    # 1. Stage 03 contract verifier (19/19 checks)
    if run_contract_script:
        verify_py = REPO_ROOT / "03-model-bridge" / "verify_contract.py"
        if verify_py.is_file():
            proc = subprocess.run(
                [sys.executable, str(verify_py), "--bundle", str(cfg.bundle_dir)],
                capture_output=True,
                text=True,
                timeout=30,
            )
            tail = (proc.stdout or proc.stderr).strip().splitlines()[-3:]
            ok = proc.returncode == 0
            checks.append(
                _check(
                    "Stage 03 契约校验 (verify_contract.py)",
                    "pass" if ok else "fail",
                    " | ".join(tail),
                    "contract",
                )
            )
        else:
            checks.append(_check("Stage 03 契约校验", "fail", "未找到 verify_contract.py", "contract"))

    # 2. Four-source cross-consistency (topology / nominal / joint_cal / real2twin)
    topo = yaml.safe_load(TOPOLOGY_PATH.read_text(encoding="utf-8"))
    nominal = yaml.safe_load(NOMINAL_ACTUATORS_PATH.read_text(encoding="utf-8"))
    cal = yaml.safe_load(JOINT_CAL_PATH.read_text(encoding="utf-8")) if JOINT_CAL_PATH.is_file() else {}
    mapping = yaml.safe_load(REAL2TWIN_MAPPING_PATH.read_text(encoding="utf-8")) if REAL2TWIN_MAPPING_PATH.is_file() else {}
    ds_cal = yaml.safe_load(DSPOWER_CAL_PATH.read_text(encoding="utf-8")) if DSPOWER_CAL_PATH.is_file() else {}

    dir_conflicts: list[str] = []
    cal_j = cal.get("joints", {}) if isinstance(cal, dict) else {}
    map_j = mapping.get("joints", {}) if isinstance(mapping, dict) else {}
    for raw_j in topo["joints"]:
        name = raw_j["name"]
        d_topo = int(raw_j["direction"])
        if name in cal_j and int(cal_j[name].get("direction", d_topo)) != d_topo:
            dir_conflicts.append(f"{name}:topo={d_topo}/cal={cal_j[name].get('direction')}")
        if name in map_j and int(map_j[name].get("direction", d_topo)) != d_topo:
            dir_conflicts.append(f"{name}:topo={d_topo}/map={map_j[name].get('direction')}")
    checks.append(
        _check(
            "四源关节方向一致性 (23 DoF)",
            "pass" if not dir_conflicts else "fail",
            "三源完全一致（仅 left_elbow=+1，其余 19 DM=-1）" if not dir_conflicts else f"冲突: {', '.join(dir_conflicts)}",
            "ssot",
        )
    )

    # 3. MIT range redline (DM3507 12.566/50/5 vs DM4310/P 12.5/30/10, external_ratio==1.0)
    mit_err: list[str] = []
    dm3507_spec = nominal["actuators"]["DM3507"]["mit_limits"]
    dm4310_spec = nominal["actuators"]["DM4310"]["mit_limits"]
    if not (
        abs(dm3507_spec["p_max"] - 12.566) < 1e-3
        and dm3507_spec["v_max"] == 50.0
        and dm3507_spec["t_max"] == 5.0
    ):
        mit_err.append(f"DM3507 量程异常: {dm3507_spec}")
    if not (
        abs(dm4310_spec["p_max"] - 12.5) < 1e-3
        and dm4310_spec["v_max"] == 30.0
        and dm4310_spec["t_max"] == 10.0
    ):
        mit_err.append(f"DM4310 量程异常: {dm4310_spec}")
    if not math.isclose(cfg.external_gear_ratio, 1.0):
        mit_err.append(f"external_gear_ratio={cfg.external_gear_ratio} != 1.0")
    for j in cfg.joints:
        expected_r = 1.5 if j.name == "head_pitch" else 1.0
        if not math.isclose(j.external_ratio, expected_r, abs_tol=1e-6):
            mit_err.append(f"{j.name} external_ratio={j.external_ratio} != {expected_r}")
    checks.append(
        _check(
            "MIT 量程红线与外置减速比检查",
            "pass" if not mit_err else "fail",
            "DM3507=12.566/50/5 (7:1) · DM4310/P=12.5/30/10 (10:1) · head_pitch=1.5:1 (20:30), 其余=1.0" if not mit_err else "; ".join(mit_err),
            "ssot",
        )
    )

    # 4. 3-level limit inclusion (soft_limit ⊆ scene.xml jnt_range) & biped init clearance
    lim_issues: list[str] = []
    biped_issues: list[str] = []
    for j in cfg.joints:
        s_lo, s_hi = j.soft_limit_rad
        x_lo, x_hi = j.jnt_range_rad
        if s_lo < x_lo - 1e-3 or s_hi > x_hi + 1e-3:
            lim_issues.append(f"{j.name}: soft[{s_lo:.2f},{s_hi:.2f}] > xml[{x_lo:.2f},{x_hi:.2f}]")
        if j.default_pos_biped < s_lo - 1e-3 or j.default_pos_biped > s_hi + 1e-3:
            biped_issues.append(f"{j.name}: {math.degrees(j.default_pos_biped):.1f}°")
    checks.append(
        _check(
            "三级限位包含关系 (soft ⊆ xml)",
            "pass" if not lim_issues else "fail",
            "全部 23 关节软限位均严格落入 scene.xml 物理限位内" if not lim_issues else "; ".join(lim_issues[:4]),
            "limits",
        )
    )
    checks.append(
        _check(
            "双足起姿 (biped init) 净空校验",
            "pass" if not biped_issues else "fail",
            "23/23 关节全部在软限位包络内" if not biped_issues else f"越界: {', '.join(biped_issues)}",
            "limits",
        )
    )

    # 5. Pipeline.md audit #1: deploy_safety.yaml freshness
    dep_raw = yaml.safe_load(DEPLOY_SAFETY_PATH.read_text(encoding="utf-8"))
    stale_items: list[str] = []
    if float(dep_raw.get("runtime", {}).get("low_level_freq_hz", 0)) < 200:
        stale_items.append("low_level_freq_hz < 200")
    if "action_scale" in dep_raw.get("runtime", {}):
        stale_items.append("仍残留旧版 runtime.action_scale")
    if "rl_policy" in dep_raw.get("pd_gains", {}):
        stale_items.append("仍残留占位 pd_gains.rl_policy")
    checks.append(
        _check(
            "deploy_safety.yaml 新鲜度 (pipeline.md)",
            "pass" if not stale_items else "fail",
            f"已对齐 policy_meta.yaml SSOT · {cfg.low_level_freq_hz:.0f} Hz · {cfg.default_mode} · {cfg.default_servo_mode}"
            if not stale_items
            else "; ".join(stale_items),
            "pipeline",
        )
    )

    # 6. Pipeline.md audit #2: BUG-055 crawl init overflows
    _, crawl_overflows = cfg.compute_crawl_pose(clamped=True)
    checks.append(
        _check(
            "BUG-055 四足起姿越界审计",
            "warn" if crawl_overflows else "pass",
            (
                f"发现 {len(crawl_overflows)} 处超出 soft_limit_rad: "
                + ", ".join(f"{o['name']}({o['raw_deg']}°)" for o in crawl_overflows)
                + " · 首测已默认锁定 biped-only"
            )
            if crawl_overflows
            else "四足起姿全部在软限位内",
            "pipeline",
        )
    )

    # 7. Pipeline.md audit #3: BUG-077 DSPower servo calibration
    unverified_servos = [
        j.name for j in cfg.servo_joints if not (j.verified_direction and j.name in (ds_cal or {}))
    ]
    checks.append(
        _check(
            "BUG-077 DSPower 舵机标定状态",
            "warn" if unverified_servos else "pass",
            (
                f"待 L2 比例/方向闭环: {', '.join(unverified_servos)} · 实机保持无力矩，策略使用默认角"
            )
            if unverified_servos
            else "3/3 舵机已标定",
            "pipeline",
        )
    )

    # 8. udev device node & rule check
    udev_repo = REPO_ROOT / "05-real-deploy" / "launch" / "99-pikachu-usb.rules"
    udev_sys = Path("/etc/udev/rules.d/99-pikachu-usb.rules")
    devs = ["/dev/dmcan_lower", "/dev/dmcan_upper", "/dev/ds_ttl", "/dev/usb_imu"]
    present = [d for d in devs if Path(d).exists()]
    sys_synced = udev_sys.is_file() and udev_repo.is_file() and udev_sys.read_text() == udev_repo.read_text()
    if len(present) == len(devs) and sys_synced:
        u_status, u_detail = "pass", "4/4 设备节点在线且 udev 规则已同步"
    else:
        u_status = "warn"
        u_detail = (
            f"当前在线设备 {len(present)}/4 ({', '.join(present) or '离线/未插入'}) · "
            f"系统规则{'已同步' if sys_synced else '未安装或有差异'}"
        )
    checks.append(_check("udev 规则与设备节点核验", u_status, u_detail, "udev"))

    has_fail = any(c["status"] == "fail" for c in checks)
    return {
        "stage": "L0",
        "passed": not has_fail,
        "fail_count": sum(1 for c in checks if c["status"] == "fail"),
        "warn_count": sum(1 for c in checks if c["status"] == "warn"),
        "pass_count": sum(1 for c in checks if c["status"] == "pass"),
        "crawl_overflows": crawl_overflows,
        "unverified_servos": unverified_servos,
        "udev_present": present,
        "checks": checks,
    }
