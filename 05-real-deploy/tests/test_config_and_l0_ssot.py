"""Tests for SSOT config, deploy_safety.yaml freshness, L0 audit, and SHA-256 stamp."""

from __future__ import annotations

from pathlib import Path
import sys
import numpy as np

DEPLOY_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(DEPLOY_DIR))
from runtime._paths import bootstrap_paths

bootstrap_paths()

from preflight.check_static_ssot import run_l0_audit
from preflight.stamp import verify_stamp, write_stamp
from runtime.config import load_deploy_config


def test_config_loads_and_matches_ssot_mit_limits():
    cfg = load_deploy_config()
    assert len(cfg.joints) == 23
    assert len(cfg.dm_joints) == 20
    assert len(cfg.servo_joints) == 3
    assert cfg.external_gear_ratio == 1.0
    assert cfg.low_level_freq_hz >= 200.0
    assert cfg.default_mode == "full"
    assert cfg.default_servo_mode == "full"

    # DM3507 redline
    for name in ("left_arm_yaw", "right_arm_yaw"):
        j = cfg.by_name[name]
        assert j.actuator == "DM3507"
        assert j.mit_limits is not None
        assert abs(j.mit_limits.p_max - 12.566) < 1e-3
        assert j.mit_limits.v_max == 50.0
        assert j.mit_limits.t_max == 5.0
        # V3/V4 nominal kp=11.6502; V4-Opt/V5 real-deploy aligned kp=7.0
        assert abs(j.kp_nom - 7.0) < 1e-2 or abs(j.kp_nom - 11.6502) < 1e-2

    # DM4310/P redline
    for j in cfg.dm_joints:
        if j.actuator in ("DM4310", "DM4310P"):
            assert j.mit_limits is not None
            assert abs(j.mit_limits.p_max - 12.5) < 1e-3
            assert j.mit_limits.v_max == 30.0
            assert j.mit_limits.t_max == 10.0

    # Permutation round-trip
    vec = np.arange(23, dtype=np.float32)
    assert np.array_equal(cfg.policy_to_real(cfg.real_to_policy(vec)), vec)

    # Crawl init pose is inside scene.xml joint limits (no soft_limit clamping)
    crawl_pose, overflows = cfg.compute_crawl_pose()
    assert len(overflows) == 0
    for j in cfg.policy_joints:
        assert j.jnt_range_rad[0] - 1e-6 <= crawl_pose[j.policy_idx] <= j.jnt_range_rad[1] + 1e-6
        assert j.soft_limit_rad == j.jnt_range_rad


def test_l0_audit_passes_with_contract_19_19():
    cfg = load_deploy_config()
    res = run_l0_audit(cfg, run_contract_script=True)
    assert res["passed"] is True, res
    assert res["fail_count"] == 0
    contract_chk = next(c for c in res["checks"] if "verify_contract.py" in c["name"])
    assert contract_chk["status"] == "pass"
    assert "19/19" in contract_chk["detail"]


def test_stamp_write_verify_and_tamper_detection(tmp_path):
    cfg = load_deploy_config()
    stamp_file = tmp_path / "preflight_pass.json"
    stages = {k: {"passed": True} for k in ("L0", "L1", "L2", "L3")}
    doc = write_stamp(cfg, stages=stages, stamp_path=stamp_file)
    assert doc["all_required_passed"] is True

    ok, info = verify_stamp(cfg, stamp_path=stamp_file)
    assert ok is True, info

    # Tamper saved hash to simulate config/ONNX drift
    text = stamp_file.read_text(encoding="utf-8")
    tampered = text.replace(next(iter(doc["hashes"].values())), "0" * 64, 1)
    stamp_file.write_text(tampered, encoding="utf-8")
    ok2, info2 = verify_stamp(cfg, stamp_path=stamp_file)
    assert ok2 is False
    assert "失效" in info2["reason"]
