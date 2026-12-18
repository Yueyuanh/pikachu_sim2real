#!/usr/bin/env python3
"""Copy verified PACE direction/zero values into the twin mapping, without hardware I/O."""
import argparse
from pathlib import Path
import sys
import yaml

PACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACE))
from common.config import load_pace_config
from common.experiment_contract import MAPPING_PATH, assert_mapping_matches


def main(argv=None):
    p = argparse.ArgumentParser(description="离线同步已验证的 PACE 标定至数字孪生映射")
    p.add_argument("--joints", nargs="+", required=True)
    p.add_argument("--write", action="store_true", help="写入映射文件；默认只检查")
    args = p.parse_args(argv)
    cfg = load_pace_config()
    joints = cfg.resolve_joints(joints=args.joints, dm_only=True)
    if args.write:
        missing = [j.name for j in joints if not j.calibration.is_verified]
        if missing:
            raise ValueError(f"标定尚未验证，拒绝同步：{missing}")
        doc = yaml.safe_load(MAPPING_PATH.read_text())
        for j in joints:
            doc["joints"][j.name].update(direction=j.calibration.direction,
                motor_zero_rad=j.calibration.motor_zero_rad, sim_zero_offset_deg=0.,
                verified_direction=True, verified_zero=True)
        # Preserve the original commented map for local recovery.
        backup = MAPPING_PATH.with_suffix(".yaml.local.bak")
        backup.write_text(MAPPING_PATH.read_text())
        MAPPING_PATH.write_text(yaml.safe_dump(doc, allow_unicode=True, sort_keys=False))
    assert_mapping_matches(joints)
    print(f"{len(joints)} 个关节的方向与零点一致；未连接硬件")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
