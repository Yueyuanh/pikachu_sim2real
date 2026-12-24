#!/usr/bin/env python3
"""Unified CLI entrypoint for Stage 05 L0-L3 preflight checks & stamp verification."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from runtime._paths import bootstrap_paths, ensure_runtime_python  # noqa: E402

ensure_runtime_python()
bootstrap_paths()

from preflight.check_hw_readonly import run_l1_health_scan  # noqa: E402
from preflight.check_static_ssot import run_l0_audit  # noqa: E402
from preflight.stamp import verify_stamp  # noqa: E402
from runtime.config import load_deploy_config  # noqa: E402
from runtime.hardware_io import RealHardwareTransport  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Pikachu V038 Preflight Checks (L0-L3)")
    p.add_argument("--stage", choices=("rehearsal", "L0", "L1", "verify-stamp"), default="L0")
    p.add_argument("--json", action="store_true", help="Output raw JSON")
    args = p.parse_args(argv)

    cfg = load_deploy_config()
    if args.stage == "rehearsal":
        from preflight.rehearsal import run_rehearsal

        res = run_rehearsal(cfg)
        print(json.dumps(res, indent=2, ensure_ascii=False))
        return 0 if res["passed"] else 1

    if args.stage == "verify-stamp":
        ok, info = verify_stamp(cfg)
        print(json.dumps({"ok": ok, **info}, indent=2, ensure_ascii=False))
        return 0 if ok else 2

    if args.stage == "L0":
        res = run_l0_audit(cfg)
        if args.json:
            print(json.dumps(res, indent=2, ensure_ascii=False))
        else:
            print(f"=== L0 Static SSOT & pipeline.md Audit ({'PASS' if res['passed'] else 'FAIL'}) ===")
            for c in res["checks"]:
                print(f"[{c['status'].upper():4s}] {c['name']}: {c['detail']}")
        return 0 if res["passed"] else 1

    # L1 is strictly read-only (0xFD disable only, never enables torque)
    transport = RealHardwareTransport(cfg)
    try:
        transport.open()
        res = run_l1_health_scan(cfg, transport)
    finally:
        transport.close()
    if args.json:
        print(json.dumps(res, indent=2, ensure_ascii=False))
    else:
        print(f"=== L1 Read-Only Scan: DM {res['dm_online']}/{res['dm_total']} | Servo {res['servo_online']}/{res['servo_total']} | IMU={'OK' if res['imu']['ok'] else 'WARN'} ===")
        for issue in res["dm_issues"] + res["servo_issues"]:
            print(f"  [ISSUE] {issue}")
    return 0 if (res["dm_ok"] and res["servo_ok"] and res["imu"]["ok"]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
