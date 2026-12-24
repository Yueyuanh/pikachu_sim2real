#!/usr/bin/env python3
"""Unified Stage 05 CLI deployment runner (twin / sim / real)."""

from __future__ import annotations

import argparse
import sys
import time

from _paths import bootstrap_paths, ensure_runtime_python

ensure_runtime_python()
bootstrap_paths()

from preflight.stamp import verify_stamp  # noqa: E402
from runtime.config import load_deploy_config  # noqa: E402
from runtime.control_loop import DeployRuntime  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="Pikachu V038 Real-Deploy Unified Runtime")
    p.add_argument("--target", choices=("twin", "sim", "real"), default="twin")
    p.add_argument("--twin-port", type=int, default=8082)
    p.add_argument(
        "--mode",
        choices=("crawl-only", "biped-crawl", "allow-down", "allow-up", "full", "biped-only"),
        default="crawl-only",
    )
    p.add_argument("--servo-mode", choices=("full", "hold_zero", "readonly"), default="full")
    p.add_argument("--record", action="store_true", help="Enable full-rate blackbox recording")
    p.add_argument("--mirror-twin", action="store_true", help="Stream telemetry to Digital Twin 3D")
    args = p.parse_args(argv)

    cfg = load_deploy_config()
    if args.target == "real":
        ok, info = verify_stamp(cfg)
        if not ok:
            print(f"[BLOCKED] preflight_pass.json 校验未通过: {info.get('reason')}", file=sys.stderr)
            print("请先通过现场 Web 工作台完成 L0-L3 检查。", file=sys.stderr)
            return 2

    rt = DeployRuntime(
        cfg,
        target=args.target,
        twin_target=args.twin_port,
        deploy_mode=args.mode,
        servo_mode=args.servo_mode,
        mirror_twin=args.mirror_twin,
    )
    if args.record:
        rt.blackbox.start(target=args.target, mode=args.mode, servo_mode=args.servo_mode, tag="cli")

    print(f"[real-deploy] Starting target={args.target} mode={args.mode} servo={args.servo_mode} RL=1.0 (IDLE monitor)")
    print("[real-deploy] Motors stay DISABLED (IDLE) until explicitly commanded. Press Ctrl+C to safely stop & disable.")
    try:
        rt.start_loops()
        while True:
            time.sleep(0.5)
            st = rt.telemetry_dict()
            print(
                f"\rFSM={st['fsm']['state']:15s} policy={st['active_policy']:10s} "
                f"DM={st['dm_online']:2d}/20 SV={st['servo_online']}/3 "
                f"tilt={st['imu'].get('tilt_deg', 0.0):5.1f}° "
                f"ctrl={st['control_hz']:5.1f}Hz",
                end="",
                flush=True,
            )
    except KeyboardInterrupt:
        print("\n[real-deploy] Shutting down safely (3x 0xFD + servo torque OFF)...")
    finally:
        rt.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
