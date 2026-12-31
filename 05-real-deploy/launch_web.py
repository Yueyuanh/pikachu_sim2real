#!/usr/bin/env python3
"""One-command launcher for the Pikachu V038 `real-deploy` visual web workbench."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from runtime._paths import bootstrap_paths, ensure_runtime_python  # noqa: E402

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")
ensure_runtime_python()
bootstrap_paths()

from runtime.config import load_deploy_config  # noqa: E402
from web.server import RealDeployWebServer  # noqa: E402
from web.workbench import RealDeployWorkbench  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(allow_abbrev=False, description="Pikachu V038 Real-Deploy Web Workbench")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8090)
    p.add_argument("--twin-port", type=int, default=8082)
    p.add_argument("--bundle", default=None, help="初始模型包 (v5_1 / v5 / v4opt / v4 / v4h15 / v3 或目录路径，默认读取 deploy_safety.yaml)")
    p.add_argument("--no-gamepad", action="store_true")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--offline", action="store_true", help="仅开放仿真，锁定实机入口")
    mode.add_argument("--allow-real", action="store_true", help="本机预选实机硬件，仍需完成常规向导")
    mode.add_argument("--root", action="store_true", help="本机管理员直达 L4，跳过向导，连接后仍保持失能")
    mode.add_argument("--rootc", action="store_true", help="本机管理员直达 L4（C++ 实时底层控制与推理后端），跳过向导，连接后仍保持失能")
    args = p.parse_args(argv)
    local = args.host in ("127.0.0.1", "localhost")
    is_root = bool(args.root or args.rootc)
    if (args.allow_real or is_root) and not local:
        p.error("实机工作台仅允许本机访问")

    if args.rootc:
        from cpp_backend.cpp_runtime import ensure_cpp_library_built

        ensure_cpp_library_built(verbose=True)

    cfg = load_deploy_config(bundle_dir=args.bundle) if args.bundle else None
    wb = RealDeployWorkbench(cfg=cfg, twin_port=args.twin_port, enable_gamepad=not args.no_gamepad,
                             allow_real=local and not args.offline, root=is_root,
                             preselect_real=args.allow_real,
                             backend="cpp" if args.rootc else "python")
    srv = RealDeployWebServer(wb, host=args.host, port=args.port)
    srv.serve_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
