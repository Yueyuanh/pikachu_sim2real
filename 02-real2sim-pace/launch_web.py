#!/usr/bin/env python3
"""One-click launcher for the Pikachu V038 Visual PACE Web Platform (Default Port 8088)."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import yaml

PACE_DIR = Path(__file__).resolve().parent
REPO_ROOT = PACE_DIR.parent

# Auto-re-exec into the mjlab Python environment (same as digital_twin/launch.py)
_pace_cfg = yaml.safe_load((PACE_DIR / "configs" / "pace_v038.yaml").read_text(encoding="utf-8"))
_python_bin = Path(_pace_cfg["mjlab"]["python_bin"])
if Path(sys.executable).resolve() != _python_bin.resolve() and _python_bin.exists():
    os.execv(str(_python_bin), [str(_python_bin), str(Path(__file__).resolve()), *sys.argv[1:]])

for _p in (str(REPO_ROOT), str(PACE_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from web.server import PaceWebServer  # noqa: E402
from web.workbench import PaceWebWorkbench  # noqa: E402


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Pikachu V038 Real2Sim-PACE 可视化 Web 工作台")
    parser.add_argument("--host", default="0.0.0.0", help="Web 服务绑定地址 (默认 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8088, help="PACE Web 平台端口 (默认 8088)")
    parser.add_argument("--twin-port", default="8082", help="数字孪生 Viser 端口或桥接地址 (默认 8082)")
    args = parser.parse_args(argv)

    wb = PaceWebWorkbench(twin_target=args.twin_port)
    srv = PaceWebServer(wb, host=args.host, port=args.port)
    srv.serve_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
