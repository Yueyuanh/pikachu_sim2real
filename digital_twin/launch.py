#!/usr/bin/env python3
"""Pikachu V038 统一数字孪生 & Apple Liquid Glass Viser 一键启动器。

支持从系统 python3 或 mjlab_pikachu/.venv/bin/python 直接运行：
若当前解释器缺少 mjlab/viser，将自动无缝切入配置的 mjlab_pikachu/.venv/bin/python！

用法示例：
    # 1) 默认有舵机串口时同步镜像，无串口时悬空仿真
    python3 digital_twin/launch.py

    # 2) 真机 20 电机 + HiPNUC IMU 实时同步映射（全程无力矩只读，手掰核对方向与零点！）
    python3 digital_twin/launch.py --mode sync_mirror --hw --imu

    # 3) 纯离线模拟真机 + 模拟 IMU 演示同步映射与液态玻璃 HUD
    python3 digital_twin/launch.py --mode sync_mirror --mock-hw --mock-imu

    # 4) 地面物理仿真模式（落地站立、外力推搡抗干扰、后续接入 ONNX 策略）
    python3 digital_twin/launch.py --mode on_ground

    # 5) 回放历史采集的 PACE 数据集
    python3 digital_twin/launch.py --mode replay --replay-file 02-real2sim-pace/datasets/runs/<run>/raw_hardware_log.npz
"""

from __future__ import annotations

import argparse
import faulthandler
import os
from pathlib import Path
import sys

faulthandler.enable()

import yaml

TWIN_DIR = Path(__file__).resolve().parent
REPO_ROOT = TWIN_DIR.parent
DEFAULT_CFG_PATH = TWIN_DIR / "configs" / "twin_config.yaml"


def _ensure_mjlab_python(cfg: dict) -> None:
    """Re-exec with mjlab_pikachu/.venv/bin/python if current Python lacks mjlab/viser."""
    try:
        import mujoco  # noqa: F401
        import viser  # noqa: F401
        import mjlab  # noqa: F401
        return
    except ImportError:
        pass

    mjlab_py = Path(cfg.get("mjlab", {}).get("python_bin", ""))
    if mjlab_py.is_file() and Path(sys.executable).resolve() != mjlab_py.resolve():
        os.execv(str(mjlab_py), [str(mjlab_py), str(Path(__file__).resolve()), *sys.argv[1:]])
    raise RuntimeError(
        f"当前 Python ({sys.executable}) 缺少 mjlab/viser，且未找到配置的 venv: {mjlab_py}"
    )


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pikachu V038 统一数字孪生 & Apple Liquid Glass Viser")
    p.add_argument("--config", type=Path, default=DEFAULT_CFG_PATH, help="配置文件路径")
    p.add_argument(
        "--mode",
        choices=("sync_mirror", "in_air", "on_ground", "replay", "sim_pd_tune", "real_pd_tune", "deploy"),
        default=None,
        help="初始运行模式 (默认读 twin_config.yaml)",
    )
    p.add_argument("--host", type=str, default=None, help="Viser 绑定地址 (默认 127.0.0.1)")
    p.add_argument("--port", type=int, default=None, help="Viser 端口 (默认 8082)")
    p.add_argument("--hw", action="store_true", help="启动时自动连接双路 USB2CANFD_D 20 电机（启动只读）")
    p.add_argument("--mock-hw", action="store_true", help="使用离线模拟 20 电机镜像")
    p.add_argument("--servos", action="store_true", help="启动时连接 DSPower 获取反馈")
    p.add_argument("--imu", action="store_true", help="启动时自动连接实体 HiPNUC IMU 串口")
    p.add_argument("--mock-imu", action="store_true", help="使用离线模拟 IMU 姿态源")
    p.add_argument("--imu-port", type=str, default=None, help="覆盖 IMU 串口路径 (如 /dev/usb_imu 或 /dev/ttyUSB0)")
    p.add_argument("--imu-baud", type=int, default=None, help="覆盖 IMU 波特率 (默认 115200)")
    p.add_argument("--replay-file", type=Path, default=None, help="启动时直接载入回放的 .npz 或 .pt 文件")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    cfg = yaml.safe_load(args.config.read_text(encoding="utf-8"))
    if args.mode == "deploy" and (args.hw or args.servos or args.imu or args.replay_file):
        raise SystemExit("deploy 仅接受 Stage 05 仿真与镜像，请移除硬件或回放参数")
    _ensure_mjlab_python(cfg)

    if str(REPO_ROOT) not in sys.path:
        sys.path.insert(0, str(REPO_ROOT))

    from digital_twin.core.state_bus import TwinMode
    from digital_twin.ui.viser_app import PikachuDigitalTwinApp

    from digital_twin.core.dspower import ds

    start_mode = TwinMode(args.mode) if args.mode else None
    auto_servo = (
        not (args.mock_hw or args.mock_imu or args.replay_file)
        and start_mode in (None, TwinMode.SYNC_MIRROR)
        and Path(ds.BUS["port"]).exists()
    )
    if start_mode is None and (auto_servo or args.servos):
        start_mode = TwinMode.SYNC_MIRROR
    app = PikachuDigitalTwinApp(
        cfg,
        host=args.host,
        port=args.port,
        start_mode=start_mode,
        use_real_hw=args.hw,
        use_mock_hw=args.mock_hw,
        use_real_imu=args.imu,
        use_mock_imu=args.mock_imu,
        imu_port=args.imu_port,
        imu_baud=args.imu_baud,
        replay_file=args.replay_file,
    )
    if args.servos or auto_servo:
        app.servo_panel.connect()
    app.run_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
