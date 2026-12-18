#!/usr/bin/env python3
"""桥接 mjlab_pikachu (MuJoCo-Warp CUDA) 运行 Pikachu V038 PACE CMA-ES 拟合。

特性：
  1. 兼容任意单关节 / 单肢体 (leg_l/arm_l) / 半身 (legs_10/arms_head_10) / 全机 (dm_20/all_23) 数据集；
  2. 自动读取 `pace_meta.json` 获取 `mjcf_names`，避免关节顺序错位；
  3. 自动调用 `mjlab_pikachu/.venv/bin/python` 运行 GPU 并行 CMA-ES，并自动出图；
  4. 也支持 `--mode verify` 直接在 GPU 上跑上游端到端合成真值恢复验收。

示例：
  # 拟合一次真实采集的 legs_10 悬空数据集
  python3 02-real2sim-pace/pace_fit/run_pace_fit.py \
    --data 02-real2sim-pace/datasets/runs/20261218_xxxx_L4_half_legs_10 \
    --num-envs 256 --max-iterations 150 --delay-mode command

  # 在 RTX 4060 上快速复现离线闭环验证
  python3 02-real2sim-pace/pace_fit/run_pace_fit.py --verify --group legs_10 --num-envs 128 --max-iterations 50
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import load_pace_config  # noqa: E402


_INLINE_FIT_DRIVER = r'''
import json, sys
from pathlib import Path
import torch
from mjlab.sysid.cli import fit_pace_parameters, resolve_device
from mjlab.sysid.plot import generate_pace_plots

cfg = json.loads(sys.argv[1])
data_path = Path(cfg["data_pt"])
joint_order = list(cfg["mjcf_names"])
device = resolve_device(cfg.get("device"))
data = torch.load(data_path, map_location="cpu", weights_only=True)
res = fit_pace_parameters(
    data=data,
    joint_order=joint_order,
    num_envs=int(cfg["num_envs"]),
    max_iterations=int(cfg["max_iterations"]),
    dt=float(cfg["dt"]),
    max_delay=int(cfg["max_delay"]),
    delay_mode=str(cfg["delay_mode"]),
    sigma=float(cfg["sigma"]),
    device=device,
    log_dir=Path(cfg["log_dir"]),
)
run_dir = Path(res["run_dir"])
(run_dir / "fit_result.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
plots = generate_pace_plots(run_dir)
res["plots"] = [str(p) for p in plots]
print(json.dumps(res, indent=2))
'''


def _resolve_dataset_inputs(
    data_arg: Path, group: str | None, cfg
) -> tuple[Path, list[str]]:
    if data_arg.is_dir():
        pt_path = data_arg / "chirp_data.pt"
        meta_path = data_arg / "pace_meta.json"
    else:
        pt_path = data_arg
        meta_path = data_arg.parent / "pace_meta.json"

    if not pt_path.exists():
        raise FileNotFoundError(
            f"未找到 PACE 标准数据集 {pt_path}。若仅有 raw_hardware_log.npz，请先运行 excitation/resample_to_pace.py。"
        )

    if meta_path.exists():
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        mjcf_names = list(meta["mjcf_names"])
    elif group is not None:
        mjcf_names = [j.mjcf_name for j in cfg.resolve_joints(group=group)]
    else:
        raise ValueError("数据集目录缺少 pace_meta.json，请显式提供 --group 以指定关节顺序。")
    return pt_path, mjcf_names


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Pikachu V038 PACE GPU CMA-ES 拟合启动器")
    p.add_argument("--data", type=Path, default=None, help="采集 run 目录或 chirp_data.pt 路径")
    p.add_argument("--group", type=str, default=None, help="关节组名（verify 模式必填，fit 模式优先读取 pace_meta.json）")
    p.add_argument("--verify", action="store_true", help="运行 mjlab.sysid 端到端合成真值恢复验收")
    p.add_argument("--num-envs", type=int, default=128, help="GPU 并行候选数 (RTX 4060 推荐 128~256)")
    p.add_argument("--max-iterations", type=int, default=120, help="CMA-ES 迭代轮数（正式建议 100~200）")
    p.add_argument("--dt", type=float, default=0.005, help="仿真步长（必须与数据 dt 一致，默认 0.005s）")
    p.add_argument("--max-delay", type=int, default=10, help="最大搜索延迟步数 (10 步 @ 200Hz = 50ms)")
    p.add_argument("--delay-mode", choices=("torque", "command"), default="command", help="达妙 MIT CAN 推荐 command，PACE 原文默认 torque")
    p.add_argument("--sigma", type=float, default=0.4, help="CMA-ES 初始步长")
    p.add_argument("--device", type=str, default=None, help="cuda:0 或 cpu（默认自动检测）")
    p.add_argument("--log-dir", type=Path, default=_PACE_DIR / "pace_fit" / "runs", help="拟合结果输出根目录")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    cfg = load_pace_config()
    mjlab_cfg = cfg.pace_cfg["mjlab"]
    mjlab_python = Path(mjlab_cfg["python_bin"])
    mjlab_repo = Path(mjlab_cfg["repo_path"])
    if not mjlab_python.exists():
        print(f"❌ 未找到 mjlab Python 环境: {mjlab_python}")
        return 2

    args.log_dir.mkdir(parents=True, exist_ok=True)

    if args.verify:
        group = args.group or "legs_10"
        cmd = [
            str(mjlab_python),
            "-m",
            "mjlab.sysid",
            "verify",
            "--group",
            group,
            "--num-envs",
            str(args.num_envs),
            "--max-iterations",
            str(args.max_iterations),
            "--dt",
            str(args.dt),
            "--max-delay",
            str(args.max_delay),
            "--delay-mode",
            args.delay_mode,
            "--sigma",
            str(args.sigma),
            "--log-dir",
            str(args.log_dir.resolve()),
        ]
        if args.device:
            cmd.extend(["--device", args.device])
        print(f"[PACE verify] running in {mjlab_repo}: {' '.join(cmd)}")
        return subprocess.run(cmd, cwd=str(mjlab_repo), check=False).returncode

    if args.data is None:
        print("请提供 --data <chirp_data.pt 或 run 目录>，或使用 --verify 跑离线合成验收。")
        return 2

    pt_path, mjcf_names = _resolve_dataset_inputs(args.data.resolve(), args.group, cfg)
    payload = {
        "data_pt": str(pt_path),
        "mjcf_names": mjcf_names,
        "num_envs": args.num_envs,
        "max_iterations": args.max_iterations,
        "dt": args.dt,
        "max_delay": args.max_delay,
        "delay_mode": args.delay_mode,
        "sigma": args.sigma,
        "device": args.device,
        "log_dir": str(args.log_dir.resolve()),
    }
    print(f"[PACE fit] dataset={pt_path} joints={len(mjcf_names)} envs={args.num_envs} iters={args.max_iterations}")
    res = subprocess.run(
        [str(mjlab_python), "-c", _INLINE_FIT_DRIVER, json.dumps(payload)],
        cwd=str(mjlab_repo),
        check=False,
    )
    return res.returncode


if __name__ == "__main__":
    raise SystemExit(main())
