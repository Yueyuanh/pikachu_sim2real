"""Hardware-free collection, hidden-parameter fitting and cross-gain acceptance."""
from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path

import numpy as np

from common.config import load_pace_config, REPO_ROOT
from common.experiment_contract import experiment_joints
from common.trajectory import build_full_excitation_schedule
from excitation.run_excitation import run_excitation_session
from pace_fit.mujoco_fit import fit_dataset, load_dataset, replay, validate_fit
from digital_twin.core.pace_rig import MujocoPaceRig


def hidden_parameters(cfg, joints):
    armature = []
    for j in joints:
        a = cfg.nominal_actuators[j.actuator]
        armature.append(a["bench_nominal"]["rotor_inertia_kgm2"] * a["electrical"]["gear_ratio"]**2 * 3)
    return {"armature": armature, "damping": [0.15]*len(joints),
            "friction": [0.06]*len(joints), "bias": [0.006]*len(joints), "delay_steps": 2}


def collect(cfg, joints, root, label, *, validation=False, with_hidden_parameters=False):
    rig = MujocoPaceRig(cfg, joints, parameters=hidden_parameters(cfg, joints) if with_hidden_parameters else None)
    with rig:
        result = run_excitation_session(cfg, joints, rig, stage="L0_offline", group_label=label,
            duration_s=3.5 if validation else 4.0, amp_scale_override=0.65 if validation else 0.7,
            kp_scale_override=0.7 if validation else 0.85, max_freq_override=1.3 if validation else 2.0,
            output_root=root, is_mock=True, allow_unverified_mock=True)
    if result["aborted"] or not (result.get("resample_qc") or {}).get("passed"):
        raise RuntimeError(f"数字孪生采集未通过：{result}")
    return Path(result["run_dir"])


def main(argv=None):
    p = argparse.ArgumentParser(description="全程纯仿真：四肢 18 关节采集和轨迹检查；默认不拟合")
    p.add_argument("--out-root", type=Path, default=REPO_ROOT / "digital_twin/logs/pace")
    p.add_argument("--iterations", type=int, default=16)
    p.add_argument("--population", type=int, default=12)
    p.add_argument("--with-fit", action="store_true", help="可选：用模拟数据检查拟合代码；不生成实机参数")
    p.add_argument("--geometry", action="store_true", help="额外运行完整轨迹的 STL 表面采样净空预检")
    args = p.parse_args(argv)
    root = args.out_root / datetime.now().strftime("%Y%m%d_%H%M%S_%f_acceptance")
    root.mkdir(parents=True)
    cfg = load_pace_config()
    report = {"source_backend": "mujoco_twin", "hardware_opened": False,
              "head_and_servos_excluded": True, "scope": "software_pipeline_and_response_prediction",
              "limbs": {}, "fits": {}}
    checker = None
    if args.geometry:
        from mjlab.sysid.safety import STLInterferenceChecker
        checker = STLInterferenceChecker(dense=True)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(6, 3, figsize=(16, 18))
    axis_iter = iter(axes.ravel())
    for group in ("leg_l", "leg_r", "arm_l", "arm_r"):
        joints = experiment_joints(cfg.resolve_joints(group=group, dm_only=True))
        path = collect(cfg, joints, root / "captures", group, with_hidden_parameters=args.with_fit)
        _, _, data, meta = load_dataset(path)
        model = MujocoPaceRig(cfg, joints)
        parameters = hidden_parameters(cfg, joints) if args.with_fit else {
            "armature": model.model.dof_armature[model.vadr].tolist(),
            "damping": model.model.dof_damping[model.vadr].tolist(),
            "friction": model.model.dof_frictionloss[model.vadr].tolist(),
            "bias": [0.]*len(joints), "delay_steps": 0}
        prediction = replay(model, data, parameters)
        identity_error = float(np.sqrt(np.mean((prediction-data["dof_pos"])**2)))
        row = {"dataset": str(path), "joint_count": len(joints), "quality": meta,
               "interface_replay_rmse_rad": identity_error}
        if checker is not None:
            from common.geometry_preflight import check_schedule_geometry
            schedule = build_full_excitation_schedule(joints, [j.chirp_center_rad for j in joints],
                dt=0.005, chirp_duration_s=4, amp_scale=0.7, max_frequency=2,
                goto_duration_s=6, goto_max_vel_rad_s=np.radians(8), return_duration_s=6)
            row["geometry"] = check_schedule_geometry(cfg, joints, schedule, checker=checker)
        if identity_error > 0.002:
            raise RuntimeError(f"{group} 采集与回放时序误差过大：{identity_error}")
        report["limbs"][group] = row
        for i, j in enumerate(joints):
            ax = next(axis_iter)
            ax.plot(data["time"], np.degrees(data["des_dof_pos"][:, i]), label="target", alpha=.7)
            ax.plot(data["time"], np.degrees(data["dof_pos"][:, i]), label="measured")
            ax.set(title=j.name, xlabel="s", ylabel="deg")
            ax.grid(alpha=.25)
    axes.ravel()[0].legend()
    fig.tight_layout()
    fig.savefig(root / "limbs_tracking.png", dpi=120)
    plt.close(fig)
    report["fit_executed"] = bool(args.with_fit)
    if not args.with_fit:
        report["scope"] = "simulation_collection_and_trajectory_checks"
        report["passed"] = True
        (root / "acceptance_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(f"四肢数字孪生采集与轨迹检查完成，未执行拟合：{root}")
        return 0
    for name in ("left_knee", "left_arm_yaw"):
        joints = experiment_joints([cfg.get_joint(name)])
        train = collect(cfg, joints, root / "captures", name + "_train", with_hidden_parameters=True)
        test = collect(cfg, joints, root / "captures", name + "_heldout", validation=True, with_hidden_parameters=True)
        fitted = fit_dataset(train, log_dir=root / "fits", population=args.population,
                             iterations=args.iterations, max_delay=4)
        validation = validate_fit(Path(fitted["run_dir"]), test)
        if not validation["passed"] or not validation["cross_gain"]:
            raise RuntimeError(f"{name} 独立验证失败：{validation}")
        truth = hidden_parameters(cfg, joints)
        recovery = {key + "_max_abs_error": float(np.max(np.abs(np.asarray(fitted["best_params"][key]) - truth[key])))
                    for key in ("armature", "damping", "friction", "bias")}
        recovery["delay_error_steps"] = fitted["best_params"]["delay_steps"] - truth["delay_steps"]
        report["fits"][name] = {"fit": fitted, "validation": validation,
                               "hidden_truth": truth, "parameter_recovery": recovery}
        with np.load(Path(fitted["run_dir"]) / "held_out_replay.npz") as arrays:
            fig, ax = plt.subplots(figsize=(9, 3))
            ax.plot(arrays["time"], np.degrees(arrays["measured"][:, 0]), label="hidden plant")
            ax.plot(arrays["time"], np.degrees(arrays["predicted"][:, 0]), label="identified replay")
            ax.set(title=name + " held-out / changed gains", xlabel="s", ylabel="deg")
            ax.legend(); fig.tight_layout(); fig.savefig(root / (name + "_heldout.png"), dpi=120); plt.close(fig)
    report["passed"] = True
    (root / "acceptance_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"数字孪生采集/拟合/独立验证通过，报告和曲线：{root}")
    return 0
