"""PACE migration: normalized CMA-ES and encoder residual on the V038 twin.

Adapted from pace-sim2real-mjlab 0.1.2 optim/cma_es.py and utils/model.py.
Copyright 2026 Ziqi Fan; Copyright 2025 ETH Zurich, Robotic Systems Lab,
Filip Bjelonic. Apache-2.0; see ../third_party/pace/.

The local port uses native MuJoCo CPU worlds, the robot's measured gains,
command delay, and a global best candidate whose saved replay is identical.
"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import replace
from datetime import datetime
import json
from pathlib import Path
import sys

import cmaes
import mujoco
import numpy as np

from common.config import load_pace_config, REPO_ROOT
from common.experiment_contract import experiment_joints, validate_controller_contract

if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
from digital_twin.core.pace_rig import MujocoPaceRig


def load_dataset(path: Path):
    directory = path if path.is_dir() else path.parent
    meta = json.loads((directory / "pace_meta.json").read_text())
    if not meta.get("passed"):
        raise ValueError(f"数据质检未通过：{meta.get('reasons')}")
    cfg = load_pace_config()
    snapshot = directory / "model_snapshot.xml"
    if not snapshot.is_file():
        raise ValueError("缺少采集时的模型快照，请重新录制")
    frozen = deepcopy(cfg.pace_cfg)
    frozen["mjlab"]["v038_xml_rel"] = str(snapshot.resolve())
    cfg = replace(cfg, pace_cfg=frozen)
    names = meta["joint_names"]
    if not names or len(set(names)) != len(names):
        raise ValueError("关节名缺失或重复")
    joints = experiment_joints([cfg.get_joint(n) for n in names])
    if meta["mjcf_names"] != [j.mjcf_name for j in joints]:
        raise ValueError("关节顺序不一致")
    c = validate_controller_contract(meta, len(joints))
    expected_fixture = {j.name: j.chirp_center_rad for j in cfg.joints if j.name not in names}
    f = meta.get("fixture", {})
    if f.get("torso") != "rigid_fixed" or f.get("passive_joints") != "locked_at_chirp_centers" or f.get("passive_q_robot") != expected_fixture:
        raise ValueError("数据工装条件与当前模型不一致")
    with np.load(directory / "chirp_data_200hz.npz", allow_pickle=False) as arrays:
        data = {k: arrays[k].copy() for k in ("time", "dof_pos", "des_dof_pos", "dof_vel", "des_dof_vel", "kp", "kd", "joint_names", "mjcf_names")}
    n, count = data["dof_pos"].shape
    if n < 10 or count != len(joints) or data["des_dof_pos"].shape != (n, count) or data["dof_vel"].shape != (n, count):
        raise ValueError("数据张量形状无效")
    if data["joint_names"].tolist() != names or data["mjcf_names"].tolist() != meta["mjcf_names"]:
        raise ValueError("元信息与数据关节顺序冲突")
    for key in ("time", "dof_pos", "des_dof_pos", "dof_vel", "kp", "kd"):
        if not np.isfinite(data[key]).all():
            raise ValueError(f"数据 {key} 包含 NaN/Inf")
    dt = float(meta["dt_s"])
    if dt <= 0 or not np.allclose(np.diff(data["time"]), dt, atol=2e-6) or not np.all(data["des_dof_vel"] == 0):
        raise ValueError("采样步长或速度目标与契约冲突")
    for key in ("kp", "kd"):
        if not np.allclose(data[key], c[key], atol=1e-6, rtol=1e-6):
            raise ValueError(f"元信息与数据增益冲突：{key}")
    for i, j in enumerate(joints):
        if not (0 < c["kp"][i] <= j.mit_limits.kp_max and 0 <= c["kd"][i] <= j.mit_limits.kd_max):
            raise ValueError(f"数据增益超出 MIT 量程：{j.name}")
    data["kp"], data["kd"] = np.asarray(c["kp"]), np.asarray(c["kd"])
    return cfg, joints, data, meta


def parameter_bounds(joints, max_delay):
    upper_arm = [0.015 if j.actuator == "DM3507" else 0.05 for j in joints]
    upper_damp = [0.6 if j.actuator == "DM3507" else 1.5 for j in joints]
    upper_friction = [0.4 if j.actuator == "DM3507" else 0.8 for j in joints]
    return np.array([(0.00001, u) for u in upper_arm] + [(0., u) for u in upper_damp] + [(0., u) for u in upper_friction] + [(-0.08, 0.08)] * len(joints) + [(0., max_delay + 0.999)])


def unpack_parameters(vector, count):
    return {key: np.asarray(vector[i*count:(i+1)*count]).tolist() for i, key in enumerate(("armature", "damping", "friction", "bias"))} | {"delay_steps": int(vector[-1])}


def replay(rig, data, parameters):
    """Score before stepping; q_encoder=q_physical-bias, as in original PACE."""
    rig.set_parameters(parameters)
    rig.reset(q=data["dof_pos"][0], dq=data["dof_vel"][0])
    targets = data["des_dof_pos"]
    kp, kd = data["kp"], data["kd"]
    limit = np.array([j.mit_limits.t_max for j in rig.joints])
    output = np.empty_like(data["dof_pos"], dtype=np.float64)
    for k in range(len(targets)):
        output[k] = rig.data.qpos[rig.qadr] - rig.bias
        # The center hold precedes the chirp, so fill the delay with target[0].
        target = targets[max(0, k - rig.delay_steps)]
        for _ in range(rig.substeps):
            q = rig.data.qpos[rig.qadr] - rig.bias
            torque = np.clip(kp * (target - q) - kd * rig.data.qvel[rig.vadr], -limit, limit)
            rig.data.qfrc_applied[rig.vadr] = torque
            mujoco.mj_step(rig.model, rig.data)
    return output


def fit_dataset(
    path: Path,
    *,
    log_dir: Path,
    population=16,
    iterations=30,
    max_delay=10,
    sigma=0.4,
    progress_callback=None,
    stop_event=None,
):
    if population < 4 or iterations < 1 or not 0 <= max_delay <= 50 or not np.isfinite(sigma) or sigma <= 0:
        raise ValueError("无效 CMA-ES 人口数、迭代数、延迟范围或步长")
    cfg, joints, data, meta = load_dataset(path)
    rig = MujocoPaceRig(cfg, joints, dt=meta["dt_s"])
    bounds = parameter_bounds(joints, max_delay)
    optimizer = cmaes.CMA(mean=np.zeros(len(bounds)), sigma=sigma, bounds=np.tile([-1., 1.], (len(bounds), 1)), population_size=population, seed=0)
    run_dir = log_dir / datetime.now().strftime("%Y%m%d_%H%M%S_%f_mujoco")
    run_dir.mkdir(parents=True)
    best_score = float("inf")
    best_params, best_prediction = None, None
    history = []
    completed_iters = 0
    for iteration in range(iterations):
        if stop_event is not None and stop_event.is_set():
            break
        solutions = []
        for _ in range(population):
            if stop_event is not None and stop_event.is_set():
                break
            normalized = optimizer.ask()
            vector = bounds[:, 0] + (normalized + 1) * 0.5 * (bounds[:, 1] - bounds[:, 0])
            params = unpack_parameters(vector, len(joints))
            predicted = replay(rig, data, params)
            score = float(np.mean(np.sum(np.square(predicted - data["dof_pos"]), axis=1)))
            if not np.isfinite(score):
                score = 1e12
            solutions.append((normalized, score))
            if score < best_score:
                best_score, best_params, best_prediction = score, params, predicted.copy()
        if len(solutions) < population:
            break
        optimizer.tell(solutions)
        completed_iters = iteration + 1
        history.append(best_score)
        best_rms = float(np.sqrt(best_score / len(joints)))
        print(f"[PACE] {completed_iters}/{iterations} best RMSE={best_rms:.6f} rad", flush=True)
        if progress_callback is not None:
            progress_callback(
                {
                    "iteration": completed_iters,
                    "total_iterations": int(iterations),
                    "progress": round(completed_iters / max(1, int(iterations)), 4),
                    "best_score": float(best_score),
                    "best_rms_rad": round(best_rms, 6),
                    "best_rms_deg": round(float(np.degrees(best_rms)), 3),
                    "best_params": best_params,
                    "history_rms_deg": [round(float(np.degrees(np.sqrt(s / len(joints)))), 3) for s in history],
                }
            )
    if best_params is None:
        raise RuntimeError("所有候选仿真失败或已提前中止")
    # A checkpoint contains one evaluated best candidate and its matching trace.
    result = {
        "schema_version": 2, "run_dir": str(run_dir), "backend": "mujoco_cpu",
        "source_backend": meta["source_backend"], "dataset": str(path.resolve()),
        "joint_order": meta["mjcf_names"], "dt": meta["dt_s"],
        "delay_mode": "command", "controller": meta["controller"], "fixture": meta["fixture"],
        "iterations": completed_iters, "population": population, "best_score": best_score,
        "best_joint_rms_rad": float(np.sqrt(best_score / len(joints))),
        "best_params": best_params, "history": history,
        "acceptance": "fit_only_pending_held_out_validation",
    }
    (run_dir / "summary.json").write_text(json.dumps(result, indent=2, ensure_ascii=False))
    np.savez(run_dir / "best_replay.npz", time=data["time"], measured=data["dof_pos"], predicted=best_prediction)
    np.savez(run_dir / "twin_replay.npz", time=data["time"], dof_pos=best_prediction,
             des_dof_pos=data["dof_pos"], mjcf_names=np.asarray(meta["mjcf_names"]), dt=meta["dt_s"])
    return result


def _validation_replay(fit, validation_data: Path, threshold):
    training = Path(fit["dataset"]).resolve()
    if validation_data == (training.parent if training.is_file() else training):
        raise ValueError("独立验证须使用另一轮录制数据")
    cfg, joints, data, meta = load_dataset(validation_data)
    if meta["mjcf_names"] != fit["joint_order"] or meta["fixture"] != fit["fixture"] or meta["source_backend"] != fit["source_backend"]:
        raise ValueError("训练与验证的关节顺序、工装或后端不一致")
    capture = validation_data / "metadata.json"
    recording = json.loads(capture.read_text()) if capture.exists() else {}
    if recording.get("aborted"):
        raise ValueError("验证录包已中止")
    if all(np.allclose(fit["controller"][key], meta["controller"][key], rtol=1e-4, atol=1e-5)
           for key in ("kp", "kd")):
        raise ValueError("验证录包与训练集的实际 Kp、Kd 相同")
    if not np.isclose(fit["dt"], meta["dt_s"]):
        raise ValueError("训练与验证的时间基准不一致")
    rig = MujocoPaceRig(cfg, joints, dt=meta["dt_s"])
    prediction = replay(rig, data, fit["best_params"])
    residual = prediction - data["dof_pos"]
    per_joint = np.sqrt(np.mean(residual**2, axis=0))
    report = {"passed": bool(np.isfinite(per_joint).all() and np.all(per_joint <= threshold)),
              "source_backend": meta["source_backend"], "dataset": str(validation_data.resolve()),
              "cross_gain": True, "per_joint_rmse_rad": per_joint.tolist(),
              "max_error_rad": float(np.max(np.abs(residual))), "threshold_rad": threshold}
    if not np.isfinite(residual).all():
        raise ValueError("验证回放含非有限值")
    report["kp_scale"] = recording.get("kp_scale")
    report["controller"] = meta["controller"]
    return report, data, prediction


def validate_fit(run_dir: Path, validation_data: Path | list[Path], *, threshold=0.035):
    """Replay each held-out capture from its own initial state and frozen PD settings."""
    fit = json.loads((run_dir / "summary.json").read_text())
    paths = validation_data if isinstance(validation_data, list) else [validation_data]
    paths = [(p if p.is_dir() else p.parent).resolve() for p in paths]
    if not paths or len(set(paths)) != len(paths):
        raise ValueError("请选择互不重复的独立验证录包")
    if not np.isfinite(threshold) or threshold <= 0:
        raise ValueError("验证阈值无效")
    results = [_validation_replay(fit, p, threshold) for p in paths]
    reports = [item[0] for item in results]
    # Keep the default plot tied to an actual capture, never a concatenated trajectory.
    worst = max(range(len(results)), key=lambda i: max(reports[i]["per_joint_rmse_rad"]))
    summary = dict(reports[worst])
    if len(results) > 1:
        summary.update(
            datasets=reports, preview_index=worst,
            passed=all(r["passed"] for r in reports),
            per_joint_rmse_rad=np.max([r["per_joint_rmse_rad"] for r in reports], axis=0).tolist(),
            max_error_rad=max(r["max_error_rad"] for r in reports),
        )
    for i, (_, data, prediction) in enumerate(results):
        prefix = "held_out" if i == worst else f"held_out_{i}"
        np.savez(run_dir / f"{prefix}_replay.npz", time=data["time"], measured=data["dof_pos"], predicted=prediction)
        np.savez(run_dir / f"{prefix}_twin_replay.npz", time=data["time"], dof_pos=prediction,
                 des_dof_pos=data["dof_pos"], mjcf_names=np.asarray(fit["joint_order"]), dt=fit["dt"])
    report_path = run_dir / "held_out_validation.json"
    tmp = report_path.with_suffix(".tmp")
    tmp.write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False))
    tmp.replace(report_path)
    return summary
