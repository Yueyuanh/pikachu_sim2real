"""Freeze the PD controller and coordinate convention used by an experiment."""

from dataclasses import replace
import math
from pathlib import Path

import numpy as np
import yaml

from .config import JointRecord, REPO_ROOT

PROFILE_PATH = REPO_ROOT / "digital_twin/configs/pd_tuning_profile.yaml"
MAPPING_PATH = REPO_ROOT / "digital_twin/configs/real2twin_mapping.yaml"
SCHEMA_VERSION = 2


def experiment_joints(
    joints: list[JointRecord], profile_path: Path = PROFILE_PATH, *, twin_l3: bool = False, simulation: bool = False
) -> list[JointRecord]:
    """Use simulated head gains only in the twin. PACE owns the chirp amplitude."""
    profiles = yaml.safe_load(profile_path.read_text())["joints"]
    result = []
    for j in joints:
        if not j.is_dm_motor:
            raise ValueError(f"当前采集仅开放 20 颗达妙电机（四肢+头部），舵机暂未接入：{j.name}")
        p = profiles[j.name]
        sim_head = simulation and j.name in ("head_pitch", "head_roll")
        if not sim_head and not p.get("real_tuned"):
            raise ValueError(f"尚未完成实机 PD 整定：{j.name}")
        source = "sim" if sim_head else "real"
        kp, kd = float(p[f"{source}_kp"]), float(p[f"{source}_kd"])
        if not (np.isfinite([kp, kd]).all() and 0 < kp <= j.mit_limits.kp_max and 0 <= kd <= j.mit_limits.kd_max):
            raise ValueError(f"无效实验增益：{j.name}")
        amp = j.twin_l3_amp_rad if twin_l3 else j.chirp_amp_rad
        if not math.isfinite(amp) or amp <= 0:
            raise ValueError(f"无效实验幅值：{j.name}")
        result.append(replace(j, test_kp=kp, test_kd=kd, chirp_amp_rad=amp))
    return result


def assert_mapping_matches(joints: list[JointRecord], mapping_path: Path = MAPPING_PATH) -> None:
    mapping = yaml.safe_load(mapping_path.read_text())["joints"]
    for j in joints:
        m = mapping[j.name]
        # q_robot = s*(q_motor-zero)/r + offset = s*(q_motor - (zero - s*offset*r))/r
        r = float(getattr(j.calibration, "external_ratio", 1.0))
        effective_zero = float(m["motor_zero_rad"]) - int(m["direction"]) * math.radians(float(m.get("sim_zero_offset_deg", 0))) * r
        if int(m["direction"]) != j.calibration.direction or not math.isclose(effective_zero, j.calibration.motor_zero_rad, abs_tol=2e-6):
            raise ValueError(f"PACE 与数字孪生标定不一致：{j.name}，请先同步方向和零点")


def validate_controller_contract(meta: dict, count: int) -> dict:
    c = meta.get("controller")
    if meta.get("schema_version") != SCHEMA_VERSION or not isinstance(c, dict):
        raise ValueError("数据缺少 v2 实验控制参数，请用新采集程序重新录制")
    for key in ("kp", "kd"):
        a = np.asarray(c.get(key), dtype=float)
        if a.shape != (count,) or not np.isfinite(a).all() or np.any(a < 0):
            raise ValueError(f"控制参数 {key} 的顺序、长度或数值无效")
    if c.get("velocity_target") != "zero" or c.get("feedforward_torque") != "zero":
        raise ValueError("当前拟合使用 dq_des=0、tau_ff=0，请保留采集时的约定")
    if meta.get("sample_phase") != "before_step":
        raise ValueError("数据采样时序未声明为 before_step")
    return c
