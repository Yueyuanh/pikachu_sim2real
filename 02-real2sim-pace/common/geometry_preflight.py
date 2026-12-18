"""Sampled STL surface-clearance preflight for the complete planned motion."""
import math
import numpy as np


def check_schedule_geometry(cfg, joints, schedule, *, checker=None):
    if checker is None:
        from mjlab.sysid.safety import STLInterferenceChecker
        checker = STLInterferenceChecker(dense=True)
    delta = float(np.max(np.abs(np.diff(schedule.q_des_robot, axis=0))))
    stride = max(1, int(math.radians(1) / max(delta, 1e-12)))
    result = checker.check_trajectory_clearance(
        [j.mjcf_name for j in joints], schedule.q_des_robot, sample_stride=stride,
        base_neutral_rad={j.mjcf_name: j.chirp_center_rad for j in cfg.joints})
    minimum = float(result["min_clearance_mm"])
    if not math.isfinite(minimum) or minimum < 5.0:
        raise ValueError(f"STL 表面采样净空不足：{minimum:.2f}mm，{result['worst_pair']}")
    return {"method": "sampled_stl_surface_distance", "min_clearance_mm": minimum,
            "worst_pair": result["worst_pair"], "sampled_steps": len(result["sampled_steps"]),
            "max_sample_angle_deg": 1.0}
