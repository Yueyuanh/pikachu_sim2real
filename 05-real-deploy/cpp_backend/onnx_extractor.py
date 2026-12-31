"""Extract pure-MLP weights & normalizers from Stage 03 ONNX files for the C++ AVX2 engine."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import onnx
from onnx import numpy_helper
import yaml

ACT_NONE = 0
ACT_ELU = 1
ACT_RELU = 2
ACT_TANH = 3


@dataclass
class ExtractedLayer:
    in_dim: int
    out_dim: int
    weight: np.ndarray  # (out_dim, in_dim) contiguous float32
    bias: np.ndarray    # (out_dim,) contiguous float32
    act_type: int
    act_alpha: float = 1.0


@dataclass
class ExtractedMlp:
    obs_dim: int
    action_dim: int
    norm_mean: np.ndarray | None     # (obs_dim,) contiguous float32
    norm_inv_std: np.ndarray | None  # (obs_dim,) contiguous float32
    layers: list[ExtractedLayer]


def extract_mlp_from_onnx(onnx_path: Path | str) -> ExtractedMlp:
    """Parse a PACE V3/V4/V5/V5.1 ONNX MLP graph into normalized linear+activation layers."""
    model = onnx.load(str(onnx_path))
    graph = model.graph
    inits: dict[str, np.ndarray] = {
        init.name: np.asarray(numpy_helper.to_array(init), dtype=np.float32)
        for init in graph.initializer
    }
    constants: dict[str, np.ndarray] = {}

    obs_dim = int(graph.input[0].type.tensor_type.shape.dim[-1].dim_value)
    action_dim = int(graph.output[0].type.tensor_type.shape.dim[-1].dim_value)

    norm_mean: np.ndarray | None = None
    norm_std: np.ndarray | None = None
    layers: list[ExtractedLayer] = []

    for node in graph.node:
        op = node.op_type
        if op == "Constant":
            for a in node.attribute:
                if a.name == "value":
                    constants[node.output[0]] = np.asarray(numpy_helper.to_array(a.t), dtype=np.float32)
        elif op == "Concat":
            continue
        elif op == "Sub":
            # obs - mean
            rhs = node.input[1]
            if rhs in inits:
                norm_mean = np.ascontiguousarray(inits[rhs].reshape(-1), dtype=np.float32)
        elif op == "Clip":
            src = node.input[0]
            base = inits.get(src, constants.get(src))
            if base is not None:
                arr = np.asarray(base, dtype=np.float32).copy()
                min_v = None
                max_v = None
                if len(node.input) > 1 and node.input[1]:
                    min_v = constants.get(node.input[1], inits.get(node.input[1]))
                if len(node.input) > 2 and node.input[2]:
                    max_v = constants.get(node.input[2], inits.get(node.input[2]))
                if min_v is not None:
                    arr = np.maximum(arr, min_v)
                if max_v is not None:
                    arr = np.minimum(arr, max_v)
                constants[node.output[0]] = arr
        elif op == "Div":
            rhs = node.input[1]
            arr = constants.get(rhs, inits.get(rhs))
            if arr is not None:
                norm_std = np.ascontiguousarray(arr.reshape(-1), dtype=np.float32)
        elif op == "Gemm":
            w = np.asarray(inits[node.input[1]], dtype=np.float32)
            b = np.asarray(inits[node.input[2]], dtype=np.float32).reshape(-1)
            trans_b = 0
            alpha = 1.0
            beta = 1.0
            for a in node.attribute:
                if a.name == "transB":
                    trans_b = int(a.i)
                elif a.name == "alpha":
                    alpha = float(a.f)
                elif a.name == "beta":
                    beta = float(a.f)
            if trans_b == 0:
                w = w.T
            if alpha != 1.0:
                w = w * alpha
            if beta != 1.0:
                b = b * beta
            w = np.ascontiguousarray(w, dtype=np.float32)
            b = np.ascontiguousarray(b, dtype=np.float32)
            layers.append(
                ExtractedLayer(
                    in_dim=int(w.shape[1]),
                    out_dim=int(w.shape[0]),
                    weight=w,
                    bias=b,
                    act_type=ACT_NONE,
                    act_alpha=1.0,
                )
            )
        elif op in ("Elu", "Relu", "Tanh"):
            if not layers:
                raise ValueError(f"Unexpected activation {op} before Gemm in {onnx_path}")
            if op == "Elu":
                a_val = 1.0
                for a in node.attribute:
                    if a.name == "alpha":
                        a_val = float(a.f)
                layers[-1].act_type = ACT_ELU
                layers[-1].act_alpha = a_val
            elif op == "Relu":
                layers[-1].act_type = ACT_RELU
            elif op == "Tanh":
                layers[-1].act_type = ACT_TANH
        else:
            raise ValueError(f"Unsupported ONNX op {op!r} in {onnx_path} for FastMlpModel")

    norm_inv_std: np.ndarray | None = None
    if norm_mean is not None and norm_std is not None:
        if norm_mean.size == 1:
            norm_mean = np.full(obs_dim, float(norm_mean[0]), dtype=np.float32)
        if norm_std.size == 1:
            norm_std = np.full(obs_dim, float(norm_std[0]), dtype=np.float32)
        norm_inv_std = np.ascontiguousarray(1.0 / norm_std, dtype=np.float32)
    elif norm_mean is not None or norm_std is not None:
        if norm_mean is None:
            norm_mean = np.zeros(obs_dim, dtype=np.float32)
        if norm_std is None:
            norm_inv_std = np.ones(obs_dim, dtype=np.float32)
        else:
            norm_inv_std = np.ascontiguousarray(1.0 / norm_std, dtype=np.float32)

    if not layers:
        raise ValueError(f"No Gemm layers found in {onnx_path}")

    return ExtractedMlp(
        obs_dim=obs_dim,
        action_dim=action_dim,
        norm_mean=norm_mean,
        norm_inv_std=norm_inv_std,
        layers=layers,
    )


def build_bundle_meta_payload(cfg, bundle) -> dict[str, Any]:
    """Serialize BundleMeta + transitions/safety YAML into JSON dict for C++ pikachu_bundle_create."""
    from policy_core.safety import BIPED_ATTITUDE_RULE, RULES

    default_terms = {
        "biped": ["base_lin_vel", "base_ang_vel", "projected_gravity", "joint_pos", "joint_vel", "actions", "command", "stand_hold"],
        "crawl": ["base_lin_vel", "base_ang_vel", "projected_gravity", "joint_pos", "joint_vel", "actions", "command", "crawl_phase"],
        "transition_down": ["command", "motion_anchor_pos_b", "motion_anchor_ori_b", "base_lin_vel", "base_ang_vel", "joint_pos", "joint_vel", "actions"],
        "transition_up": ["command", "motion_anchor_pos_b", "motion_anchor_ori_b", "base_lin_vel", "base_ang_vel", "joint_pos", "joint_vel", "actions"],
    }

    ctrls_payload: dict[str, Any] = {}
    for name, meta in bundle.controllers.items():
        ctrls_payload[name] = {
            "obs_dim": int(meta.obs_dim),
            "action_dim": int(meta.action_dim),
            "history_length": int(meta.history_length),
            "obs_terms": list(meta.obs_terms) if meta.obs_terms else default_terms[name],
            "default_joint_pos": [float(v) for v in meta.default_joint_pos],
            "action_scale": [float(v) for v in meta.action_scale],
        }

    ext_payload: dict[str, Any] = {}
    for name, meta in (bundle.extended_controllers or {}).items():
        if not meta.onnx_path.is_file():
            continue
        entry: dict[str, Any] = {
            "kind": str(meta.kind),
            "group": str(meta.group),
            "obs_dim": int(meta.obs_dim),
            "action_dim": int(meta.action_dim),
            "duration_s": float(meta.duration_s),
            "time_constant_s": float(meta.time_constant_s),
            "max_vel_rad_s": float(meta.max_vel_rad_s),
        }
        if meta.kind == "smooth_posture":
            init_key = meta.default_init_state or ("prone" if name == "recovery" else "crawl")
            if init_key in bundle.init_states:
                dpos = bundle.init_joint_pos_vec(init_key)
            else:
                dpos = bundle.controllers["crawl"].default_joint_pos
            entry["default_joint_pos"] = [float(v) for v in dpos]
        ext_payload[name] = entry

    # Load transitions YAML overrides
    gate_cfg: dict[str, Any] = {
        "up_playback_speed": 1.0,
        "match_reference_duration": True,
        "slew_rate": 0.25,
        "endpoint_mix": 0.10,
        "endpoint_sharpness": 2,
        "zero_twist_in_interior": True,
        "handoff_blend_steps": 15,
        "settle_min_s": 0.6,
        "settle_stable_s": 0.3,
        "settle_timeout_s": 5.0,
        "settle_speed": 0.06,
        "settle_angular_speed": 0.2,
        "settle_tilt_deg": 20.0,
        "up_endpoint_mix": None,
        "up_handoff_blend_steps": None,
        "crawl_align_enabled": False,
        "crawl_align_max_ang_vel": 0.25,
        "crawl_align_hip_trigger_deg": 6.0,
        "crawl_align_hip_ok_deg": 3.5,
        "crawl_align_max_lat_deg": 8.0,
        "crawl_align_lat_ok_deg": 6.0,
        "crawl_align_vx_mps": 0.15,
        "crawl_align_min_step_s": 0.16,
        "crawl_align_max_step_s": 0.65,
        "crawl_align_settle_s": 0.30,
        "crawl_align_timeout_s": 2.0,
    }
    if bundle.default_transitions_yaml.is_file():
        raw_t = yaml.safe_load(bundle.default_transitions_yaml.read_text(encoding="utf-8")) or {}
        if isinstance(raw_t.get("gate"), dict):
            for k in (
                "up_playback_speed",
                "slew_rate",
                "endpoint_mix",
                "up_endpoint_mix",
                "endpoint_sharpness",
                "handoff_blend_steps",
                "up_handoff_blend_steps",
                "zero_twist_in_interior",
            ):
                if k in raw_t["gate"]:
                    gate_cfg[k] = raw_t["gate"][k]
        if isinstance(raw_t.get("posture_settle"), dict):
            ps = raw_t["posture_settle"]
            for yk, ck in (("min_s", "settle_min_s"), ("stable_s", "settle_stable_s"), ("timeout_s", "settle_timeout_s"),
                           ("max_lin_vel", "settle_speed"), ("max_ang_vel", "settle_angular_speed")):
                if yk in ps:
                    gate_cfg[ck] = float(ps[yk])
        if isinstance(raw_t.get("crawl_up_align"), dict):
            ca = raw_t["crawl_up_align"]
            if "enabled" in ca:
                gate_cfg["crawl_align_enabled"] = bool(ca["enabled"])
            for yk, ck in (
                ("max_ang_vel", "crawl_align_max_ang_vel"),
                ("hip_asym_trigger_deg", "crawl_align_hip_trigger_deg"),
                ("hip_asym_ok_deg", "crawl_align_hip_ok_deg"),
                ("max_lat_deg", "crawl_align_max_lat_deg"),
                ("lat_ok_deg", "crawl_align_lat_ok_deg"),
                ("align_vx_mps", "crawl_align_vx_mps"),
                ("min_step_s", "crawl_align_min_step_s"),
                ("max_step_s", "crawl_align_max_step_s"),
                ("post_step_settle_s", "crawl_align_settle_s"),
                ("timeout_s", "crawl_align_timeout_s"),
            ):
                if yk in ca:
                    gate_cfg[ck] = float(ca[yk])

    # Load safety YAML rules
    rules_dict: dict[str, Any] = {
        k: {
            "label": r.label,
            "warning": float(r.warning),
            "trip": float(r.trip),
            "hard": float(r.hard),
            "duration": float(r.duration),
            "unit": r.unit,
            "enabled": bool(r.enabled),
        }
        for k, r in RULES.items()
    }
    biped_att = {
        "label": BIPED_ATTITUDE_RULE.label,
        "warning": float(BIPED_ATTITUDE_RULE.warning),
        "trip": float(BIPED_ATTITUDE_RULE.trip),
        "hard": float(BIPED_ATTITUDE_RULE.hard),
        "duration": float(BIPED_ATTITUDE_RULE.duration),
        "unit": BIPED_ATTITUDE_RULE.unit,
        "enabled": bool(BIPED_ATTITUDE_RULE.enabled),
    }
    prot_damp = 1.5
    quat_tol = 0.05
    if bundle.default_safety_yaml.is_file():
        raw_s = yaml.safe_load(bundle.default_safety_yaml.read_text(encoding="utf-8")) or {}
        if isinstance(raw_s.get("rules"), dict):
            for k, entry in raw_s["rules"].items():
                if k in rules_dict and isinstance(entry, dict):
                    for f in ("enabled", "warning", "trip", "hard", "duration"):
                        if f in entry:
                            rules_dict[k][f] = bool(entry[f]) if f == "enabled" else float(entry[f])
        if isinstance(raw_s.get("biped_attitude"), dict):
            ba = raw_s["biped_attitude"]
            biped_att = dict(rules_dict["attitude"])
            for f in ("enabled", "warning", "trip", "hard", "duration"):
                if f in ba:
                    biped_att[f] = bool(ba[f]) if f == "enabled" else float(ba[f])
        if isinstance(raw_s.get("damping"), dict) and "protection_scale" in raw_s["damping"]:
            prot_damp = float(raw_s["damping"]["protection_scale"])
        if isinstance(raw_s.get("health"), dict) and "imu_quat_norm_tol" in raw_s["health"]:
            quat_tol = float(raw_s["health"]["imu_quat_norm_tol"])

    init_crawl_rot = [float(v) for v in bundle.init_states["crawl"]["rot_wxyz"]]
    has_prone = "prone" in bundle.init_states
    init_prone_pos = [float(v) for v in bundle.init_joint_pos_vec("prone")] if has_prone else None
    init_prone_rot = [float(v) for v in bundle.init_states["prone"]["rot_wxyz"]] if has_prone else None

    return {
        "bundle_id": str(bundle.bundle_id),
        "pace_version": str(bundle.pace_version),
        "step_dt": float(bundle.step_dt),
        "biped_stand_height_m": float(bundle.biped_stand_height_m),
        "crawl_period_s": float(bundle.crawl_period_s),
        "crawl_moving_threshold": float(bundle.crawl_moving_threshold),
        "joint_names": list(bundle.joint_names),
        "effort_limits_policy": [float(v) for v in cfg.effort_limits_policy],
        "jnt_limits_policy": [[float(lo), float(hi)] for lo, hi in cfg.jnt_limits_policy],
        "init_biped_pos": [float(v) for v in bundle.init_joint_pos_vec("biped")],
        "init_crawl_pos": [float(v) for v in bundle.init_joint_pos_vec("crawl")],
        "init_prone_pos": init_prone_pos,
        "init_crawl_rot_wxyz": init_crawl_rot,
        "init_prone_rot_wxyz": init_prone_rot,
        "controllers": ctrls_payload,
        "extended_controllers": ext_payload,
        "gate": gate_cfg,
        "safety_rules": rules_dict,
        "biped_attitude_rule": biped_att,
        "protection_damping_scale": prot_damp,
        "imu_quat_norm_tol": quat_tol,
    }
