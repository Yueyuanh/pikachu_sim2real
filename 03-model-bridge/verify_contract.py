#!/usr/bin/env python3
"""Stage 03 contract verifier (standalone: ZERO dependency on mjlab or torch).

Verifies that an imported bundle under ``03-model-bridge/imported/<version>/``
satisfies every contract required by Stage 04 (``04-sim2sim-onnx``) and
Stage 05 (``05-real-deploy``):

  1. ``policy_meta.yaml`` schema (50 Hz, dt=0.005, decimation=4, wxyz, zero_bias, direct-drive)
  2. Exact 23-joint match & unambiguous permutation vs ``configs/robot_topology.yaml``
  3. Strictly 4 PACE V2 base ONNX models exist (no non-PACE extended models), match
     SHA-256, load in onnxruntime, match declared (1, obs_dim) -> (1, 23) shapes,
     and yield finite outputs
  4. Standalone ``scene.xml`` compiles via ``mujoco.MjModel.from_xml_path``, matches
     expected Body01 total mass, contains ``tail_yaw_policy_stub``, all 23 joints,
     and all 20 DM motors' armature/damping/friction/forcerange match
     ``configs/actuators/identified_pace.yaml`` and ``configs/actuators/nominal_actuators.yaml``
  5. Transition motion ``.npz`` clips exist with expected frame counts and shapes
"""

from __future__ import annotations

import argparse
import hashlib
import os
from pathlib import Path
import sys
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent


def _auto_reexec_if_needed() -> None:
    try:
        import mujoco  # noqa: F401
        import numpy  # noqa: F401
        import onnxruntime  # noqa: F401
        import yaml  # noqa: F401
        return
    except ImportError:
        pass
    candidates = []
    if os.environ.get("PIKACHU_SIM2REAL_PYTHON"):
        candidates.append(Path(os.environ["PIKACHU_SIM2REAL_PYTHON"]))
    pace_cfg_path = REPO_ROOT / "02-real2sim-pace/configs/pace_v038.yaml"
    if pace_cfg_path.is_file():
        import yaml as _yaml

        raw = _yaml.safe_load(pace_cfg_path.read_text(encoding="utf-8"))
        py = raw.get("mjlab", {}).get("python_bin")
        if py:
            candidates.append(Path(py))
    for cand in candidates:
        if cand.exists() and Path(sys.executable).resolve() != cand.resolve():
            os.execv(str(cand), [str(cand), str(Path(__file__).resolve()), *sys.argv[1:]])


_auto_reexec_if_needed()

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import onnxruntime as ort  # noqa: E402
import yaml  # noqa: E402


def _sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class ContractChecker:
    def __init__(self) -> None:
        self.results: list[tuple[str, bool, str]] = []

    def check(self, name: str, ok: bool, detail: str) -> None:
        self.results.append((name, bool(ok), detail))
        tag = "PASS" if ok else "FAIL"
        print(f"[{tag}] {name:34s} {detail}")

    @property
    def passed(self) -> bool:
        return all(ok for _, ok, _ in self.results)


def verify_bundle(bundle_dir: Path) -> int:
    c = ContractChecker()
    bundle_dir = bundle_dir.resolve()
    meta_path = bundle_dir / "policy_meta.yaml"
    topo_path = REPO_ROOT / "configs/robot_topology.yaml"
    nominal_path = REPO_ROOT / "configs/actuators/nominal_actuators.yaml"
    pace_path = REPO_ROOT / "configs/actuators/identified_pace.yaml"

    if not meta_path.is_file():
        c.check("policy_meta.yaml exists", False, str(meta_path))
        return 1

    meta: dict[str, Any] = yaml.safe_load(meta_path.read_text(encoding="utf-8"))
    topo: dict[str, Any] = yaml.safe_load(topo_path.read_text(encoding="utf-8"))
    nominal: dict[str, Any] = yaml.safe_load(nominal_path.read_text(encoding="utf-8"))
    pace: dict[str, Any] = yaml.safe_load(pace_path.read_text(encoding="utf-8"))

    # 1. Core schema checks
    c.check(
        "control_freq_hz / dt / decimation",
        meta.get("control_freq_hz") == 50
        and np.isclose(meta.get("sim_dt", -1), 0.005)
        and meta.get("decimation") == 4,
        f"freq={meta.get('control_freq_hz')} Hz, dt={meta.get('sim_dt')} s, dec={meta.get('decimation')}",
    )
    c.check(
        "quaternion_convention",
        meta.get("quaternion_convention") == "wxyz",
        str(meta.get("quaternion_convention")),
    )
    c.check(
        "external_gear_ratio == 1.0",
        np.isclose(meta.get("external_gear_ratio", -1), 1.0),
        str(meta.get("external_gear_ratio")),
    )
    c.check(
        "zero_bias == True",
        meta.get("zero_bias") is True,
        str(meta.get("zero_bias")),
    )

    # 2. 23-joint topology alignment & permutation uniqueness
    joints_cfg = sorted(topo["joints"], key=lambda j: int(j["real_idx"]))
    short_to_mjcf = {j["name"]: j["mjcf_name"] for j in joints_cfg}
    mjcf_to_real = {j["mjcf_name"]: int(j["real_idx"]) for j in joints_cfg}
    mjcf_to_actuator = {j["mjcf_name"]: j["actuator"] for j in joints_cfg}
    mjcf_to_short = {j["mjcf_name"]: j["name"] for j in joints_cfg}
    expected_policy_order = [short_to_mjcf[n] for n in topo["policy_joint_order"]]
    meta_joints = list(meta.get("joint_names", []))
    c.check(
        "23-joint policy order SSOT match",
        meta_joints == expected_policy_order,
        f"count={len(meta_joints)} (expected {len(expected_policy_order)})",
    )
    perm = [mjcf_to_real[n] for n in meta_joints if n in mjcf_to_real]
    c.check(
        "real <-> policy permutation valid",
        len(perm) == 23 and sorted(perm) == list(range(23)),
        f"unique={len(set(perm))}/23",
    )

    # 3. Base & extended ONNX models
    rng = np.random.default_rng(0)
    base_ctrls = meta.get("controllers", {})
    c.check(
        "4 base controllers present",
        set(base_ctrls.keys()) == {"biped", "crawl", "transition_down", "transition_up"},
        str(sorted(base_ctrls.keys())),
    )
    for name, info in base_ctrls.items():
        onnx_path = bundle_dir / info["onnx_path"]
        if not onnx_path.is_file():
            c.check(f"base ONNX: {name}", False, f"missing {onnx_path}")
            continue
        actual_sha = _sha256(onnx_path)
        sha_ok = actual_sha == info.get("onnx_sha256")
        sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
        inp = sess.get_inputs()[0]
        out = sess.get_outputs()[0]
        obs_dim = int(inp.shape[-1])
        act_dim = int(out.shape[-1])
        sample = rng.standard_normal((1, obs_dim), dtype=np.float32) * 0.2
        y0 = sess.run(None, {inp.name: np.zeros((1, obs_dim), dtype=np.float32)})[0]
        y1 = sess.run(None, {inp.name: sample})[0]
        finite_ok = bool(np.isfinite(y0).all() and np.isfinite(y1).all())
        ok = (
            sha_ok
            and obs_dim == int(info["obs_dim"])
            and act_dim == 23
            and len(info.get("default_joint_pos", [])) == 23
            and len(info.get("action_scale", [])) == 23
            and finite_ok
        )
        c.check(
            f"base ONNX: {name}",
            ok,
            f"obs={obs_dim} act={act_dim} sha_ok={sha_ok} finite={finite_ok}",
        )

    ext_models = meta.get("extended_models", {})
    ext_dir = bundle_dir / "models" / "extended"
    c.check(
        "no non-PACE extended models",
        not ext_models and not ext_dir.exists(),
        f"meta_ext={len(ext_models)} dir_exists={ext_dir.exists()}",
    )

    # 4. Standalone scene.xml & PACE physics match (supports V2: 20 DM, V3: 20 DM + BAM head_yaw)
    is_v3 = str(meta.get("pace_version", "")).startswith("pace-v3") or bool(meta.get("deployable_proprioceptive"))
    if is_v3:
        privileged = {"base_lin_vel", "stand_hold", "motion_anchor_pos_b", "body_pos", "body_ori"}
        leaked = []
        for name, info in base_ctrls.items():
            terms = {
                str(t["name"] if isinstance(t, dict) else t)
                for t in info.get("obs_terms", ())
            }
            bad = sorted(terms & privileged)
            if bad:
                leaked.append(f"{name}:{bad}")
        c.check(
            "V3 actor pure proprioceptive",
            len(leaked) == 0 and all(len(i.get("obs_terms", ())) > 0 for i in base_ctrls.values()),
            "no privileged terms in any actor" if not leaked else "; ".join(leaked),
        )

    scene_path = bundle_dir / meta.get("scene_xml", "scene.xml")
    if not scene_path.is_file():
        c.check("scene.xml compiles", False, f"missing {scene_path}")
    else:
        model = mujoco.MjModel.from_xml_path(str(scene_path))
        total_mass = float(model.body_mass.sum())
        expected_mass = float(meta.get("total_mass_kg", 0.0))
        c.check(
            "scene.xml compiles & mass match",
            np.isclose(total_mass, expected_mass, rtol=1e-4, atol=1e-4)
            and model.nv == 29
            and model.nu == 23,
            f"mass={total_mass:.5f} kg (expected {expected_mass:.5f}), nv={model.nv}, nu={model.nu}",
        )
        stub_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "tail_yaw_policy_stub")
        c.check("tail_yaw_policy_stub present", stub_id >= 0, f"body_id={stub_id}")

        pace_joints = pace["joints"]
        mismatches = []
        for jname in expected_policy_order:
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
            aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, jname)
            if jid < 0 or aid < 0:
                mismatches.append(f"{jname}:missing(jid={jid},aid={aid})")
                continue
            dof_idx = int(model.jnt_dofadr[jid])
            act_type = mjcf_to_actuator[jname]
            short_name = mjcf_to_short[jname]
            if act_type != "DSPOWER_SERVO":
                row = pace_joints[short_name]
                actual_dyn = [
                    float(model.dof_armature[dof_idx]),
                    float(model.dof_damping[dof_idx]),
                    float(model.dof_frictionloss[dof_idx]),
                ]
                exp_dyn = [
                    float(row["armature_kgm2"]),
                    float(row["damping_nms"]),
                    float(row["friction_nm"]),
                ]
                if not np.allclose(actual_dyn, exp_dyn, rtol=1e-4, atol=1e-7):
                    mismatches.append(f"{jname}:dyn({actual_dyn}!={exp_dyn})")
                exp_t = float(nominal["actuators"][act_type]["mit_limits"]["t_max"])
                act_t = float(np.max(np.abs(model.actuator_forcerange[aid])))
                if not np.isclose(act_t, exp_t, rtol=1e-4, atol=1e-4):
                    mismatches.append(f"{jname}:t_max({act_t}!={exp_t})")
        c.check(
            "20 DM motors PACE & MIT match",
            len(mismatches) == 0,
            "all 20 DM motors match identified_pace.yaml & nominal_actuators.yaml"
            if not mismatches
            else "; ".join(mismatches[:4]),
        )

        if is_v3:
            v3_meta_act = meta.get("actuators", {}).get("head_yaw_joint", {})
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "head_yaw_joint")
            aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, "head_yaw_joint")
            dof_idx = int(model.jnt_dofadr[jid])
            bam_ok = (
                np.isclose(float(model.dof_armature[dof_idx]), float(v3_meta_act.get("armature_kgm2", -1)), rtol=1e-4, atol=1e-6)
                and np.isclose(float(model.dof_frictionloss[dof_idx]), float(v3_meta_act.get("friction_nm", -1)), rtol=1e-4, atol=1e-6)
                and np.isclose(float(model.actuator_gainprm[aid, 0]), float(v3_meta_act.get("kp", -1)), rtol=1e-4, atol=1e-3)
                and np.isclose(float(-model.actuator_biasprm[aid, 2]), float(v3_meta_act.get("kd", -1)), rtol=1e-4, atol=1e-3)
                and np.isclose(float(np.max(np.abs(model.actuator_forcerange[aid]))), float(v3_meta_act.get("effort_limit_nm", -1)), rtol=1e-4, atol=1e-3)
            )
            c.check(
                "head_yaw BAM m1 match",
                bam_ok,
                f"armature={float(model.dof_armature[dof_idx]):.6f} fric={float(model.dof_frictionloss[dof_idx]):.5f} "
                f"kp={float(model.actuator_gainprm[aid, 0]):.1f} kd={float(-model.actuator_biasprm[aid, 2]):.2f} "
                f"eff={float(np.max(np.abs(model.actuator_forcerange[aid]))):.1f}",
            )

    # 5. Transition motion NPZ clips
    for direction, info in meta.get("motions", {}).items():
        mpath = bundle_dir / info["motion_file"]
        if not mpath.is_file():
            c.check(f"motion clip: {direction}", False, f"missing {mpath}")
            continue
        sha_ok = _sha256(mpath) == info.get("sha256")
        npz = np.load(mpath)
        frames = int(npz["joint_pos"].shape[0])
        joints_dim = int(npz["joint_pos"].shape[1])
        ok = (
            sha_ok
            and frames == int(info["num_frames"])
            and joints_dim == 23
            and int(npz["body_pos_w"].shape[1]) == len(info["body_names"])
        )
        c.check(
            f"motion clip: {direction}",
            ok,
            f"frames={frames} bodies={npz['body_pos_w'].shape[1]} sha_ok={sha_ok}",
        )

    print()
    if c.passed:
        print(f"RESULT: PASS ({len(c.results)}/{len(c.results)} checks)")
        return 0
    failed = sum(1 for _, ok, _ in c.results if not ok)
    print(f"RESULT: FAIL ({failed} of {len(c.results)} checks failed)")
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify a Stage 03 model-bridge bundle.")
    parser.add_argument(
        "--bundle",
        default=str(REPO_ROOT / "03-model-bridge/imported/v038_pace_v2"),
        help="Path to imported bundle directory",
    )
    args = parser.parse_args()
    return verify_bundle(Path(args.bundle))


if __name__ == "__main__":
    raise SystemExit(main())
