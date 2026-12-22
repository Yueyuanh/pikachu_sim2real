"""Comprehensive V038 resonance analysis using identified PACE parameters.

Generates docs/resonance_report/data.json from SSOT configs and MuJoCo V038 model.
Pure offline simulation — never connects to hardware.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any

import mujoco as mj
import numpy as np
import yaml
from scipy.linalg import eig, eigh
from v038_modes import ROOT, SIDES, XML, assemble, linearize, poles, support

UP = ROOT.parent / "pikachu_playground/mjlab_pikachu"
OUT = ROOT / "docs/resonance_report"
LEG_PARTS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch")
ARM_PARTS = ("arm_pitch", "arm_roll", "arm_yaw", "elbow")


def read_yaml(rel_path: str) -> dict[str, Any]:
    return yaml.safe_load((ROOT / rel_path).read_text(encoding="utf-8"))


def compute_identified_params() -> dict[str, Any]:
    pace = read_yaml("configs/actuators/identified_pace.yaml")
    topo = read_yaml("configs/robot_topology.yaml")["joints"]
    prof = read_yaml("digital_twin/configs/pd_tuning_profile.yaml")["joints"]
    nom = read_yaml("configs/actuators/nominal_actuators.yaml")["actuators"]

    topo_map = {j["name"]: j for j in topo}
    leg_rows = []
    for part in LEG_PARTS:
        for side in SIDES:
            name = f"{side}_{part}"
            p = pace["joints"][name]
            t = topo_map[name]
            pr = prof[name]
            act = nom[t["actuator"]]
            leg_rows.append(
                {
                    "name": name,
                    "side": side,
                    "part": part,
                    "actuator": t["actuator"],
                    "gear_ratio": float(act["electrical"]["gear_ratio"]),
                    "armature_kgm2": float(p["armature_kgm2"]),
                    "damping_nms": float(p["damping_nms"]),
                    "friction_nm": float(p["friction_nm"]),
                    "bias_rad": float(p["bias_rad"]),
                    "bias_deg": float(np.rad2deg(p["bias_rad"])),
                    "real_kp": float(pr["real_kp"]),
                    "real_kd": float(pr["real_kd"]),
                    "sim_kp": float(pr["sim_kp"]),
                    "sim_kd": float(pr["sim_kd"]),
                }
            )

    asymmetry = []
    for part in LEG_PARTS:
        L = pace["joints"][f"left_{part}"]
        R = pace["joints"][f"right_{part}"]
        asymmetry.append(
            {
                "part": part,
                "armature_L": float(L["armature_kgm2"]),
                "armature_R": float(R["armature_kgm2"]),
                "armature_ratio_R_L": float(R["armature_kgm2"] / L["armature_kgm2"]),
                "damping_L": float(L["damping_nms"]),
                "damping_R": float(R["damping_nms"]),
                "damping_ratio_R_L": float(R["damping_nms"] / L["damping_nms"]),
                "friction_L": float(L["friction_nm"]),
                "friction_R": float(R["friction_nm"]),
                "friction_ratio_R_L": float(R["friction_nm"] / L["friction_nm"]),
                "bias_deg_L": float(np.rad2deg(L["bias_rad"])),
                "bias_deg_R": float(np.rad2deg(R["bias_rad"])),
            }
        )

    arm_rows = []
    for part in ARM_PARTS:
        for side in SIDES:
            name = f"{side}_{part}"
            p = pace["joints"][name]
            t = topo_map[name]
            pr = prof[name]
            arm_rows.append(
                {
                    "name": name,
                    "side": side,
                    "part": part,
                    "actuator": t["actuator"],
                    "armature_kgm2": float(p["armature_kgm2"]),
                    "damping_nms": float(p["damping_nms"]),
                    "friction_nm": float(p["friction_nm"]),
                    "bias_deg": float(np.rad2deg(p["bias_rad"])),
                    "real_kp": float(pr["real_kp"]),
                    "real_kd": float(pr["real_kd"]),
                }
            )

    return {
        "metadata": {
            "status": pace["metadata"]["status"],
            "identified_date": pace["metadata"]["identified_date"],
            "excitation_signal": pace["metadata"]["excitation_signal"],
            "timing": pace["timing"],
        },
        "legs": leg_rows,
        "arms": arm_rows,
        "leg_asymmetry": asymmetry,
    }


def compute_whole_body_modes() -> dict[str, Any]:
    """Linearize key configurations including open-loop, train PD, bench PD, twin PD, shell-off."""
    twin_cfg = read_yaml("digital_twin/configs/twin_config.yaml")["simulation"][
        "pd_gains"
    ]
    topo = read_yaml("configs/robot_topology.yaml")["joints"]
    act_map = {j["name"]: j["actuator"] for j in topo}

    def apply_twin_pd(names, kp, kd):
        kp2, kd2 = kp.copy(), kd.copy()
        for i, n in enumerate(names):
            if i < 6:
                continue
            a = act_map[n]
            if a == "DM3507":
                kp2[i], kd2[i] = float(twin_cfg["j3507_kp"]), float(twin_cfg["j3507_kd"])
            elif a == "DSPOWER_SERVO":
                kp2[i], kd2[i] = float(twin_cfg["servo_kp"]), float(twin_cfg["servo_kd"])
            else:
                kp2[i], kd2[i] = float(twin_cfg["j4310_kp"]), float(twin_cfg["j4310_kd"])
        return kp2, kd2

    configs = [
        ("full_stand_train", "完整站立 · 训练PD", False, (), False, "stand", "train"),
        ("full_stand_bench", "完整站立 · 实机R3 PD", False, (), True, "stand", "bench"),
        ("full_stand_twin", "完整站立 · 孪生默认PD", False, (), False, "stand", "twin"),
        ("full_stand_open", "完整站立 · 开环(无PD)", False, (), False, "stand", "open"),
        ("full_squat_train", "完整蹲姿 · 训练PD", False, (), False, "squat", "train"),
        ("full_arms_train", "完整垂臂 · 训练PD", False, (), False, "arms", "train"),
        ("full_crawl_train", "完整四足 · 训练PD", True, (), False, "crawl", "train"),
        ("fixture_train", "悬空吊装 · 训练PD", False, (), False, "fixture", "train"),
        ("fixture_bench", "悬空吊装 · 实机R3 PD", False, (), True, "fixture", "bench"),
        ("fixture_open", "悬空吊装 · 开环(无PD)", False, (), False, "fixture", "open"),
        (
            "shell_off_stand_train",
            "去头壳无尾 · 训练PD",
            False,
            (),
            False,
            "stand",
            "train",
        ),
    ]

    results = {}
    for key, label, is_crawl, stubs, bench, pose, ctrl in configs:
        m, d, names, kp, kd, limits = assemble(UP, is_crawl, stubs, bench)
        if key == "shell_off_stand_train":
            # Remove head_yaw_link and tail_yaw_link payload masses on the compiled model
            for lnk in ("head_yaw_link", "tail_yaw_link"):
                bid = m.body(lnk).id
                m.body_mass[bid] = 1e-5
                m.body_inertia[bid] = 1e-8
                m.body_ipos[bid] = 0.0
        if ctrl == "open":
            kp = np.zeros_like(kp)
            kd = np.zeros_like(kd)
        elif ctrl == "twin":
            kp, kd = apply_twin_pd(names, kp, kd)
        pts = support(m, d, pose, names)
        M, C, K, N, stats = linearize(m, d, pts, [], kp, kd, limits)
        mass_kg = float(m.body_mass.sum())

        # Extract eigenmodes
        n = len(M)
        A = np.block(
            [
                [np.zeros_like(M), np.eye(n)],
                [-np.linalg.solve(M, K), -np.linalg.solve(M, C)],
            ]
        )
        vals, vecs = eig(A)
        mode_list = []
        for z, v in zip(vals, vecs[:n].T):
            if z.imag < -1e-7:
                continue
            sigma = float(z.real)
            omega = float(abs(z.imag))
            wn = float(abs(z))
            fn = wn / (2 * np.pi)
            fd = omega / (2 * np.pi)
            zeta = float(-sigma / wn) if wn > 1e-12 else 0.0
            full_v = N @ v
            amps = np.abs(full_v[3:])
            top_idx = np.argsort(-amps)[:4]
            top_joints = [
                {
                    "name": names[i + 3],
                    "rel_amp": float(amps[i] / (amps[top_idx[0]] + 1e-15)),
                    "deg": float(np.angle(full_v[i + 3], deg=True)),
                }
                for i in top_idx
            ]
            # Classify mode
            if omega < 1e-6:
                kind = "unstable_real" if sigma > 1e-6 else "stable_real"
            else:
                kind = "unstable_osc" if sigma > 1e-6 else "osc"
            mode_list.append(
                {
                    "sigma": round(sigma, 4),
                    "omega": round(omega, 4),
                    "fn_hz": round(fn, 3),
                    "fd_hz": round(fd, 3),
                    "zeta": round(zeta, 4),
                    "kind": kind,
                    "top_joints": top_joints,
                    "leg_energy_share": round(
                        float(
                            sum(
                                amps[i] ** 2
                                for i in range(len(amps))
                                if ("hip" in names[i + 3] or "knee" in names[i + 3] or "ankle" in names[i + 3])
                            )
                            / (np.sum(amps**2) + 1e-15)
                        ),
                        3,
                    ),
                }
            )
        mode_list.sort(key=lambda r: (r["kind"] != "unstable_real", r["fn_hz"]))

        # Also extract undamped natural frequencies if positive definite
        undamped_hz = []
        try:
            w2 = eigh(K, M, eigvals_only=True)
            undamped_hz = [round(float(np.sqrt(w) / (2 * np.pi)), 3) for w in w2 if w > 0][:10]
        except Exception:
            pass

        results[key] = {
            "label": label,
            "pose": pose,
            "control": ctrl,
            "mass_kg": round(mass_kg, 3),
            "dof_reduced": int(stats["n"]),
            "undamped_lowest_hz": undamped_hz,
            "modes": mode_list,
        }
    return results


def compute_leg_bode() -> dict[str, Any]:
    """Closed-loop command-to-angle Bode and open/closed disturbance admittance for both legs."""
    f = np.unique(
        np.concatenate(
            [
                np.logspace(-1, np.log10(30.0), 220),
                np.linspace(0.5, 8.0, 120),
            ]
        )
    )
    w = 2j * np.pi * f[:, None, None]
    twin_cfg = read_yaml("digital_twin/configs/twin_config.yaml")["simulation"][
        "pd_gains"
    ]

    def run_cfg(bench: bool, ctrl: str):
        m, d, names, kp, kd, limits = assemble(UP, False, (), bench)
        if ctrl == "open":
            kp_eff = np.zeros_like(kp)
            kd_eff = np.zeros_like(kd)
        elif ctrl == "twin":
            kp_eff, kd_eff = kp.copy(), kd.copy()
            for i, n in enumerate(names):
                if i >= 6:
                    kp_eff[i] = float(twin_cfg["j4310_kp"])
                    kd_eff[i] = float(twin_cfg["j4310_kd"])
        else:
            kp_eff, kd_eff = kp.copy(), kd.copy()

        M, C, K, N, _ = linearize(m, d, support(m, d, "fixture", names), [], kp_eff, kd_eff, limits)
        legs = [f"{s}_{p}" for s in SIDES for p in LEG_PARTS]
        ix = [names.index(n) for n in legs]
        # Disturbance admittance H_dist = q / tau_dist (rad / N·m)
        rhs_dist = N[ix].T
        Z = M * w**2 + C * w + K
        x_dist = np.linalg.solve(Z, np.broadcast_to(rhs_dist, (len(f), *rhs_dist.shape)))
        adm = N[ix] @ x_dist  # (nf, 10, 10)

        # Closed-loop command transfer T(jw) = q / q_des (only nonzero when Kp>0)
        if ctrl == "open":
            cl = np.zeros_like(adm)
        else:
            rhs_cl = N[ix].T * kp_eff[ix]
            x_cl = np.linalg.solve(Z, np.broadcast_to(rhs_cl, (len(f), *rhs_cl.shape)))
            cl = N[ix] @ x_cl

        return legs, cl, adm

    legs, cl_train, adm_train = run_cfg(False, "train")
    _, cl_bench, adm_bench = run_cfg(True, "bench")
    _, cl_twin, adm_twin = run_cfg(False, "twin")
    _, _, adm_open = run_cfg(False, "open")

    def pack_curve(h: np.ndarray) -> dict[str, Any]:
        mag = np.abs(h)
        db = 20 * np.log10(np.maximum(mag, 1e-6))
        phase = np.unwrap(np.angle(h)) * 180.0 / np.pi
        pk = int(np.argmax(mag))
        return {
            "mag": np.round(mag, 5).tolist(),
            "db": np.round(db, 3).tolist(),
            "phase_deg": np.round(phase, 2).tolist(),
            "peak_hz": round(float(f[pk]), 3),
            "peak_mag": round(float(mag[pk]), 4),
            "peak_db": round(float(db[pk]), 2),
        }

    pairs = [
        ("hip_pitch", "hip_pitch"),
        ("hip_pitch", "knee"),
        ("hip_pitch", "ankle_pitch"),
        ("knee", "knee"),
        ("knee", "hip_pitch"),
        ("hip_roll", "hip_roll"),
        ("hip_yaw", "hip_yaw"),
        ("ankle_pitch", "ankle_pitch"),
    ]

    closed_loop = {}
    admittance = {}
    for src, dst in pairs:
        key = f"{src}->{dst}"
        closed_loop[key] = {}
        admittance[key] = {}
        for side in SIDES:
            si = legs.index(f"{side}_{src}")
            di = legs.index(f"{side}_{dst}")
            closed_loop[key][side] = {
                "train": pack_curve(cl_train[:, di, si]),
                "bench": pack_curve(cl_bench[:, di, si]),
                "twin": pack_curve(cl_twin[:, di, si]),
            }
            admittance[key][side] = {
                "open": pack_curve(adm_open[:, di, si]),
                "train": pack_curve(adm_train[:, di, si]),
                "bench": pack_curve(adm_bench[:, di, si]),
                "twin": pack_curve(adm_twin[:, di, si]),
            }

    # Summarize all 50 same-leg transfer peaks (train PD & bench PD)
    peak_summary = []
    for ctrl_name, cl_arr in [("train", cl_train), ("bench", cl_bench)]:
        for i, src in enumerate(legs):
            for j, dst in enumerate(legs):
                if i // 5 != j // 5:
                    continue
                mag = np.abs(cl_arr[:, j, i])
                pk = int(np.argmax(mag))
                peak_summary.append(
                    {
                        "control": ctrl_name,
                        "src": src,
                        "dst": dst,
                        "side": "left" if i < 5 else "right",
                        "peak_hz": round(float(f[pk]), 2),
                        "peak_gain": round(float(mag[pk]), 3),
                        "dc_gain": round(float(mag[0]), 3),
                    }
                )

    return {
        "freq_hz": np.round(f, 4).tolist(),
        "closed_loop": closed_loop,
        "admittance": admittance,
        "peak_summary": peak_summary,
    }


def compute_delay_stability() -> dict[str, Any]:
    """Compute phase margin, gain margin, and critical delay for leg joints across Kp & delay."""
    m, d, names, kp_train, kd_train, limits = assemble(UP, False, (), False)
    pts = support(m, d, "fixture", names)
    M_full = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, M_full)
    pace = read_yaml("configs/actuators/identified_pace.yaml")["joints"]
    prof = read_yaml("digital_twin/configs/pd_tuning_profile.yaml")["joints"]

    w = 2 * np.pi * np.logspace(-0.5, 2.2, 1200)
    delays_ms = [0, 5, 10, 15, 20, 25, 30, 40]
    kp_grid = [4.0, 8.71, 13.0, 18.0, 25.0, 35.0, 45.0, 60.0]

    joint_analysis = {}
    for side in SIDES:
        for part in LEG_PARTS:
            name = f"{side}_{part}"
            idx = names.index(name)
            # Effective diagonal inertia at standing posture (includes rotor armature + link inertia)
            J_eff = float(M_full[idx, idx])
            J_arm = float(pace[name]["armature_kgm2"])
            b_phys = float(pace[name]["damping_nms"])
            kp_t = float(kp_train[idx])
            kd_t = float(kd_train[idx])
            kp_r = float(prof[name]["real_kp"])
            kd_r = float(prof[name]["real_kd"])

            def metrics(kp_v: float, kd_v: float, tau_s: float) -> dict[str, float]:
                # Loop transfer L(jw) = (Kp + jw Kd) / (-J w^2 + jw b) * exp(-jw tau)
                L = (kp_v + 1j * w * kd_v) / (-J_eff * w**2 + 1j * w * b_phys) * np.exp(-1j * w * tau_s)
                mag = np.abs(L)
                ph = np.unwrap(np.angle(L)) * 180.0 / np.pi
                # Gain crossover (|L| = 1)
                idx_gc = np.where((mag[:-1] >= 1.0) & (mag[1:] < 1.0))[0]
                if len(idx_gc):
                    i0 = int(idx_gc[0])
                    t = (1.0 - mag[i0]) / (mag[i0 + 1] - mag[i0] + 1e-12)
                    w_gc = float(w[i0] + t * (w[i0 + 1] - w[i0]))
                    ph_gc = float(ph[i0] + t * (ph[i0 + 1] - ph[i0]))
                    pm = 180.0 + ph_gc
                else:
                    w_gc = 0.0
                    pm = 180.0
                # Closed-loop resonant peak with delay: T = L / (1 + L)
                T = L / (1.0 + L)
                mr = float(np.max(np.abs(T)))
                f_mr = float(w[int(np.argmax(np.abs(T)))] / (2 * np.pi))
                # Critical delay where PM hits 0 deg
                tau_crit_ms = (pm * np.pi / 180.0) / w_gc * 1000.0 if (tau_s == 0.0 and w_gc > 0) else 0.0
                return {
                    "pm_deg": round(pm, 1),
                    "fc_hz": round(w_gc / (2 * np.pi), 2),
                    "mr": round(min(mr, 25.0), 3),
                    "mr_db": round(20 * np.log10(max(min(mr, 25.0), 1e-6)), 2),
                    "f_mr_hz": round(f_mr, 2),
                    "tau_crit_ms": round(tau_crit_ms, 1),
                }

            base_train = metrics(kp_t, kd_t, 0.0)
            base_bench = metrics(kp_r, kd_r, 0.0)
            base_twin = metrics(45.0, 2.2, 0.0)

            pm_vs_delay_train = [metrics(kp_t, kd_t, d_ms * 1e-3)["pm_deg"] for d_ms in delays_ms]
            pm_vs_delay_bench = [metrics(kp_r, kd_r, d_ms * 1e-3)["pm_deg"] for d_ms in delays_ms]
            mr_vs_delay_train = [metrics(kp_t, kd_t, d_ms * 1e-3)["mr"] for d_ms in delays_ms]
            mr_vs_delay_bench = [metrics(kp_r, kd_r, d_ms * 1e-3)["mr"] for d_ms in delays_ms]

            # Critical delay curve for heatmap: Kp x delay -> PM
            heatmap_pm = []
            for kp_v in kp_grid:
                # Scale Kd proportionally to maintain nominal damping
                kd_v = kd_t * np.sqrt(kp_v / kp_t)
                heatmap_pm.append([metrics(kp_v, kd_v, d_ms * 1e-3)["pm_deg"] for d_ms in delays_ms])

            # Natural frequency & damping ratio (coupled inertia vs rotor only)
            wn_train = np.sqrt(kp_t / J_eff) / (2 * np.pi)
            zeta_train = (kd_t + b_phys) / (2 * np.sqrt(kp_t * J_eff))
            wn_bench = np.sqrt(kp_r / J_eff) / (2 * np.pi)
            zeta_bench = (kd_r + b_phys) / (2 * np.sqrt(kp_r * J_eff))
            wn_twin = np.sqrt(45.0 / J_eff) / (2 * np.pi)
            zeta_twin = (2.2 + b_phys) / (2 * np.sqrt(45.0 * J_eff))

            joint_analysis[name] = {
                "J_eff_kgm2": round(J_eff, 5),
                "J_armature_kgm2": round(J_arm, 5),
                "armature_share_pct": round(J_arm / J_eff * 100.0, 1),
                "b_phys": round(b_phys, 4),
                "train_pd": {"kp": round(kp_t, 2), "kd": round(kd_t, 3), "fn_hz": round(wn_train, 2), "zeta": round(zeta_train, 3), **base_train},
                "bench_pd": {"kp": round(kp_r, 2), "kd": round(kd_r, 3), "fn_hz": round(wn_bench, 2), "zeta": round(zeta_bench, 3), **base_bench},
                "twin_pd": {"kp": 45.0, "kd": 2.2, "fn_hz": round(wn_twin, 2), "zeta": round(zeta_twin, 3), **base_twin},
                "pm_vs_delay_train": pm_vs_delay_train,
                "pm_vs_delay_bench": pm_vs_delay_bench,
                "mr_vs_delay_train": mr_vs_delay_train,
                "mr_vs_delay_bench": mr_vs_delay_bench,
                "heatmap_pm": heatmap_pm,
            }

    return {
        "delays_ms": delays_ms,
        "kp_grid": kp_grid,
        "joints": joint_analysis,
    }


def compute_time_domain_simulations() -> dict[str, Any]:
    """MuJoCo time-domain simulations:
    1) Foot forward impulse (2 N x 40 ms): Open-loop vs Train PD vs Bench PD vs Twin PD
    2) Single-joint step response (left_knee vs right_knee, no delay vs 20 ms delay)
    3) Periodic hip_pitch sine sweep at 1.0 Hz, 3.0 Hz, 6.0 Hz showing knee resonance
    """
    m_base, d_base, names, kp_t, kd_t, _ = assemble(UP, False, (), False)
    support(m_base, d_base, "fixture", names)
    q0 = d_base.qpos.copy()

    prof = read_yaml("digital_twin/configs/pd_tuning_profile.yaml")["joints"]
    twin_cfg = read_yaml("digital_twin/configs/twin_config.yaml")["simulation"]["pd_gains"]

    def make_fixed(kp_vec, kd_vec, use_friction=False):
        spec = mj.MjSpec.from_file(str(UP / XML))
        for key in list(spec.keys):
            spec.delete(key)
        spec.delete(spec.joint("floating_base"))
        fixed = spec.compile()
        fixed.dof_armature[:] = m_base.dof_armature[6:]
        fixed.dof_damping[:] = m_base.dof_damping[6:] + kd_vec
        fixed.dof_frictionloss[:] = m_base.dof_frictionloss[6:] if use_friction else 0.0
        fixed.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
        fixed.opt.timestep = 0.0005
        fixed.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
        return fixed

    kp_train = kp_t[6:].copy()
    kd_train = kd_t[6:].copy()
    kp_open = np.zeros(23)
    kd_open = np.zeros(23)
    kp_bench = kp_train.copy()
    kd_bench = kd_train.copy()
    kp_twin = kp_train.copy()
    kd_twin = kd_train.copy()
    for i in range(23):
        jname = names[i + 6]
        if jname in prof:
            kp_bench[i] = float(prof[jname]["real_kp"])
            kd_bench[i] = float(prof[jname]["real_kd"])
        kp_twin[i] = float(twin_cfg["j4310_kp"])
        kd_twin[i] = float(twin_cfg["j4310_kd"])

    # 1) Foot impulse comparison (left foot, 2 N x 40 ms)
    impulse = {}
    for label, kpv, kdv in [
        ("open", kp_open, kd_open),
        ("train", kp_train, kd_train),
        ("bench", kp_bench, kd_bench),
        ("twin", kp_twin, kd_twin),
    ]:
        fixed = make_fixed(kpv, kdv)
        st = mj.MjData(fixed)
        st.qpos[:] = q0[7:]
        mj.mj_forward(fixed, st)
        preload = st.qfrc_bias.copy()
        site = fixed.site("left_foot")
        p0 = st.site_xpos[site.id].copy()
        steps = 4001  # 2.0 s
        t = np.arange(steps) * fixed.opt.timestep
        foot_mm = np.empty(steps)
        knee_deg = np.empty(steps)
        hip_deg = np.empty(steps)
        lk_idx = names.index("left_knee") - 6
        lh_idx = names.index("left_hip_pitch") - 6
        for a, ts in enumerate(t):
            x = st.qpos - q0[7:]
            st.qfrc_applied[:] = preload - kpv * x
            mj.mj_fwdPosition(fixed, st)
            p = st.site_xpos[site.id]
            foot_mm[a] = (p[0] - p0[0]) * 1000.0
            knee_deg[a] = np.rad2deg(x[lk_idx])
            hip_deg[a] = np.rad2deg(x[lh_idx])
            if ts < 0.04:
                force = np.array([2.0 * np.sin(np.pi * ts / 0.04), 0.0, 0.0])
                mj.mj_applyFT(fixed, st, force, np.zeros(3), p, site.bodyid[0], st.qfrc_applied)
            mj.mj_step(fixed, st)
        impulse[label] = {
            "t": np.round(t[::10], 4).tolist(),
            "foot_mm": np.round(foot_mm[::10], 4).tolist(),
            "knee_deg": np.round(knee_deg[::10], 4).tolist(),
            "hip_deg": np.round(hip_deg[::10], 4).tolist(),
            "foot_peak_mm": round(float(np.max(np.abs(foot_mm))), 3),
            "knee_peak_deg": round(float(np.max(np.abs(knee_deg))), 3),
        }

    # 2) Knee step response (0 -> +10 deg) comparing L vs R and 0 ms vs 20 ms delay
    step_resp = {}
    lk_i = names.index("left_knee") - 6
    rk_i = names.index("right_knee") - 6
    dt = 0.0005
    steps = 3001  # 1.5 s
    t_s = np.arange(steps) * dt
    amp = np.deg2rad(10.0)
    for label, kpv, kdv, delay_ms in [
        ("train_0ms", kp_train, kd_train, 0),
        ("train_20ms", kp_train, kd_train, 20),
        ("bench_0ms", kp_bench, kd_bench, 0),
        ("bench_20ms", kp_bench, kd_bench, 20),
        ("twin_20ms", kp_twin, kd_twin, 20),
    ]:
        # Simulate damping purely in torque so delay affects both Kp and Kd properly
        fixed = make_fixed(kpv, np.zeros(23))
        st = mj.MjData(fixed)
        st.qpos[:] = q0[7:]
        mj.mj_forward(fixed, st)
        preload = st.qfrc_bias.copy()
        d_steps = int(round(delay_ms * 1e-3 / dt))
        q_hist = np.tile(q0[7:], (max(d_steps, 1) + 1, 1))
        v_hist = np.zeros((max(d_steps, 1) + 1, 23))
        l_out = np.empty(steps)
        r_out = np.empty(steps)
        for a in range(steps):
            q_del = q_hist[0] if d_steps > 0 else st.qpos
            v_del = v_hist[0] if d_steps > 0 else st.qvel
            q_des = q0[7:].copy()
            q_des[lk_i] += amp
            q_des[rk_i] -= amp
            tau = preload + kpv * (q_des - q_del) - kdv * v_del
            st.qfrc_applied[:] = np.clip(tau, -10.0, 10.0)
            l_out[a] = np.rad2deg(st.qpos[lk_i] - q0[7 + lk_i])
            r_out[a] = -np.rad2deg(st.qpos[rk_i] - q0[7 + rk_i])
            mj.mj_step(fixed, st)
            if d_steps > 0:
                q_hist = np.roll(q_hist, -1, axis=0)
                v_hist = np.roll(v_hist, -1, axis=0)
                q_hist[-1] = st.qpos
                v_hist[-1] = st.qvel
        step_resp[label] = {
            "t": np.round(t_s[::6], 4).tolist(),
            "left_deg": np.round(l_out[::6], 3).tolist(),
            "right_deg": np.round(r_out[::6], 3).tolist(),
            "left_overshoot_pct": round(float((np.max(l_out) - 10.0) / 10.0 * 100.0), 1),
            "right_overshoot_pct": round(float((np.max(r_out) - 10.0) / 10.0 * 100.0), 1),
        }

    # 3) Periodic hip_pitch excitation (5 deg amplitude) at 1.0 Hz, 3.0 Hz, 6.0 Hz -> knee coupled response
    sine_res = {}
    lh_i = names.index("left_hip_pitch") - 6
    rh_i = names.index("right_hip_pitch") - 6
    for freq_hz in (1.0, 3.0, 6.0):
        fixed = make_fixed(kp_train, kd_train)
        st = mj.MjData(fixed)
        st.qpos[:] = q0[7:]
        mj.mj_forward(fixed, st)
        preload = st.qfrc_bias.copy()
        dur = 3.0
        n_steps = int(dur / dt) + 1
        ts_arr = np.arange(n_steps) * dt
        hip_cmd = np.deg2rad(5.0) * np.sin(2 * np.pi * freq_hz * ts_arr)
        l_knee = np.empty(n_steps)
        r_knee = np.empty(n_steps)
        for a, _ in enumerate(ts_arr):
            q_des = q0[7:].copy()
            q_des[lh_i] += hip_cmd[a]
            q_des[rh_i] -= hip_cmd[a]
            st.qfrc_applied[:] = preload + kp_train * (q_des - st.qpos)
            l_knee[a] = np.rad2deg(st.qpos[lk_i] - q0[7 + lk_i])
            r_knee[a] = -np.rad2deg(st.qpos[rk_i] - q0[7 + rk_i])
            mj.mj_step(fixed, st)
        steady = ts_arr >= 1.5
        sine_res[f"{freq_hz:.1f}Hz"] = {
            "t": np.round(ts_arr[::10], 4).tolist(),
            "hip_cmd_deg": np.round(np.rad2deg(hip_cmd[::10]), 3).tolist(),
            "left_knee_deg": np.round(l_knee[::10], 3).tolist(),
            "right_knee_deg": np.round(r_knee[::10], 3).tolist(),
            "left_ss_peak_deg": round(float(np.max(np.abs(l_knee[steady]))), 3),
            "right_ss_peak_deg": round(float(np.max(np.abs(r_knee[steady]))), 3),
        }

    return {
        "impulse": impulse,
        "step": step_resp,
        "sine_coupling": sine_res,
    }


def load_flex_sensitivity() -> list[dict[str, Any]]:
    rows = []
    flex_path = ROOT / "docs/v038_modes/leg_flex.csv"
    if not flex_path.exists():
        return rows
    with flex_path.open(encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append(
                {
                    "pose": r["pose"],
                    "direction": r["direction"],
                    "control": r["control"],
                    "thigh_mm": float(r["thigh_mm"]),
                    "shin_mm": float(r["shin_mm"]),
                    "fn_hz": round(float(r["fn_Hz"]), 2),
                    "main": r["main"],
                    "thigh_share": round(float(r["thigh_share"]), 3),
                }
            )
    return rows


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    print("1/5 Computing identified parameter asymmetry...")
    params = compute_identified_params()
    print("2/5 Computing whole-body modal analysis (11 cases)...")
    modes = compute_whole_body_modes()
    print("3/5 Computing leg Bode & disturbance admittance...")
    bode = compute_leg_bode()
    print("4/5 Computing control/communication delay stability...")
    delay = compute_delay_stability()
    print("5/5 Computing MuJoCo time-domain simulations...")
    td = compute_time_domain_simulations()
    flex = load_flex_sensitivity()

    data = {
        "generated_at": "2026-12-21",
        "robot": "Pikachu V038 (23-DoF)",
        "identified_params": params,
        "whole_body_modes": modes,
        "leg_bode": bode,
        "delay_stability": delay,
        "time_domain": td,
        "flex_sensitivity": flex,
    }
    out_file = OUT / "data.json"
    out_file.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    print(f"Saved {out_file} ({out_file.stat().st_size / 1024:.1f} KB)")

    # Print quick key findings summary for sanity check
    print("\n=== KEY FINDINGS ===")
    for k in ["full_stand_train", "full_stand_bench", "full_stand_open", "fixture_train", "fixture_open", "shell_off_stand_train"]:
        r = modes[k]
        unstable = [m for m in r["modes"] if m["kind"].startswith("unstable")]
        osc = [m for m in r["modes"] if m["kind"] == "osc"][:3]
        print(f"[{k}] mass={r['mass_kg']}kg  unstable={len(unstable)}  lowest_osc={[(m['fn_hz'], m['zeta']) for m in osc]}")
    print("Impulse peaks:", {k: (v["foot_peak_mm"], v["knee_peak_deg"]) for k, v in td["impulse"].items()})
    print("Sine hip->knee SS peaks:", {k: (v["left_ss_peak_deg"], v["right_ss_peak_deg"]) for k, v in td["sine_coupling"].items()})
    print("Bode hip_pitch->knee train L/R peak:",
          bode["closed_loop"]["hip_pitch->knee"]["left"]["train"]["peak_hz"],
          bode["closed_loop"]["hip_pitch->knee"]["left"]["train"]["peak_mag"],
          "vs R:",
          bode["closed_loop"]["hip_pitch->knee"]["right"]["train"]["peak_hz"],
          bode["closed_loop"]["hip_pitch->knee"]["right"]["train"]["peak_mag"])


if __name__ == "__main__":
    main()
