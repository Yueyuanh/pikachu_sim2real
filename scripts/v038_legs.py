"""Head-on V038 leg response. Flexibility is a sensitivity study, not a material fit."""

import csv
import json

import mujoco as mj
import numpy as np
from scipy.linalg import eigh
from v038_modes import ROOT, SIDES, XML, assemble, linearize, support

UP = ROOT.parent / "pikachu_playground/mjlab_pikachu"
OUT = ROOT / "docs/v038_modes"
PARTS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch")
MATERIALS = {"thigh": "PETG-CF FDM", "shin": "PA12 powder sintered"}


def flex_cases(show_mode=None):
    base = assemble(UP, False, (), False)[0]
    for direction, axis in [("sagittal", [0, 1, 0]), ("lateral", [1, 0, 0])]:
        m, d, names, kp, kd, limits = assemble(UP, False, (), False, axis)
        np.testing.assert_allclose(m.body_mass, base.body_mass)
        np.testing.assert_allclose(m.body_inertia, base.body_inertia)
        flex = [side + "_" + p + "_bend" for side in SIDES for p in MATERIALS]
        ids = [names.index(n) for n in flex]
        lengths = [
            np.linalg.norm(m.body(side + "_" + child + "_link").pos)
            for side in SIDES
            for child in ("hip_yaw", "ankle")
        ]
        q0 = d.qpos.copy()
        for pose in ("stand", "fixture"):
            d.qpos[:] = q0
            pts = support(m, d, pose, names)
            M, _, K, N, _ = linearize(m, d, pts, [], kp, kd, limits)
            for thigh in (1.0, 0.3, 0.1):
                for shin in (1.0, 0.3, 0.1):
                    # Equivalent rotation at the proximal end: Ktheta = F L² / delta.
                    stiffness = (
                        10 * np.square(lengths) / (np.array([thigh, shin] * 2) * 0.001)
                    )
                    H = N[ids]
                    extra = H.T @ (stiffness[:, None] * H)
                    for control in ("PD", "open"):
                        total = K + extra
                        if control == "open":
                            total = total - N.T @ np.diag(kp) @ N
                        w2, v = eigh(total, M)
                        vfull = N @ v
                        for i, w in enumerate(w2):
                            if w <= 0:
                                continue
                            energy = stiffness * vfull[ids, i] ** 2
                            if sum(energy) / w < 0.5:
                                continue
                            np.testing.assert_allclose(
                                total @ v[:, i], w * M @ v[:, i], atol=1e-6
                            )
                            if (
                                show_mode == direction
                                and pose == "stand"
                                and control == "PD"
                                and thigh == shin == 0.3
                            ):
                                yield (
                                    m,
                                    d,
                                    names,
                                    ids,
                                    vfull[:, i],
                                    np.sqrt(w) / (2 * np.pi),
                                )
                                return
                            if show_mode is not None:
                                continue
                            yield dict(
                                head_kg=m.body("head_yaw_link").mass[0],
                                **MATERIALS,
                                pose=pose,
                                direction=direction,
                                control=control,
                                thigh_mm=thigh,
                                shin_mm=shin,
                                thigh_K=stiffness[0],
                                shin_K=stiffness[1],
                                fn_Hz=np.sqrt(w) / (2 * np.pi),
                                main=flex[np.argmax(energy)],
                                thigh_share=(energy[0] + energy[2]) / sum(energy),
                            )


def transfer():
    m, d, names, kp, kd, limits = assemble(UP, False, (), False)
    M, C, K, N, _ = linearize(m, d, support(m, d, "fixture", names), [], kp, kd, limits)
    f = np.arange(1501) * 0.01
    w = 2j * np.pi * f[:, None, None]
    legs = [side + "_" + p for side in SIDES for p in PARTS]
    ix = [names.index(n) for n in legs]
    rhs = N[ix].T * kp[ix]
    x = np.linalg.solve(
        M * w**2 + C * w + K, np.broadcast_to(rhs, (len(f), *rhs.shape))
    )
    resp = N[ix] @ x
    for i, source in enumerate(legs):
        for j, target in enumerate(legs):
            if i // 5 != j // 5:
                continue
            h = resp[:, j, i]
            p = abs(h).argmax()
            yield {
                "head_kg": m.body("head_yaw_link").mass[0],
                "src": source,
                "dst": target,
                "peak_hz": f[p],
                "gain": abs(h[p]),
                "phase_deg": np.angle(h[p], deg=True),
                "dc": abs(h[0]),
            }


def pulse(opened):
    m, d, names, kp, kd, _ = assemble(UP, False, (), False)
    support(m, d, "fixture", names)
    spec = mj.MjSpec.from_file(str(UP / XML))
    for key in list(spec.keys):
        spec.delete(key)
    spec.delete(spec.joint("floating_base"))
    fixed = spec.compile()
    assert fixed.nv == 23 and all(
        fixed.joint(i).name == m.joint(i + 1).name for i in range(23)
    )
    fixed.dof_armature[:] = m.dof_armature[6:]
    fixed.dof_damping[:] = m.dof_damping[6:] + (0 if opened else kd[6:])
    fixed.dof_frictionloss[:] = 0
    fixed.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
    fixed.opt.timestep = 0.0005
    fixed.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    state = mj.MjData(fixed)
    q0 = d.qpos.copy()
    state.qpos[:] = q0[7:]
    mj.mj_forward(fixed, state)
    preload = state.qfrc_bias.copy()
    t = np.arange(4001) * fixed.opt.timestep
    motion = np.zeros((len(t), m.nv))
    dx = np.empty(len(t))
    site = fixed.site("left_foot")
    p0 = state.site_xpos[site.id].copy()
    for a, ts in enumerate(t):
        x = state.qpos - q0[7:]
        motion[a, 6:] = x
        state.qfrc_applied[:] = preload if opened else preload - kp[6:] * x
        mj.mj_fwdPosition(fixed, state)
        p = state.site_xpos[site.id]
        dx[a] = (p[0] - p0[0]) * 1000
        if ts < 0.04:
            force = np.array([2 * np.sin(np.pi * ts / 0.04), 0, 0])
            mj.mj_applyFT(
                fixed, state, force, np.zeros(3), p, site.bodyid[0], state.qfrc_applied
            )
        mj.mj_step(fixed, state)
    traces = {key: np.rad2deg(motion[:, names.index("left_" + key)]) for key in PARTS}
    traces["foot_mm"] = dx
    assert np.isfinite(motion).all() and abs(motion).max() < 0.2
    return t, motion, traces, q0


def write_csv(name, rows):
    rows = list(rows)
    with (OUT / name).open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def main():
    OUT.mkdir(exist_ok=True, parents=True)
    write_csv("leg_flex.csv", flex_cases())
    write_csv("leg_transfer.csv", transfer())
    result = {}
    for ctl in ["PD", "open"]:
        t, _, traces, _ = pulse(ctl == "open")
        result[ctl] = {}
        for key, vals in traces.items():
            i = np.argmax(abs(vals))
            result[ctl][key] = {
                "max_abs": abs(vals[i]),
                "time": t[i],
                "wave": np.round(vals[::10], 6).tolist(),
            }
    head = json.loads((OUT / "inputs.json").read_text())["full"]["head_payload_kg"]
    (OUT / "leg_pulse.json").write_text(
        json.dumps({"head_kg": head, "dt": 0.005, "data": result}) + "\n"
    )


if __name__ == "__main__":
    main()
