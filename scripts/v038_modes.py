"""Offline V038 small-signal modes. No driver, policy, viewer or device access."""

import argparse
import csv
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from scipy.linalg import eig, eigh, null_space
from scipy.optimize import brentq

ROOT = Path(__file__).resolve().parents[1]
XML = "src/mjlab/asset_zoo/robots/pikachu/xmls/pikachu_v038/mjcf/pikachu_v038_train.xml"
RUNS = {
    "biped": "biped-pace-shell-off-progress/local-continuation/E02-R02-26-12-21",
    "crawl": "crawl-pace-shell-off/2-smoke/E01-R02-26-12-21",
}
SERVO_YAW = ("head_yaw", "tail_yaw")
SIDES = ("left", "right")


def read_yaml(path):
    return yaml.safe_load((ROOT / path).read_text())


def assemble(upstream, crawl, stubs, bench, bend_axis=None):
    run = RUNS["crawl" if crawl else "biped"]
    path = upstream / "logs/rsl_rl/pikachu_v038/velocity-flat" / run / "config/env.yaml"
    # BaseLoader treats the archived Python tags as data and constructs no objects.
    cfg = yaml.load(path.read_text(), Loader=yaml.BaseLoader)["scene"]["entities"][
        "robot"
    ]
    rows = cfg["articulation"]["actuators"]
    actuators = {r["target_names_expr"][0]: r for r in rows}
    topology = read_yaml("configs/robot_topology.yaml")["joints"]
    by_name = {j["name"]: j["mjcf_name"] for j in topology}
    pace = read_yaml("configs/actuators/identified_pace.yaml")["joints"]
    profile = read_yaml("digital_twin/configs/pd_tuning_profile.yaml")["joints"]
    spec = mj.MjSpec.from_file(str(upstream / XML))
    if stubs:
        for name in stubs:
            body = spec.body(by_name[name].removesuffix("_joint") + "_link")
            for geom in list(body.geoms):
                spec.delete(geom)
            body.mass = 1e-5
            body.ipos[:] = 0
            body.iquat[:] = (1, 0, 0, 0)
            body.inertia[:] = 1e-8
    bends = []
    if bend_axis is not None:
        for key in list(spec.keys):
            spec.delete(key)
        for side in SIDES:
            for part, link in [("thigh", "hip_roll"), ("shin", "knee")]:
                body = spec.body(f"{side}_{link}_link")
                name = f"{side}_{part}_bend"
                bends.append(name)
                body.add_joint(
                    name=name,
                    type=mj.mjtJoint.mjJNT_HINGE,
                    pos=[0, 0, 0],
                    axis=bend_axis,
                )
    m = spec.compile()
    head_mass = m.body(by_name["head_yaw"].removesuffix("_joint") + "_link").mass[0]
    if head_mass < 1:
        raise ValueError("Expected the full V038 head payload")
    d = mj.MjData(m)
    init = cfg["init_state"]
    d.qpos[:3], d.qpos[3:7] = init["pos"], init["rot"]
    kp, kd, limits = np.zeros((3, m.nv))
    names = ["base_x", "base_y", "base_z", "base_roll", "base_pitch", "base_yaw"] + [
        ""
    ] * (m.nv - 6)
    identified = 0
    if (
        len(rows) != 23
        or set(actuators) != set(by_name.values())
        or m.nv != 29 + len(bends)
    ):
        raise ValueError("Expected V038 floating base and 23 distinct drives")
    for joint in topology:
        name, key = joint["name"], joint["mjcf_name"]
        j, a = m.joint(key), actuators[key]
        i = j.dofadr[0]
        names[i] = name
        d.qpos[j.qposadr[0]] = float(init["joint_pos"].get(key, 0))
        kp[i], kd[i], limits[i] = map(
            float, (a["stiffness"], a["damping"], a["effort_limit"])
        )
        if bench and name in profile:
            kp[i], kd[i] = profile[name]["real_kp"], profile[name]["real_kd"]
        if joint["group"] in ("leg_l", "leg_r", "arm_l", "arm_r"):
            p = pace[name]
            vals = p["armature_kgm2"], p["damping_nms"], p["friction_nm"]
            ref = [float(a[k]) for k in ("armature", "viscous_damping", "frictionloss")]
            np.testing.assert_allclose(vals, ref, rtol=1e-8)
            m.dof_armature[i], m.dof_damping[i], m.dof_frictionloss[i] = vals
            identified += 1
        elif a["armature"] != "null" and name not in SERVO_YAW:
            m.dof_armature[i] = float(a["armature"])
    for name in bends:
        i = m.joint(name).dofadr[0]
        names[i] = name
        limits[i] = np.inf
        m.dof_damping[i] = m.dof_frictionloss[i] = m.dof_armature[i] = 0
    if identified != 18:
        raise ValueError("Expected 18 identified limb joints")
    return m, d, names, kp, kd, limits


def foot(m, d, side):
    # Outer sole capsules: two ends per line on the flat sole.
    points = []
    for n in (1, 5):
        g = m.geom(f"{side}_foot{n}_collision")
        axis = d.geom_xmat[g.id].reshape(3, 3)[:, 2]
        for end in (-1, 1):
            points.append(
                d.geom_xpos[g.id] + end * g.size[1] * axis - [0, 0, g.size[0]]
            )
    return g.bodyid[0], np.array(points)


def elbow(m, d, side):
    g = m.geom(f"{side}_elbow_link_collision")
    mesh = m.mesh(g.dataid[0])
    start = mesh.vertadr[0]
    vertices = m.mesh_vert[start : start + mesh.vertnum[0]]
    R = d.geom_xmat[g.id].reshape(3, 3)
    return g.bodyid[0], d.geom_xpos[g.id] + R @ vertices[np.argmin(vertices @ R[2])]


def support(m, d, pose, names):
    if pose == "squat":
        # Scale all six sagittal angles together to keep the soles parallel.
        for side in SIDES:
            for key in ("hip_pitch", "knee", "ankle_pitch"):
                d.qpos[names.index(side + "_" + key) + 1] *= 1.5
    if pose == "arms":
        for side in SIDES:
            d.qpos[names.index(side + "_arm_roll") + 1] = 0
    if pose == "crawl":

        def gap(pitch):
            d.qpos[3:7] = [np.cos(pitch / 2), 0, np.sin(pitch / 2), 0]
            mj.mj_forward(m, d)
            return foot(m, d, "left")[1][:, 2].min() - elbow(m, d, "left")[1][2]

        gap(brentq(gap, 1.3, 1.5))
    mj.mj_forward(m, d)
    if pose == "fixture":
        return []
    points = []
    for side in SIDES:
        body, corners = foot(m, d, side)
        if pose == "crawl":
            # One point per limb. Choose the lowest sole corner.
            points.append((body, corners[np.argmin(corners[:, 2])]))
            points.append(elbow(m, d, side))
        else:
            points.extend((body, p) for p in corners)
    heights = np.array([p[2] for _, p in points])
    if np.ptp(heights) > 1e-5:
        raise ValueError(f"Supports not coplanar {heights}")
    local = [(b, d.xmat[b].reshape(3, 3).T @ (p - d.xpos[b])) for b, p in points]
    d.qpos[2] -= heights.mean()
    mj.mj_forward(m, d)
    return local


def jacobians(m, d, points):
    jac = np.empty((len(points), 3, m.nv))
    for i, (b, p) in enumerate(points):
        x = d.xpos[b] + d.xmat[b].reshape(3, 3) @ p
        mj.mj_jac(m, d, jac[i], None, x, b)
    return jac


def linearize(m, d, points, locks, kp, kd, limits):
    # Static load split: minimum-norm vertical reactions balancing the floating base.
    J = jacobians(m, d, points)
    forces = np.linalg.lstsq(J[:, 2, :6].T, d.qfrc_bias[:6], rcond=None)[0]
    if points and forces.min() < 0:
        raise ValueError(f"Contact would lift: {forces}")
    hold = d.qfrc_bias - J[:, 2].T @ forces
    if points:
        np.testing.assert_allclose(hold[:6], 0, atol=1e-7)
    fixed = locks if points else locks + list(range(6))
    B = np.vstack([J.reshape(-1, m.nv), np.eye(m.nv)[fixed]])
    N = null_space(B, rcond=1e-8)
    np.testing.assert_allclose(B @ N, 0, atol=1e-8)
    mass = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, d, mass)
    M = N.T @ mass @ N
    C = N.T @ np.diag(kd + m.dof_damping) @ N
    q0 = d.qpos.copy()

    def residual(v, h):
        d.qpos[:] = q0
        mj.mj_integratePos(m, d.qpos, v, h)
        mj.mj_forward(m, d)
        return d.qfrc_bias - jacobians(m, d, points)[:, 2].T @ forces

    def stiffness(h):
        derivative = np.column_stack(
            [(residual(v, h) - residual(v, -h)) / (2 * h) for v in N.T]
        )
        return N.T @ (derivative + kp[:, None] * N)

    K = stiffness(1e-5)
    delta = np.max(abs(K - stiffness(5e-6)))
    d.qpos[:] = q0
    mj.mj_forward(m, d)
    np.testing.assert_allclose(K, K.T, atol=1e-7)
    if delta > 1e-6 or np.linalg.eigvalsh(M)[0] <= 0:
        raise ValueError("Stiffness derivative or inertia check failed")
    stats = {
        "n": len(M),
        "force_N": forces.tolist(),
        "max_effort_fraction": max(abs(hold[6:]) / limits[6:]),
        "derivative_error": delta,
        "constraint_error": np.max(abs(B @ N)),
        "qpos": q0.tolist(),
        "hold_Nm": hold[6:].tolist(),
    }
    return M, C, (K + K.T) / 2, N, stats


def poles(M, C, K, N, names):
    n = len(M)
    A = np.block(
        [
            [np.zeros_like(M), np.eye(n)],
            [-np.linalg.solve(M, K), -np.linalg.solve(M, C)],
        ]
    )
    values, modes = eig(A)
    rows = []
    for z, v in zip(values, modes[:n].T):
        if z.imag < -1e-7:
            continue
        terms = [z**2 * M @ v, z * C @ v, K @ v]
        error = np.linalg.norm(sum(terms)) / sum(np.linalg.norm(t) for t in terms)
        if error > 1e-7:
            raise ValueError(f"Eigenpair residual {error}")
        angular = (N @ v)[3:]
        order = np.argsort(-abs(angular))
        angular /= angular[order[0]]
        row = {
            "kind": "growth" if z.real > 0 else "ring" if z.imag > 1e-7 else "decay",
            "sigma_s": z.real,
            "fd_Hz": z.imag / (2 * np.pi),
            "fn_Hz": abs(z) / (2 * np.pi),
            "zeta": -z.real / abs(z),
            "half_or_double_s": np.log(2) / abs(z.real),
            "top": " ".join(names[i + 3] for i in order[:4] if abs(angular[i]) > 0.05),
            "error": error,
        }
        for key, amp in zip(names[3:], angular):
            row[key + "_amp"] = abs(amp)
            row[key + "_deg"] = np.angle(amp, deg=True) if abs(amp) > 1e-6 else 0
        rows.append(row)
    if len(rows) + sum(r["fd_Hz"] > 0 for r in rows) != 2 * n:
        raise ValueError("Missing pole")
    return sorted(rows, key=lambda r: (r["kind"] == "decay", r["fd_Hz"], -r["sigma_s"]))


def analyze(upstream, case):
    bench = case.endswith("bench")
    stubs = ("tail_yaw",) if case == "head" else ()
    pose = case.removeprefix("full_").removesuffix("_bench")
    m, d, names, kp, kd, limits = assemble(upstream, pose == "crawl", stubs, bench)
    if case.endswith("_open"):
        kp[:] = kd[:] = 0
        pose = pose.removesuffix("_open")
    points = support(m, d, pose, names)
    locks = [names.index(key) for key in stubs]
    M, C, K, N, stats = linearize(m, d, points, locks, kp, kd, limits)
    rows = poles(M, C, K, N, names)
    # Check the least eigenvalue by differentiating potential energy directly.
    vals, V = eigh(K, M)
    direction = N @ V[:, 0]
    direction /= max(abs(direction))
    q0 = d.qpos.copy()

    def potential(h):
        d.qpos[:] = q0
        mj.mj_integratePos(m, d.qpos, direction, h)
        mj.mj_forward(m, d)
        gravity = -m.body_mass @ d.xipos @ m.opt.gravity
        contact = sum(
            f * (d.xpos[b, 2] + d.xmat[b].reshape(3, 3)[2] @ p)
            for (b, p), f in zip(points, stats["force_N"])
        )
        return gravity - contact + 0.5 * h * h * (kp @ direction**2)

    h = 2e-4
    curvature = (potential(h) - 2 * potential(0) + potential(-h)) / h**2
    np.testing.assert_allclose(
        curvature, vals[0] / max(abs(N @ V[:, 0])) ** 2, atol=3e-5
    )
    outside = []
    for joint in read_yaml("configs/robot_topology.yaml")["joints"]:
        lo, hi = joint["soft_limit_rad"]
        if not lo <= q0[m.joint(joint["mjcf_name"]).qposadr[0]] <= hi:
            outside.append(joint["name"])
    potential(0)
    stats.update(
        head_payload_kg=m.body("head_yaw_link").mass[0],
        tail_installed=not stubs,
        outside_soft_limits=outside,
        mass_kg=sum(m.body_mass),
        com_m=d.subtree_com[1].tolist(),
        names=names,
        kp=kp.tolist(),
        kd=kd.tolist(),
        damping=m.dof_damping.tolist(),
        armature=m.dof_armature.tolist(),
        min_curvature=curvature,
        undamped_omega_squared=vals.tolist(),
        max_eigen_error=max(r["error"] for r in rows),
    )
    if points and pose != "crawl":
        # Rigid forward tilt about both ankles with both soles held still.
        potential(0)
        feet = [m.body(side + "_ankle_link").id for side in SIDES]
        ankle_z = d.xpos[feet[0], 2]
        lever = d.xipos[:, 2] - ankle_z
        lever[feet] = 0
        gravity_k = -m.opt.gravity[2] * (m.body_mass @ lever)
        ankle_k = sum(kp[names.index(side + "_ankle_pitch")] for side in SIDES)
        stats.update(gravity_k=gravity_k, ankle_k=ankle_k)
        # Project this feasible displacement onto the same constrained coordinates.
        tilt = np.zeros(m.nv)
        tilt[:3] = np.cross([0, 1, 0], d.qpos[:3] - d.xpos[feet[0]])
        tilt[4] = 1
        for b in feet:
            j = m.body_jntadr[b]
            tilt[m.jnt_dofadr[j]] = -d.xaxis[j, 1]
        v = N.T @ tilt
        np.testing.assert_allclose(N @ v, tilt, atol=1e-8)
        np.testing.assert_allclose(v @ K @ v, ankle_k - gravity_k, atol=1e-7)
    if pose in ("fixture", "crawl") and not case.endswith("_open"):
        if any(r["sigma_s"] >= 0 for r in rows):
            raise ValueError("Steady-state sweep requires a stable equilibrium")
        f = np.arange(1501) * 0.01
        w = 2j * np.pi * f[:, None, None]
        traces = {}
        for src, dst in (
            ("left_hip_pitch", "left_hip_pitch"),
            ("left_hip_pitch", "left_knee"),
            ("left_arm_roll", "left_arm_roll"),
            ("head_roll", "head_roll"),
            ("head_pitch", "head_pitch"),
        ):
            i, j = names.index(src), names.index(dst)
            rhs = (kp[i] * N[i])[:, None]
            x = np.linalg.solve(
                M * w**2 + C * w + K, np.broadcast_to(rhs, (len(f), len(M), 1))
            )
            gain = abs((N[j] @ x).ravel())
            peak = np.argmax(gain)
            if src == dst == "head_roll":
                stats["roll_1hz"] = [
                    gain[100],
                    np.angle((N[j] @ x[100]).item(), deg=True),
                ]
            traces[src + " to " + dst] = gain
            stats.setdefault("response", {})[src + " to " + dst] = {
                "dc": gain[0],
                "peak": gain[peak],
                "peak_hz": f[peak],
            }
        return rows, stats, (f, traces)
    return rows, stats, None


CASES = [
    "full",
    "full_bench",
    "full_squat",
    "full_arms",
    "full_fixture",
    "full_crawl",
    "head",
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mjlab", type=Path, default=ROOT.parent / "pikachu_playground/mjlab_pikachu"
    )
    parser.add_argument("--out", type=Path, default=ROOT / "docs/v038_modes")
    args = parser.parse_args()
    records, summary, sweeps = [], {}, {}
    for case in [*CASES, "full_open", "full_fixture_open"]:
        rows, stats, sweep = analyze(args.mjlab, case)
        if sweep:
            sweeps[case] = sweep
        summary[case] = stats
        print(case, stats["n"], round(stats["min_curvature"], 3), "Nm/rad")
        for row in rows:
            records.append(
                {
                    "case": case,
                    "head_kg": stats["head_payload_kg"],
                    "tail": stats["tail_installed"],
                    **row,
                }
            )
            if row["kind"] != "decay":
                print(
                    "  {kind} {sigma_s:.3f} /s {fd_Hz:.3f} Hz z={zeta:.3f} {top}".format(
                        **row
                    )
                )
    args.out.mkdir(exist_ok=True, parents=True)
    with (args.out / "modes.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=records[0])
        writer.writeheader()
        writer.writerows(
            {k: f"{v:.8g}" if isinstance(v, float) else v for k, v in r.items()}
            for r in records
        )
    (args.out / "inputs.json").write_text(
        json.dumps(summary, indent=2, allow_nan=False) + "\n"
    )

    plot(args.out, records, sweeps)


def plot(out, rows, sweeps):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update(
        {
            "font.family": "Noto Sans CJK JP",
            "axes.unicode_minus": False,
            "text.color": "#19324a",
            "axes.labelcolor": "#19324a",
            "xtick.color": "#456075",
            "ytick.color": "#19324a",
            "font.size": 11,
        }
    )
    fig = plt.figure(figsize=(12, 8.6), facecolor="white")
    grid = fig.add_gridspec(
        2,
        2,
        left=0.16,
        right=0.965,
        top=0.84,
        bottom=0.105,
        hspace=0.52,
        wspace=0.35,
        height_ratios=[1.45, 1],
    )
    ax = fig.add_subplot(grid[0, :])
    fig.text(0.043, 0.94, "V038   /   整机小扰动分析", fontsize=20, weight="bold")
    fig.text(
        0.043,
        0.896,
        "上图看自由振动，下图看给定指令下的响应。图中均保留关节 PD，冻结策略输出，采用刚性支撑。",
        color="#456075",
    )
    labels = [
        "带头尾 · 训练",
        "带头尾 · 调试",
        "带头尾 · 屈膝",
        "带头尾 · 展臂",
        "带头尾 · 固定",
        "带头尾 · 四点",
        "带头 · 去尾末端",
    ]
    for i, case in enumerate(CASES):
        series = [r for r in rows if r["case"] == case]
        for r in series:
            if r["kind"] == "ring":
                ax.scatter(
                    r["fd_Hz"],
                    i,
                    c=[r["zeta"]],
                    vmin=0.4,
                    vmax=1,
                    cmap="viridis_r",
                    edgecolors="white",
                    s=120,
                    linewidth=0.7,
                )
            if r["kind"] == "growth":
                ax.text(
                    3.48,
                    i,
                    f"偏差翻倍 {r['half_or_double_s']:.3f} s",
                    color="#b14426",
                    va="center",
                    fontsize=10,
                )
    ax.set(
        yticks=range(len(labels)),
        yticklabels=labels,
        ylim=(len(labels) - 0.4, -0.6),
        xlim=(0, 4.4),
        xticks=np.arange(0, 3.51, 0.5),
        xlabel="衰减振动频率  fd  (Hz)",
    )
    ax.text(
        0.0,
        1.045,
        "每个点为一对振荡极点，纯实极点另列在数据表中",
        transform=ax.transAxes,
        fontsize=11,
    )
    bar = fig.add_axes([0.731, 0.86, 0.18, 0.011])
    fig.colorbar(
        plt.cm.ScalarMappable(norm=plt.Normalize(0.4, 1), cmap="viridis_r"),
        cax=bar,
        orientation="horizontal",
        ticks=[0.4, 0.6, 0.8, 1],
    )
    bar.tick_params(labelsize=9, pad=0, length=2)
    fig.text(0.92, 0.858, "阻尼比", fontsize=10)
    for i, (case, label, src, dst) in enumerate(
        [
            (
                "full_fixture",
                "带头固定躯干   /   左髋指令 → 左膝",
                "left_hip_pitch",
                "left_knee",
            ),
            (
                "full_fixture",
                "带头固定躯干   /   点头指令 → 点头",
                "head_pitch",
                "head_pitch",
            ),
        ]
    ):
        a = fig.add_subplot(grid[1, i])
        freq, traces = sweeps[case]
        g = traces[src + " to " + dst]
        p = g.argmax()
        a.plot(freq, g, color="#007f80", lw=2.4)
        a.fill_between(freq, g, color="#e4f5f4")
        a.scatter(freq[p], g[p], color="#007f80", s=45)
        a.annotate(
            f"{freq[p]:.2f} Hz  ·  {g[p]:.3f}",
            (freq[p], g[p]),
            xytext=(12, 2),
            textcoords="offset points",
            color="#006766",
        )
        a.set(
            xlim=(0, 10),
            ylim=(0, 1.23 * g[p]),
            xlabel="指令频率 (Hz)",
            ylabel="角度幅值比",
        )
        a.set_title(label, loc="left", pad=12, fontsize=13, color="#19324a")
    for a in fig.axes:
        if a != bar:
            a.set_axisbelow(True)
            a.grid(color="#e1e8ea", linewidth=0.7)
            a.spines[:].set_visible(False)
            a.tick_params(length=0, pad=6)
    fig.savefig(out / "modes.png", dpi=155)
    plt.close(fig)


if __name__ == "__main__":
    main()
