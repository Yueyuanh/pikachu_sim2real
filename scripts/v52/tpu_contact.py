"""Offline identification of an effective foot-ground contact. No scene edits."""

import argparse
import csv
import json
from multiprocessing import get_context

import mujoco as mj
import numpy as np
from scipy.stats import qmc
from start_diagnosis import ROOT, STARTS, Study, summary

OUT = ROOT / "logs/sim/tpu"
FIELDS = ("time_s", "damping", "d0", "dw", "width_m", "midpoint", "power")
DEFAULT = (0.02, 1.0, 0.9, 0.95, 0.001, 0.5, 2.0)


def candidates():
    yield DEFAULT
    for tau in (0.01, 0.015, 0.025, 0.03, 0.04, 0.05):
        yield (tau, *DEFAULT[1:])
    for d in (0.08, 0.2, 0.4, 0.6, 0.75, 0.85, 0.95, 0.99):
        yield (0.02, 1.0, d, d, 0.001, 0.5, 2.0)
    for a, b, c, d, e, f, g in qmc.Sobol(7, seed=95).random_base2(9):
        d0 = 0.08 + 0.87 * c
        yield tuple(
            np.round(
                [
                    0.01 * 5**a,
                    0.45 * 4**b,
                    d0,
                    d0 + (0.995 - d0) * d,
                    0.0003 * 20**e,
                    0.2 + 0.6 * f,
                    1 + 3 * g,
                ],
                6,
            )
        )


class Replay:
    def __init__(self):
        self.s = Study()
        self.real = {start: self.s.real(start) for start in STARTS}
        self.targets = {t: summary(z, z) for t, z in self.real.items()}
        assert self.s.m.npair == 0
        assert (
            self.s.m.geom_priority[self.s.plane] > self.s.m.geom_priority[self.s.pads]
        ).all()
        assert np.allclose([*self.s.ref, *self.s.imp], DEFAULT)

    def set_contact(self, ref, imp):
        return ref, imp

    def evaluate(self, p, start, dt, poses=None, trace=None):
        real, target = self.real[start], self.targets[start]
        ref, imp = p[:2], p[2:]
        checked = False

        def observe(d, cmd):
            nonlocal checked
            if not checked:
                for contact in d.contact:
                    if self.s.plane in contact.geom:
                        assert np.allclose(contact.solref, ref)
                        assert np.allclose(contact.solimp, imp)
                        checked = True
                        break

        rows, reason, depth = self.s.sim(
            start,
            dt=dt,
            contact=self.set_contact(ref, imp),
            observe=observe,
            save=poses,
        )
        if not checked:
            raise RuntimeError("Missing ground contacts")
        if trace is not None:
            trace.extend(rows)
        v = summary(rows, real)
        # Pose and timing matter even when a large peak can be reproduced.
        grid = rows[1:-1, 0]

        def err(j):
            return float(
                np.mean(abs(rows[1:-1, j] - np.interp(grid, real[:, 0], real[:, j])))
            )

        v.update(
            depth_mm=round(float(depth), 3),
            guard=reason,
            com_mae_cm=round(err(1), 3),
            gap_mae_cm=round(err(2), 3),
            tilt_mae_deg=round(err(4), 3),
        )
        loss = (
            abs(v["gap_cm"] - target["gap_cm"]) / 4
            + abs(v["tilt_deg"] - target["tilt_deg"]) / 3
            + abs(v["gap_peak_s"] - target["gap_peak_s"]) / 0.2
            + abs((v["lift_s"] or 1.4) - target["lift_s"]) / 0.12
            + abs(
                (v["pitch_rate_at_lift_deg_s"] or 0)
                - target["pitch_rate_at_lift_deg_s"]
            )
            / 25
            + v["early_com_mae_cm"] / 0.5
            + v["com_mae_cm"]
            + v["gap_mae_cm"] / 3
            + v["tilt_mae_deg"] / 2
        )
        v["score"] = round(loss, 4)
        return v


def initialize():
    global replay
    replay = Replay()


def screen(job):
    p, dt = job
    return {**dict(zip(FIELDS, p)), **replay.evaluate(p, STARTS[0], dt)}


def boundary():
    # Shorter time constants for hard contacts, evaluated only at 2.5 ms or finer.
    for tau in (0.005, 0.006, 0.008):
        for ratio in (0.6, 1.0, 1.5):
            for d0, dw in ((0.5, 0.95), (0.9, 0.95), (0.95, 0.99), (0.99, 0.999)):
                yield (tau, ratio, d0, dw, 0.001, 0.5, 2.0)
    # Extreme stress cases deliberately extend beyond the material hypothesis.
    for tau in (0.01, 0.02, 0.04, 0.06, 0.08):
        for ratio in (0.5, 1.0, 1.5):
            for d0, dw in (
                (0.01, 0.01),
                (0.03, 0.03),
                (0.05, 0.1),
                (0.08, 0.5),
                (0.3, 0.6),
                (0.5, 0.95),
            ):
                yield (tau, ratio, d0, dw, 0.003, 0.5, 2.0)


def low_impedance():
    for tau in (0.014, 0.016, 0.018, 0.020, 0.022, 0.024, 0.026, 0.028, 0.03, 0.032):
        for ratio in (0.8, 1.0, 1.2, 1.5):
            for d in (0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.07, 0.08, 0.1):
                yield (tau, ratio, d, d, 0.003, 0.5, 2.0)


def scan(workers, dt, path, samples=candidates):
    OUT.mkdir(exist_ok=True, parents=True)
    with (
        get_context("spawn").Pool(workers, initializer=initialize) as pool,
        (OUT / path).open("w") as f,
    ):
        for j, row in enumerate(
            pool.imap(screen, [(p, dt) for p in samples()], chunksize=4)
        ):
            if j == 0:
                writer = csv.DictWriter(f, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            if j % 20 == 0:
                f.flush()


# Selected by the first start only. The remaining starts are validation cases.
TRIGGER = (0.024, 1.5, 0.03, 0.03, 0.003, 0.5, 2.0)
FIT = (0.032002, 0.564373, 0.937628, 0.977729, 0.000412, 0.233644, 2.445898)
EXTREME = (0.02, 1.5, 0.01, 0.01, 0.003, 0.5, 2.0)
CASES = {"original": DEFAULT, "trigger": TRIGGER, "fit": FIT, "extreme": EXTREME}


def video(r):
    from balance_video import render

    poses = [[], []]
    curves = [[], []]
    for j, p in enumerate((DEFAULT, TRIGGER)):
        r.evaluate(p, STARTS[0], 0.005, poses[j], curves[j])

    def clips():
        for i in range(len(poses[0])):
            pair = []
            for j, name in enumerate(("原接触参数", "低阻抗实验   ·   未做材料标定")):
                pose = poses[j][i]
                t, x, gap, _, tilt, *_ = curves[j][i]
                a, b, c, d = poses[j][0][3:7]
                yaw = np.arctan2(2 * (a * d + b * c), 1 - 2 * (c * c + d * d))
                look = [
                    *(poses[j][0][:2] + 0.09 * np.array([np.cos(yaw), np.sin(yaw)])),
                    0.29,
                ]
                pair.append(
                    (
                        name,
                        pose,
                        look,
                        1.16,
                        90 + np.degrees(yaw),
                        -9,
                        f"重心领先   {x:+.1f} cm     脚距   {gap:.1f} cm     倾角   {tilt:.1f}°",
                    )
                )
            for _ in range(2):
                yield f"5 ms     /     0.25×     /     {t:.2f} s", pair

    render(r.s.m, OUT, "contact", "V5.1 同一起姿与指令    /    仅改变接触参数", clips())


def validate(r):
    records = {"real": r.targets, "parameters": CASES, "runs": {}, "ablation": {}}
    for dt in (0.005, 0.0025, 0.001, 0.0005):
        runs = records["runs"][f"{1000 * dt:g}ms"] = {}
        for name, p in CASES.items():
            trials = runs[name] = {}
            for t in STARTS:
                trace = []
                trials[t] = r.evaluate(p, t, dt, trace=trace)
                if t == STARTS[0] and name in ("original", "trigger"):
                    np.savetxt(
                        OUT / f"{name}_{dt * 1000:g}ms.csv",
                        trace,
                        delimiter=",",
                        fmt="%.6f",
                        header="time_s,com_cm,gap_cm,delta_z_mm,tilt_deg,pitch_rate_deg_s,left_pitch_deg,right_pitch_deg,body_pitch_deg",
                        comments="",
                    )
            print(dt, name, [v["gap_cm"] for v in trials.values()], flush=True)
        records["ablation"][f"{1000 * dt:g}ms"] = {
            "solref_only": contact_stats(r, TRIGGER[:2] + DEFAULT[2:], dt),
            "solimp_only": contact_stats(r, DEFAULT[:2] + TRIGGER[2:], dt),
        }
        for name in ("original", "trigger"):
            details = contact_stats(r, CASES[name], dt)
            assert runs[name][STARTS[0]]["gap_cm"] == details["gap_cm"]
            runs[name][STARTS[0]] = details
    (OUT / "results.json").write_text(
        json.dumps(records, indent=2, ensure_ascii=False) + "\n"
    )
    return records


def rescreen():
    # Check every coarse-run match with the same parameters at finer resolution.
    for path in ("coarse.csv", "low.csv"):
        with (OUT / path).open() as f:
            for v in csv.DictReader(f):
                if (
                    not v["guard"]
                    and float(v["gap_cm"]) >= 15
                    and 0.63 <= float(v["lift_s"] or 0) <= 0.83
                ):
                    yield tuple(float(v[k]) for k in FIELDS)


def contact_stats(r, p, dt, start=STARTS[0]):
    """Count substeps with no contact, including events between policy observations."""
    samples = {}

    def sample(m, d):
        if d is r.s.env.data and 0 <= d.time < 1.4 - 1e-8:
            depth = [-1000 * c.dist for c in d.contact if r.s.plane in c.geom]
            samples[round(d.time / dt)] = (len(depth), max(depth, default=0.0))

    previous = mj.get_mjcb_control()
    if previous is not None:
        raise RuntimeError("Run this offline study in a clean process")
    try:
        mj.set_mjcb_control(sample)
        result = r.evaluate(p, start, dt)
    finally:
        mj.set_mjcb_control(previous)
    assert len(samples) == round(1.4 / dt)
    counts, depths = np.array([samples[i] for i in range(len(samples))]).T
    result["no_ground_contact_ms"] = float(sum(counts == 0) * dt * 1000)
    result["no_ground_contact_first_700ms"] = float(
        sum(counts[: round(0.7 / dt)] == 0) * dt * 1000
    )
    result["max_depth_all_steps_mm"] = round(float(max(depths)), 3)
    return result


def plot(r):
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

    font = FontProperties(
        fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", size=12
    )
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.4), sharex=True)
    fig.subplots_adjust(left=0.105, right=0.96, top=0.86, bottom=0.09, hspace=0.34)
    fig.text(
        0.045,
        0.945,
        "V5.1   |   轻推起步时的重心、脚距与机身倾角",
        fontproperties=font,
        fontsize=17,
        color="#122b40",
    )
    for name, label, color, style in [
        ("real", "实机录包", "#20344d", "-"),
        ("original_5ms", "原参数  5 ms", "#8594a8", "--"),
        ("trigger_5ms", "低阻抗  5 ms", "#d05a28", "-"),
        ("trigger_1ms", "低阻抗  1 ms", "#007e82", "-"),
    ]:
        z = (
            r.real[STARTS[0]]
            if name == "real"
            else np.loadtxt(OUT / (name + ".csv"), skiprows=1, delimiter=",")
        )
        for ax, j in zip(axes, [1, 2, 4]):
            ax.plot(z[:, 0], z[:, j], style, color=color, lw=2, label=label)
    for ax, title in zip(
        axes, ["重心相对双脚中点向前距离 (cm)", "两脚前后间距 (cm)", "机身倾角 (°)"]
    ):
        ax.set_title(title, fontproperties=font, loc="left", color="#20344d")
        ax.set_xlim(0, 1.4)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, colors="#516278", pad=6)
        ax.grid(color="#e4ebef")
    axes[-1].set_xlabel("指令开始后的时间 (s)", fontproperties=font, color="#20344d")
    fig.legend(
        *axes[0].get_legend_handles_labels(),
        loc="upper left",
        bbox_to_anchor=(0.045, 0.94),
        frameon=False,
        ncol=4,
        prop=font,
    )
    fig.savefig(OUT / "contact-curves.png", dpi=135)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scan", action="store_true")
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    if args.scan:
        scan(5, 0.0025, "screen.csv")
        scan(5, 0.005, "coarse.csv")
        scan(5, 0.0025, "boundary.csv", boundary)
        scan(5, 0.005, "low.csv", low_impedance)
        scan(4, 0.001, "recheck.csv", rescreen)
    r = Replay()
    validate(r)
    if args.video:
        plot(r)
        video(r)


if __name__ == "__main__":
    main()
