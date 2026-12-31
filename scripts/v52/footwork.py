"""Offline floating-base balance and stepping experiments. No deployment backend."""

import argparse
import json
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from single_support import ROOT, Stand

OUT = ROOT / "logs/sim/footwork"
DT = 0.005
HOLD = 1.8
CYCLE = HOLD + 2.1
SPEED = 0.11
SIDES = ("left", "right")


@dataclass(frozen=True)
class Gait:
    period: float
    bend: float
    swing_fraction: float
    lift_rad: float
    hip_fraction: float
    load: float
    sway_sin: float
    sway_cos: float
    roll_kp: float
    roll_kd: float
    pitch_kp: float
    pitch_kd: float


# Flat-ground simulation fits. The alternate cadence also changes lift and feedback.
MARCH = Gait(
    0.20, 1.226, 0.733, 0.35, 0.451, 0.852, -0.060, -0.039, 0.767, 0.007, 1.051, 0.179
)
QUICK = Gait(
    0.15, 1.296, 0.745, 0.34, 0.485, 0.808, -0.050, 0.003, 0.937, 0.022, 1.239, 0.14
)


class Footwork(Stand):
    def __init__(self, gait=MARCH):
        self.gait = gait
        super().__init__()
        self.feet = [self.left, self.right]
        self.bodies = self.m.site_bodyid[self.feet]
        self.leg = np.asarray(self.legs)
        self.roll = [self.idx[side + "_hip_roll"] for side in SIDES]
        self.arms = [self.idx[side + "_arm_roll"] for side in SIDES]

    def stance(self, bend):
        """Plan gravity compensation for each load distribution on scratch data."""
        m = self.m
        live = self.d
        self.d = d = mj.MjData(m)
        mid = self.default.copy()
        mid[self.leg] *= bend
        self.pose(mid, 0.0)
        d.qpos[2] -= 0.001
        mj.mj_forward(m, d)
        loads = []
        for foot in self.feet:
            tau = d.qfrc_bias.copy()
            mj.mj_applyFT(
                m,
                d,
                np.array([0.0, 0.0, -d.qfrc_bias[2]]),
                np.zeros(3),
                np.array([d.subtree_com[self.base, 0], d.site_xpos[foot, 1], 0]),
                m.site_bodyid[foot],
                tau,
            )
            loads.append(tau[self.vel])
        self.d = live
        self.mid = mid
        self.weight = np.mean(loads, axis=0)
        self.transfer = loads[1] - self.weight
        return d

    def recovery(self, k):
        # Intermediate pose that brings the raised foot down before centering.
        sign = 1 - 2 * k
        q = self.mid.copy()
        q[self.roll[k]] = sign * 0.195
        q[self.roll[1 - k]] = -sign * 0.099
        q[self.idx["head_roll"]] = sign * 0.144
        q[self.arms[k]] = -sign * 0.58
        q[self.arms[1 - k]] = sign * 0.63
        q[self.leg[k]] *= 0.948
        q[self.leg[1 - k]] *= 1.095
        q[self.leg[k, [0, 2]]] -= sign * 0.033
        return np.clip(q, self.lo + 0.01, self.hi - 0.01)

    def alternate(self):
        regs = []
        for k in range(2):
            self.design(-18.0 * (1 - 2 * k), k)
            regs.append((self.ref, self.u0, self.feedback))
        self.d = self.stance(1.5)
        for j in range(4):
            k = j % 2
            target = self.transfer_target(self.mid, k)
            back = self.recovery(k)
            for i in range(-round(0.4 / DT) if j == 0 else 0, round(CYCLE / DT)):
                t = i * DT
                u = t - HOLD
                if u <= 0.51:
                    cmd = self.transfer_control(
                        t, self.mid, target, self.weight, regs[k]
                    )
                    w = np.clip(u / 0.32, 0, 1)
                    cmd = w * self.track(back, self.weight) + (1 - w) * cmd
                else:
                    w = min(1, (u - 0.51) / 0.25)
                    cmd = self.track((1 - w) * back + w * self.mid, self.weight)
                self.d.ctrl[:] = cmd
                yield j * CYCLE + t

    def stride(self, j, p, n, step):
        """Alternate swing legs. Ramp body speed on the first and final steps."""
        g = self.gait
        k = j % 2
        sign = 1 - 2 * k
        u = np.clip(0.5 + (p - 0.5) / g.swing_fraction, 0.0, 1.0)
        lift = np.sin(np.pi * u) ** 2
        motion = 0.5 - 0.5 * np.cos(np.pi * u)
        goal = self.mid.copy()
        goal[self.leg[k]] += (
            sign
            * g.lift_rad
            * lift
            * np.array([g.hip_fraction, 1.0, g.hip_fraction - 1.0])
        )
        b = sign * np.sin(np.pi * p)
        c = sign * np.cos(np.pi * p)
        ff = self.weight + self.transfer * g.load * b
        offset = (g.sway_sin * b + g.sway_cos * c) * min(
            1.0, (j + p) * 3, (n - j - p) * 3
        )
        goal[self.roll] += (
            offset + g.roll_kp * self.d.xmat[self.base, 7] + g.roll_kd * self.d.qvel[3]
        )
        body = j + p - 0.5
        if j == 0:
            body = 0.5 * p * p
        if j == n - 1:
            body = j - 0.5 + p - 0.5 * p * p
        for a in range(2):
            foot = j
            if k == a:
                foot = j - (j > 0) + motion * (1 + (0 < j < n - 1))
            # Effective leg reach in metres. Rotate hip and ankle together.
            goal[self.leg[a, [0, 2]]] += (1 - 2 * a) * (step * (foot - body) / 0.18)
        return goal, ff

    def step_command(self, i, speed, n=12):
        ticks = round(self.gait.period / DT)
        goal, ff = self.mid.copy(), self.weight
        if 0 <= i < ticks * n:
            goal, ff = self.stride(
                i // ticks, i % ticks / ticks, n, speed * self.gait.period
            )
        pitch = (
            -self.d.xmat[self.base, 6] * self.gait.pitch_kp
            + self.d.qvel[4] * self.gait.pitch_kd
        )
        goal[self.leg[:, 2]] += [pitch, -pitch]
        return self.track(goal, ff)

    def steps(self, speed, n=12):
        for i in range(-round(0.30 / DT), round((self.gait.period * n + 0.6) / DT)):
            self.d.ctrl[:] = self.step_command(i, speed, n)
            yield i * DT

    def rise(self):
        start, ff = self.mid, self.weight
        self.stance(self.gait.bend)
        for i in range(round(0.8 / DT)):
            w = min(1.0, i * DT / 0.55)
            w = w * w * (3 - 2 * w)
            self.d.ctrl[:] = self.track(
                (1 - w) * start + w * self.mid, (1 - w) * ff + w * self.weight
            )
            yield i * DT

    def stress(self):
        m = self.m
        m.geom_solimp[m.geom("terrain").id, :2] = 0.08
        for side in SIDES:
            for i in range(1, 6):
                pad = m.geom(side + f"_foot{i}_collision")
                pad.quat[0] = np.cos(np.deg2rad(-91) / 2)
                pad.quat[2] = np.sin(np.deg2rad(-91) / 2)
        mj.mj_setConst(m, self.d)


class Trace:
    def __init__(self, robot):
        self.robot = robot
        m = robot.m
        self.plane = m.geom("terrain").id
        self.shoes = [
            np.where((m.geom_bodyid == b) & (m.geom_contype != 0))[0]
            for b in robot.bodies
        ]
        self.obs = mj.MjData(m)
        self.rows = []
        self.poses = []

    def sample(self, t):
        r = self.robot
        m, d = r.m, self.obs
        for key in ("qpos", "qvel", "ctrl", "qacc_warmstart"):
            getattr(d, key)[:] = getattr(r.d, key)
        mj.mj_forward(m, d)
        self.poses.append(d.qpos.copy())
        forces = np.zeros(3)
        wrench = np.empty(6)
        self_contact = 0
        slip = 0.0
        jac = np.empty((3, m.nv))
        for j, c in enumerate(d.contact):
            if self.plane not in c.geom:
                self_contact += 1
                continue
            body = m.geom_bodyid[c.geom].max()
            k = 0 if body == r.bodies[0] else 1 if body == r.bodies[1] else 2
            mj.mj_contactForce(m, d, j, wrench)
            load = abs((c.frame.reshape(3, 3).T @ wrench[:3])[2])
            forces[k] += load
            # Tangential speed at the actual contact point, weighted by vertical load.
            mj.mj_jac(m, d, jac, None, c.pos, body)
            slip += load * np.linalg.norm(jac[:2] @ d.qvel)
        height = [
            1000
            * min(mj.mj_geomDistance(m, d, self.plane, g, 0.5, None) for g in geoms)
            for geoms in self.shoes
        ]
        mat = d.xmat[r.base]
        heading = mat[[0, 3]] / np.linalg.norm(mat[[0, 3]])
        yaw = np.arctan2(heading[1], heading[0])
        tilt = np.degrees(np.arccos(np.clip(mat[8], -1, 1)))
        feet = d.site_xpos[r.feet, :2]
        gap = 100 * abs((feet[0] - feet[1]) @ heading)
        q = d.qpos[r.adr]
        margin = np.degrees(np.minimum(q - r.lo, r.hi - q).min())
        self.rows.append(
            [
                t,
                *d.subtree_com[r.base, :2] * 100,
                yaw,
                tilt,
                gap,
                *forces,
                *height,
                margin,
                np.linalg.norm(d.qvel[3:6]),
                self_contact,
                max(abs(d.actuator_force) / m.actuator_forcerange[:, 1]),
                np.degrees(np.arcsin(-mat[6])),
                *feet.flatten() * 100,
                slip / max(1.0, sum(forces)),
            ]
        )

    def run(self, commands):
        r = self.robot
        for t in commands:
            self.sample(t)
            mj.mj_step(r.m, r.d, nstep=round(DT / r.m.opt.timestep))
            if r.d.qpos[2] < 0.13:
                raise RuntimeError(f"Fell at {t:.3f} s")
        return self

    def summary(self):
        z = np.array(self.rows)
        (
            t,
            _x,
            _y,
            yaw,
            tilt,
            gap,
            left,
            right,
            other,
            _lh,
            _rh,
            margin,
            w,
            collision,
            sat,
            pitch,
            *_,
        ) = z.T
        dt = np.median(np.diff(t))
        direction = np.array([np.cos(yaw[0]), np.sin(yaw[0])])
        delta = z[-1, 1:3] - z[0, 1:3]
        info = {
            "contact_speed_mean_mm_s": np.mean(z[:, -1]) * 1000,
            "advance_cm": delta @ direction,
            "lateral_cm": delta @ np.array([-direction[1], direction[0]]),
            "max_heading_change_deg": max(abs(np.degrees(np.unwrap(yaw) - yaw[0]))),
            "gap_cm": max(gap),
            "tilt_deg": max(tilt),
            "pitch_deg": max(abs(pitch)),
            "omega_rms_rad_s": np.mean(w**2) ** 0.5,
            "no_support_ms": sum((left + right) < 0.01) * dt * 1000,
            "other_force_N": max(other),
            "self_contact_ms": sum(collision > 0) * dt * 1000,
            "min_margin_deg": min(margin),
            "saturated_ms": sum(sat >= 0.999) * dt * 1000,
            "final_tilt_deg": tilt[-1],
            "final_omega_rad_s": w[-1],
        }
        return {k: round(float(v), 4) for k, v in info.items()}

    def supports(self, n, stand=False):
        z = np.array(self.rows)
        dt = np.median(np.diff(z[:, 0]))
        period = CYCLE if stand else self.robot.gait.period
        rows = []
        for i in range(n):
            k = i % 2 if stand else 1 - i % 2
            t = z[:, 0] - i * period
            part = z[(t >= -1e-7) & (t < (HOLD if stand else period) - 1e-7)]
            height = part[:, 10 - k]
            ok = (
                (part[:, 6 + k] > 1)
                & (part[:, 7 - k] < 0.01)
                & (part[:, 8] < 0.01)
                & (height > (10 if stand else 2))
            )
            if stand:
                ok &= part[:, 12] < 0.3
            edges = np.flatnonzero(np.diff(np.r_[False, ok, False]))
            duration = max(np.diff(edges)[::2], default=0) * dt
            rows.append(
                {
                    "support": SIDES[k],
                    "continuous_ms": round(duration * 1000),
                    "peak_clearance_mm": round(float(max(height)), 2),
                }
            )
        return rows

    def save(self, name):
        header = "t_s,x_cm,y_cm,yaw_rad,tilt_deg,gap_cm,left_N,right_N,other_N,left_mm,right_mm,margin_deg,omega_rad_s,self_contacts,saturation,pitch_deg,lx_cm,ly_cm,rx_cm,ry_cm,contact_speed_m_s"
        np.savetxt(
            OUT / (name + ".csv"),
            self.rows,
            delimiter=",",
            header=header,
            comments="",
            fmt="%.7f",
        )


def render_sequence(m, traces):
    from balance_video import render

    def clips():
        for name, title in zip(
            traces,
            [
                "01   左右交替单脚站立",
                "02   回到双脚支撑",
                "03   原地踏步",
                "04   小步前进",
            ],
        ):
            trace = traces[name]
            stride = 16 if name == "balance" else 8
            start = np.array(trace.rows[0])
            forward = np.array([np.cos(start[3]), np.sin(start[3])])
            for i in range(0, len(trace.rows), stride):
                t, x, y, _, tilt, gap, left, right, _, lh, rh, *_ = trace.rows[i]
                advance = (np.array([x, y]) - start[1:3]) @ forward
                pose = trace.poses[i]
                look = [0.10 if name == "walk" else 0, -0.11, 0.30]
                yield (
                    f"{stride / 8:g}×     /     {t - start[0]:.2f} s",
                    [
                        (
                            title,
                            pose,
                            look,
                            1.21,
                            180,
                            -9,
                            f"左脚支撑力   {left:.0f} N      右脚   {right:.0f} N      倾角   {tilt:.1f}°",
                        ),
                        (
                            "侧面   ·   沿起始朝向测量前进距离",
                            pose,
                            look,
                            1.15,
                            90,
                            -9,
                            f"前进   {advance:+.1f} cm      前后脚距   {gap:.1f} cm      抬脚   {max(lh, rh, 0):.0f} mm",
                        ),
                    ],
                )

    render(m, OUT, "sequence", "连续换脚与小步行走    /    MuJoCo 离线仿真", clips())


def sequence(video=False):
    OUT.mkdir(parents=True, exist_ok=True)
    r = Footwork()
    results = {}
    traces = {}
    for name, g in [
        ("balance", r.alternate()),
        ("rise", r.rise()),
        ("march", r.steps(0)),
        ("walk", r.steps(SPEED)),
    ]:
        trace = traces[name] = Trace(r).run(g)
        trace.save(name)
        result = results[name] = trace.summary()
        if name != "rise":
            stand = name == "balance"
            result["support_windows"] = trace.supports(4 if stand else 12, stand)
    # Independent 2.4 s check at the quicker cadence, from double support.
    quick = Footwork(QUICK)
    quick.d = quick.stance(QUICK.bend)
    trial = Trace(quick).run(quick.steps(SPEED, 16))
    trial.save("quick")
    results["quick"] = trial.summary()
    results["quick"]["support_windows"] = trial.supports(16)
    for name, gait, n in [("long", MARCH, 48), ("long_quick", QUICK, 64)]:
        r_long = Footwork(gait)
        r_long.d = r_long.stance(gait.bend)
        trial = Trace(r_long).run(r_long.steps(SPEED, n))
        results[name] = trial.summary()
        results[name]["support_windows"] = trial.supports(n)
    (OUT / "sequence.json").write_text(json.dumps(results, indent=2) + "\n")
    if video:
        render_sequence(r.m, traces)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", action="store_true")
    results = sequence(parser.parse_args().video)
    for name, row in results.items():
        print(name, {k: v for k, v in row.items() if k != "support_windows"})
        stable = name == "balance"
        if (
            row["min_margin_deg"] < 0
            or row["self_contact_ms"]
            or row["other_force_N"] > 0.01
            or row["final_tilt_deg"] > 1
            or row["final_omega_rad_s"] > 0.1
            or any(
                w["continuous_ms"] < (700 if stable else 20)
                for w in row.get("support_windows", [])
            )
            or (not stable and row["no_support_ms"] > 0)
            or (name == "march" and np.hypot(row["advance_cm"], row["lateral_cm"]) > 2)
            or (
                name.startswith("long")
                and (
                    row["gap_cm"] > 4
                    or row["advance_cm"] < 80
                    or abs(row["lateral_cm"]) > 5
                )
            )
            or (
                name in ("walk", "quick")
                and (
                    row["gap_cm"] > 4
                    or row["advance_cm"] < 18
                    or abs(row["lateral_cm"]) > 3
                )
            )
        ):
            raise SystemExit(f"Simulation check failed: {name}")


if __name__ == "__main__":
    main()
