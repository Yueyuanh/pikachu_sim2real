"""Offline MuJoCo experiment: transfer from two feet to the edge of the left foot.

Uses simulator state feedback only. Does not import a deployment or hardware backend.
"""

import argparse
import copy
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from scipy.linalg import solve_discrete_are
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "logs/sim/balance"
MODEL = ROOT / "03-model-bridge/imported/v0385_pace_v5_1/scene.xml"


class Stand:
    def __init__(self):
        m = self.m = mj.MjModel.from_xml_path(str(MODEL))
        self.d = mj.MjData(m)
        topology = yaml.safe_load((ROOT / "configs/robot_topology.yaml").read_text())
        specs = {j["mjcf_name"]: j for j in topology["joints"]}
        names = [m.actuator(i).name for i in range(m.nu)]
        self.idx = {specs[n]["name"]: i for i, n in enumerate(names)}
        self.default = np.array([specs[n]["default_pos_rad"] for n in names])
        self.lo, self.hi = np.array([specs[n]["soft_limit_rad"] for n in names]).T
        self.adr = np.array([m.joint(n).qposadr[0] for n in names])
        self.vel = np.array([m.joint(n).dofadr[0] for n in names])
        self.left, self.right = [
            m.site(side + "_foot").id for side in ("left", "right")
        ]
        self.base = m.body("base_link").id
        self.legs = [
            [
                self.idx[side + "_" + part]
                for part in ("hip_pitch", "knee", "ankle_pitch")
            ]
            for side in ("left", "right")
        ]
        self.gain = m.actuator_gainprm[:, 0]
        self.damping = m.actuator_biasprm[:, 2]
        self.kp = np.full(m.nu, 65.0)
        self.kd = np.full(m.nu, 2.0)
        for i, n in enumerate(names):
            group = specs[n]["group"]
            if group.startswith("leg"):
                self.kp[i], self.kd[i] = 100.0, 3.0
            elif group == "head":
                self.kp[i], self.kd[i] = 30.0, 0.85
            elif group == "servo":
                self.kp[i], self.kd[i] = self.gain[i], -self.damping[i]

    def pose(self, q, roll, side=0):
        """For planning only. Align the supporting sole with the chosen contact angle."""
        support, swing = (
            (self.left, self.right) if side == 0 else (self.right, self.left)
        )
        m, d = self.m, self.d
        d.qpos[self.adr] = q
        d.qpos[:7] = [0, 0, 0.3, 1, 0, 0, 0]
        mj.mj_fwdPosition(m, d)
        r = (
            Rotation.from_euler("x", roll, degrees=True)
            * Rotation.from_matrix(d.site_xmat[support].reshape(3, 3)).inv()
        )
        d.qpos[3:7] = np.roll(r.as_quat(), 1)
        d.qpos[:3] = [0, 0, 0.001] - r.apply(d.site_xpos[support] - d.qpos[:3])
        mj.mj_forward(m, d)
        com = d.subtree_com[self.base].copy()
        tau = d.qfrc_bias.copy()
        mj.mj_applyFT(
            m,
            d,
            np.array([0.0, 0.0, -d.qfrc_bias[2]]),
            np.zeros(3),
            np.array([com[0], com[1], 0]),
            m.site_bodyid[support],
            tau,
        )
        return (
            com,
            tau[self.vel],
            r.as_euler("xyz", degrees=True),
            d.site_xpos[swing].copy(),
        )

    def cost(self, q, roll, side):
        sign = 1 - 2 * side
        c, t, r, b = self.pose(q, roll, side)
        edge = self.d.geom(
            ("left_foot5_collision", "right_foot1_collision")[side]
        ).xpos[1]
        overlap = -min([0] + [v.dist for v in self.d.contact if 0 not in v.geom])
        return np.r_[
            (c[1] - edge) * 600,
            c[0] * 300,
            (b[2] - 0.115) * 10,
            (b[1] + sign * 0.18) * 12,
            (b[0] - 0.08) * 11,
            r[1] / 6,
            (r[0] + sign * 24) / 10,
            q - self.default,
            np.maximum(0, abs(t) - 8),
            overlap * 500,
        ]

    def design(self, roll=-18.0, side=0):
        """Linearize a smooth surrogate on a copy. Rollout keeps all original contacts."""
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        q = least_squares(
            self.cost,
            self.default,
            bounds=(self.lo + 0.045, self.hi - 0.045),
            args=(roll, side),
            max_nfev=50,
        ).x
        _, tau, _, _ = self.pose(q, roll, side)
        d.qpos[2] -= min(v.dist for v in d.contact if 0 in v.geom) + 0.0005
        d.ctrl[:] = q + tau / self.gain
        self.ref, self.u0 = d.qpos.copy(), d.ctrl.copy()
        linear = copy.copy(m)
        linear.dof_frictionloss[:] = 0
        geom = linear.geom(("left", "right")[side] + "_ankle_link_collision")
        geom.contype[0] = geom.conaffinity[0] = 0
        nv, nu = m.nv, m.nu
        A = np.zeros((2 * nv, 2 * nv))
        B = np.zeros((2 * nv, nu))
        mj.mj_forward(linear, d)
        mj.mjd_transitionFD(linear, d, 1e-6, True, A, B, None, None)
        U = np.diag(0.05 * self.gain**2)
        W = np.diag(
            np.r_[[0.1, 0.1, 0.1, 150, 150, 1], np.full(nu, 30.0), np.full(nv, 0.15)]
        )
        P = solve_discrete_are(A, B, W, U)
        self.feedback = np.linalg.solve(U + B.T @ P @ B, B.T @ P @ A)

    def track(self, goal, ff):
        pos, vel = self.d.qpos[self.adr], self.d.qvel[self.vel]
        return (
            pos
            + (ff + self.kp * (goal - pos) - (self.damping + self.kd) * vel) / self.gain
        )

    def transfer_target(
        self, initial, side, lr=1.269, rr=-6.707, ext=0.193, squat=1.181
    ):
        sign = 1 - 2 * side
        stance, swing = ("left", "right") if side == 0 else ("right", "left")
        target = initial.copy()
        target[self.legs[side]] *= squat
        target[self.legs[1 - side]] *= ext
        for name, angle in zip(
            (
                stance + "_hip_roll",
                swing + "_hip_roll",
                stance + "_arm_roll",
                swing + "_arm_roll",
                "head_pitch",
                "head_roll",
            ),
            (lr, rr, -10.0, 70.0, 0.0, -7.0),
        ):
            target[self.idx[name]] = np.radians(angle * sign)
        return target

    def transfer_control(
        self, t, initial, target, ff, regulator, switch=0.27, period=0.197
    ):
        m, d = self.m, self.d
        ref, u0, feedback = regulator
        width = 0.12
        diff = np.empty(m.nv)
        if t < switch - width * 0.5:
            w = np.clip(t / period, 0.0, 1.0)
            cmd = self.track(initial + w * (target - initial), ff)
        else:
            mj.mj_differentiatePos(m, diff, 1.0, ref, d.qpos)
            cmd = u0 - feedback @ np.r_[diff, d.qvel]
            # Cross-fade over six policy periods, then brake joints near their limits.
            if t < switch + width * 0.5:
                mix = (t - switch + width * 0.5) / width
                cmd = mix * cmd + (1 - mix) * self.track(target, ff)
            future = d.qpos[self.adr] + 0.045 * d.qvel[self.vel]
            correction = (
                np.clip(future, self.lo + 0.02, self.hi - 0.02) - future
            ) * 220
            cmd += correction / self.gain
        return cmd

    def simulate(
        self,
        seconds=8.0,
        switch=0.27,
        period=0.197,
        bend=1.5,
        lr=1.269,
        rr=-6.707,
        ext=0.193,
        squat=1.181,
    ):
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        initial = self.default.copy()
        initial[self.legs] *= bend
        self.pose(initial, 0.0)
        d.qpos[2] -= 0.001
        mj.mj_forward(m, d)
        tau = d.qfrc_bias.copy()
        for foot in (self.left, self.right):
            mj.mj_applyFT(
                m,
                d,
                np.array([0.0, 0.0, -d.qfrc_bias[2] / 2]),
                np.zeros(3),
                np.array([d.subtree_com[self.base, 0], d.site_xpos[foot, 1], 0]),
                m.site_bodyid[foot],
                tau,
            )
        ff = tau[self.vel]
        target = self.transfer_target(initial, 0, lr, rr, ext, squat)
        regulator = self.ref, self.u0, self.feedback
        dt = m.opt.timestep
        # From this point on only joint actuators drive the floating robot.
        for k in range(-round(0.4 / dt), round(seconds / dt)):
            t = k * dt
            d.ctrl[:] = self.transfer_control(
                t, initial, target, ff, regulator, switch, period
            )
            yield t
            mj.mj_step(m, d)
            if d.qpos[2] < 0.13:
                break

    def run(self, seconds=8.0, switch=0.27):
        m, d = self.m, self.d
        frames = []
        margins = []
        samples = []
        foot_bodies = m.site_bodyid[[self.left, self.right]]
        force = np.empty(6)
        obs = mj.MjData(m)
        for t in self.simulate(seconds=seconds, switch=switch):
            q = d.qpos[self.adr]
            margins.append(np.minimum(self.hi - q, q - self.lo))
            frames.append(d.qpos.copy())
            # Recompute the contact forces at the logged state, without altering the rollout.
            obs.qpos[:] = d.qpos
            obs.qvel[:] = d.qvel
            obs.ctrl[:] = d.ctrl
            obs.qacc_warmstart[:] = d.qacc_warmstart
            mj.mj_forward(m, obs)
            grf = np.zeros(3)
            self_contacts = 0
            for j, c in enumerate(obs.contact):
                if 0 not in m.geom_bodyid[c.geom]:
                    self_contacts += 1
                    continue
                body = m.geom_bodyid[c.geom].max()
                group = (
                    0 if body == foot_bodies[0] else 1 if body == foot_bodies[1] else 2
                )
                mj.mj_contactForce(m, obs, j, force)
                grf[group] += abs((c.frame.reshape(3, 3).T @ force[:3])[2])
            # Lowest point of any right shoe collision shape, including the mesh.
            heights = []
            for g in range(
                m.body_geomadr[foot_bodies[1]],
                m.body_geomadr[foot_bodies[1]] + m.body_geomnum[foot_bodies[1]],
            ):
                if m.geom_contype[g] == 0:
                    continue
                z = obs.geom_xpos[g, 2]
                row = obs.geom_xmat[g, 6:]
                if m.geom_type[g] == mj.mjtGeom.mjGEOM_CAPSULE:
                    heights.append(
                        z - m.geom_size[g, 0] - m.geom_size[g, 1] * abs(row[2])
                    )
                elif m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
                    mesh = m.geom_dataid[g]
                    first = m.mesh_vertadr[mesh]
                    heights.append(
                        z
                        + np.min(
                            m.mesh_vert[first : first + m.mesh_vertnum[mesh]] @ row
                        )
                    )
            roll = np.degrees(
                np.arctan2(obs.xmat[self.base, 7], obs.xmat[self.base, 8])
            )
            saturation = np.max(abs(obs.actuator_force) / m.actuator_forcerange[:, 1])
            samples.append(
                [
                    t,
                    *grf,
                    min(heights) * 1000,
                    roll,
                    saturation,
                    self_contacts,
                    np.linalg.norm(obs.qvel[3:6]),
                ]
            )
        trace = np.array(samples)
        low = np.min(margins, axis=0)
        t, l, r, other, h, roll, sat, touch, w = trace.T
        hold = t >= 2
        success = (l > 0) & (r < 0.01) & (other < 0.01) & (h >= 10)
        dt = m.opt.timestep
        duration = round((len(t) - 1 - np.flatnonzero(~success)[-1]) * dt, 3)
        report = {
            "hold_seconds": duration,
            "completed": bool(t[-1] >= seconds - dt - 1e-6),
            "min_limit_margin_deg": float(np.degrees(low.min())),
            "closest_joint": m.actuator(low.argmin()).name,
            "clipped_ms": round(1000 * dt * int((sat >= 0.999).sum())),
            "self_contact_frames": int((touch > 0).sum()),
        }
        if hold.any():
            report.update(
                min_clearance_mm=min(h[hold]),
                mean_left_N=l[hold].mean(),
                max_right_N=max(r[hold]),
                max_other_N=max(other[hold]),
                mean_roll_deg=roll[hold].mean(),
                peak_gyro_rad_s=max(w[hold]),
                peak_torque_fraction=max(sat[hold]),
            )
        report["passed"] = bool(
            report["completed"]
            and hold.any()
            and success[hold].all()
            and low.min() >= 0
            and not touch.any()
            and max(w[hold]) < 0.3
        )
        return report, np.array(frames), trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    robot = Stand()
    robot.design()
    report, frames, trace = robot.run()
    timing = {}
    for ms in [260, 265, 275, 280]:
        timing[ms] = robot.run(switch=ms * 0.001)[0]
    result = {"nominal": report, "switch_ms": timing}
    print(json.dumps(result, indent=2))
    (OUT / "support.json").write_text(json.dumps(result, indent=2))
    np.savetxt(
        OUT / "support.csv",
        trace,
        delimiter=",",
        fmt="%.6f",
        header="t,left_N,right_N,other_N,clearance_mm,roll_deg,torque_fraction,self_contacts,gyro_rad_s",
        comments="",
    )
    if args.video:
        from balance_video import render_support

        render_support(robot.m, frames, trace, OUT)
    if not report["passed"] or not all(item["passed"] for item in timing.values()):
        raise SystemExit("Support criteria failed")


if __name__ == "__main__":
    main()
