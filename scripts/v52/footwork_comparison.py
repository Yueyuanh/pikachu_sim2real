"""Pair the small-step controller with the original V5.1 replay at 50 Hz."""

import argparse
import json

import mujoco as mj
import numpy as np
from footwork import DT, MARCH, OUT, QUICK, Footwork, Trace
from start_diagnosis import Study


def metrics(r, states):
    m, d = r.m, mj.MjData(r.m)
    rows = []
    for q, v in states:
        d.qpos[:] = q
        mj.mj_fwdPosition(m, d)
        rot = d.xmat[r.base]
        heading = rot[[0, 3]] / np.linalg.norm(rot[[0, 3]])
        left, right = d.site_xpos[r.feet, :2]
        com = d.subtree_com[r.base, :2]
        rows.append(
            [
                *com * 100,
                np.arctan2(heading[1], heading[0]),
                100 * abs((left - right) @ heading),
                np.degrees(np.arccos(np.clip(rot[8], -1, 1))),
                np.degrees(np.arcsin(-rot[6])),
                100 * (com - (left + right) / 2) @ heading,
                np.linalg.norm(v[3:6]),
                np.degrees(np.arctan2(rot[7], rot[8])),
            ]
        )
    z = np.array(rows)
    _x, _y, yaw, gap, tilt, pitch, over, omega, roll = z.T
    delta = z[-1, :2] - z[0, :2]
    direction = np.array([np.cos(yaw[0]), np.sin(yaw[0])])
    values = {
        "roll_deg": max(abs(roll)),
        "gap_cm": max(gap),
        "tilt_deg": max(tilt),
        "pitch_deg": max(abs(pitch)),
        "max_com_ahead_cm": max(over),
        "advance_cm": delta @ direction,
        "lateral_cm": delta @ np.array([-direction[1], direction[0]]),
        "heading_deg": max(abs(np.degrees(np.unwrap(yaw) - yaw[0]))),
        "omega_rms_rad_s": np.mean(omega**2) ** 0.5,
    }
    return {k: round(float(v), 4) for k, v in values.items()}


def compare(study, start, soft, sub, video=False):
    r = Footwork()
    dt = r.m.opt.timestep = DT / sub
    if soft:
        r.stress()
    original = []
    commands = []

    def snapshot(d, cmd):
        original.append((d.qpos.copy(), d.qvel.copy()))
        commands.append(cmd.copy())

    _, reason, _ = study.sim(
        start,
        imp=0.08 if soft else None,
        angle=-1 if soft else 0,
        dt=dt,
        observe=snapshot,
    )
    if reason:
        raise RuntimeError(reason)
    # Start immediately from the same recorded body and joints. No settling interval.
    if np.any(np.array(commands)[:, 1:] != 0):
        raise ValueError("This comparison requires a straight command")
    result = {"v51": metrics(r, original)}
    # Keep the failed direct switch as a control. In the blended transition
    # the arm yaw actuators retain their native simulated velocity damping.
    arms = [r.idx[side + "_arm_yaw"] for side in ("left", "right")]
    for name, gait, blend in [
        ("direct", QUICK, 0),
        ("small", MARCH, 20),
        ("quick", QUICK, 20),
    ]:
        if blend:
            r.kd[arms] = -r.damping[arms]
        r.gait = gait
        d = r.d = r.stance(gait.bend)
        d.qpos[:], d.qvel[:] = original[0]
        mj.mj_forward(r.m, d)
        small = []
        diagnostics = Trace(r)
        for j, cmd in enumerate(commands):
            small.append((d.qpos.copy(), d.qvel.copy()))
            if j == len(commands) - 1:
                break
            for k in range(4):
                tick = 4 * j + k
                target = r.step_command(tick - blend, float(cmd[0]))
                if tick < blend:
                    w = tick / blend
                    target = w * target + (1 - w) * r.track(
                        original[0][0][r.adr], r.weight
                    )
                d.ctrl[:] = target
                diagnostics.sample((4 * j + k) * DT)
                mj.mj_step(r.m, d, nstep=sub)
        result[name] = metrics(r, small)
        result[name]["diagnostics_200Hz"] = diagnostics.summary()
    if video:
        render_pair(r, original, small)
    return result


def render_pair(r, original, quick):
    from balance_video import render

    m, d = r.m, mj.MjData(r.m)

    def clips():
        for i, states in enumerate(zip(original, quick)):
            pair = []
            for name, (pose, _) in zip(
                ["V5.1   ·   原策略", "小步控制   ·   每步 0.15 秒"], states
            ):
                d.qpos[:] = pose
                mj.mj_fwdPosition(m, d)
                mat = d.xmat[r.base]
                axis = mat[[0, 3]] / np.linalg.norm(mat[[0, 3]])
                if i == 0:
                    yaw = np.degrees(np.arctan2(axis[1], axis[0]))
                    look = [*(pose[:2] + axis * 0.065), 0.295]
                feet = d.site_xpos[r.feet, :2]
                gap = 100 * abs((feet[0] - feet[1]) @ axis)
                ahead = 100 * (d.subtree_com[r.base, :2] - np.mean(feet, axis=0)) @ axis
                tilt = np.degrees(np.arccos(np.clip(mat[8], -1, 1)))
                pair.append(
                    (
                        name,
                        pose,
                        look,
                        1.12,
                        90 + yaw,
                        -9,
                        f"重心领先   {ahead:+.1f} cm      脚距   {gap:.1f} cm      倾角   {tilt:.1f}°",
                    )
                )
            yield f"0.5×    /    {i * 0.02:.2f} s", pair

    render(m, OUT, "replay", "同一起姿与前进指令    /    原场景起步对照", clips())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True, parents=True)
    study = Study()
    results = {}
    for soft in [False, True]:
        for sub in [1, 2, 5]:
            key = f"{'stress' if soft else 'nominal'}_{DT * 1000 / sub:g}ms"
            results[key] = compare(
                study, 102.05, soft, sub, args.video and not soft and sub == 1
            )
            print(key, results[key])
    (OUT / "comparison.json").write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    main()
