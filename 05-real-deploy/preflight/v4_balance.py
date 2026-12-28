"""Offline V3/R08 comparison. No hardware transport, sockets or runtime threads."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from dataclasses import replace
from functools import lru_cache
from itertools import product
from multiprocessing import get_context
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "05-real-deploy"))
sys.path.insert(1, str(ROOT / "04-sim2sim-onnx"))
from policy_core.bundle import BUNDLE_DIRS
from runtime.config import load_deploy_config
from runtime.control_loop import DeployRuntime
from runtime.hardware_io import _pack_snapshot_from_dict

from digital_twin.core.deploy_sim_rig import DeploySimRig

OUT = ROOT / "04-sim2sim-onnx/reports/v4_balance"
ANKLES = ("left_ankle_pitch", "right_ankle_pitch")


def write_csv(path, rows):
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


@lru_cache
def runtime(version):
    cfg = load_deploy_config(bundle_dir=BUNDLE_DIRS[version])
    return DeployRuntime(
        cfg,
        target="sim",
        enable_gamepad=False,
        install_process_hooks=False,
        servo_mode="full",
        deploy_mode="biped-only",
    )


def start(rt, q, last_target, kp, kd, now, blend):
    rt.safety_policy.restart()
    rt._policy_step_index = 0
    f = rt.fsm
    f.request_stand_up(q, last_target, now=now - 5.0)
    f._last_stand_q_des = last_target.copy()
    f._last_stand_kp, f._last_stand_kd = kp.copy(), kd.copy()
    f.request_rl_policy(q, blend_in_s=blend, now=now)


def policy(rt, q, dq, tau, quat, gyro, acc, cmd, t):
    rt._latest_snapshot = NS(
        q_policy=q,
        dq_policy=dq,
        tau_policy=tau,
        imu=NS(quat_wxyz=quat, gyro_rad_s=gyro, acc_m_s2=acc),
        base_pos_w=None,
        sim_time_s=t,
    )
    rt._active_cmd_vel[:] = cmd
    return rt.step_policy_once()


def commands(rt, q, output, t):
    target, kp, kd = output
    return rt.fsm.compute_commands(
        q, target, policy_kp_scale=kp, policy_kd_scale=kd, servo_mode="full", now=t
    )[:2]


@lru_cache
def rig(version):
    return DeploySimRig(bundle_dir=BUNDLE_DIRS[version])


def tilt(q):
    return np.degrees(np.arccos(np.clip(1 - 2 * (q[1] ** 2 + q[2] ** 2), -1, 1)))


def simulate(version, sk, sd, rk, rd, case, movie="", blend=0.04):
    rt, sim = runtime(version), rig(version)
    cfg, f = rt.cfg, rt.fsm
    a = [j.policy_idx for j in cfg.dm_joints if j.name in ANKLES]
    # The FSM reads nominal RL gains from cfg.joints. Only this process-local
    # simulation copy is varied, never the installed metadata or the real rig.
    f.cfg = replace(
        cfg, joints=tuple(replace(j, kp_nom=rk, kd_nom=rd) if j.name in ANKLES else j for j in cfg.joints)
    )
    sim.reset("biped")
    sim.enable_motors()
    sim.set_servo_mode("full")
    sim.set_servo_torque(None, True)
    m, d = sim.model, sim.data
    dt = sim.sim_dt
    assert np.isclose(dt, 0.005) and sim.decimation == 4
    q0 = cfg.default_biped_policy.copy()
    f.request_stand_up(q0, q0, duration_s=0.2, now=0.0)
    stand, servo = f.compute_commands(q0, q0, now=5.0, servo_mode="full")[:2]
    pk, pd = f._last_stand_kp.copy(), f._last_stand_kd.copy()
    pk[a], pd[a] = sk, sd
    for name in ANKLES:
        stand[name] = (sk, sd, *stand[name][2:])
    direction = [0, 1, -1, 1, -1, 1, -1][case]
    if case:
        # Small, opposite static ankle reference biases and matched ground.
        bias = direction * np.deg2rad(0.35 if case < 3 else 0.6)
        for name, sign in zip(ANKLES, (1, -1)):
            x = stand[name]
            stand[name] = (*x[:2], x[2] + bias * sign, *x[3:])
    last = q0.copy()
    for j in cfg.dm_joints:
        last[j.policy_idx] = stand[j.name][2]
    foot_ids = [m.body(side + "_ankle_link").id for side in ("left", "right")]
    push = movie == "push"
    total = 2000 if push else 1440
    logs = []
    poses = []
    fail = ""
    for i in range(total):
        t = i * dt
        q = d.qpos[sim.qpos_adr]
        speed = 0.15 if 580 <= i < 1180 and not push else 0.0
        if i == 320:
            start(rt, q, last, pk, pd, t, blend)
        if i >= 320:
            if i % 4 == 0:
                out = policy(
                    rt,
                    q,
                    d.qvel[sim.dof_adr],
                    d.actuator_force[sim.act_ids],
                    sim._read_sensor("imu_quat"),
                    sim._read_sensor("imu_ang_vel"),
                    sim._read_sensor("imu_acc"),
                    [speed, 0, 0],
                    t,
                )
                if out[1] <= 0 or rt.safety_policy.monitor.latched:
                    fail = "policy_guard"
                    break
            dm, servo = commands(rt, q, out, t)
        else:
            dm = stand
        # A short force at the base COM, world frame, never a discontinuity in qpos.
        force = np.zeros(3)
        if case and not movie:
            if 160 <= i < 170:
                force[0] = direction * (6 if case < 3 else 10)
            if 448 <= i < 458:
                force[int(case > 4)] = direction * (24 if case < 3 else 36)
        if push:
            for tick, axis, magnitude in [(520, 0, 60), (980, 0, -60), (1440, 1, 60)]:
                if tick <= i < tick + 12:
                    force[axis] = magnitude
        d.xfrc_applied[sim.root_body_id, :3] = force
        sim.step_mit(dm, servo, substeps=1)
        angle = tilt(d.qpos[3:7])
        if movie and i % 4 == 3:
            poses.append(d.qpos.copy())
        logs.append(
            [
                t + dt,
                angle,
                *d.qpos[:3],
                *d.qvel[:3],
                np.linalg.norm(d.qvel[3:6]),
                *d.actuator_force[sim.act_ids[a]],
                *d.xpos[foot_ids, 0],
                speed,
                *force,
                *[dm[n][2] for n in ANKLES],
            ]
        )
        if angle > 45 or d.qpos[2] < 0.14 or not np.isfinite(d.qpos).all():
            fail = "fall"
            break
    x = np.asarray(logs)
    if movie:
        np.savez(OUT / f"{version}_{movie}.npz", qpos=poses, trace=x, fail=fail)
    row = {
        "version": version,
        "stand_kp": sk,
        "stand_kd": sd,
        "rl_kp": rk,
        "rl_kd": rd,
        "case": case,
        "blend": blend,
        "fail": fail,
        "seconds": len(x) * dt,
    }
    if fail:
        return row
    if push:
        return dict(row, peak=x[519:, 1].max(), end=x[-100:, 1].mean())
    first = np.flatnonzero(((x[580:1180, 11:13] - x[579, 11:13]) > 0.02).any(1))
    return dict(
        row,
        stand_peak=x[159:320, 1].max(),
        stand_end=x[280:320, 1].mean(),
        stand_rate=np.sqrt(np.mean(x[180:320, 8] ** 2)),
        handoff=x[320:440, 1].max(),
        kick_peak=x[447:580, 1].max(),
        start_peak=x[580:780, 1].max(),
        first_s=(first[0] + 1) * dt if len(first) else 3.0,
        speed=(x[1179, 2] - x[779, 2]) / 2,
        drift_cm=100 * abs(x[1179, 3] - x[579, 3]),
        stop_speed=np.linalg.norm(x[-80:, 5:7], axis=1).mean(),
        peak_tau=np.abs(x[:, 9:11]).max(),
        jump_tau=np.abs(np.diff(x[319:380, 9:11], axis=0)).max(),
        jump_deg=np.rad2deg(np.abs(np.diff(x[319:380, 17:19], axis=0))).max(),
    )


def baseline():
    cfg = load_deploy_config(bundle_dir=BUNDLE_DIRS["v4"])
    j = next(j for j in cfg.dm_joints if j.name == ANKLES[0])
    return j.kp_nom, j.kd_nom


def scan(workers):
    k, d = baseline()
    configs = [("v3", 45, 1.8, k, d)]
    configs.extend(
        ("v4", p, b, k, d) for p, b in product([27.87, 35, 45, 55, 65, 80], [1.0, 1.4, 1.8, 2.2, 2.6])
    )
    configs.extend(("v4", 45, 1.8, p, b) for p, b in product([6.5, k, 11, 14, 18], [0.35, d, 0.75, 1.0]))
    configs = list(dict.fromkeys(configs))
    with get_context("spawn").Pool(workers) as pool:
        rows = pool.starmap(simulate, [(*c, i) for c in configs for i in range(5)], chunksize=3)
    write_csv(OUT / "scan.csv", sorted(rows, key=len, reverse=True))
    print(len(rows), "trials", sum(bool(r["fail"]) for r in rows), "failed")


def refine(workers):
    k, d = baseline()
    settings = [(45, 1.8, k, d), (27.8686, 1.2, k, d)]
    settings += [
        (p, b, x, y)
        for p, b in [(50, 2.6), (55, 1.8), (55, 2.6), (60, 2.6)]
        for x, y in [(k, d), (k, 0.35), (11, 0.35), (11, d)]
    ]
    with get_context("spawn").Pool(workers) as pool:
        rows = pool.starmap(
            simulate,
            [("v4", *g, i, "", blend) for g in settings for blend in [0.04, 0.08, 0.12] for i in range(7)],
            chunksize=4,
        )
    write_csv(OUT / "refine.csv", sorted(rows, key=len, reverse=True))
    print(len(rows), "trials", sum(bool(r["fail"]) for r in rows), "failed")


def commanded_tau(u, q, dq):
    return u[:, :, 0] * (u[:, :, 2] - q) + u[:, :, 1] * (u[:, :, 3] - dq) + u[:, :, 4]


def replay(history=False):
    """Hold measured motion fixed, recompute 50 Hz decisions and 200 Hz FSM targets."""
    rows, series = [], []
    refs = sorted((ROOT / "05-real-deploy/telemetry/recordings").glob("20261225_*_l4_biped_hold.npz"))
    for file in refs:
        meta = json.loads(file.with_suffix(".json").read_text())
        if meta["target"] != "real" or meta["servo_mode"] != "full":
            continue
        with np.load(file, allow_pickle=False) as f:
            d = {
                k: f[k]
                for k in (
                    "t",
                    "fsm_state",
                    "joint_names",
                    "q",
                    "dq",
                    "tau",
                    "quat_wxyz",
                    "gyro_b",
                    "acc_b",
                    "cmd_vel",
                    "kp",
                    "kd",
                    "q_des",
                    "dq_des",
                    "tau_ff",
                    "estop",
                )
            }
        states = d["fsm_state"]
        for i in np.flatnonzero((states[1:] == "RL_POLICY") & (states[:-1] == "STAND_UP")) + 1:
            t = d["t"]
            stop = np.searchsorted(t, t[i] + 0.300001)
            if np.any(d["estop"][i:stop]) or not np.all(states[i:stop] == "RL_POLICY"):
                raise ValueError(f"Interrupted handoff {file}")
            tag = file.stem.split("_")[1]
            prev = i - 1
            tt = t[prev:stop] - t[i]
            keys = ("kp", "kd", "q_des", "dq_des", "tau_ff")
            measured = np.stack([d[key][prev:stop] for key in keys], axis=-1)
            versions = ["v4", "v4h15"] if history else ["v4"]
            cases = [("recorded", 40), *product(versions, (40, 80, 120))]
            if not history:
                cases.append(("v3", 40))
            for version, ms in cases:
                rt = runtime("v3" if version == "recorded" else version)
                rt.fsm.cfg = rt.cfg
                assert tuple(d["joint_names"]) == rt.bundle.joint_names
                a = measured.copy()
                if version != "recorded":
                    start(
                        rt, d["q"][prev], d["q_des"][prev], d["kp"][prev], d["kd"][prev], 0.0, ms / 1000.0
                    )
                    next_policy = 0
                    for h in range(i, stop):
                        z = h - prev
                        if tt[z] + 1e-8 >= next_policy:
                            # The snapshot available to this control tick is the preceding feedback.
                            k = h - 1
                            out = policy(
                                rt,
                                d["q"][k],
                                d["dq"][k],
                                d["tau"][k],
                                d["quat_wxyz"][k],
                                d["gyro_b"][k],
                                d["acc_b"][k],
                                d["cmd_vel"][k],
                                tt[z],
                            )
                            if out[1] <= 0 or rt.safety_policy.monitor.latched:
                                raise ValueError("Policy guard in replay")
                            next_policy += rt.cfg.policy_dt
                        dm, _ = commands(rt, d["q"][h - 1], out, tt[z])
                        for j in rt.cfg.dm_joints:
                            a[z, j.policy_idx] = dm[j.name]
                q, dq = d["q"][prev : stop - 1], d["dq"][prev : stop - 1]
                # Evaluate the old and new MIT commands at the same q,dq for each pair.
                diff = commanded_tau(a[1:], q, dq) - commanded_tau(a[:-1], q, dq)
                delta = np.degrees(np.diff(a[:, :, 2], axis=0))
                for j in rt.cfg.dm_joints:
                    p = j.policy_idx
                    fb = d["tau"][prev:stop, p]
                    ix = np.argmax(abs(diff[:, p]))
                    iz = np.argmax(abs(delta[:, p]))
                    rows.append(
                        {
                            "record": tag,
                            "version": version,
                            "blend_ms": ms,
                            "joint": j.name,
                            "initial_kp": a[0, p, 0],
                            "initial_kd": a[0, p, 1],
                            "first_kp": a[1, p, 0],
                            "first_target_deg": delta[0, p],
                            "first_cmd_jump_nm": diff[0, p],
                            "max_target_step_deg": abs(delta[iz, p]),
                            "target_at_ms": tt[iz + 1] * 1000,
                            "max_cmd_jump_nm": abs(diff[ix, p]),
                            "cmd_at_ms": tt[ix + 1] * 1000,
                            "max_total_target_deg": np.degrees(np.max(abs(a[1:, p, 2] - a[0, p, 2]))),
                            "first_feedback_nm": fb[1] - fb[0] if version == "recorded" else "",
                            "max_feedback_step_nm": abs(np.diff(fb)).max() if version == "recorded" else "",
                        }
                    )
                    for z, time in enumerate(tt):
                        series.append(
                            {
                                "record": tag,
                                "version": version,
                                "blend_ms": ms,
                                "joint": j.name,
                                "ms": time * 1000,
                                "kp": a[z, p, 0],
                                "kd": a[z, p, 1],
                                "target_deg": np.degrees(a[z, p, 2]),
                                "q_deg": np.degrees(d["q"][prev + z, p]),
                                "delta_cmd_nm": diff[z - 1, p] if z else 0.0,
                                "measured_nm": fb[z] if version == "recorded" else "",
                            }
                        )
    if not rows:
        raise ValueError("No PD -> RL transitions found")
    write_csv(OUT / "replay.csv", rows)
    write_csv(OUT / "replay_ticks.csv", series)


def release(history=False, packed=False):
    """Reconstruct a plausible unsupported state, not a measured contact wrench."""
    import mujoco as mj

    rows = []
    for file in sorted((ROOT / "05-real-deploy/telemetry/recordings").glob("20261225_*_l4_biped_hold.npz")):
        with np.load(file) as d:
            states = d["fsm_state"]
            entries = np.flatnonzero((states[:-1] == "STAND_UP") & (states[1:] == "RL_POLICY"))
            if not len(entries):
                continue
            assert len(entries) == 1
            i = entries[0]
            snap = {
                k: d[k][i].copy() for k in ("q", "dq", "tau", "quat_wxyz", "gyro_b", "kp", "kd", "q_des")
            }
            assert tuple(d["joint_names"]) == runtime("v4").bundle.joint_names
        nominal = baseline()
        variants = (
            [("v4", nominal), ("v4h15", nominal)]
            if history
            else [("v3", nominal), ("v4", nominal), ("v4", (11.0, 0.35))]
        )
        for (version, gains), ms in product(variants, (40, 80, 120)):
            sim, rt = rig(version), runtime(version)
            rt.fsm.cfg = replace(
                rt.cfg,
                joints=tuple(
                    replace(j, kp_nom=gains[0], kd_nom=gains[1]) if j.name in ANKLES else j
                    for j in rt.cfg.joints
                ),
            )
            m, data = sim.model, sim.data
            sim.reset("biped")
            sim.enable_motors()
            sim.set_servo_mode("full")
            sim.set_servo_torque(None, True)
            # Remove global yaw, preserving measured gravity. Only the floating
            # base's translational velocity and height are missing in telemetry.
            w, x, y, z = snap["quat_wxyz"].astype(float)
            yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            mj.mju_mulQuat(
                data.qpos[3:7],
                np.array([np.cos(yaw / 2), 0.0, 0.0, -np.sin(yaw / 2)]),
                np.array([w, x, y, z]),
            )
            data.qpos[3:7] /= np.linalg.norm(data.qpos[3:7])
            data.qpos[sim.qpos_adr] = snap["q"]
            data.qvel[sim.dof_adr] = snap["dq"]
            data.qvel[3:6] = snap["gyro_b"]
            for name in ("tail_pitch_joint", "tail_yaw_joint"):
                idx = sim.mjcf_to_idx[name]
                data.qpos[sim.qpos_adr[idx]] = data.qvel[sim.dof_adr[idx]] = 0
            mj.mj_forward(m, data)
            lowest = []
            for side in ("left", "right"):
                g = m.geom(f"{side}_ankle_link_collision").id
                mesh = m.geom_dataid[g]
                a = m.mesh_vertadr[mesh]
                verts = m.mesh_vert[a : a + m.mesh_vertnum[mesh]]
                lowest.append(data.geom_xpos[g, 2] + np.min(verts @ data.geom_xmat[g].reshape(3, 3)[2]))
            data.qpos[2] -= min(lowest)
            mj.mj_forward(m, data)
            np.testing.assert_allclose(
                tilt(sim._read_sensor("imu_quat")), tilt(snap["quat_wxyz"]), atol=0.002
            )
            start(rt, snap["q"], snap["q_des"], snap["kp"], snap["kd"], 0.0, ms / 1000)
            poses = []
            trace = []
            fail = ""
            indices = [j.policy_idx for j in rt.cfg.dm_joints]
            prior = np.stack([snap[key][indices] for key in ("kp", "kd", "q_des")], axis=1)
            peak_step = peak_delta = 0.0
            step_joint = delta_joint = ""
            step_ms = delta_ms = 0
            for h in range(1000):
                t = h * sim.sim_dt
                q = data.qpos[sim.qpos_adr]
                if h % 4 == 0:
                    # Stage 05 reports torque for DM motors only. Keep the full
                    # physics run as a separate diagnostic including servo loads.
                    tau = data.actuator_force[sim.act_ids]
                    if packed:
                        tau = _pack_snapshot_from_dict(
                            rt.cfg, sim.get_hardware_state(), source="local_sim"
                        ).tau_policy
                    out = policy(
                        rt,
                        q,
                        data.qvel[sim.dof_adr],
                        tau,
                        sim._read_sensor("imu_quat"),
                        sim._read_sensor("imu_ang_vel"),
                        sim._read_sensor("imu_acc"),
                        [0.15 if 400 <= h < 800 else 0.0, 0.0, 0.0],
                        t,
                    )
                    if out[1] <= 0 or rt.safety_policy.monitor.latched:
                        fail = "policy_guard"
                        break
                dm, servo = commands(rt, q, out, t)
                if h <= 60:  # First 300 ms. Both commands operate on the same measured state.
                    current = np.array([dm[j.name][:3] for j in rt.cfg.dm_joints])
                    step = np.degrees(abs(current[:, 2] - prior[:, 2]))
                    if step.max() > peak_step:
                        peak_step = step.max()
                        step_joint = rt.cfg.dm_joints[step.argmax()].name
                        step_ms = round(1000 * t)
                    delta = (
                        current[:, 0] * (current[:, 2] - q[indices])
                        - prior[:, 0] * (prior[:, 2] - q[indices])
                        - (current[:, 1] - prior[:, 1]) * data.qvel[sim.dof_adr[indices]]
                    )
                    if abs(delta).max() > peak_delta:
                        peak_delta = abs(delta).max()
                        delta_joint = rt.cfg.dm_joints[abs(delta).argmax()].name
                        delta_ms = round(1000 * t)
                    prior = current
                sim.step_mit(dm, servo)
                if h % 4 == 3:
                    poses.append(data.qpos.copy())
                trace.append(
                    [
                        tilt(data.qpos[3:7]),
                        np.linalg.norm(data.qvel[:2]),
                        np.linalg.norm(data.qvel[3:6]),
                        *data.qpos[:2],
                        *data.actuator_force[sim.act_ids],
                    ]
                )
                if trace[-1][0] > 45 or data.qpos[2] < 0.14:
                    fail = "fall"
                    break
            z = np.array(trace)
            reason = rt.safety_policy.monitor.reason if fail else ""
            if (
                file.stem.split("_")[1] == "212453"
                and ms in ((40, 120) if history else (40,))
                and gains == nominal
            ):
                suffix = ("_packed" if packed else "") + ("_120" if ms == 120 else "")
                np.savez(
                    OUT / f"{version}_release{suffix}.npz", qpos=poses, trace=z, fail=fail, reason=reason
                )
            r = {
                "record": file.stem.split("_")[1],
                "version": version,
                "blend_ms": ms,
                "rl_kp": gains[0],
                "rl_kd": gains[1],
                "reason": reason,
                "step_joint": step_joint,
                "step_ms": step_ms,
                "delta_joint": delta_joint,
                "delta_ms": delta_ms,
                "max_step_300ms_deg": peak_step,
                "max_cmd_delta_300ms_nm": peak_delta,
                "initial_tilt": tilt(snap["quat_wxyz"]),
                "other_foot_gap_mm": 1000 * np.ptp(lowest),
                "fail": fail,
                "duration_s": len(z) * sim.sim_dt,
                "peak_tilt": z[:400, 0].max() if len(z) else None,
            }
            if not fail:
                ok = (z[:, 0] < 3) & (z[:, 1] < 0.05) & (z[:, 2] < 0.2)
                windows = np.flatnonzero(np.lib.stride_tricks.sliding_window_view(ok[:400], 100).all(1))
                r.update(
                    settled=bool(ok[300:400].all()),
                    first_stable_s=windows[0] * sim.sim_dt if len(windows) else None,
                    drift_cm=np.linalg.norm(z[399, 3:5]) * 100,
                    speed=z[799, 3] - z[599, 3],
                    stopped=bool(ok[-100:].all()),
                    ankle_peak_nm=np.abs(z[:400, [5 + sim.name_to_idx[n] for n in ANKLES]]).max(),
                )
            rows.append(r)
    write_csv(
        OUT / ("release_packed.csv" if packed else "release.csv"), sorted(rows, key=len, reverse=True)
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("job", choices=["history", "release", "replay", "scan", "refine", "movies"])
    parser.add_argument("--workers", type=int, default=6)
    args = parser.parse_args()
    if args.job == "history":
        OUT = OUT / "history"
        OUT.mkdir(parents=True, exist_ok=True)
        replay(history=True)
        release(history=True)
        release(history=True, packed=True)
        summary = []
        for version in ("v4", "v4h15"):
            for movie in ("walk", "push"):
                result = simulate(version, 45, 1.8, *baseline(), 0, movie)
                print(version, movie, result, flush=True)
            for blend in (0.04, 0.12):
                for case in range(7):
                    summary.append(simulate(version, 45, 1.8, *baseline(), case, blend=blend))
        write_csv(OUT / "matched.csv", sorted(summary, key=len, reverse=True))
    OUT.mkdir(parents=True, exist_ok=True)
    if args.job == "release":
        release()
    if args.job == "replay":
        replay()
    if args.job == "scan":
        scan(args.workers)
    if args.job == "refine":
        refine(args.workers)
    if args.job == "movies":
        for version in ("v3", "v4"):
            for movie in ("walk", "push"):
                print(simulate(version, 45, 1.8, *baseline(), 0, movie))
