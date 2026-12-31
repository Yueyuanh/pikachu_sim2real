"""Fixed paired starts, braking, walking and standing pushes with V5 physical DR."""

import argparse
import json
from dataclasses import replace
from pathlib import Path

import mjlab.tasks  # noqa: F401
import numpy as np
import torch
from actors import HEAD, META, OUT, infer, read_actor
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg
from mjlab.tasks.velocity.config.pikachu_v038.pace_v5_1 import task_for

CASES = {
    "slow": (0.1, 0, 0),
    "mid": (0.3, 0, 0),
    "fast": (0.5, 0, 0),
    "back": (-0.2, 0, 0),
    "reverse": (-0.4, 0, 0),
    "side": (0, 0.2, 0),
    "turn": (0, 0, 0.3),
    "start_push": (0.3, 0, 0),
    "brake_push": (0.3, 0, 0),
    "tap_011": (0.11, 0, 0),
    "tap_050": (0.5, 0, 0),
    "push": (0, 0, 0),
    "stress": (0, 0, 0),
}


def recorded_starts(dt, device):
    root = Path("05-real-deploy/telemetry/recordings")
    with np.load(next(root.glob("20261231_124059*hold.npz"))) as a:
        t = a["t"] - a["t"][0]
        traces = {}
        for key, start in (("tap_011", 102.05), ("tap_050", 267.57)):
            frames = np.searchsorted(t, start + np.arange(round(1.8 / dt)) * dt)
            assert (a["active_policy"][frames] == "biped").all()
            traces[key] = torch.tensor(a["cmd_vel"][frames], device=device)
    return traces


def make_env(n, seed, lag, fixed):
    task = task_for("biped")
    cfg = load_env_cfg(task, play=True)
    train = load_env_cfg(task, play=False)
    cfg.scene.num_envs = n
    cfg.seed = seed
    cfg.episode_length_s = 30.0
    cfg.terminations.clear()
    cfg.rewards.clear()
    for key in (
        "base_com",
        "head_com_inertia",
        "limb_mass_inertia",
        "tail_root_mass",
        "foot_friction",
        "pace_joint_friction",
        "pace_joint_damping",
        "pace_pd_gains",
        "imu_tilt_bias",
    ):
        cfg.events[key] = train.events[key]
    cfg.observations["actor"].terms["projected_gravity"].func = (
        train.observations["actor"].terms["projected_gravity"].func
    )
    if lag:
        cfg.scene.entities["robot"].articulation.actuators = train.scene.entities[
            "robot"
        ].articulation.actuators
    if fixed:
        art = cfg.scene.entities["robot"].articulation
        art.actuators = tuple(replace(a, delay_hold_prob=1.0) for a in art.actuators)
    return ManagerBasedRlEnv(cfg, device="cuda:0")


@torch.no_grad()
def rollout(env, label, reps, seed, delay):
    robot = env.scene["robot"]
    assert list(robot.joint_names) == META["joint_names"]
    head = robot.joint_names.index(HEAD)
    feet = [robot.site_names.index(s + "_foot") for s in ("left", "right")]
    device = env.device
    params = {
        k: v.to(device)
        for k, v in read_actor("v51" if label == "quiet_head" else label).items()
    }
    cmd = env.command_manager.get_term("twist")
    target = torch.tensor(list(CASES.values()), device=device).repeat_interleave(
        reps, 0
    )
    indices = torch.arange(len(target), device=device)
    # Both signs, with the same commands and perturbations for every policy.
    target[:, 1:] *= torch.where(indices[:, None] % 2 == 0, 1.0, -1.0)
    angle = 2 * torch.pi * (indices % reps) / reps

    def rows(key):
        i = list(CASES).index(key)
        return slice(i * reps, (i + 1) * reps)

    obs, _ = env.reset(seed=seed + 1)
    dt = env.step_dt
    if delay is not None:
        # Controlled stress test. Pin lag in physics ticks by actuator group.
        for act in robot.actuators:
            if act.has_delay:
                lag = delay if HEAD not in act.target_names else 2 * delay
                act.set_lags(torch.full_like(indices, lag))
    traces = recorded_starts(dt, device)
    kicks = {
        round(2.0 / dt): [("push", 0.35), ("stress", 0.55)],
        round(1.72 / dt): [("start_push", 0.30)],
        round(5.04 / dt): [("brake_push", 0.35)],
    }
    samples = []
    for step in range(round(6.4 / dt)):
        t = step * dt
        scale = min(1, max(0, (t - 1.2) / 0.8), max(0, (5.0 - t) / 0.6))
        cmd.vel_command_b[:] = target * scale
        for key, trace in traces.items():
            j = step - round(1.2 / dt)
            cmd.vel_command_b[rows(key)] = trace[j] if 0 <= j < len(trace) else 0.0
        # Force each command in the actor input even if the env resampled on this tick.
        obs["actor"][:, -3:] = cmd.vel_command_b
        for key, magnitude in kicks.get(step, []):
            ids = indices[rows(key)]
            vel = robot.data.root_link_vel_w[ids].clone()
            vel[:, :2] += magnitude * torch.stack((angle.cos(), angle.sin()), 1)[ids]
            robot.write_root_link_velocity_to_sim(vel, env_ids=ids)
        act = infer(params, obs["actor"])
        if label == "quiet_head":
            act[:, head] *= 0.25
        obs, *_ = env.step(act)
        d = robot.data
        g = d.projected_gravity_b
        diff = d.site_pos_w[:, feet[0]] - d.site_pos_w[:, feet[1]]
        yaw = d.heading_w
        dx = (diff[:, 0] * yaw.cos() + diff[:, 1] * yaw.sin()).abs()
        samples.append(
            torch.stack(
                (
                    d.root_link_lin_vel_b[:, 0],
                    d.root_link_lin_vel_b[:, 1],
                    d.root_link_ang_vel_b[:, 2],
                    torch.rad2deg(torch.acos((-g[:, 2]).clamp(-1, 1))),
                    dx * 100,
                    torch.rad2deg(d.joint_pos[:, head]),
                    d.root_link_pos_w[:, 2] - env.scene.env_origins[:, 2],
                    d.root_link_ang_vel_b[:, :2].norm(dim=-1),
                    yaw,
                    diff[:, 2],
                    d.site_pos_w[:, feet[0], 0],
                    d.site_pos_w[:, feet[0], 1],
                    d.site_pos_w[:, feet[1], 0],
                    d.site_pos_w[:, feet[1], 1],
                ),
                -1,
            )
        )
    a = torch.stack(samples).cpu().numpy()
    assert np.isfinite(a).all()
    return a, dt, target.cpu().numpy()


def summarize(a, dt, target):
    results = {}
    times = np.arange(len(a)) * dt
    start = (times >= 1.2) & (times < 2.6)
    cruise = (times >= 2.6) & (times < 4.4)
    for key, idx in zip(
        CASES, np.split(np.arange(len(target)), len(CASES)), strict=True
    ):
        x = a[:, idx]
        ok = (x[:, :, 3].max(0) < 50) & (x[:, :, 6].min(0) > 0.14)
        y = x[:, ok]
        stats = {"trials": len(idx), "falls": int((~ok).sum())}
        if ok.any():
            axis = np.argmax(np.abs(CASES[key]))
            v = y[cruise, :, axis].mean(0) * np.sign(target[idx[ok], axis])
            yaw = np.unwrap(y[:, :, 8], axis=0)
            # Proxy for the first swing: a sole rises >8 mm above the other
            # and returns to <4 mm. Keep missed steps separate.
            foot = y[start]
            steps = []
            for trial in foot.transpose(1, 0, 2):
                lifted = np.flatnonzero(abs(trial[:, 9]) > 0.008)
                if not len(lifted):
                    continue
                k = lifted[0]
                sign = np.sign(trial[k, 9])
                landing = np.flatnonzero(trial[k:, 9] * sign < 0.004)
                if not len(landing):
                    continue
                col = 10 if sign > 0 else 12
                delta = trial[k + landing[0], col : col + 2] - trial[0, col : col + 2]
                steps.append(
                    100 * abs(delta @ [np.cos(trial[0, 8]), np.sin(trial[0, 8])])
                )
            stats["detected_first_steps"] = len(steps)
            if steps:
                stats["first_step90_cm"] = np.percentile(steps, 90)
            stats.update(
                speed=v.mean(),
                active=int((v > 0.5 * abs(CASES[key][axis])).sum()),
                yaw_deg=np.abs(np.rad2deg(yaw[cruise][-1] - yaw[start][0])).mean(),
                span_cm=y[start, :, 4].max(0).mean(),
                span90_cm=np.percentile(y[start, :, 4].max(0), 90),
                start_tilt=y[start, :, 3].max(0).mean(),
                tilt=y[cruise, :, 3].mean(),
                head_range=np.ptp(y[start | cruise, :, 5], axis=0).mean(),
                head_abs=np.abs(y[start | cruise, :, 5]).mean(),
                stop_speed=np.linalg.norm(y[times > 5.8, :, :2], axis=2).mean(),
            )
            if key.startswith("tap_"):
                del stats["speed"], stats["active"]
                stats["progress_cm"] = 100 * dt * y[start, :, 0].sum(0).mean()
            if key in ("push", "stress", "brake_push") or key.startswith("tap_"):
                at = (
                    5.04
                    if key == "brake_push"
                    else 3.0
                    if key.startswith("tap_")
                    else 2.0
                )
                end = (times >= at + 0.84) & (times < at + 1.34)
                stable = (
                    (y[end, :, 3] < 6)
                    & (np.linalg.norm(y[end, :, :2], axis=2) < 0.10)
                    & (y[end, :, 7] < 0.65)
                )
                stats.update(
                    recovered=int((stable.mean(0) > 0.9).sum()),
                    peak_tilt=y[(times >= at) & (times < at + 1.34), :, 3]
                    .max(0)
                    .mean(),
                )
        results[key] = {k: round(float(v), 4) for k, v in stats.items()}
    return results


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("actors", nargs="+")
    p.add_argument("--seed", type=int, default=314)
    p.add_argument("--reps", type=int, default=48)
    p.add_argument("--no-lag", action="store_true")
    p.add_argument("--delay", type=int, default=None)
    args = p.parse_args()
    env = make_env(
        args.reps * len(CASES), args.seed, not args.no_lag, args.delay is not None
    )
    try:
        result = {"protocol": vars(args), "scores": {}}
        for i, label in enumerate(args.actors):
            a, dt, target = rollout(env, label, args.reps, args.seed, args.delay)
            np.savez_compressed(
                OUT / f"{args.tag}_{i}.npz", samples=a, dt=dt, target=target
            )
            score = summarize(a, dt, target)
            print(label, score)
            result["scores"][label] = score
            tmp = OUT / f"{args.tag}.tmp"
            tmp.write_text(json.dumps(result, indent=2, allow_nan=False))
            tmp.replace(OUT / f"{args.tag}.json")
    finally:
        env.close()
