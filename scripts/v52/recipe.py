"""V5.2 offline variants. All inherit V5.1 dynamics, observation and actuator DR."""

from pathlib import Path

import torch
import yaml
from actors import HEAD, infer, read_actor
from mjlab.tasks.velocity.config.pikachu_v038 import pace_v5_1 as v51
from mjlab.tasks.velocity.config.pikachu_v038.stand_hold import is_stand
from rsl_rl.extensions import Symmetry

PAD = yaml.safe_load(Path("configs/deploy/gamepad_velocity.yaml").read_text())["biped"]


class StartCommand(v51.V51BipedCommand):
    """Add short and sustained sagittal commands to the existing omni curriculum."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.levels = torch.tensor(
            [
                0.08,
                0.11,
                0.16,
                0.22,
                0.30,
                0.38,
                0.45,
                PAD["vx_fwd"],
                -0.12,
                -0.2,
                -0.3,
                -PAD["vx_rev"],
            ],
            device=self.device,
        )

    def _update_command(self, env_ids=None):
        super()._update_command(env_ids)
        ids = (
            torch.arange(self.num_envs, device=self.device)
            if env_ids is None
            else env_ids
        )
        # The original 0..7 slots keep their low-speed, lateral and yaw examples.
        ids = ids[(ids % 20 >= 8) & (ids % 20 < 14)]
        t = self._env.episode_length_buf[ids] * self._env.step_dt
        cycle = (t / 6.0).long()
        phase = t.remainder(6.0)
        group = (ids // 20) * 6 + ids % 20 - 8
        goal = self.levels[(group + 5 * cycle) % len(self.levels)]
        slope = max(PAD["vx_fwd"], PAD["vx_rev"]) / PAD["ramp_seconds"]
        duration = torch.where(((group // 12 + cycle) % 3) == 0, 1.7, 3.6)
        level = (
            torch.minimum(phase - 1.25, 1.25 + duration - phase).clamp(min=0) * slope
        )
        vx = goal.sign() * torch.minimum(goal.abs(), level)
        self.vel_command_b[ids] = 0.0
        self.vel_command_b[ids, 0] = vx


class StartCfg(v51.V51BipedCommandCfg):
    def build(self, env):
        return StartCommand(self, env)


class CompactStart:
    """Discourage long splits early. Relax the cost when a catch step is needed."""

    def __init__(self, cfg, env):
        self.feet = [
            env.scene["robot"].site_names.index(s + "_foot") for s in ("left", "right")
        ]
        self.still = torch.zeros(env.num_envs, device=env.device)
        self.age = torch.full_like(self.still, 10.0)

    def reset(self, env_ids=None):
        rows = slice(None) if env_ids is None else env_ids
        self.still[rows] = 0
        self.age[rows] = 10

    def __call__(self, env):
        cmd = env.command_manager.get_command("twist")
        idle = is_stand(cmd)
        start = (~idle) & (self.still >= 0.25)
        self.still = torch.where(idle, self.still + env.step_dt, 0.0)
        self.age = torch.where(start, 0.0, (self.age + env.step_dt).clamp_max(10.0))
        d = env.scene["robot"].data
        vx = cmd[:, 0]
        straight = (
            (vx.abs() > 0.015) & (cmd[:, 1].abs() < 0.04) & (cmd[:, 2].abs() < 0.07)
        )
        diff = d.site_pos_w[:, self.feet[0]] - d.site_pos_w[:, self.feet[1]]
        dx = (diff[:, 0] * d.heading_w.cos() + diff[:, 1] * d.heading_w.sin()).abs()
        early = ((1.5 - self.age) / 0.65).clamp(0, 1)
        cap = 0.045 + 0.145 * vx.abs() + 0.022 * (1 - early)
        tilt = d.projected_gravity_b[:, :2].norm(dim=1)
        rate = d.root_link_ang_vel_b[:, :2].norm(dim=1)
        safe = ((0.23 - tilt) / 0.10).clamp(0, 1) * ((2.0 - rate) / 0.9).clamp(0, 1)
        split = ((dx - cap) / 0.035).clamp(0, 2).square()
        wobble = (tilt / 0.11).square() + 0.35 * (rate / 0.8).square()
        speed = d.root_link_lin_vel_b[:, 0] * vx.sign()
        lunge = ((speed - vx.abs() - 0.045) / 0.10).clamp(0, 2).square()
        return straight * (
            safe * ((0.4 + early) * split + early * lunge)
            + 0.35 * early * wobble.clamp_max(5)
        )


class FirstSwing:
    """Score foot displacement from rest until the first landing, including weight transfer."""

    def __init__(self, cfg, env):
        self.feet = [
            env.scene["robot"].site_names.index(s + "_foot") for s in ("left", "right")
        ]
        self.still = torch.zeros(env.num_envs, device=env.device)
        self.age = torch.full_like(self.still, 10.0)
        self.raised = torch.zeros_like(self.still)
        self.origin = torch.zeros(env.num_envs, 2, 2, device=env.device)
        self.heading = torch.zeros_like(self.still)

    def reset(self, env_ids=None):
        rows = slice(None) if env_ids is None else env_ids
        self.still[rows] = self.raised[rows] = 0.0
        self.age[rows] = 10.0

    def __call__(self, env):
        cmd = env.command_manager.get_command("twist")
        d = env.scene["robot"].data
        feet = d.site_pos_w[:, self.feet]
        idle = is_stand(cmd)
        straight = (
            (cmd[:, 0] > 0.01) & (cmd[:, 1].abs() < 0.04) & (cmd[:, 2].abs() < 0.07)
        )
        begin = (self.still >= 0.25) & straight
        self.still = torch.where(idle, self.still + env.step_dt, 0.0)
        self.origin = torch.where(begin[:, None, None], feet[:, :, :2], self.origin)
        self.heading = torch.where(begin, d.heading_w, self.heading)
        self.age = torch.where(begin, 0.0, self.age + env.step_dt)
        self.raised = torch.where(begin, 0.0, self.raised)
        dz = feet[:, 0, 2] - feet[:, 1, 2]
        self.raised = torch.where(
            (self.raised == 0) & (dz.abs() > 0.008), dz.sign(), self.raised
        )
        landing = (self.raised != 0) & (dz * self.raised < 0.004)
        active = straight & (self.age < 1.4)
        diff = feet[:, :, :2] - self.origin
        dist = (
            (
                diff[:, :, 0] * self.heading.cos()[:, None]
                + diff[:, :, 1] * self.heading.sin()[:, None]
            )
            .abs()
            .amax(1)
        )
        limit = 0.055 + 0.12 * cmd[:, 0].clamp(0, 0.5)
        excess = ((dist - limit) / 0.035).clamp(0, 2.5)
        tilt = d.projected_gravity_b[:, :2].norm(dim=1)
        # A recovery step remains unrestricted when the body is already falling.
        stable = ((0.21 - tilt) / 0.09).clamp(0, 1)
        delay = ((self.age - 0.55) / 0.35).clamp(0, 1)
        self.age = torch.where(landing | ~straight, 10.0, self.age)
        return (
            active * stable * ((1.0 + 5.0 * landing) * excess.square() + 0.45 * delay)
        )


def head_cost(env):
    robot = env.scene["robot"]
    idx = robot.joint_names.index(HEAD)
    d = robot.data
    pitch = d.joint_pos[:, idx]
    target = d.joint_pos_target[:, idx]
    rate = d.joint_vel[:, idx]
    return torch.log1p(
        (pitch / 0.14).square()
        + 0.5 * (target / 0.16).square()
        + 0.2 * (rate / 1.2).square()
    )


def progress_cost(env):
    cmd = env.command_manager.get_command("twist")
    d = env.scene["robot"].data
    active = (cmd[:, 0] > 0.12) & (cmd[:, 1].abs() < 0.05) & (cmd[:, 2].abs() < 0.08)
    deficit = (cmd[:, 0] - d.root_link_lin_vel_b[:, 0]).clamp_min(0)
    return active * torch.log1p((deficit / 0.11).square())


def randomize_lag(env, env_ids):
    """Sample initial latency even for short episodes with long delay hold periods."""
    lag = torch.randint(0, 4, (len(env_ids),), device=env.device)
    head_lag = torch.randint(0, 6, (len(env_ids),), device=env.device)
    for act in env.scene["robot"].actuators:
        if act.has_delay:
            ticks = head_lag if HEAD in act.target_names else lag
            act.set_lags(
                ticks.clamp(act.cfg.delay_min_lag, act.cfg.delay_max_lag), env_ids
            )
    if not hasattr(env, "lag_counts") and len(env_ids) == env.num_envs:
        env.lag_counts = {
            "main": torch.bincount(lag).tolist(),
            "pitch": torch.bincount(head_lag).tolist(),
        }


class GuidedSymmetry(Symmetry):
    """Pair the PPO mirror loss with online imitation of frozen deployment policies."""

    def __init__(self, source, device, variant):
        super().__init__(
            source.env,
            source.data_augmentation_func,
            use_data_augmentation=True,
            use_mirror_loss=True,
            mirror_loss_coeff=1.0,
        )
        self.teachers = [
            {k: v.to(device) for k, v in read_actor(n).items()} for n in ("v5", "v51")
        ]
        self.start_aware = variant in ("firststep", "gentle")
        self.gentle = variant == "gentle"
        if self.start_aware:
            assert (
                source.env.unwrapped.observation_manager.active_terms["critic"][0]
                == "base_lin_vel"
            )

    def compute_loss(self, actor, batch, original_batch_size):
        # PPO has already computed the means for the original and mirrored minibatch.
        pred = actor.output_mean
        with torch.no_grad():
            obs = batch.observations["actor"]
            vx, vy, wz = obs[:, -3:].unbind(-1)
            forward = ((vx - 0.07) / 0.25).clamp(0, 1)
            straight = (1.0 - vy.abs() / 0.12).clamp(0, 1) * (
                1.0 - wz.abs() / 0.22
            ).clamp(0, 1)
            idle = (1.0 - (vx.abs() + vy.abs() + wz.abs()) / 0.055).clamp(0, 1)
            if self.start_aware:
                # Training-only speed controls the teacher mix. Actor stays at 78 inputs.
                moving = ((batch.observations["critic"][:, 0] - 0.06) / 0.14).clamp(
                    0, 1
                )
                forward = forward * (0.10 + 0.90 * moving)
            mix = (0.78 * forward * straight + 0.35 * idle)[:, None]
            if self.gentle:
                # Reduce only the teachers' requested forward speed during the
                # initial weight shift. PPO still sees the full requested command.
                speed = batch.observations["critic"][:, 0]
                settled = ((speed - 0.09) / 0.15).clamp(0, 1)
                release = (obs[:, :2].norm(dim=1) / 1.6).clamp(0, 1)
                ramp = (1.0 - settled) * (1.0 - release) * straight
                obs = obs.clone()
                obs[:, -3] -= ramp * (vx - 0.14).clamp_min(0)
                mix = (0.62 * forward * straight + 0.60 * idle)[:, None]
            v5, v51 = (infer(p, obs) for p in self.teachers)
            reference = torch.lerp(v51, v5, mix)
            _, mirror = self.data_augmentation_func(
                env=self.env, obs=None, actions=pred[:original_batch_size]
            )
        symmetry = (
            (pred[original_batch_size:] - mirror[original_batch_size:]).square().mean()
        )
        return 0.05 * symmetry + 65.0 * (pred - reference).square().mean()


def configure(cfg, variant):
    cmd = StartCfg(**vars(cfg.commands["twist"]))
    cmd.ranges.lin_vel_x = (-PAD["vx_rev"], PAD["vx_fwd"])
    cmd.ranges.lin_vel_y = (-PAD["vy_max"], PAD["vy_max"])
    cfg.commands["twist"] = cmd
    if variant == "sampling":
        return
    cfg.rewards["compact_start"] = v51.RewardTermCfg(func=CompactStart, weight=-1.65)
    cfg.rewards["forward_progress"] = v51.RewardTermCfg(func=progress_cost, weight=-2.0)
    cfg.rewards["short_step_air_time"].weight = -0.8
    cfg.rewards["recover_balance"].weight = -3.0
    cfg.rewards["upright"].weight = 1.5
    cfg.rewards["straight_travel"].weight = -1.2
    if variant in ("full", "guided", "firststep", "gentle"):
        cfg.rewards["head_pitch_stability"] = v51.RewardTermCfg(
            func=head_cost, weight=-1.5
        )
    if variant in ("guided", "firststep", "gentle"):
        cfg.events["initial_delay"] = v51.EventTermCfg(func=randomize_lag, mode="reset")
        cfg.rewards["forward_progress"].weight = -3.5
        cfg.rewards["compact_start"].weight = -1.15
    if variant in ("firststep", "gentle"):
        cfg.rewards["first_swing"] = v51.RewardTermCfg(func=FirstSwing, weight=-4.0)
        cfg.rewards["compact_start"].weight = -2.0
