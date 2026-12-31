"""Offline V5.2 fine-tuning using the local PACE snapshot. No deployment writes."""

import argparse
import shutil
from dataclasses import asdict
from datetime import datetime
from functools import partial
from pathlib import Path

import torch
import train_pace_v5_1 as base
from actors import META, OUT, infer, read_actor


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run")
    parser.add_argument(
        "variant",
        choices=[
            "control",
            "sampling",
            "compact",
            "full",
            "guided",
            "firststep",
            "gentle",
        ],
    )
    parser.add_argument("--updates", type=int, default=120)
    parser.add_argument("--envs", type=int, default=1024)
    parser.add_argument("--seed", type=int, default=52)
    parser.add_argument("--lr", type=float, default=4e-5)
    parser.add_argument("--save", type=int, default=60)
    parser.add_argument("--resume", type=Path)
    args = parser.parse_args()
    assert torch.cuda.is_available()
    base.configure_torch_backends()
    task = base.task_for("biped")
    cfg = base.TrainConfig.from_task(task)
    cfg.env.scene.num_envs = args.envs
    cfg.env.seed = cfg.agent.seed = args.seed
    cfg.agent.logger = "tensorboard"
    cfg.agent.upload_model = cfg.agent.export_onnx = False
    cfg.agent.algorithm.learning_rate = args.lr
    cfg.agent.algorithm.schedule = "fixed"
    cfg.agent.algorithm.entropy_coef = 0.0015
    cfg.agent.max_iterations = args.updates
    cfg.agent.save_interval = args.save
    for event in cfg.env.events.values():
        if "ramp_steps" in event.params:
            event.params["ramp_steps"] = 24 * 30
    if args.variant != "control":
        from recipe import configure

        configure(cfg.env, args.variant)
    run = (OUT / args.run).resolve()
    config = run / "config"
    config.mkdir(parents=True, exist_ok=False)
    for src in Path(__file__).parent.glob("*.py"):
        shutil.copy(src, config)
    cfg.env.sim.nan_guard.enabled = True
    cfg.env.sim.nan_guard.output_dir = str(run / "nan_dumps")
    agent = asdict(cfg.agent)
    agent["use_run_layout"] = True
    base.dump_yaml(config / "agent.yaml", agent)
    base.dump_yaml(config / "env.yaml", asdict(cfg.env))
    state = {
        **vars(args),
        "resume": str(args.resume) if args.resume else None,
        "task": task,
        "base_source": str(base.__file__),
        "device": torch.cuda.get_device_name(),
        "parent": str(args.resume or META["controllers"]["biped"]["onnx_path"]),
        "started": datetime.now().astimezone().isoformat(),
        "phase": "starting",
    }
    base.record(run / "status.json", state)
    env = None
    try:
        env = base.ManagerBasedRlEnv(cfg.env, device="cuda:0")
        physics = base.verify_model_v5(env, True)
        mass = env.sim.model.body_mass
        physics["mass_total_std_kg"] = float(mass.sum(-1).std())
        assert physics["mass_total_std_kg"] > 0
        base.record(config / "physics.json", physics)
        wrapped = base.RslRlVecEnvWrapper(env, clip_actions=cfg.agent.clip_actions)
        runner = base.load_runner_cls(task)(wrapped, agent, str(run), "cuda:0")
        runner.logger.log = partial(runner.logger.log, print_minimal=True)
        if args.variant in ("guided", "firststep", "gentle"):
            from recipe import GuidedSymmetry

            alg = runner.alg
            alg.symmetry = GuidedSymmetry(
                alg.symmetry, env.device, variant=args.variant
            )
            alg.optimizer = torch.optim.Adam(
                [
                    {"params": alg.actor.parameters(), "lr": args.lr},
                    {"params": alg.critic.parameters(), "lr": 1e-4},
                ]
            )
            physics["initial_delay_histogram_ticks"] = env.lag_counts
            base.record(config / "physics.json", physics)
            state.update(
                teachers=["v5", "v51"],
                critic_lr=0.0001,
                auxiliary="0.05 mirror + 65 teacher MSE",
            )
        if args.resume:
            runner.load(str(args.resume), map_location="cuda:0")
            runner.current_learning_iteration += 1
        else:
            actor = runner.alg.actor
            params = read_actor("v51")
            missing, extra = actor.load_state_dict(params, strict=False)
            assert (
                set(missing) == {"obs_normalizer.count", "distribution.std_param"}
                and not extra
            )
            with torch.no_grad():
                actor.obs_normalizer.count.fill_(30_000_000)
                actor.distribution.std_param.fill_(
                    0.12 if args.variant in ("guided", "firststep", "gentle") else 0.22
                )
                x = (
                    params["obs_normalizer._mean"]
                    + torch.randn(64, 78) * params["obs_normalizer._std"]
                )
                out = actor({"actor": x.cuda()}, stochastic_output=False).cpu()
                torch.testing.assert_close(
                    out, infer(params, x), atol=0.004, rtol=0.005
                )
                state["initial_max_action_diff"] = float(
                    (out - infer(params, x)).abs().max()
                )
        state.update(
            phase="training",
            first=runner.current_learning_iteration,
            last=runner.current_learning_iteration + args.updates - 1,
        )
        base.record(run / "status.json", state)
        runner.learn(num_learning_iterations=args.updates, init_at_random_ep_len=True)
        assert (run / "checkpoints" / f"model_{state['last']}.pt").is_file()
        state["phase"] = "trained"
    except BaseException as exc:
        state.update(phase="failed", failure=repr(exc))
        raise
    finally:
        state["finished"] = datetime.now().astimezone().isoformat()
        base.record(run / "status.json", state)
        if env is not None:
            env.close()


if __name__ == "__main__":
    main()
