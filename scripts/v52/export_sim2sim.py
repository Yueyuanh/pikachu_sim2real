"""Run with bash scripts/v52/run.sh export_sim2sim.py to rebuild the simulation candidate."""

import numpy as np
import onnx
import onnxruntime as ort
import torch
import yaml
from actors import BRIDGE, OUT, infer, read_actor
from mjlab.sim2sim.export_onnx import build_torch_actor, export_onnx


def main():
    checkpoint = OUT / "guided2/checkpoints/model_599.pt"
    parent = BRIDGE / "v0385_pace_v5_1"
    dest = BRIDGE / "v0385_pace_v5_2"
    meta = yaml.safe_load((parent / "policy_meta.yaml").read_text())
    biped = meta["controllers"]["biped"]
    actor = build_torch_actor(checkpoint)
    assert (actor.obs_dim, actor.action_dim) == (biped["obs_dim"], biped["action_dim"])
    path = export_onnx(actor, dest / biped["onnx_path"])
    onnx.checker.check_model(str(path))
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    params = read_actor(checkpoint)
    noise = torch.randn(256, actor.obs_dim, generator=torch.Generator().manual_seed(52))
    obs = noise * params["obs_normalizer._std"] + params["obs_normalizer._mean"]
    obs = torch.cat([torch.zeros(1, actor.obs_dim), obs])
    expected = infer(params, obs).detach().numpy()
    actual = np.concatenate(
        [session.run(["actions"], {"obs": x[None].numpy()})[0] for x in obs]
    )
    np.testing.assert_allclose(actual, expected, atol=2e-5, rtol=0, equal_nan=False)
    error = float(np.max(np.abs(actual - expected)))

    # Reuse V5.1's scene, transitions, safety settings and all non-biped controllers.
    def share(entry, key):
        entry[key] = f"../{parent.name}/{entry[key]}"

    for key in ("scene_xml", "pace_json"):
        share(meta, key)
    for key in ("transitions_yaml", "safety_yaml"):
        share(meta["default_configs"], key)
    for motion in meta["motions"].values():
        share(motion, "motion_file")
    for group in ("controllers", "pace_extended_controllers"):
        for controller in meta[group].values():
            if controller is not biped:
                share(controller, "onnx_path")
    meta["bundle_id"] = dest.name
    biped.pop("onnx_sha256", None)
    biped.pop("checkpoint_sha256", None)
    biped.update(
        recipe="v5_2_guided",
        experiment="V5.2-guided2",
        behavior="V5.2 biped simulation candidate, 600 updates with domain randomization",
        checkpoint_rel=str(checkpoint),
        parity_max_diff=error,
    )
    (dest / "policy_meta.yaml").write_text(
        yaml.safe_dump(meta, sort_keys=False, allow_unicode=True)
    )
    print(f"{path}: {len(obs)} samples, max absolute error {error:.3g}")


if __name__ == "__main__":
    main()
