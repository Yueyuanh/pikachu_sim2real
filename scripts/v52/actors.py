"""Read deterministic actors from the deployed bundles or a local PPO run."""

from pathlib import Path

import numpy as np
import torch
import yaml

OUT = Path("logs/sim/v52")
BRIDGE = Path("03-model-bridge/imported")
META = yaml.safe_load((BRIDGE / "v0385_pace_v5_1_biped/policy_meta.yaml").read_text())
HEAD = next(
    j["mjcf_name"]
    for j in yaml.safe_load(Path("configs/robot_topology.yaml").read_text())["joints"]
    if j["name"] == "head_pitch"
)


def read_actor(label):
    if label not in ("v5", "v51"):
        return torch.load(label, map_location="cpu", weights_only=False)[
            "actor_state_dict"
        ]
    import onnx
    import onnxruntime

    path = (
        BRIDGE
        / ("v0385_pace_v5_1" if label == "v51" else "v0385_pace_v5")
        / "models/biped.onnx"
    )
    graph = onnx.load(path).graph
    params = {
        x.name.removeprefix("actor."): torch.tensor(onnx.numpy_helper.to_array(x))
        for x in graph.initializer
    }
    std = params.pop(next(x for x in params if x.startswith("onnx::Div"))) - 0.01
    params.update({"obs_normalizer._std": std, "obs_normalizer._var": std.square()})
    opts = onnxruntime.SessionOptions()
    opts.intra_op_num_threads = 1
    ort = onnxruntime.InferenceSession(
        str(path), opts, providers=["CPUExecutionProvider"]
    )
    x = (
        torch.randn(32, 78, generator=torch.Generator().manual_seed(5)) * std
        + params["obs_normalizer._mean"]
    )
    expected = np.concatenate(
        [ort.run(None, {"obs": row[None].numpy()})[0] for row in x]
    )
    np.testing.assert_allclose(infer(params, x).numpy(), expected, atol=2e-5)
    return params


def infer(p, x):
    x = (x - p["obs_normalizer._mean"]) / (p["obs_normalizer._std"] + 0.01)
    for i in (0, 2, 4, 6):
        x = torch.nn.functional.linear(x, p[f"mlp.{i}.weight"], p[f"mlp.{i}.bias"])
        if i < 6:
            x = torch.nn.functional.elu(x)
    return x
