"""Install V4 biped ONNX (R08 single frame or R07 history). Keep all other V3 assets shared."""

import argparse
import hashlib
import json
import shutil
from pathlib import Path

import numpy as np
import onnxruntime as ort
import yaml


def install(source: Path):
    root = Path(__file__).resolve().parent / "imported"
    v3 = root / "v038_pace_v3"
    record = json.loads((source / "balance.json").read_text())
    checkpoint = Path(record["checkpoint"])
    if checkpoint.parts[-3:] == ("R08-extend1", "checkpoints", "model_1800.pt"):
        history, recipe, suffix = 1, "pushed", ""
    elif checkpoint.parts[-3:] == ("R07-extend15", "checkpoints", "model_1600.pt"):
        history, recipe, suffix = 15, "recover15", "h15"
    else:
        raise ValueError("Expected R08 model_1800 or R07 model_1600")
    if (record["history"], record["obs_dim"], record["action_dim"]) != (history, 78 * history, 23):
        raise ValueError("Unexpected V4 actor dimensions")
    v4 = root / ("v038_pace_v4" + suffix)
    model = source / "biped.onnx"
    session = ort.InferenceSession(str(model), providers=["CPUExecutionProvider"])
    x = np.zeros((1, record["obs_dim"]), np.float32)
    y = session.run(None, {session.get_inputs()[0].name: x})[0]
    if y.shape != (1, 23) or not np.isfinite(y).all():
        raise ValueError("Invalid V4 actor")
    meta = yaml.safe_load((v3 / "policy_meta.yaml").read_text())
    meta["bundle_id"] = v4.name
    # pace_version identifies the unchanged physics fit, not the policy revision.
    for mapping, key in [
        (meta, "scene_xml"),
        (meta, "pace_json"),
        *[(meta["default_configs"], k) for k in ("transitions_yaml", "safety_yaml")],
        *((v, "motion_file") for v in meta["motions"].values()),
        *((v, "onnx_path") for k, v in meta["controllers"].items() if k != "biped"),
    ]:
        if not (v3 / mapping[key]).is_file():
            raise FileNotFoundError(v3 / mapping[key])
        mapping[key] = f"../{v3.name}/{mapping[key]}"
    b = meta["controllers"]["biped"]
    b.pop("checkpoint_sha256", None)
    onnx_sha = hashlib.sha256(model.read_bytes()).hexdigest()
    b.update(
        onnx_sha256=onnx_sha,
        task_id=record["task"],
        recipe=recipe,
        history_length=history,
        obs_dim=78 * history,
        experiment=f"V4-{checkpoint.parts[-3]}",
        behavior=f"V4 {recipe}, history={history}, {checkpoint.name}",
        checkpoint_rel=str(checkpoint),
        parity_max_diff=record["onnx_max_error"],
    )
    (v4 / "models").mkdir(parents=True, exist_ok=True)
    shutil.copyfile(model, v4 / b["onnx_path"])
    (v4 / "policy_meta.yaml").write_text(yaml.safe_dump(meta, sort_keys=False, allow_unicode=True))
    print(v4)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Directory containing balance.json and biped.onnx")
    install(parser.parse_args().source)
