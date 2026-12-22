"""Thin single-thread CPU ONNX Runtime wrapper (pure numpy)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import onnxruntime as ort


class OnnxPolicySession:
    def __init__(self, path: Path, *, expected_action_dim: int = 23) -> None:
        self.path = Path(path)
        if not self.path.is_file():
            raise FileNotFoundError(f"ONNX model not found: {self.path}")
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        opts.inter_op_num_threads = 1
        self._session = ort.InferenceSession(
            str(self.path), sess_options=opts, providers=["CPUExecutionProvider"]
        )
        inputs = self._session.get_inputs()
        outputs = self._session.get_outputs()
        self.input_names = [i.name for i in inputs]
        self.obs_dim = int(inputs[0].shape[-1])
        self.action_dim = int(outputs[0].shape[-1])
        if self.action_dim != expected_action_dim:
            raise ValueError(
                f"{self.path}: expected action_dim={expected_action_dim}, got {self.action_dim}"
            )
        self.metadata = dict(self._session.get_modelmeta().custom_metadata_map)

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        x = np.asarray(obs, dtype=np.float32)
        if x.ndim == 1:
            x = x[None, :]
        if x.shape != (1, self.obs_dim):
            raise ValueError(f"{self.path.name}: expected obs (1, {self.obs_dim}), got {x.shape}")
        (out,) = self._session.run(None, {self.input_names[0]: x})
        return np.ascontiguousarray(out[0], dtype=np.float32)

    def run_named(self, outputs: list[str], feed: dict[str, np.ndarray]) -> list[np.ndarray]:
        return [np.ascontiguousarray(a, dtype=np.float32) for a in self._session.run(outputs, feed)]
