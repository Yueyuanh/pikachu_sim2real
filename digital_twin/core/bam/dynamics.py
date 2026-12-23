"""BAM single-axis dynamics shared by the viewer and PACE replay."""
import math
from pathlib import Path
import yaml

from .friction import FIELDS, Friction
from ..dspower import ds

SPEC = ds.NOMINAL["actuators"]["DSPOWER_SERVO"]
ROOT = Path(__file__).resolve().parents[3]
FILES = {"SIMULATED": ROOT / "configs/actuators/bam_simulated.yaml",
         "HARDWARE": ROOT / "configs/actuators/identified_bam.yaml"}


def profile(source, name, load):
    path = FILES[source]
    config = yaml.safe_load(path.read_text()) if path.exists() else {}
    if config and config["source"] != source:
        raise ValueError("BAM 配置来源冲突")
    return config.get("joints", {}).get(name, {}).get(load)


class Axis:
    def __init__(self, inertia, model, angle, gain=8., gravity=(0., 0.), **params):
        self.inertia = inertia
        self.model = Friction(model)
        self.gravity = gravity
        for name, value in params.items():
            if name not in FIELDS[model] or not math.isfinite(value):
                raise ValueError(f"摩擦参数与模型不符 {name}")
            setattr(self.model, name, value)
        self.gain = gain
        self.q, self.v = angle, 0.
        self.limit = SPEC["stall_torque_nm"]
        self.speed = SPEC["nominal_speed_rad_s"]

    def move(self, target, dt):
        stiff_h = 0.15 / math.sqrt(max(1.0, self.limit * max(self.gain, 0.5) / self.inertia))
        damp_h = 0.25 * self.inertia / (self.limit / self.speed + 0.5)
        h_max = max(2e-4, min(0.002, damp_h, stiff_h))
        count = max(1, math.ceil(dt / h_max - 1e-8))
        h = dt / count
        for _ in range(count):
            duty = max(-1.0, min(1.0, self.gain * (target - self.q)))
            drive = self.limit * max(-1.0, min(1.0, duty - self.v / self.speed))
            external = self.gravity[0] * math.cos(self.q) + self.gravity[1] * math.sin(self.q)
            base, damping = self.model.compute_frictions(drive, external, self.v)
            net = drive + external
            budget = float(base + damping * abs(self.v))
            friction = max(-budget, min(budget, net + self.inertia * self.v / h))
            self.v += (net - friction) * h / self.inertia
            self.q += self.v * h
        return drive
