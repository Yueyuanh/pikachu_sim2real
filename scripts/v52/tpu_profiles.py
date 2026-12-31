"""Screen candidate episode-level contact profiles against the V5.1 starts."""

import json

from tpu_contact import DEFAULT, OUT, STARTS, Replay, contact_stats

# Proposed sampling weights, not measured TPU material properties.
PROFILES = {
    "reference": (0.50, DEFAULT),
    "short": (0.25, (0.016, 0.95, 0.94, 0.98, 0.001, 0.5, 2.0)),
    "long": (0.25, (0.024, 1.05, 0.85, 0.92, 0.001, 0.5, 2.0)),
}


class TrainingFootReplay(Replay):
    """Use the two foot contact settings from the compiled biped training scene.
    Keep ONNX, friction, initial states and other dynamics unchanged.
    """

    def __init__(self):
        super().__init__()
        m = self.s.m
        m.geom_priority[self.s.plane] = 0
        for side in ("left", "right"):
            mesh = m.geom(side + "_ankle_link_collision")
            mesh.contype[0] = mesh.conaffinity[0] = 0

    def set_contact(self, ref, imp):
        self.s.m.geom_solref[self.s.pads] = ref
        self.s.m.geom_solimp[self.s.pads] = imp


def main():
    OUT.mkdir(exist_ok=True, parents=True)
    scenes = {"export": Replay(), "training_feet": TrainingFootReplay()}
    report = {}
    for name, (weight, p) in PROFILES.items():
        case = report[name] = {
            "weight": weight,
            "solref": p[:2],
            "solimp": p[2:],
            "replays": {},
        }
        for scene, r in scenes.items():
            for dt in (0.005, 0.0025, 0.001):
                runs = case["replays"][f"{scene}_{dt * 1000:g}ms"] = {}
                for t in STARTS:
                    runs[t] = contact_stats(r, p, dt, start=t)
                print(
                    name,
                    scene,
                    dt,
                    [
                        (
                            v["gap_cm"],
                            v["tilt_deg"],
                            v["max_depth_all_steps_mm"],
                            v["no_ground_contact_ms"],
                            v["guard"],
                        )
                        for v in runs.values()
                    ],
                    flush=True,
                )
    (OUT / "profiles.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    )


if __name__ == "__main__":
    main()
