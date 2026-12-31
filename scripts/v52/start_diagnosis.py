"""Offline only. Reuse recorded commands and initial state, never future actions."""

import argparse
import contextlib
import io
import json
import sys
import tempfile
from dataclasses import replace
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "04-sim2sim-onnx"))
from mujoco_harness.runner import StandaloneRunConfig, build_standalone_runtime
from mujoco_harness.sim_env import StandaloneMuJoCoEnv
from policy_core.bundle import BUNDLE_DIRS

OUT = ROOT / "logs/sim/balance"
STARTS = [102.05, 47.19, 127.93, 267.57]


class Study:
    def __init__(self):
        with contextlib.redirect_stdout(io.StringIO()):
            self.env, self.policy = build_standalone_runtime(
                StandaloneRunConfig(bundle=str(BUNDLE_DIRS["v5_1"]))
            )
        self.original = self.env
        self.m = self.env.model
        self.kin = mj.MjData(self.m)
        self.feet = [self.m.site(l + "_foot").id for l in ("left", "right")]
        self.pads = [
            self.m.geom(l + f"_foot{i}_collision").id
            for l in ("left", "right")
            for i in range(1, 6)
        ]
        self.base = self.m.body("base_link").id
        self.plane = self.m.geom("terrain").id
        self.imp = self.m.geom_solimp[self.plane].copy()
        self.ref = self.m.geom_solref[self.plane].copy()
        self.quat = self.m.geom_quat[self.pads].copy()
        self.load_recording("20261231_124059")

    def load_recording(self, stamp):
        self.stamp = stamp
        path = next(
            (ROOT / "05-real-deploy/telemetry/recordings").glob(stamp + "*hold.npz")
        )
        if json.loads(path.with_suffix(".json").read_text())["target"] != "real":
            raise ValueError(f"Expected a hardware recording for {stamp}")
        with np.load(path) as a:
            self.a = {
                key: a[key]
                for key in [
                    "q",
                    "dq",
                    "tau",
                    "t",
                    "quat_wxyz",
                    "gyro_b",
                    "cmd_vel",
                    "q_des",
                    "estop",
                    "active_policy",
                    "joint_names",
                ]
            }
        self.t = self.a["t"] - self.a["t"][0]
        assert list(self.a["joint_names"]) == list(self.env.bundle.joint_names)

    def fit(self):
        a = self.a
        idx = [
            list(a["joint_names"]).index(l + "_ankle_joint") for l in ("left", "right")
        ]
        mask = (
            (a["active_policy"] == "biped")
            & (a["estop"] == 0)
            & (abs(a["cmd_vel"]).max(1) < 0.015)
            & (abs(a["gyro_b"]).max(1) < 0.1)
            & (abs(a["dq"][:, idx]).max(1) < 0.2)
        )
        if self.stamp == "20261231_124059":
            for start in STARTS:
                mask &= abs(self.t - start) > 2
        i = np.where(mask)[0][::4]
        rows = np.array(
            [self.metrics(a["q"][j], a["quat_wxyz"][j], a["gyro_b"][j]) for j in i]
        )
        side = a["tau"][i][:, idx] * [1, -1]
        keep = (abs(rows[:, 2]) < 3) & (abs(rows[:, 5] - rows[:, 6]) < 3)
        x = side[keep].mean(1)
        y = rows[keep, 5:7].mean(1)
        slope, bias = np.polyfit(x, y, 1)
        return {
            "samples": len(x),
            "correlation": np.corrcoef(x, y)[0, 1],
            "deg_per_Nm": slope,
            "bias_deg": bias,
            "stiffness": 1 / np.radians(slope),
        }

    def build_flex(self):
        """Split the motor and shoe about a common pitch axis. No new policy channels."""
        bundle = self.original.bundle
        tree = ET.parse(bundle.scene_xml)
        root = tree.getroot()
        root.remove(root.find("keyframe"))
        root.find("compiler").set("meshdir", str(bundle.scene_xml.parent / "meshes"))
        for side in ("left", "right"):
            knee = root.find(f".//body[@name='{side}_knee_link']")
            shoe = knee.find(f"body[@name='{side}_ankle_link']")
            joint = shoe.find("joint")
            knee.remove(shoe)
            rotor = ET.SubElement(
                knee, "body", name=side + "_rotor", pos=shoe.attrib.pop("pos")
            )
            ET.SubElement(
                rotor,
                "inertial",
                pos="0 0 0",
                mass="1e-7",
                diaginertia="1e-9 1e-9 1e-9",
            )
            shoe.remove(joint)
            rotor.append(joint)
            rotor.append(shoe)
            ET.SubElement(
                shoe,
                "joint",
                name=side + "_flex",
                axis="0 1 0",
                stiffness="30",
                damping="0.1",
                frictionloss="0",
            )
            ET.SubElement(
                root.find("contact"),
                "exclude",
                body1=side + "_knee_link",
                body2=side + "_ankle_link",
            )
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "study.xml"
            tree.write(path)
            self.flex = StandaloneMuJoCoEnv(replace(bundle, scene_xml=path))

    def metrics(self, q, quat, gyro):
        d = self.kin
        d.qpos[self.original.qpos_adr] = q
        d.qpos[3:7] = quat
        mj.mj_fwdPosition(self.m, d)
        r = d.xmat[self.base].reshape(3, 3)
        x = r[:2, 0] / np.linalg.norm(r[:2, 0])
        l, h = d.site_xpos[self.feet]
        pitch = np.degrees(np.arcsin(-d.site_xmat[self.feet, 6]))
        return [
            100 * (d.subtree_com[self.base, :2] - (l + h)[:2] * 0.5) @ x,
            100 * abs((l - h)[:2] @ x),
            1000 * (l - h)[2],
            np.degrees(np.arccos(np.clip(r[2, 2], -1.0, 1.0))),
            np.degrees(gyro[1]),
            *pitch,
            np.degrees(np.arcsin(-r[2, 0])),
        ]

    def real(self, start):
        i = np.where((self.t >= start) & (self.t < start + 1.4))[0]
        assert np.all(self.a["active_policy"][i] == "biped")
        return np.array(
            [
                [
                    self.t[j] - start,
                    *self.metrics(
                        self.a["q"][j], self.a["quat_wxyz"][j], self.a["gyro_b"][j]
                    ),
                ]
                for j in i
            ]
        )

    def sim(
        self,
        start,
        imp=None,
        angle=0,
        save=None,
        spring=None,
        fine=False,
        *,
        dt=None,
        observe=None,
        contact=None,
    ):
        e = self.flex if spring else self.original
        s, m = self.policy, e.model
        # Use an identical finer integrator and contact time constant on both sides
        # of the spring comparison. A light shoe is unstable at the original 5 ms.
        e.head_backlash.physics_dt = m.opt.timestep = e.sim_dt = (
            0.001 if fine else (dt if dt is not None else 0.005)
        )
        e.decimation = round(0.02 / e.sim_dt)
        m.geom_solref[self.plane] = self.ref
        m.geom_solimp[self.plane] = self.imp
        if fine:
            m.geom_solref[self.plane, 0] = 0.006
        if imp is not None:
            m.geom_solimp[self.plane, :2] = imp
        if contact is not None:
            m.geom_solref[self.plane], m.geom_solimp[self.plane] = contact
        if spring:
            stiffness, bias, damping = spring
            joints = [m.joint(l + "_flex").id for l in ("left", "right")]
            flex = m.jnt_qposadr[joints]
            m.jnt_stiffness[joints] = stiffness
            m.qpos_spring[flex] = -np.radians(bias)
            m.dof_damping[m.jnt_dofadr[joints]] = damping
        d = e.data
        m.geom_quat[self.pads] = self.quat
        if angle:
            m.geom_quat[self.pads, 0] = np.cos(np.deg2rad(-90 + angle) / 2)
            m.geom_quat[self.pads, 2] = np.sin(np.deg2rad(-90 + angle) / 2)
        mj.mj_setConst(m, d)
        e.reset()
        s.restart()
        a = self.a
        i = np.searchsorted(self.t, start)
        d.qpos[e.qpos_adr] = a["q"][i]
        d.qpos[3:7] = a["quat_wxyz"][i]
        d.qvel[e.dof_adr] = a["dq"][i]
        d.qvel[3:6] = a["gyro_b"][i]
        d.ctrl[e.act_ids] = a["q_des"][i - 1]
        s.policy.store_previous_raw(a["q_des"][i - 1])
        if spring:
            d.qpos[flex] = -np.radians(
                self.metrics(a["q"][i], a["quat_wxyz"][i], a["gyro_b"][i])[5:7]
            )
        d.qpos[2] = 0.19
        mj.mj_forward(m, d)
        d.qpos[2] -= min(c.dist for c in d.contact if self.plane in c.geom) + 0.0004
        mj.mj_forward(m, d)
        state = e.get_state()
        rows = []
        penetration = 0.0
        for k in range(71):
            time = 0.02 * k
            cmd = a["cmd_vel"][np.searchsorted(self.t, start + time)]
            if observe is not None:
                observe(d, cmd)
            rows.append(
                [time, *self.metrics(state.joint_pos, state.root_quat_w, d.qvel[3:6])]
            )
            if save is not None:
                save.append(d.qpos.copy())
            penetration = max(
                [penetration]
                + [-1000 * c.dist for c in d.contact if self.plane in c.geom]
            )
            target, kp, kd, _ = s.step(state, cmd.copy())
            state = e.step(target, kp_scale=kp, kd_scale=kd)
        return np.array(rows), s.monitor.reason, penetration


def summary(rows, real):
    t, x, gap, dz, tilt, w, l, r, _ = rows.T
    up = np.flatnonzero(abs(dz) > 8)
    j = up[0] if len(up) else None
    # Use common observation times, even for the virtual compliant sole.
    grid = np.arange(0.04, 0.421, 0.02)

    def mae(u, v):
        return np.mean(abs(np.interp(grid, t, u) - np.interp(grid, real[:, 0], v)))

    return {
        key: round(float(val), 3) if val is not None else None
        for key, val in {
            "lift_s": t[j] if j is not None else None,
            "pre_peak_cm": max(x[: j + 1]) if j is not None else None,
            "pitch_rate_at_lift_deg_s": w[j] if j is not None else None,
            "gap_cm": max(gap),
            "tilt_deg": max(tilt),
            "foot_pitch_600ms_deg": np.interp(0.6, t, (l + r) / 2),
            "x_700ms_cm": np.interp(0.7, t, x),
            "gap_peak_s": t[gap.argmax()],
            "early_foot_pitch_mae_deg": mae((l + r) / 2, real[:, 6:8].mean(1)),
            "early_com_mae_cm": mae(x, real[:, 1]),
        }.items()
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--video", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    study = Study()
    fit = study.fit()
    comparison = {}
    for stamp in (
        "20261228_171110",
        "20261230_200923",
        "20261231_111159",
        "20261231_114148",
    ):
        study.load_recording(stamp)
        comparison[stamp] = study.fit()
    study.load_recording("20261231_124059")
    prior = comparison["20261228_171110"]
    study.build_flex()
    spring = (fit["stiffness"], fit["bias_deg"], 0.12)
    cases = {
        "original": {},
        "angle": {"angle": -1},
        "impedance": {"imp": 0.08},
        "both": {"angle": -1, "imp": 0.08},
        "nearby": {"angle": -1, "imp": 0.10},
        "fine": {"fine": True},
        "flex_zero_bias": {"spring": (spring[0], 0.0, spring[2]), "fine": True},
        "flex": {"spring": spring, "fine": True},
        "flex_dec28": {
            "spring": (prior["stiffness"], prior["bias_deg"], 0.12),
            "fine": True,
        },
    }
    result = {"fit": fit, "other_recordings": comparison, "cases": cases, "starts": {}}
    poses = []
    records = []
    for start in STARTS:
        real = study.real(start)
        data = {"recording": summary(real, real)}
        result["starts"][start] = data
        for name, params in cases.items():
            save = [] if start == STARTS[0] and name in ("original", "both") else None
            rows, reason, depth = study.sim(start, save=save, **params)
            data[name] = {
                **summary(rows, real),
                "guard": reason,
                "sampled_max_penetration_mm": round(float(depth), 3),
            }
            if save is not None:
                poses.append(save)
                records.append(rows)
        print(start, {name: vals["gap_cm"] for name, vals in data.items()}, flush=True)
    (OUT / "start.json").write_text(json.dumps(result, indent=2, ensure_ascii=False))
    if args.video:
        from balance_video import render_walk

        render_walk(study.m, poses, records, OUT)


if __name__ == "__main__":
    main()
