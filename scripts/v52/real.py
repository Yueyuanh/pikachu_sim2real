"""Estimate foot separation by forward kinematics; no speed inferred from joystick."""

import json
from pathlib import Path

import mujoco as mj
import numpy as np
import torch
from actors import BRIDGE, HEAD, META, OUT, infer, read_actor

paths = Path("05-real-deploy/telemetry/recordings")
model = mj.MjModel.from_xml_path(str(BRIDGE / "v0385_pace_v5/scene.xml"))
data = mj.MjData(model)
joints = META["joint_names"]
head = joints.index(HEAD)
addr = [model.joint(n).qposadr[0] for n in joints]
feet = [model.site(s + "_foot").id for s in ("left", "right")]
params = {v: read_actor(v) for v in ("v5", "v51")}
meta = META["controllers"]["biped"]
default, scale = [np.array(meta[k]) for k in ("default_joint_pos", "action_scale")]


def analyze(file):
    assert json.loads(file.with_suffix(".json").read_text())["target"] == "real"
    a = dict(np.load(file))
    assert list(a["joint_names"]) == joints
    mask = (a["active_policy"] == "biped") & (a["estop"] == 0)
    t = a["t"] - a["t"][0]
    q, des = a["q"], a["q_des"]
    w, x, y, z = a["quat_wxyz"].T
    gravity = np.stack(
        [2 * (w * y - x * z), -2 * (y * z + w * x), 2 * (x * x + y * y) - 1], 1
    )
    tilt = np.degrees(np.arccos((-gravity[:, 2]).clip(-1, 1)))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    vx, vy, wz = a["cmd_vel"].T
    # Approximate the previous raw action with the last target for version identification.
    changes = np.where(
        mask
        & np.roll(mask, 5)
        & (np.abs(np.diff(des, axis=0, prepend=des[:1])).max(1) > 1e-4)
    )[0]
    prev = (des[changes - 1] - default) / np.where(scale, scale, 1)
    prev[:, scale == 0] = 0
    fit = {}
    for version, p in params.items():
        errors = []
        for lag in range(5):
            i = changes - lag
            obs = np.c_[
                a["gyro_b"][i],
                gravity[i],
                q[i] - default,
                a["dq"][i],
                prev,
                a["cmd_vel"][i],
            ]
            pred = (
                infer(p, torch.tensor(obs, dtype=torch.float32)).numpy() * scale
                + default
            )
            errors.append(np.median(np.abs(pred - des[changes])[:, scale > 0]))
        fit[version] = round(float(min(errors)), 5)
    signed = np.zeros_like(t)
    dz = np.zeros_like(t)
    for i in np.where(mask)[0]:
        data.qpos[3:7] = a["quat_wxyz"][i]
        data.qpos[addr] = q[i]
        mj.mj_fwdPosition(model, data)
        diff = data.site_xpos[feet[0]] - data.site_xpos[feet[1]]
        signed[i] = 100 * (diff[0] * np.cos(yaw[i]) + diff[1] * np.sin(yaw[i]))
        dz[i] = diff[2]
    span = abs(signed)
    pitch = np.degrees(q[:, head])
    goals = np.degrees(des[:, head])

    def stats(m):
        return {
            "seconds": round(float(np.diff(t, append=t[-1])[m].sum()), 2),
            "tilt95": float(np.percentile(tilt[m], 95)),
            "span95": float(np.percentile(span[m], 95)),
            "pitch": np.percentile(pitch[m], [5, 50, 95]).tolist(),
            "goal": np.percentile(goals[m], [5, 50, 95]).tolist(),
            "head_rate95": float(np.percentile(abs(np.degrees(a["dq"][m, head])), 95)),
            "gyro_pitch95": float(
                np.percentile(abs(np.degrees(a["gyro_b"][m, 1])), 95)
            ),
        }

    straight = (abs(vy) < 0.02) & (abs(wz) < 0.025)
    idle = np.max(abs(a["cmd_vel"]), axis=1) < 0.015
    settled = (
        idle & mask & (t - np.maximum.accumulate(np.where(idle & mask, 0, t)) > 1.0)
    )
    result = {"fit_rad": fit, "groups": {}, "starts": [], "first_swing": []}
    for k, m in {
        "all": mask,
        "idle": idle,
        "idle_after_one_second": settled,
        "forward": straight & (vx > 0.06),
        "fast": straight & (vx > 0.24),
        "reverse": straight & (vx < -0.06),
        "side": (abs(vy) > 0.06) & (abs(vx) < 0.02),
        "turn": (abs(wz) > 0.08) & (abs(vx) < 0.02),
    }.items():
        if (m & mask).sum() > 20:
            result["groups"][k] = stats(m & mask)
    for i in np.where(mask & ~idle & np.roll(idle, 1))[0]:
        pre = slice(np.searchsorted(t, t[i] - 0.30), i)
        k = np.searchsorted(t, t[i] + 1.4)
        if (
            i < 60
            or not (mask[pre] & idle[pre]).all()
            or k == len(t)
            or not mask[i:k].all()
        ):
            continue
        window = slice(i, k)
        if not straight[window].all() or max(abs(vx[window])) < 0.08:
            continue
        peak = i + np.argmax(abs(vx[window]))
        # No foot switches in these logs. Estimate swing and landing from relative height.
        raised = np.flatnonzero(abs(dz[window]) > 0.008)
        if len(raised):
            lift = i + raised[0]
            down = np.flatnonzero(dz[lift:k] * np.sign(dz[lift]) < 0.004)
            if len(down):
                land = lift + down[0]
                result["first_swing"].append(
                    {
                        "start_s": round(float(t[i]), 2),
                        "lift_after_s": round(float(t[lift] - t[i]), 3),
                        "land_after_s": round(float(t[land] - t[i]), 3),
                        "relative_change_cm": round(
                            float(abs(signed[land] - signed[i])), 2
                        ),
                        "tilt_at_lift_deg": round(float(tilt[lift]), 2),
                        "span_peak_after_s": round(
                            float(t[i + np.argmax(span[window])] - t[i]), 3
                        ),
                    }
                )
        result["starts"].append(
            [
                round(float(v), 2)
                for v in (
                    t[i],
                    vx[peak],
                    span[i],
                    span[window].max(),
                    tilt[window].max(),
                    np.ptp(pitch[window]),
                    np.ptp(goals[window]),
                )
            ]
        )
    return result


res = {}
for stamp in (
    "20261230_165036",
    "20261230_200923",
    "20261231_111159",
    "20261231_114148",
    "20261231_124059",
):
    r = res[stamp] = analyze(next(paths.glob(stamp + "*hold.npz")))
    print(stamp, r["fit_rad"], r["starts"], r["groups"].get("forward"))
(OUT / "real.json").write_text(json.dumps(res, indent=2))
