"""V038 full assembly: constrained mode replay and fixed-torso MuJoCo trials."""

import json
import os
import subprocess
from functools import lru_cache

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from v038_legs import OUT, UP, flex_cases, pulse
from v038_modes import assemble

FPS = 24
TEAL = "#51ead6"
GOLD = "#ffbe67"


def trials():
    m, d, *_ = assemble(UP, False, (), False)
    results = {"head_kg": m.body("head_yaw_link").mass[0]}
    for opened in (False, True):
        t, motion, tr, q0 = pulse(opened)
        n = "02" if opened else "01"
        title = "打开外环，脚底受冲击" if opened else "保留 PD，脚底受冲击"
        results[n] = {
            "foot_peak_mm": max(abs(tr["foot_mm"])),
            "knee_peak_deg": max(abs(tr["knee"])),
        }
        yield (
            m,
            d,
            (
                n,
                title,
                "躯干固定   /   左脚向前，2 N 半正弦 40 ms",
                t,
                motion,
                "°",
                3,
                6,
                [("左膝", tr["knee"], GOLD), ("左髋俯仰", tr["hip_pitch"], TEAL)],
                q0,
            ),
        )
    for dr, n, title in [
        ("lateral", "03", "小腿侧弯 · 假设振型"),
        ("sagittal", "04", "前后弯曲 · 假设振型"),
    ]:
        m, d, names, ids, v, f = next(flex_cases(dr))
        i = ids[np.argmax(abs(v[ids]))]
        side = "左" if "left" in names[i] else "右"
        j = names.index(("left" if side == "左" else "right") + "_thigh_bend")
        t = np.linspace(0, 3 / f, 1201)
        motion = np.cos(2 * np.pi * f * t[:, None]) * v * np.deg2rad(0.1) / v[i]
        results[n] = {"Hz": f, "visual_scale": 35, "main": names[i]}
        yield (
            m,
            d,
            (
                n,
                title,
                f"{f:.2f} Hz   /   假设两段各 10 N 挠曲 0.3 mm",
                t,
                motion,
                "°",
                round(2 * f, 2),
                35,
                [
                    (side + "小腿等效角", np.rad2deg(motion[:, i]), GOLD),
                    (side + "大腿等效角", np.rad2deg(motion[:, j]), TEAL),
                ],
                d.qpos.copy(),
            ),
        )
    (OUT / "trials.json").write_text(json.dumps(results, indent=2) + "\n")


@lru_cache
def font(size, bold):
    return ImageFont.truetype(
        "/usr/share/fonts/opentype/noto/NotoSansCJK-"
        + ("Bold" if bold else "Regular")
        + ".ttc",
        size,
        index=2,
    )


def frame(renderer, m, d, cam, opt, trial, fraction):
    number, title, subtitle, t, motion, unit, slow, scale, curves, q0 = trial
    a = round((len(t) - 1) * fraction)
    d.qpos[:] = q0
    mj.mj_integratePos(m, d.qpos, motion[a].copy(), scale)
    mj.mj_forward(m, d)
    cam.azimuth = 175 if number == "03" else 243
    cam.elevation = -8
    cam.distance = 1.1
    cam.lookat[:] = [-0.075, 0, 0.34]
    renderer.update_scene(d, camera=cam, scene_option=opt)
    sc = renderer.scene
    for i in range(sc.ngeom):
        g = sc.geoms[i]
        body = m.body(m.geom_bodyid[g.objid]).name
        g.rgba[:3] = [0.24, 0.75, 0.77] if "hip" in body else [0.64, 0.72, 0.8]
        if "knee" in body:
            g.rgba[:3] = [1, 0.67, 0.29]
    pixels = renderer.render()
    pixels[(pixels == 0).all(axis=2)] = [13, 28, 43]
    im = Image.new("RGB", (1280, 720), "#0d1c2b")
    im.paste(Image.fromarray(pixels), (0, 20))
    draw = ImageDraw.Draw(im)

    def label(x, y, text, size, color="#eef7fa", bold=False):
        draw.text((x, y), text, fill=color, font=font(size, bold), anchor="lt")

    label(
        38,
        32,
        "V038    /    PACE     +     PD"
        if number != "02"
        else "V038    /    OPEN LOOP",
        17,
        TEAL,
        True,
    )
    label(655, 56, f"实验  {number}    /    完整头尾装配", 22, TEAL, True)
    label(655, 110, title, 40, bold=True)
    label(655, 183, subtitle, 22, "#c1d4df")
    label(655, 253, f"{t[a]:.3f} s", 36, bold=True)
    label(921, 253, f"{curves[0][1][a]:+.3f}{unit}", 36, curves[0][2], True)
    for i, (key, vals, color) in enumerate(curves):
        label(655 + 195 * i, 327, "●  " + key, 20, color)
    peak = max(np.max(np.abs(vals)) for _, vals, _ in curves)
    x0, x1 = 660, 1215
    mid = 471
    for y in (385, 471, 557):
        draw.line((x0, y, x1, y), fill="#30455b", width=2)
    for _, vals, color in curves:
        x = x0 + t / t[-1] * (x1 - x0)
        y = mid - vals / peak * 86
        draw.line(list(zip(x[::5], y[::5])), fill="#445b6d", width=2)
        draw.line(list(zip(x[: a + 1 : 3], y[: a + 1 : 3])), fill=color, width=4)
        draw.ellipse((x[a] - 6, y[a] - 6, x[a] + 6, y[a] + 6), fill=color)
    label(x0, 578, "0 s", 17, "#9fb7cb")
    label(x1 - 80, 578, f"{t[-1]:.3f} s", 17, "#9fb7cb")
    label(
        655,
        643,
        f"慢放 {slow} 倍   ·   姿态偏移放大 {scale} 倍   ·   曲线为原值",
        20,
        "#a6c0d2",
    )
    return im


def main():
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    opt.sitegroup[:] = 0
    cam = mj.MjvCamera()
    cmd = [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1280x720",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-threads",
        "4",
        "-pix_fmt",
        "yuv420p",
        "-crf",
        "17",
        "-movflags",
        "+faststart",
        str(OUT / "v038-legs.mp4"),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
        for m, d, trial in trials():
            m.vis.quality.offsamples = 1
            m.vis.global_.offwidth = 640
            m.vis.global_.offheight = 680
            m.vis.headlight.ambient[:] = 0.44
            m.vis.headlight.diffuse[:] = 0.68
            print("Rendering", trial[0], flush=True)
            with mj.Renderer(m, 680, 640) as renderer:
                for f in np.linspace(0, 1, 6 * FPS):
                    im = frame(renderer, m, d, cam, opt, trial, f)
                    encoder.stdin.write(im.tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("ffmpeg failed")


if __name__ == "__main__":
    main()
