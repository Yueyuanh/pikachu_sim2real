"""Render two synchronized MuJoCo views with measured labels from the rollout."""

import subprocess

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont


def render(m, out, path, title, clips):
    font_path = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    title_font = ImageFont.truetype(font_path, 26)
    label = ImageFont.truetype(font_path, 20)
    font = ImageFont.truetype(font_path, 18)
    m.mat_reflectance[:] = 0
    m.light_diffuse[:] = 0.42
    m.light_ambient[:] = 0.1
    m.vis.quality.shadowsize = 1024
    m.vis.quality.offsamples = 2
    option = mj.MjvOption()
    option.geomgroup[3:] = 0
    option.sitegroup[:] = 0
    camera = mj.MjvCamera()
    mj.mjv_defaultCamera(camera)
    d = mj.MjData(m)
    args = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        "1152x648",
        "-r",
        "25",
        "-i",
        "-",
        "-c:v",
        "libx264",
        "-threads",
        "3",
        "-crf",
        "17",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out / (path + ".mp4")),
    ]
    with (
        mj.Renderer(m, height=464, width=576) as renderer,
        subprocess.Popen(args, stdin=subprocess.PIPE) as proc,
    ):
        for number, (clock, pair) in enumerate(clips):
            im = Image.new("RGB", (1152, 648), "#101c2a")
            draw = ImageDraw.Draw(im)
            draw.text((22, 12), title, font=title_font, fill="white")
            draw.text((1130, 32), clock, font=label, fill="#c3d0df", anchor="rm")
            for j, (name, pose, look, dist, azimuth, elevation, info) in enumerate(
                pair
            ):
                x = 576 * j
                color = ["#78dace", "#f9bc7a"][j]
                draw.text((x + 22, 59), name, font=label, fill=color)
                camera.lookat[:] = look
                camera.distance = dist
                camera.azimuth = azimuth
                camera.elevation = elevation
                d.qpos[:] = pose
                mj.mj_forward(m, d)
                renderer.update_scene(d, camera=camera, scene_option=option)
                im.paste(Image.fromarray(renderer.render()), (x, 100))
                draw.text((x + 22, 584), info, font=font, fill="white")
            draw.line((575, 60, 575, 625), fill="#36495f", width=2)
            if number == 64:
                im.save(out / (path + ".png"))
            proc.stdin.write(im.tobytes())
        proc.stdin.close()
        if proc.wait() != 0:
            raise RuntimeError("ffmpeg failed")


def render_support(m, frames, trace, out):
    def clips():
        for i in range(0, len(frames), 8):
            t, left, right, _other, height, roll, *_ = trace[i]
            pose = frames[i]
            yield (
                f"1×    /    {t:+.2f} s",
                [
                    (
                        "正面    ·    全身",
                        pose,
                        [0, 0.06, 0.3],
                        1.08,
                        180,
                        -8,
                        f"机身横滚   {roll:.1f}°        右脚净空   {height:.1f} mm",
                    ),
                    (
                        "斜前方    ·    支撑脚",
                        pose,
                        [0.05, 0.04, 0.11],
                        0.61,
                        134,
                        -11,
                        f"左脚支撑力   {left:.1f} N        右脚支撑力   {right:.1f} N",
                    ),
                ],
            )

    render(m, out, "single-support", "单脚站立    /    MuJoCo 离线控制", clips())


def render_walk(m, poses, rows, out):
    def clips():
        for i in range(len(poses[0])):
            pair = []
            for j, name in enumerate(
                ["原始接触模型", "接触参数实验    ·    非实测标定"]
            ):
                t, x, gap, _, tilt, *_ = rows[j][i]
                pose = poses[j][i]
                w, a, b, c = poses[j][0][3:7]
                yaw = np.degrees(
                    np.arctan2(2 * (w * c + a * b), 1 - 2 * (b * b + c * c))
                )
                pair.append(
                    (
                        name,
                        pose,
                        [0, 0, 0.30],
                        1.12,
                        90 + yaw,
                        -10,
                        f"重心相对脚中点   {x:+.1f} cm     脚间距   {gap:.1f} cm     倾角   {tilt:.1f}°",
                    )
                )
            for _ in range(2):
                yield f"0.25×    /    {t:.2f} s", pair

    render(
        m, out, "start-comparison", "同一起姿与前进指令    /    V5.1 闭环仿真", clips()
    )
