"""Render 4-scene V038 resonance analysis MP4 using MuJoCo EGL + ffmpeg.

Scenes:
  01: Open-loop vs Closed-loop PD foot impact (left foot 2 N x 40 ms)
  02: 3.0 Hz hip_pitch -> knee coupling resonance (L vs R identified asymmetry)
  03: Whole-body standing dominant low-frequency mode (full 12.33 kg head-on)
  04: Assumed leg structural bending mode (lateral 10.68 Hz, clearly labeled sensitivity)
"""

from __future__ import annotations

import os
import subprocess
from functools import lru_cache
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.linalg import eig
from v038_legs import UP, flex_cases
from v038_modes import ROOT, XML, assemble, linearize, support

OUT = ROOT / "docs/resonance_report"
FPS = 24
DURATION_S = 5.0  # per scene -> 20s total
N_FRAMES = int(FPS * DURATION_S)

BG = "#0b1220"
TEAL = "#38bdf8"
AMBER = "#fbbf24"
CORAL = "#fb7185"
MINT = "#34d399"
SLATE = "#94a3b8"


@lru_cache
def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    path = (
        "/usr/share/fonts/opentype/noto/NotoSansCJK-"
        + ("Bold" if bold else "Regular")
        + ".ttc"
    )
    return ImageFont.truetype(path, size, index=2)


def make_fixed_model(m_base: mj.MjModel, kd_vec: np.ndarray) -> mj.MjModel:
    spec = mj.MjSpec.from_file(str(UP / XML))
    for key in list(spec.keys):
        spec.delete(key)
    spec.delete(spec.joint("floating_base"))
    fixed = spec.compile()
    fixed.dof_armature[:] = m_base.dof_armature[6:]
    fixed.dof_damping[:] = m_base.dof_damping[6:] + kd_vec
    fixed.dof_frictionloss[:] = 0.0
    fixed.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
    fixed.opt.timestep = 0.0005
    fixed.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    return fixed


def scene_01_open_vs_closed():
    """Foot impulse: open-loop (0 PD) vs training PD side-by-side waveform on fixed torso."""
    m, d, names, kp_t, kd_t, _ = assemble(UP, False, (), False)
    support(m, d, "fixture", names)
    q0 = d.qpos.copy()

    def sim(opened: bool):
        fixed = make_fixed_model(m, np.zeros(23) if opened else kd_t[6:])
        st = mj.MjData(fixed)
        st.qpos[:] = q0[7:]
        mj.mj_forward(fixed, st)
        preload = st.qfrc_bias.copy()
        site = fixed.site("left_foot")
        p0 = st.site_xpos[site.id].copy()
        steps = 3201  # 1.6 s
        t = np.arange(steps) * fixed.opt.timestep
        motion = np.zeros((steps, m.nv))
        foot_mm = np.zeros(steps)
        kpv = np.zeros(23) if opened else kp_t[6:]
        for a, ts in enumerate(t):
            x = st.qpos - q0[7:]
            motion[a, 6:] = x
            st.qfrc_applied[:] = preload - kpv * x
            mj.mj_fwdPosition(fixed, st)
            p = st.site_xpos[site.id]
            foot_mm[a] = (p[0] - p0[0]) * 1000.0
            if ts < 0.04:
                force = np.array([2.0 * np.sin(np.pi * ts / 0.04), 0.0, 0.0])
                mj.mj_applyFT(fixed, st, force, np.zeros(3), p, site.bodyid[0], st.qfrc_applied)
            mj.mj_step(fixed, st)
        return t, motion, foot_mm

    t, mot_open, foot_open = sim(True)
    _, mot_pd, foot_pd = sim(False)
    return m, d, {
        "badge": "场景 01 / 04 · 开环 vs 闭环",
        "title": "脚底受冲击：开环飘摆 vs 闭环稳住",
        "subtitle": "躯干吊装固定 · 左脚 2 N 半正弦 40 ms · 辨识 PACE 阻尼",
        "q0": q0,
        "t": t,
        "motion": mot_open,  # animate the dramatic open-loop response
        "scale": 6.0,
        "cam": (238, -8, 1.08, [-0.05, 0.0, 0.34]),
        "unit": "mm",
        "curves": [
            ("开环 (无PD) 脚底位移", foot_open, CORAL),
            ("闭环训练 PD 脚底位移", foot_pd, MINT),
        ],
        "note": "开环峰值 10.3 mm（靠物理阻尼慢衰减）；闭环 PD 峰值 2.7 mm（缩减 74%）",
        "slow": "3.1× 慢放 · 3D 姿态偏移放大 6×（开环）",
    }


def scene_02_hip_knee_resonance():
    """3.0 Hz hip_pitch excitation showing asymmetric left vs right knee coupled response."""
    m, d, names, kp_t, kd_t, _ = assemble(UP, False, (), False)
    support(m, d, "fixture", names)
    q0 = d.qpos.copy()
    fixed = make_fixed_model(m, kd_t[6:])
    st = mj.MjData(fixed)
    st.qpos[:] = q0[7:]
    mj.mj_forward(fixed, st)
    preload = st.qfrc_bias.copy()
    steps = 4001  # 2.0 s -> 6 cycles at 3.0 Hz
    t = np.arange(steps) * fixed.opt.timestep
    motion = np.zeros((steps, m.nv))
    lh_i = names.index("left_hip_pitch") - 6
    rh_i = names.index("right_hip_pitch") - 6
    lk_i = names.index("left_knee") - 6
    rk_i = names.index("right_knee") - 6
    hip_cmd = np.deg2rad(5.0) * np.sin(2 * np.pi * 3.0 * t)
    lk_deg = np.zeros(steps)
    rk_deg = np.zeros(steps)
    for a in range(steps):
        q_des = q0[7:].copy()
        q_des[lh_i] += hip_cmd[a]
        q_des[rh_i] -= hip_cmd[a]
        st.qfrc_applied[:] = preload + kp_t[6:] * (q_des - st.qpos)
        motion[a, 6:] = st.qpos - q0[7:]
        lk_deg[a] = np.rad2deg(st.qpos[lk_i] - q0[7 + lk_i])
        rk_deg[a] = -np.rad2deg(st.qpos[rk_i] - q0[7 + rk_i])
        mj.mj_step(fixed, st)

    return m, d, {
        "badge": "场景 02 / 04 · 3.0 Hz 腿部耦合共振",
        "title": "髋俯仰激励 → 左右膝非对称共振",
        "subtitle": "3.0 Hz 正弦 ±5° · 右膝阻尼是左膝 3.07 倍",
        "q0": q0,
        "t": t,
        "motion": motion,
        "scale": 3.0,
        "cam": (225, -10, 1.08, [-0.02, 0.0, 0.34]),
        "unit": "°",
        "curves": [
            ("左膝响应 (b=0.108)", lk_deg, AMBER),
            ("右膝响应 (b=0.333)", rk_deg, TEAL),
        ],
        "note": "同样 3.0 Hz 激励，右膝阻尼更大导致幅值明显被压低、相位更滞后 → 易引发偏航",
        "slow": "2.5× 慢放 · 3D 姿态偏移放大 3×",
    }


def scene_03_whole_body_mode():
    """Lowest oscillatory standing whole-body mode with full 2.07 kg head payload."""
    m, d, names, kp_t, kd_t, limits = assemble(UP, False, (), False)
    pts = support(m, d, "stand", names)
    q0 = d.qpos.copy()
    M, C, K, N, _ = linearize(m, d, pts, [], kp_t, kd_t, limits)
    n = len(M)
    A = np.block([[np.zeros_like(M), np.eye(n)], [-np.linalg.solve(M, K), -np.linalg.solve(M, C)]])
    vals, vecs = eig(A)
    # Pick lowest oscillatory mode
    osc = [(z, v) for z, v in zip(vals, vecs[:n].T) if z.imag > 0.5]
    osc.sort(key=lambda item: abs(item[0]))
    z, v = osc[0]
    fn = abs(z) / (2 * np.pi)
    fd = z.imag / (2 * np.pi)
    zeta = -z.real / abs(z)
    full_v = N @ v
    # Normalize mode amplitude so max joint motion is ~3 deg
    max_j = np.max(np.abs(full_v[6:]))
    scale_v = np.deg2rad(3.0) / max_j
    t = np.linspace(0, 2.2, 601)
    motion = np.real(np.exp(z * t[:, None]) * (full_v[None, :] * scale_v))
    # Track torso pitch and left knee
    pitch_deg = np.rad2deg(motion[:, 4])
    lk_deg = np.rad2deg(motion[:, names.index("left_knee")])
    return m, d, {
        "badge": "场景 03 / 04 · 整机站立主导模态",
        "title": f"整机低频振荡模态（{fd:.2f} Hz）",
        "subtitle": f"完整装配 12.33 kg（含头壳 2.07 kg）· fn={fn:.2f} Hz · ζ={zeta:.2f}",
        "q0": q0,
        "t": t,
        "motion": motion,
        "scale": 4.0,
        "cam": (235, -8, 1.25, [0.0, 0.0, 0.36]),
        "unit": "°",
        "curves": [
            ("左膝参与量", lk_deg, AMBER),
            ("躯干俯仰角", pitch_deg, TEAL),
        ],
        "note": "重头壳把整机低频模态拉到 1.1–1.6 Hz，恰好与日常慢走步态基频重合",
        "slow": "2.3× 慢放 · 3D 姿态偏移放大 4×（阻尼自由衰减）",
    }


def scene_04_struct_flex():
    """Assumed lateral shin bending sensitivity mode (10.68 Hz)."""
    m, d, names, ids, v, f = next(flex_cases("lateral"))
    i = ids[int(np.argmax(abs(v[ids])))]
    side = "左" if "left" in names[i] else "右"
    j = names.index(("left" if side == "左" else "right") + "_thigh_bend")
    t = np.linspace(0, 3.0 / f, 601)
    motion = np.cos(2 * np.pi * f * t[:, None]) * v * np.deg2rad(0.1) / v[i]
    return m, d, {
        "badge": "场景 04 / 04 · 结构柔性假设灵敏度",
        "title": f"小腿侧弯振型（假设 {f:.2f} Hz）",
        "subtitle": "非实测！假设大腿 PETG-CF / 小腿 PA12 各 10 N 挠曲 0.3 mm",
        "q0": d.qpos.copy(),
        "t": t,
        "motion": motion,
        "scale": 35.0,
        "cam": (175, -8, 1.10, [-0.04, 0.0, 0.34]),
        "unit": "°",
        "curves": [
            (f"{side}小腿等效弯曲角", np.rad2deg(motion[:, i]), CORAL),
            (f"{side}大腿等效弯曲角", np.rad2deg(motion[:, j]), TEAL),
        ],
        "note": "真实结构刚度待台架实测；脚落地冲击高频谐波 (10–30 Hz) 最容易激起此类弯曲",
        "slow": "18× 慢放 · 3D 弯曲偏移放大 35×",
    }


def render_frame(renderer, m, d, cam, opt, scene, frac: float) -> Image.Image:
    t = scene["t"]
    idx = round((len(t) - 1) * frac)
    d.qpos[:] = scene["q0"]
    mj.mj_integratePos(m, d.qpos, scene["motion"][idx].copy(), scene["scale"])
    mj.mj_forward(m, d)
    az, el, dist, look = scene["cam"]
    cam.azimuth, cam.elevation, cam.distance = az, el, dist
    cam.lookat[:] = look
    renderer.update_scene(d, camera=cam, scene_option=opt)
    sc = renderer.scene
    for gi in range(sc.ngeom):
        g = sc.geoms[gi]
        bname = m.body(m.geom_bodyid[g.objid]).name
        if "knee" in bname or "ankle" in bname:
            g.rgba[:3] = [0.98, 0.72, 0.19]
        elif "hip" in bname:
            g.rgba[:3] = [0.22, 0.74, 0.97]
        elif "head" in bname:
            g.rgba[:3] = [0.95, 0.85, 0.35]
        else:
            g.rgba[:3] = [0.58, 0.66, 0.76]

    pixels = renderer.render()
    pixels[(pixels == 0).all(axis=2)] = [11, 18, 32]
    im = Image.new("RGB", (1280, 720), BG)
    im.paste(Image.fromarray(pixels), (12, 20))
    draw = ImageDraw.Draw(im)

    def txt(x, y, s, size, color="#f1f5f9", bold=False):
        draw.text((x, y), s, fill=color, font=font(size, bold), anchor="lt")

    txt(32, 28, "PIKACHU V038  ·  RESONANCE ANALYSIS", 15, TEAL, True)
    txt(660, 44, scene["badge"], 20, TEAL, True)
    txt(660, 88, scene["title"], 34, "#f8fafc", True)
    txt(660, 146, scene["subtitle"], 19, "#cbd5e1")

    # Live readout
    c0_name, c0_vals, c0_col = scene["curves"][0]
    txt(660, 208, f"t = {t[idx]:.3f} s", 30, "#f8fafc", True)
    txt(910, 208, f"{c0_vals[idx]:+.3f} {scene['unit']}", 30, c0_col, True)

    # Legend
    for k, (cname, _, ccol) in enumerate(scene["curves"]):
        txt(660 + k * 270, 270, "● " + cname, 18, ccol, True)

    # Waveform plot box
    x0, x1 = 660, 1235
    y_top, y_bot = 315, 520
    y_mid = (y_top + y_bot) // 2
    draw.rounded_rectangle((x0 - 8, y_top - 10, x1 + 8, y_bot + 10), radius=12, fill="#111c2e", outline="#1e293b", width=2)
    draw.line((x0, y_mid, x1, y_mid), fill="#334155", width=2)
    draw.line((x0, y_top + 12, x1, y_top + 12), fill="#1e293b", width=1)
    draw.line((x0, y_bot - 12, x1, y_bot - 12), fill="#1e293b", width=1)

    peak = max(np.max(np.abs(v)) for _, v, _ in scene["curves"])
    peak = max(peak, 1e-6)
    span = (y_bot - y_top) / 2 - 14
    for _, vals, ccol in scene["curves"]:
        xs = x0 + (t / t[-1]) * (x1 - x0)
        ys = y_mid - (vals / peak) * span
        # Ghost full trace
        pts_all = list(zip(xs[::4], ys[::4]))
        draw.line(pts_all, fill="#334155", width=2)
        # Active trace
        if idx > 1:
            pts_cur = list(zip(xs[: idx + 1 : 2], ys[: idx + 1 : 2]))
            draw.line(pts_cur, fill=ccol, width=4)
        draw.ellipse((xs[idx] - 6, ys[idx] - 6, xs[idx] + 6, ys[idx] + 6), fill=ccol)

    txt(x0, 540, "0.00 s", 16, SLATE)
    txt(x1 - 58, 540, f"{t[-1]:.2f} s", 16, SLATE)

    # Bottom insight box
    draw.rounded_rectangle((652, 582, 1243, 668), radius=10, fill="#132238", outline="#1e3a5f", width=2)
    txt(668, 594, "工程师人话结论：" + scene["note"][:30], 17, "#f8fafc", True)
    if len(scene["note"]) > 30:
        txt(668, 622, scene["note"][30:], 17, "#cbd5e1")
    txt(660, 682, scene["slow"], 15, SLATE)
    return im


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    mp4_path = OUT / "resonance-analysis.mp4"
    opt = mj.MjvOption()
    opt.geomgroup[3] = 0
    opt.sitegroup[:] = 0
    cam = mj.MjvCamera()

    scenes = [
        scene_01_open_vs_closed(),
        scene_02_hip_knee_resonance(),
        scene_03_whole_body_mode(),
        scene_04_struct_flex(),
    ]

    cmd = [
        "ffmpeg", "-v", "error", "-y",
        "-f", "rawvideo", "-pix_fmt", "rgb24",
        "-s", "1280x720", "-r", str(FPS),
        "-i", "-",
        "-c:v", "libx264", "-threads", "4",
        "-pix_fmt", "yuv420p", "-crf", "22",
        "-movflags", "+faststart",
        str(mp4_path),
    ]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as enc:
        for i, (m, d, scene) in enumerate(scenes, 1):
            print(f"Rendering scene {i}/4: {scene['title']}", flush=True)
            m.vis.quality.offsamples = 1
            m.vis.global_.offwidth = 620
            m.vis.global_.offheight = 680
            m.vis.headlight.ambient[:] = 0.48
            m.vis.headlight.diffuse[:] = 0.65
            with mj.Renderer(m, 680, 620) as renderer:
                for frac in np.linspace(0.0, 1.0, N_FRAMES):
                    im = render_frame(renderer, m, d, cam, opt, scene, float(frac))
                    enc.stdin.write(im.tobytes())
        enc.stdin.close()
        if enc.wait():
            raise RuntimeError("ffmpeg encoding failed")
    print(f"Saved {mp4_path} ({mp4_path.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
