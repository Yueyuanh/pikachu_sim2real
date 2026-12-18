#!/usr/bin/env python3
"""生成 02-real2sim-pace/docs/images/ 全部 6 张高分辨率工程操作示意图。

结合 MuJoCo EGL 离屏 3D 渲染（真实 Pikachu V038 CAD 模型）与 2x 超采样 PIL 矢量标注
（Noto Sans CJK SC），确保 3D 姿态、关节正方向、限位偏置原理与安全流程一目了然。

用法（建议使用 mjlab_pikachu venv 以启用 MuJoCo 3D 渲染）：
    MUJOCO_GL=egl /home/finnox/Pikachu/PikachuRobot/pikachu_playground/mjlab_pikachu/.venv/bin/python \
        02-real2sim-pace/scripts/generate_pace_diagrams.py
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont

_PACE_DIR = Path(__file__).resolve().parent.parent
if str(_PACE_DIR) not in sys.path:
    sys.path.insert(0, str(_PACE_DIR))

from common.config import load_pace_config  # noqa: E402

OUT_DIR = _PACE_DIR / "docs" / "images"
OUT_DIR.mkdir(parents=True, exist_ok=True)

FONT_BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
FONT_MED = "/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc"
FONT_REG = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
CJK_IDX = 2
SCALE = 2

C = {
    "bg": "#F8FAFC",
    "white": "#FFFFFF",
    "border": "#CBD5E1",
    "border_light": "#E2E8F0",
    "ink": "#0F172A",
    "muted": "#475569",
    "subtle": "#64748B",
    "blue": "#2563EB",
    "blue_bg": "#EFF6FF",
    "blue_bd": "#93C5FD",
    "teal": "#0D9488",
    "teal_bg": "#F0FDFA",
    "teal_bd": "#5EEAD4",
    "indigo": "#4F46E5",
    "indigo_bg": "#EEF2FF",
    "indigo_bd": "#A5B4FC",
    "amber": "#D97706",
    "amber_bg": "#FFFBEB",
    "amber_bd": "#FCD34D",
    "rose": "#E11D48",
    "rose_bg": "#FFF1F2",
    "rose_bd": "#FDA4AF",
    "purple": "#7C3AED",
    "purple_bg": "#F5F3FF",
    "purple_bd": "#C4B5FD",
    "emerald": "#059669",
    "emerald_bg": "#ECFDF5",
    "emerald_bd": "#6EE7B7",
    "slate_bg": "#F1F5F9",
    "dark": "#1E293B",
}


def s(v: float) -> int:
    return int(round(v * SCALE))


def font(size: int, weight: str = "regular") -> ImageFont.FreeTypeFont:
    p = {"bold": FONT_BOLD, "medium": FONT_MED, "regular": FONT_REG}[weight]
    return ImageFont.truetype(p, s(size), index=CJK_IDX)


def new_canvas(w: int, h: int, title: str, subtitle: str) -> tuple[Image.Image, ImageDraw.ImageDraw]:
    img = Image.new("RGB", (s(w), s(h)), C["bg"])
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, s(w), s(8)], fill=C["blue"])
    draw.rectangle([s(w * 0.68), 0, s(w), s(8)], fill=C["teal"])
    draw.text((s(40), s(24)), title, font=font(25, "bold"), fill=C["ink"])
    draw.text((s(40), s(60)), subtitle, font=font(13, "regular"), fill=C["muted"])
    draw.line([s(40), s(88), s(w - 40), s(88)], fill=C["border_light"], width=s(1.5))
    return img, draw


def save_canvas(img: Image.Image, filename: str) -> Path:
    w, h = img.size
    out = img.resize((w // SCALE, h // SCALE), Image.Resampling.LANCZOS)
    path = OUT_DIR / filename
    out.save(path, format="PNG", optimize=True)
    print(f"[OK] {path} ({out.size[0]}x{out.size[1]})")
    return path


def rrect(
    draw: ImageDraw.ImageDraw,
    box: tuple[float, float, float, float],
    radius: float = 10,
    fill: str = "#FFFFFF",
    outline: str | None = None,
    width: float = 1.5,
    shadow: bool = False,
) -> None:
    x1, y1, x2, y2 = box
    if shadow:
        draw.rounded_rectangle(
            [s(x1 + 2.5), s(y1 + 3.5), s(x2 + 2.5), s(y2 + 3.5)],
            radius=s(radius),
            fill="#E2E8F0",
        )
    draw.rounded_rectangle(
        [s(x1), s(y1), s(x2), s(y2)],
        radius=s(radius),
        fill=fill,
        outline=outline,
        width=s(width) if outline else 0,
    )


def arrow(
    draw: ImageDraw.ImageDraw,
    p1: tuple[float, float],
    p2: tuple[float, float],
    color: str = "#334155",
    width: float = 2.2,
    head: float = 9.0,
) -> None:
    x1, y1 = s(p1[0]), s(p1[1])
    x2, y2 = s(p2[0]), s(p2[1])
    draw.line([x1, y1, x2, y2], fill=color, width=s(width))
    ang = math.atan2(y2 - y1, x2 - x1)
    hl = s(head)
    a1 = ang + math.pi * 0.82
    a2 = ang - math.pi * 0.82
    draw.polygon(
        [(x2, y2), (x2 + hl * math.cos(a1), y2 + hl * math.sin(a1)), (x2 + hl * math.cos(a2), y2 + hl * math.sin(a2))],
        fill=color,
    )


def text_centered(draw: ImageDraw.ImageDraw, cx: float, cy: float, txt: str, fnt, fill: str) -> None:
    bb = draw.textbbox((0, 0), txt, font=fnt)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    draw.text((s(cx) - tw / 2, s(cy) - th / 2 - bb[1]), txt, font=fnt, fill=fill)


# ---------------------------------------------------------------------------
# MuJoCo V038 3D Renderer (clean studio look)
# ---------------------------------------------------------------------------


def _build_v038_render_model(cfg):
    import mujoco

    mjlab_repo = Path(cfg.pace_cfg["mjlab"]["repo_path"])
    xml_path = mjlab_repo / cfg.pace_cfg["mjlab"]["v038_xml_rel"]
    root = ET.fromstring(xml_path.read_text(encoding="utf-8"))
    compiler = root.find("compiler")
    if compiler is not None:
        compiler.set("meshdir", str((xml_path.parent.parent / "meshes").resolve()))

    # Add nice studio visual settings and subtle color accents by limb
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "rgba", haze="0.96 0.97 0.99 1")
    ET.SubElement(visual, "global", offwidth="1200", offheight="1200")
    ET.SubElement(visual, "headlight", ambient="0.52 0.54 0.58", diffuse="0.65 0.65 0.65", specular="0.2 0.2 0.2")

    world = root.find("worldbody")
    assert world is not None
    ET.SubElement(world, "light", pos="1.5 -1.2 2.2", dir="-0.5 0.4 -0.8", diffuse="0.7 0.7 0.7", castshadow="false")
    ET.SubElement(world, "light", pos="-1.2 1.4 1.8", dir="0.4 -0.5 -0.7", diffuse="0.4 0.42 0.48", castshadow="false")

    base = root.find('./worldbody/body[@name="base_link"]')
    assert base is not None
    base.set("pos", "0 0 0.65")
    for fj in list(base.findall("freejoint")):
        base.remove(fj)
    for kf in list(root.findall("keyframe")):
        root.remove(kf)

    limb_rgba = {
        "base_link": "0.95 0.80 0.22 1",
        "head_": "0.98 0.84 0.24 1",
        "tail_": "0.85 0.52 0.16 1",
        "left_arm_": "0.24 0.53 0.88 1",
        "left_elbow": "0.24 0.53 0.88 1",
        "right_arm_": "0.14 0.64 0.58 1",
        "right_elbow": "0.14 0.64 0.58 1",
        "left_hip_": "0.32 0.44 0.82 1",
        "left_knee": "0.32 0.44 0.82 1",
        "left_ankle": "0.20 0.30 0.62 1",
        "right_hip_": "0.16 0.56 0.50 1",
        "right_knee": "0.16 0.56 0.50 1",
        "right_ankle": "0.10 0.40 0.36 1",
    }

    for geom in root.iter("geom"):
        gname = geom.attrib.get("name", "")
        if "collision" in gname or "foot" in gname:
            geom.set("rgba", "0 0 0 0")
            continue
        for prefix, rgba in limb_rgba.items():
            if gname.startswith(prefix):
                geom.set("rgba", rgba)
                break

    model = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode")).compile()
    return model


def render_v038_pose(
    model,
    joint_pos_by_mjcf: dict[str, float],
    *,
    azimuth: float = 135.0,
    elevation: float = -12.0,
    distance: float = 1.25,
    lookat: tuple[float, float, float] = (0.0, 0.0, 0.72),
    width: int = 860,
    height: int = 920,
) -> Image.Image:
    import mujoco

    data = mujoco.MjData(model)
    data.qpos[:] = 0.0
    for jname, val in joint_pos_by_mjcf.items():
        jid = model.joint(jname).id
        data.qpos[model.jnt_qposadr[jid]] = float(val)
    mujoco.mj_forward(model, data)

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat
    cam.distance = distance
    cam.azimuth = azimuth
    cam.elevation = elevation

    opt = mujoco.MjvOption()
    opt.geomgroup[2] = 1
    opt.geomgroup[3] = 0

    with mujoco.Renderer(model, height=height, width=width) as renderer:
        renderer.update_scene(data, camera=cam, scene_option=opt)
        rgb = renderer.render()

    # Replace dark MuJoCo background with clean light card background (#F8FAFC)
    arr = rgb.copy()
    bg_mask = (arr[:, :, 0] < 12) & (arr[:, :, 1] < 12) & (arr[:, :, 2] < 12)
    arr[bg_mask] = np.array([248, 250, 252], dtype=np.uint8)
    return Image.fromarray(arr)


# ---------------------------------------------------------------------------
# Diagram 1: Hanging Rig & 3 Key V038 Poses
# ---------------------------------------------------------------------------


def make_diagram_01_hanging_rig(cfg, mj_model) -> None:
    W, H = 1600, 960
    img, draw = new_canvas(
        W,
        H,
        "01 · Pikachu V038 悬空吊装摆放要求 & 三大关键基准姿态对比",
        "严格区分 URDF 零位 (q=0 直腿T-pose) / 悬空 PACE 中性态 (最小净空 7.50 mm) / 双足默认站立态，严禁把自然垂臂误标为 0°",
    )

    q_zero = {j.mjcf_name: 0.0 for j in cfg.joints}
    q_neutral = {j.mjcf_name: j.chirp_center_rad for j in cfg.joints}
    q_stand = {j.mjcf_name: j.default_pos_rad for j in cfg.joints}

    im_zero = render_v038_pose(mj_model, q_zero, azimuth=145, elevation=-10, distance=1.18, lookat=(0, 0, 0.72), width=760, height=780)
    im_neut = render_v038_pose(mj_model, q_neutral, azimuth=145, elevation=-10, distance=1.18, lookat=(0, 0, 0.72), width=760, height=780)
    im_stand = render_v038_pose(mj_model, q_stand, azimuth=145, elevation=-10, distance=1.18, lookat=(0, 0, 0.72), width=760, height=780)

    cards = [
        (
            40,
            110,
            490,
            675,
            "姿态 A · URDF 零位 (q = 0)",
            "直腿 + 双臂水平平举 (T-pose)",
            C["amber"],
            C["amber_bg"],
            im_zero,
            [
                "• 全部 23 关节 q_robot = 0.00°",
                "• 双腿完全竖直伸直，脚掌严格水平",
                "• ⚠️ 注意：arm_roll=0° 是双臂水平平举！",
                "• 绝不可把双臂自然贴体下垂直接标为 0°",
            ],
        ),
        (
            555,
            110,
            1045,
            675,
            "姿态 B · 悬空 PACE 无干涉中性态（推荐）",
            "实测 234 对真实 STL 全程最小净空 7.50 mm",
            C["blue"],
            C["blue_bg"],
            im_neut,
            [
                "• 头部：抬头 pitch=-13°, roll=+1° (远离身体)",
                "• 双臂：向下外展 left -30° / right +30° (绝不撞头)",
                "• 双腿：微外展 ±5° + 微屈膝 ±20° + 踝 ±5°",
                "• 尾巴：tail_pitch=-28° 居中悬空无遮挡",
            ],
        ),
        (
            1070,
            110,
            1560,
            675,
            "姿态 C · 双足默认站立态 (BIPED)",
            "仅作对照参考，PACE 悬空扫频请使用姿态 B",
            C["teal"],
            C["teal_bg"],
            im_stand,
            [
                "• hip_pitch ±21.5°, knee ±40.7°, ankle ∓19.3°",
                "• arm_roll 贴体下垂 ∓53.0° (接近下垂限位)",
                "• 脚掌底面保持水平 (离躯干 22.5 cm)",
                "• Stage 05 地面站立阶段才切入此姿态",
            ],
        ),
    ]

    for x1, y1, x2, y2, title, sub, col, col_bg, im, bullets in cards:
        rrect(draw, (x1, y1, x2, y2), radius=12, fill=C["white"], outline=C["border"], shadow=True)
        rrect(draw, (x1 + 12, y1 + 12, x2 - 12, y1 + 66), radius=8, fill=col_bg, outline=col, width=1.4)
        draw.text((s(x1 + 24), s(y1 + 19)), title, font=font(15, "bold"), fill=col)
        draw.text((s(x1 + 24), s(y1 + 43)), sub, font=font(11, "regular"), fill=C["muted"])

        # Paste 3D render
        box_w = s(x2 - x1 - 40)
        box_h = s(360)
        im_r = im.resize((box_w, box_h), Image.Resampling.LANCZOS)
        img.paste(im_r, (s(x1 + 20), s(y1 + 78)))

        # Draw gantry / suspension annotation on Card B
        if "姿态 B" in title:
            cx = (x1 + x2) / 2
            # Top gantry beam
            draw.rectangle([s(x1 + 70), s(y1 + 86), s(x2 - 70), s(y1 + 96)], fill=C["dark"])
            draw.line([s(cx - 28), s(y1 + 96), s(cx - 18), s(y1 + 188)], fill=C["rose"], width=s(2.5))
            draw.line([s(cx + 28), s(y1 + 96), s(cx + 18), s(y1 + 188)], fill=C["rose"], width=s(2.5))
            rrect(draw, (cx - 115, y1 + 99, cx + 115, y1 + 123), radius=6, fill=C["rose_bg"], outline=C["rose"], width=1.2)
            text_centered(draw, cx, y1 + 111, "躯干 base_link 刚性吊装/卡箍固定", font(10.5, "bold"), C["rose"])
            # Ground clearance indicator
            gy = y1 + 426
            draw.line([s(x1 + 32), s(gy), s(x2 - 32), s(gy)], fill=C["emerald"], width=s(2.0))
            arrow(draw, (x2 - 64, y1 + 382), (x2 - 64, gy - 2), color=C["emerald"], width=1.8, head=7)
            arrow(draw, (x2 - 64, gy - 2), (x2 - 64, y1 + 382), color=C["emerald"], width=1.8, head=7)
            draw.text((s(x2 - 150), s(y1 + 392)), "脚底离地 >=25cm", font=font(10.5, "bold"), fill=C["emerald"])

        # Bullets
        by = y1 + 448
        for b in bullets:
            is_warn = "⚠️" in b
            draw.text((s(x1 + 22), s(by)), b, font=font(11.5, "bold" if is_warn else "regular"), fill=C["rose"] if is_warn else C["ink"])
            by += 26

    # Bottom physical rig checklist bar
    rrect(draw, (40, 698, 1560, 930), radius=12, fill=C["white"], outline=C["blue_bd"], width=1.6, shadow=True)
    rrect(draw, (54, 710, 1546, 744), radius=8, fill=C["slate_bg"])
    draw.text((s(68), s(717)), "悬空吊装工装与现场摆放 6 项硬性要求（每次通电前逐项打勾确认）", font=font(14, "bold"), fill=C["ink"])

    reqs = [
        ("1. 躯干刚性固定", "必须固定在 base_link 躯干核心框架（严禁只吊脖子/头部或挂在手臂上！）；\n底座配重稳固，扫频 2.5 Hz 时机身晃动 < 3 mm。"),
        ("2. 立体安全净空", "脚底离地/台面 >= 25 cm（推荐 base_link 距地 65 cm）；\n左右/前后半径 >= 45 cm 无桌角、支架立柱和杂物。"),
        ("3. 线束松弛防拉扯", "电源线与两路 USB2CANFD_D 线束从躯干后/上方引出并加应力释放卡扣，\n留足 25 cm 松弛弧度，不与大头、尾巴、大腿缠绕。"),
        ("4. 独立硬急停开关", "24V 主供电必须串联触手可及的机械急停拍钮或空气开关\n（软件 Esc/Ctrl+C 仅作第二道防线，不可替代物理断电！）。"),
        ("5. 双 CAN 拓扑核对", "核对两台 USB2CANFD_D 均已刷 V2 固件：\ncan_lower (B0CA..E98) ch0左腿/ch1右腿；can_upper (9873..CE7) ch0左臂/ch1右臂+头。"),
        ("6. 电源与限流保护", "台架首测强烈推荐使用可调直流稳压电源（24.0 V，L2 限流 5~8 A；\nL4 半身限流 15~20 A），严禁无保护直接大倍率电池盲测。"),
    ]
    for idx, (k, desc) in enumerate(reqs):
        col_i = idx % 2
        row_i = idx // 2
        rx = 64 + col_i * 755
        ry = 758 + row_i * 54
        rrect(draw, (rx, ry, rx + 168, ry + 36), radius=6, fill=C["blue_bg"], outline=C["blue_bd"], width=1.0)
        text_centered(draw, rx + 84, ry + 18, k, font(11.5, "bold"), C["blue"])
        lines = desc.split("\n")
        draw.text((s(rx + 180), s(ry + 1)), lines[0], font=font(11, "regular"), fill=C["ink"])
        if len(lines) > 1:
            draw.text((s(rx + 180), s(ry + 19)), lines[1], font=font(11, "regular"), fill=C["ink"])

    save_canvas(img, "01_hanging_rig_and_poses.png")


# ---------------------------------------------------------------------------
# Diagram 2: 23 Joint Axes, CAN IDs & Mirror Directions
# ---------------------------------------------------------------------------


def make_diagram_02_joint_axes(cfg, mj_model) -> None:
    W, H = 1600, 1020
    img, draw = new_canvas(
        W,
        H,
        "02 · Pikachu V038 全机 23 关节拓扑、CAN ID 与 URDF 正方向 (+) 对照图",
        "全部正方向经 MuJoCo V038 FK 实测校验（base_link 系：+X 朝前、+Y 朝机器人左侧、+Z 朝上）；⚠️ 红色标记为左右镜像反号/易错关节",
    )

    q_neutral = {j.mjcf_name: j.chirp_center_rad for j in cfg.joints}
    im_front = render_v038_pose(mj_model, q_neutral, azimuth=180, elevation=-5, distance=1.12, lookat=(0, 0, 0.72), width=620, height=740)
    im_side = render_v038_pose(mj_model, q_neutral, azimuth=90, elevation=-5, distance=1.18, lookat=(-0.03, 0, 0.72), width=520, height=740)

    # Left: 3D Front + Side renders
    rrect(draw, (40, 108, 660, 620), radius=12, fill=C["white"], outline=C["border"], shadow=True)
    draw.text((s(58), s(118)), "正面视图（面向机器人：图左=机器人右侧，图右=机器人左侧）", font=font(12, "bold"), fill=C["ink"])
    img.paste(im_front.resize((s(320), s(380)), Image.Resampling.LANCZOS), (s(50), s(148)))
    img.paste(im_side.resize((s(265), s(380)), Image.Resampling.LANCZOS), (s(382), s(148)))
    draw.text((s(155), s(536)), "正面 (+Y 向右)", font=font(11.5, "medium"), fill=C["muted"])
    draw.text((s(455), s(536)), "左侧面 (+X 向右, +Z 向上)", font=font(11.5, "medium"), fill=C["muted"])

    # Legend box inside left panel
    rrect(draw, (54, 566, 646, 608), radius=8, fill=C["slate_bg"])
    legends = [
        (72, "DM4310P (10:1 · 12.5/30/10)", C["blue"]),
        (250, "DM4310 (10:1 · 12.5/30/10)", C["teal"]),
        (425, "DM3507 (7:1 · 12.566/50/5 ⚠️)", C["amber"]),
    ]
    for lx, ltxt, lcol in legends:
        draw.ellipse([s(lx), s(581), s(lx + 12), s(593)], fill=lcol)
        draw.text((s(lx + 18), s(579)), ltxt, font=font(10.5, "bold"), fill=lcol)

    # Coordinate frame card under renders
    rrect(draw, (40, 636, 660, 990), radius=12, fill=C["white"], outline=C["rose_bd"], width=1.6, shadow=True)
    rrect(draw, (54, 648, 646, 682), radius=8, fill=C["rose_bg"])
    draw.text((s(68), s(655)), "⚠️ 现场标定最容易搞反的 5 组镜像 / 特殊正方向（务必逐条核对！）", font=font(13, "bold"), fill=C["rose"])

    traps = [
        ("1. 左右髋 Pitch 与膝/踝完全反号", "左腿：hip_pitch(+前抬)、knee(+后屈)、ankle(+下踩)；\n右腿：hip_pitch(+后摆!)、knee(+前伸!)、ankle(+上勾!) —— 右腿正常前迈/屈膝为负值！"),
        ("2. 左右髋 Roll 同轴 (+X)，故外展反号", "left_hip_roll 外展为 +（安全框 [-5°, +14°]）；\nright_hip_roll 外展为 -（安全框 [-14°, +5°]），严禁内收超 6.8° 夹躯干！"),
        ("3. 左右臂 Roll 同轴 (+X)，q=0 是平举", "left_arm_roll 上抬撞头为 +、下垂贴体为 -（中性 -30°）；\nright_arm_roll 下垂贴体为 +、上抬撞头为 -（中性 +30°）！"),
        ("4. 头部 Pitch/Roll 严禁越界", "head_pitch(+向前低头 > +15° 撞胸!)，后仰抬头为 -（安全 [-35°, +10°]）；\nhead_roll(+向右歪头)，左右不对称（安全 [-10°, +12°]）！"),
        ("5. DM3507 (0x33/0x43) 独立 MIT 量程", "左右 arm_yaw 减速比 7:1，量程 12.566 / 50 / 5，混用 DM4310 量程会 2 倍力矩过冲！"),
    ]
    ty = 694
    for title, body in traps:
        draw.text((s(60), s(ty)), title, font=font(12, "bold"), fill=C["ink"])
        draw.text((s(72), s(ty + 19)), body, font=font(10.5, "regular"), fill=C["muted"])
        ty += 58

    # Right side: Complete 23-joint reference table
    rrect(draw, (680, 108, 1560, 990), radius=12, fill=C["white"], outline=C["border"], shadow=True)
    rrect(draw, (692, 120, 1548, 154), radius=8, fill=C["dark"])
    cols = [(702, "关节名"), (860, "ID"), (944, "型号"), (1026, "XML轴"), (1105, "URDF 正方向 (+) 物理动作 (FK 实测)")]
    for cx, ctxt in cols:
        draw.text((s(cx), s(128)), ctxt, font=font(11.5, "bold"), fill=C["white"])

    row_y = 162
    row_h = 35.2
    mirror_warn = {
        "right_hip_pitch", "right_hip_roll", "right_knee", "right_ankle_pitch",
        "left_arm_roll", "right_arm_roll", "right_arm_pitch", "head_pitch", "head_roll",
    }
    for idx, j in enumerate(cfg.joints):
        bg = C["rose_bg"] if j.name in mirror_warn else (C["slate_bg"] if idx % 2 == 1 else C["white"])
        draw.rectangle([s(694), s(row_y), s(1546), s(row_y + row_h - 1)], fill=bg)
        act_col = (
            C["blue"] if j.actuator == "DM4310P"
            else (C["teal"] if j.actuator == "DM4310" else (C["amber"] if j.actuator == "DM3507" else C["purple"]))
        )
        draw.text((s(702), s(row_y + 8)), j.name, font=font(10.8, "bold"), fill=C["ink"])
        draw.text((s(858), s(row_y + 8)), j.id_label, font=font(10.2, "medium"), fill=C["muted"])
        draw.text((s(944), s(row_y + 8)), j.actuator.replace("DSPOWER_", ""), font=font(10.2, "bold"), fill=act_col)
        ax_str = f"({j.xml_axis[0]:+d},{j.xml_axis[1]:+d},{j.xml_axis[2]:+d})"
        draw.text((s(1024), s(row_y + 8)), ax_str, font=font(10.2, "regular"), fill=C["subtle"])
        motion = j.positive_motion_zh
        draw.text(
            (s(1105), s(row_y + 8)),
            motion,
            font=font(10.5, "bold" if j.name in mirror_warn else "regular"),
            fill=C["rose"] if j.name in mirror_warn else C["ink"],
        )
        row_y += row_h

    save_canvas(img, "02_joint_axes_and_directions.png")


# ---------------------------------------------------------------------------
# Diagram 3: Stop-Based Zero Calibration & Offset Math
# ---------------------------------------------------------------------------


def make_diagram_03_zero_calibration() -> None:
    W, H = 1600, 960
    img, draw = new_canvas(
        W,
        H,
        "03 · 机械硬限位卡零点 vs URDF 零点偏置与正负方向换算原理图",
        "解决「机械靠硬限位高精度卡零，但 URDF/XML 零位在直腿/平臂处」的坐标系偏置与方向对齐问题",
    )

    # Top-left: Geometric illustration using Left Knee [-30°, +90°]
    rrect(draw, (40, 108, 790, 560), radius=12, fill=C["white"], outline=C["border"], shadow=True)
    rrect(draw, (54, 120, 776, 156), radius=8, fill=C["blue_bg"])
    draw.text((s(68), s(128)), "实例解剖：以左膝 left_knee [-30°, +90°] 靠前伸硬限位卡零点为例", font=font(14, "bold"), fill=C["blue"])

    # Draw schematic leg pivot
    px, py = 250, 265
    # Thigh vertical
    draw.line([s(px), s(180), s(px), s(py)], fill=C["dark"], width=s(10))
    draw.ellipse([s(px - 14), s(py - 14), s(px + 14), s(py + 14)], fill=C["blue"], outline=C["white"], width=s(2.5))
    draw.text((s(px - 75), s(195)), "大腿\n(基准)", font=font(11, "bold"), fill=C["dark"])

    # Three shin positions:
    # 1) Hard stop (-30 deg = front extension, to the right +X)
    L = 148
    for ang_deg, col, lbl, dash in [
        (-30, C["rose"], "① 机械硬限位\nq_ref_urdf = -30°\n(手抵此处标定)", False),
        (0, C["emerald"], "② URDF 零位\nq_robot = 0°\n(直腿基准)", False),
        (20, C["blue"], "③ 悬空中性态\nq_robot = +20°", False),
        (80, C["subtle"], "④ 安全屈膝上限\n+80° (硬限+90°)", False),
    ]:
        # Straight down is 90 deg in image coords; +angle bends backward (left in +X-right view)
        rad = math.radians(90 + ang_deg)
        ex = px + L * math.cos(rad)
        ey = py + L * math.sin(rad)
        draw.line([s(px), s(py), s(ex), s(ey)], fill=col, width=s(6 if ang_deg in (-30, 0) else 3.5))
        draw.ellipse([s(ex - 6), s(ey - 6), s(ex + 6), s(ey + 6)], fill=col)

    # Hard stop bumper block
    draw.rectangle([s(px + 48), s(py + 82), s(px + 68), s(py + 104)], fill=C["rose"])
    draw.text((s(px + 74), s(py + 84)), "① 机械硬限位挡块\nq_ref_urdf = -30.0°\n(若发0xFE则\n q_motor = 0°)", font=font(10.5, "bold"), fill=C["rose"])
    draw.text((s(px - 22), s(py + 162)), "② URDF 0°\n(直腿竖直)", font=font(11, "bold"), fill=C["emerald"])
    draw.text((s(px - 170), s(py + 135)), "③ 悬空中性\n   +20°", font=font(11, "bold"), fill=C["blue"])
    draw.text((s(px - 185), s(py - 8)), "④ 屈膝上限\n   +80°", font=font(10.5, "medium"), fill=C["subtle"])

    # Positive direction arc
    draw.arc([s(px - 72), s(py - 72), s(px + 72), s(py + 72)], start=60, end=155, fill=C["blue"], width=s(2.5))
    draw.text((s(px - 108), s(py + 70)), "URDF (+)", font=font(11, "bold"), fill=C["blue"])

    # Side-by-side number line comparing s=+1 vs s=-1
    rrect(draw, (480, 175, 772, 542), radius=10, fill=C["slate_bg"], outline=C["border"])
    draw.text((s(494), s(188)), "两种电机装向的偏置对比（限位处 q_m=0）", font=font(12, "bold"), fill=C["ink"])

    cases = [
        ("情况 1 · 正装 (direction = +1)", "手掰向后屈膝(+)时电机读数增大", C["emerald"], "+30.0° (+0.5236 rad)", "0.0°", "+30.0°", "+50.0°"),
        ("情况 2 · 反装 (direction = -1)", "手掰向后屈膝(+)时电机读数减小", C["amber"], "-30.0° (-0.5236 rad)", "0.0°", "-30.0°", "-50.0°"),
    ]
    cy = 220
    for ctitle, csub, ccol, mzero, at_stop, at_zero, at_neut in cases:
        rrect(draw, (494, cy, 758, cy + 148), radius=8, fill=C["white"], outline=ccol, width=1.4)
        draw.text((s(506), s(cy + 8)), ctitle, font=font(11.5, "bold"), fill=ccol)
        draw.text((s(506), s(cy + 27)), csub, font=font(10.2, "regular"), fill=C["muted"])
        draw.text((s(506), s(cy + 49)), f"motor_zero = 0 - ({'+' if '+1' in ctitle else '-'}1)×(-30°) = {mzero}", font=font(10.2, "bold"), fill=C["ink"])
        draw.text((s(506), s(cy + 74)), f"• 在硬限位 (-30°) : q_motor = {at_stop}", font=font(10.2, "regular"), fill=C["rose"])
        draw.text((s(506), s(cy + 96)), f"• 去 URDF 0° 直腿 : q_motor = {at_zero}", font=font(10.2, "regular"), fill=C["emerald"])
        draw.text((s(506), s(cy + 118)), f"• 去中性态 (+20°) : q_motor = {at_neut}", font=font(10.2, "regular"), fill=C["blue"])
        cy += 162

    # Top-right: Exact unified math formula box
    rrect(draw, (810, 108, 1560, 560), radius=12, fill=C["white"], outline=C["indigo_bd"], width=1.6, shadow=True)
    rrect(draw, (824, 120, 1546, 156), radius=8, fill=C["indigo_bg"])
    draw.text((s(838), s(128)), "唯一统一换算公式（kinematics_map.py · 全程 Stage 02~05 共用）", font=font(14, "bold"), fill=C["indigo"])

    fblocks = [
        ("① 由参考限位/工装计算 URDF 零位对应的电机角（标定公式）", C["amber_bg"], C["amber"], [
            "motor_zero_rad  =  q_motor_at_ref  -  direction × q_ref_urdf",
            "  • 若在该限位发了 0xFE 写电机零点，则 q_motor_at_ref = 0",
            "  • 推荐默认不写 0xFE（纯软件偏置），免改电机 Flash 更安全可逆！",
        ]),
        ("② 双限位自动解算法（同时算出 direction + motor_zero_rad + 行程校验）", C["teal_bg"], C["teal"], [
            "direction       =  sign( q_motor_high - q_motor_low )",
            "motor_zero_rad  =  0.5*(q_m_low + q_m_high) - direction × 0.5*(q_u_low + q_u_high)",
            "  • 自动核对 |q_m_high - q_m_low| 与 XML 总行程差值（>5° 立即报警！）",
        ]),
        ("③ 运行时双向映射（读回 Motor → Robot；下发 Robot → Motor）", C["blue_bg"], C["blue"], [
            "读回 (Motor → URDF):   q_robot = s × (q_motor - motor_zero_rad),   dq_r = s·dq_m,   tau_r = s·tau_m",
            "下发 (URDF → Motor):   q_motor_des = motor_zero_rad + s × q_robot_des,   dq_m = s·dq_r,   tau_m = s·tau_r",
            "开机自检防呆门禁   :   检查 q_robot ∈ [xml_min - 8°, xml_max + 8°]，掉零/标错直接拒绝使能！",
        ]),
    ]
    fy = 172
    for ft, fbg, fcol, lines in fblocks:
        bh = 114
        rrect(draw, (826, fy, 1544, fy + bh), radius=9, fill=fbg, outline=fcol, width=1.3)
        draw.text((s(840), s(fy + 8)), ft, font=font(12, "bold"), fill=fcol)
        ly = fy + 33
        for ln in lines:
            draw.text((s(846), s(ly)), ln, font=font(11, "medium" if "=" in ln else "regular"), fill=C["ink"])
            ly += 24
        fy += bh + 14

    # Bottom: 3 Calibration Methods Selection Guide
    rrect(draw, (40, 580, 1560, 930), radius=12, fill=C["white"], outline=C["border"], shadow=True)
    rrect(draw, (54, 592, 1546, 628), radius=8, fill=C["slate_bg"])
    draw.text((s(68), s(600)), "23 关节标定方法分工指南（calibrate_zero_and_dir.py 三模式覆盖全机，全程 0xFD 无力矩手掰）", font=font(14, "bold"), fill=C["ink"])

    methods = [
        (
            "方法 A · 双限位自动法 (dual_stop)",
            "精度最高 (±0.15°) · 自动测方向 + 零偏",
            C["emerald"],
            C["emerald_bg"],
            "适用关节（小行程双向硬限位）：\n"
            "• left/right_hip_roll  [-14.9°, +14.9°]\n"
            "• left/right_hip_yaw   [-14.9°, +14.9°]\n"
            "• left/right_knee      [-30°/+90° 镜像]\n"
            "• left/right_ankle     [-45.3°/+60.2° 镜像]\n\n"
            "操作：轻掰抵下限位回车 → 轻掰抵上限位回车 → 自动完成！",
        ),
        (
            "方法 B · 单限位偏置法 (single_stop)",
            "重复性好 (±0.3°) · 适合单侧安全止挡",
            C["blue"],
            C["blue_bg"],
            "适用关节（仅一侧有安全硬限位）：\n"
            "• left_arm_roll   抵下垂贴体止挡 (-90°)\n"
            "• right_arm_roll  抵下垂贴体止挡 (+90°)\n"
            "• head_pitch      仅抵后仰止挡 (-45°，严禁前顶!)\n"
            "• tail_pitch      抵上翘止挡 (+15°)\n\n"
            "操作：手掰测方向 → 抵安全止挡(可选0xFE) → 算偏置！",
        ),
        (
            "方法 C · 工装/水平仪对零法 (fixture_zero)",
            "适合大行程对称关节与防撞敏感关节",
            C["purple"],
            C["purple_bg"],
            "适用关节（无近端安全止挡）：\n"
            "• left/right_hip_pitch  (铅垂/直腿卡具 0°)\n"
            "• left/right_arm_pitch  (躯干冠状面垂线 0°)\n"
            "• left/right_arm_yaw    (肘轴朝正前 +X 为 0°)\n"
            "• left/right_elbow      (大小臂完全拉直 0°)\n"
            "• head_roll / head_yaw / tail_yaw (水平仪对正 0°)",
        ),
    ]
    mx = 58
    mw = 480
    for mtitle, msub, mcol, mbg, mbody in methods:
        rrect(draw, (mx, 644, mx + mw, 912), radius=10, fill=C["white"], outline=mcol, width=1.6)
        rrect(draw, (mx + 10, 654, mx + mw - 10, 704), radius=7, fill=mbg)
        draw.text((s(mx + 20), s(660)), mtitle, font=font(13, "bold"), fill=mcol)
        draw.text((s(mx + 20), s(682)), msub, font=font(10.8, "medium"), fill=C["muted"])
        by = 716
        for ln in mbody.split("\n"):
            draw.text((s(mx + 20), s(by)), ln, font=font(11.2, "bold" if ln.startswith("操作") or ln.startswith("适用") else "regular"), fill=C["ink"])
            by += 21.5
        mx += mw + 22

    save_canvas(img, "03_zero_calibration_and_stop_offset.png")


# ---------------------------------------------------------------------------
# Diagram 4: 23-Joint Limits, STL Safe Box, Chirp Box & Stop Reference
# ---------------------------------------------------------------------------


def make_diagram_04_joint_limits(cfg) -> None:
    W, H = 1600, 1060
    img, draw = new_canvas(
        W,
        H,
        "04 · Pikachu V038 全机 23 关节限位分层图（XML 硬限 / STL 安全框 / L4 正式扫频 / L2 首动框）",
        "所有安全框均经 234 对真实凹面 STL 净空验证 (>=5 mm)；严禁将 XML 理论限位直接用于悬空扫频或真机部署！",
    )

    # Legend bar
    rrect(draw, (40, 102, 1560, 144), radius=8, fill=C["white"], outline=C["border"])
    leg_items = [
        (60, "#CBD5E1", "XML 理论硬限位 (含自干涉风险区)"),
        (350, "#10B981", "STL >= 5mm 实测安全软限位 (Safe Box)"),
        (670, "#2563EB", "L4/L5 正式 Chirp 扫频区 (0% 碰撞)"),
        (960, "#1E3A8A", "L2 单关节首动 40% 保守区"),
        (1200, "#FFFFFF", "● 悬空中性角   ▲ 推荐限位卡零点"),
    ]
    for lx, lcol, ltxt in leg_items:
        if lcol != "#FFFFFF":
            draw.rectangle([s(lx), s(116), s(lx + 24), s(130)], fill=lcol, outline="#64748B" if lcol == "#CBD5E1" else lcol)
            draw.text((s(lx + 32), s(114)), ltxt, font=font(11.5, "bold"), fill=C["ink"])
        else:
            draw.ellipse([s(lx), s(117), s(lx + 12), s(129)], fill=C["white"], outline=C["blue"], width=s(2))
            draw.text((s(lx + 18), s(114)), "悬空中性角", font=font(11.5, "bold"), fill=C["blue"])
            tx = lx + 125
            draw.polygon([(s(tx), s(116)), (s(tx - 7), s(130)), (s(tx + 7), s(130))], fill=C["rose"])
            draw.text((s(tx + 14), s(114)), "推荐限位卡零点", font=font(11.5, "bold"), fill=C["rose"])

    # Plot region
    plot_x1, plot_x2 = 280, 1290
    plot_y1, plot_y2 = 166, 996
    min_deg, max_deg = -150.0, 150.0

    def deg_to_x(d: float) -> float:
        return plot_x1 + (d - min_deg) / (max_deg - min_deg) * (plot_x2 - plot_x1)

    rrect(draw, (40, 156, 1560, 1030), radius=12, fill=C["white"], outline=C["border"], shadow=True)

    # Vertical grid lines
    for tick in range(-150, 151, 30):
        tx = deg_to_x(tick)
        col = "#94A3B8" if tick == 0 else "#E2E8F0"
        w = 2.0 if tick == 0 else 1.0
        draw.line([s(tx), s(plot_y1), s(tx), s(plot_y2)], fill=col, width=s(w))
        text_centered(draw, tx, plot_y2 + 16, f"{tick:+d}°" if tick != 0 else "0°", font(10.5, "bold" if tick == 0 else "regular"), C["ink"] if tick == 0 else C["subtle"])

    high_risk = {"head_pitch", "head_roll", "left_arm_roll", "right_arm_roll", "left_hip_roll", "right_hip_roll", "right_hip_pitch"}
    row_h = (plot_y2 - plot_y1) / len(cfg.joints)

    for idx, j in enumerate(cfg.joints):
        yc = plot_y1 + (idx + 0.5) * row_h
        if idx % 2 == 1:
            draw.rectangle([s(48), s(yc - row_h / 2), s(1552), s(yc + row_h / 2)], fill="#F8FAFC")

        # Left label
        lbl_col = C["rose"] if j.name in high_risk else C["ink"]
        prefix = "⚠ " if j.name in high_risk else "   "
        draw.text((s(52), s(yc - 9)), f"{prefix}{j.name}", font=font(11.2, "bold" if j.name in high_risk else "medium"), fill=lbl_col)
        draw.text((s(210), s(yc - 8)), j.id_label, font=font(9.8, "regular"), fill=C["subtle"])

        # Bars
        x_lo, x_hi = j.xml_range_deg
        s_lo, s_hi = j.safe_range_deg
        c_ctr = j.chirp_center_deg
        c_amp = j.chirp_amp_deg
        c_lo, c_hi = max(s_lo, c_ctr - c_amp), min(s_hi, c_ctr + c_amp)
        l2_lo, l2_hi = max(s_lo, c_ctr - 0.4 * c_amp), min(s_hi, c_ctr + 0.4 * c_amp)

        # XML bar
        draw.rectangle([s(deg_to_x(x_lo)), s(yc - 10), s(deg_to_x(x_hi)), s(yc + 10)], fill="#CBD5E1")
        # Safe bar
        draw.rectangle([s(deg_to_x(s_lo)), s(yc - 8), s(deg_to_x(s_hi)), s(yc + 8)], fill="#10B981")
        # Chirp bar
        draw.rectangle([s(deg_to_x(c_lo)), s(yc - 5.5), s(deg_to_x(c_hi)), s(yc + 5.5)], fill="#2563EB")
        # L2 bar
        draw.rectangle([s(deg_to_x(l2_lo)), s(yc - 3), s(deg_to_x(l2_hi)), s(yc + 3)], fill="#1E3A8A")

        # Neutral white dot
        cx = deg_to_x(c_ctr)
        draw.ellipse([s(cx - 4.5), s(yc - 4.5), s(cx + 4.5), s(yc + 4.5)], fill=C["white"], outline=C["blue"], width=s(1.6))

        # Recommended stop marker
        ref_deg = math.degrees(j.recommended_ref_urdf_rad)
        rx = deg_to_x(ref_deg)
        if j.recommended_cal_method.startswith("hard_stop"):
            draw.polygon([(s(rx), s(yc - 13)), (s(rx - 5), s(yc - 5)), (s(rx + 5), s(yc - 5))], fill=C["rose"])

        # Right numeric summary
        txt_r = f"安全[{s_lo:+.0f},{s_hi:+.0f}]°  扫频 {c_ctr:+.0f}±{c_amp:.0f}°  Kp={j.test_kp:.0f}"
        draw.text((s(1304), s(yc - 8)), txt_r, font=font(10.2, "regular"), fill=C["muted"])

    save_canvas(img, "04_joint_limits_and_chirp_boxes.png")


# ---------------------------------------------------------------------------
# Diagram 5: 6-Level Progressive Safety Test Stages & Motion Timeline
# ---------------------------------------------------------------------------


def make_diagram_05_safety_stages() -> None:
    W, H = 1600, 960
    img, draw = new_canvas(
        W,
        H,
        "05 · 严禁整机直上：6 级渐进安全测试阶梯（L0 → L5）与单次使能安全时序",
        "每一级必须满足「0 异常、0 干涉、温度/跟踪正常」的过关门禁后，才允许解锁下一级；任何一级触发护栏立即 3×0xFD 急停",
    )

    stages = [
        ("L0 · 离线演练", "--stage L0_offline\n--mock-sim", C["subtle"], C["slate_bg"], "0 实体电机\n验证标定/采集/200Hz重采样/拟合闭环"),
        ("L1 · 只读与标定", "verify_calibration.py\ncalibrate_zero_and_dir.py", C["teal"], C["teal_bg"], "全程 0xFD 无力矩\n核对量程/手掰定方向与限位偏置零点"),
        ("L2 · 单关节首动", "--stage L2_single\n--joints <1颗>", C["blue"], C["blue_bg"], "限 1 关节 · 40% 幅值\n60% Kp · <=1.5 Hz\n验证方向/零点/无抖动"),
        ("L3 · 单肢体分组", "--stage L3_limb\n--group leg_l 等", C["indigo"], C["indigo_bg"], "限 4~5 关节 · 70% 幅值\n85% Kp · <=2.0 Hz\n验证同肢体联动与CAN"),
        ("L4 · 半身正式PACE", "--stage L4_half\nlegs_10 / arms_head_10", C["emerald"], C["emerald_bg"], "10 关节 · 100% Chirp框\n推荐主力 PACE 采集!\n输出正式 chirp_data.pt"),
        ("L5 · 全机联动", "--stage L5_full\n--group dm_20", C["amber"], C["amber_bg"], "20 达妙同步 · 200Hz\n全程净空 >=7.11 mm\n仅 L4 全部通过后启用"),
    ]

    sx = 44
    sw = 236
    gap = 19
    for idx, (stitle, scmd, scol, sbg, sdesc) in enumerate(stages):
        top_y = 210 - idx * 16  # gentle ascending staircase visual
        bot_y = 470
        rrect(draw, (sx, top_y, sx + sw, bot_y), radius=12, fill=C["white"], outline=scol, width=2.0, shadow=True)
        rrect(draw, (sx + 10, top_y + 10, sx + sw - 10, top_y + 46), radius=7, fill=sbg)
        text_centered(draw, sx + sw / 2, top_y + 28, stitle, font(13, "bold"), scol)

        # Command pill
        rrect(draw, (sx + 12, top_y + 56, sx + sw - 12, top_y + 104), radius=6, fill=C["dark"])
        ly = top_y + 64
        for ln in scmd.split("\n"):
            text_centered(draw, sx + sw / 2, ly + 8, ln, font(10.2, "medium"), "#E2E8F0")
            ly += 19

        # Description lines
        dy = top_y + 118
        for ln in sdesc.split("\n"):
            draw.text((s(sx + 16), s(dy)), ln, font=font(11, "regular"), fill=C["ink"])
            dy += 22

        if idx < len(stages) - 1:
            arrow(draw, (sx + sw + 2, 340), (sx + sw + gap - 2, 340), color=C["subtle"], width=2.0, head=7)
        sx += sw + gap

    # Bottom-left: Single-run safe motion waveform profile
    rrect(draw, (40, 500, 960, 930), radius=12, fill=C["white"], outline=C["border"], shadow=True)
    rrect(draw, (54, 512, 946, 546), radius=8, fill=C["blue_bg"])
    draw.text((s(68), s(519)), "单次使能五段式安全轨迹时序（run_excitation.py · 绝不阶跃跳变，结束必经阻尼刹车 + 3×0xFD）", font=font(13, "bold"), fill=C["blue"])

    # Axes for waveform sketch
    gx1, gy1, gx2, gy2 = 90, 575, 920, 840
    draw.line([s(gx1), s(gy2), s(gx2), s(gy2)], fill=C["dark"], width=s(1.6))
    draw.line([s(gx1), s(gy1), s(gx1), s(gy2)], fill=C["dark"], width=s(1.6))

    # Colored phase background bands
    bands = [
        (0.00, 0.24, "#EFF6FF", "① Goto-Neutral\n余弦缓变 3.0s\n(限速 <=0.6rad/s)", C["blue"]),
        (0.24, 0.30, "#F0FDFA", "② Hold\n0.5s", C["teal"]),
        (0.30, 0.78, "#ECFDF5", "③ Safe Chirp 扫频 (0.2→2.5 Hz)\n首尾 0.5s 余弦窗 · 截取此段送 PACE 拟合", C["emerald"]),
        (0.78, 0.91, "#EEF2FF", "④ Return\n回中性 1.5s", C["indigo"]),
        (0.91, 1.00, "#FFF1F2", "⑤ 阻尼\n3×0xFD", C["rose"]),
    ]
    for f0, f1, bcol, blbl, tcol in bands:
        bx1 = gx1 + f0 * (gx2 - gx1)
        bx2 = gx1 + f1 * (gx2 - gx1)
        draw.rectangle([s(bx1), s(gy1), s(bx2), s(gy2)], fill=bcol)
        draw.line([s(bx2), s(gy1), s(bx2), s(gy2)], fill="#CBD5E1", width=s(1))
        text_centered(draw, (bx1 + bx2) / 2, gy1 + 26, blbl.split("\n")[0], font(10.5, "bold"), tcol)
        if "\n" in blbl:
            text_centered(draw, (bx1 + bx2) / 2, gy1 + 46, blbl.split("\n")[1], font(9.5, "regular"), C["muted"])

    # Draw actual smooth curve
    pts = []
    N = 400
    y_start = gy2 - 35
    y_neut = gy1 + 145
    amp_px = 68
    for i in range(N):
        u = i / (N - 1)
        x = gx1 + u * (gx2 - gx1)
        if u < 0.24:
            a = 0.5 * (1 - math.cos(math.pi * u / 0.24))
            y = y_start + a * (y_neut - y_start)
        elif u < 0.30:
            y = y_neut
        elif u < 0.78:
            v = (u - 0.30) / 0.48
            env = 1.0
            if v < 0.12:
                env = 0.5 * (1 - math.cos(math.pi * v / 0.12))
            elif v > 0.88:
                env = 0.5 * (1 - math.cos(math.pi * (1 - v) / 0.12))
            phase = 2 * math.pi * (0.8 * v + 6.5 * v * v)
            y = y_neut - amp_px * env * math.sin(phase)
        elif u < 0.91:
            y = y_neut
        else:
            y = y_neut + 6 * ((u - 0.91) / 0.09)
        pts.append((s(x), s(y)))
    draw.line(pts, fill=C["blue"], width=s(2.6))
    # Neutral dashed line
    draw.line([s(gx1), s(y_neut), s(gx2), s(y_neut)], fill=C["emerald"], width=s(1.2))
    draw.text((s(56), s(y_neut - 8)), "中性", font=font(10, "bold"), fill=C["emerald"])
    draw.text((s(54), s(y_start - 8)), "起点", font=font(10, "bold"), fill=C["muted"])
    draw.text((s(92), s(860)), "▶ 关键防呆：从机器人当前任意实际角 q_init 平滑过渡，绝不“一使能就猛甩向中性态”；仅截取第 ③ 段送入 200 Hz 重采样。", font=font(11.2, "medium"), fill=C["ink"])
    draw.text((s(92), s(888)), "▶ 急停承诺：按 Ctrl+C 或触发任一实时护栏，立即跳入 finally 执行 3×0xFD 失能并回读确认，同时保存黑匣子原始日志排障。", font=font(11.2, "medium"), fill=C["rose"])

    # Bottom-right: 8 Real-time Safety Guardrails
    rrect(draw, (980, 500, 1560, 930), radius=12, fill=C["white"], outline=C["rose_bd"], width=1.6, shadow=True)
    rrect(draw, (994, 512, 1546, 546), radius=8, fill=C["rose_bg"])
    draw.text((s(1008), s(519)), "8 重实时安全护栏（SafetyGuard · 200 Hz 逐帧监控）", font=font(13, "bold"), fill=C["rose"])

    guards = [
        ("① 标定门禁", "verified_direction & verified_zero=false 硬拒绝使能"),
        ("② 开机零点自检", "读回 URDF 角超 XML±8°（掉零/标错）硬拒绝使能"),
        ("③ 双重软限钳位", "轨迹生成 + 下发帧双重锁死在 STL Safe Box 内"),
        ("④ 跟踪发散保护", "|q_des - q_meas| > 18°~25°（防方向反号/卡阻）急停"),
        ("⑤ 速度/力矩保护", "超过测试软限 ×1.35 立即切断力矩"),
        ("⑥ 耦合防撞监控", "实时盯防 head_pitch/roll 与 arm_roll 撞头禁区"),
        ("⑦ 温度/故障保护", "MOS>=68°C / 线圈>=78°C / 硬件 ERR>=0x8 立即停机"),
        ("⑧ 通信断联保护", "任一关节 >40ms 无回包或连续丢帧 >8 次立即急停"),
    ]
    gy = 560
    for gk, gv in guards:
        rrect(draw, (998, gy, 1142, gy + 34), radius=6, fill=C["slate_bg"], outline=C["border"])
        text_centered(draw, 1070, gy + 17, gk, font(11, "bold"), C["ink"])
        draw.text((s(1152), s(gy + 8)), gv, font=font(11, "regular"), fill=C["muted"])
        gy += 44

    save_canvas(img, "05_progressive_safety_stages.png")


# ---------------------------------------------------------------------------
# Diagram 6: End-to-End Real2Sim PACE Architecture
# ---------------------------------------------------------------------------


def make_diagram_06_architecture() -> None:
    W, H = 1600, 860
    img, draw = new_canvas(
        W,
        H,
        "06 · 02-real2sim-pace 端到端工程架构与 Real2Sim 闭环数据流",
        "统一串联 01-motors/dmcan_fd 双路 USB2CANFD_D 硬件驱动、本目录安全标定/采集/评估工具与 mjlab_pikachu GPU CMA-ES 拟合",
    )

    # Row 1: Hardware -> Calibration -> Excitation -> Resample -> GPU Fit -> Export
    nodes = [
        (45, 130, 225, 250, C["amber"], C["amber_bg"], "1. 悬空硬件层", [
            "2× USB2CANFD_D (V2)",
            "• can_lower: 腿 10 颗",
            "• can_upper: 臂8+头2",
            "• DSPower: 舵机 3 颗",
            "",
            "复用 01-motors/dmcan_fd",
            "实测 1550 Hz / <0.75 ms",
        ]),
        (300, 130, 235, 250, C["teal"], C["teal_bg"], "2. L1 标定与巡检", [
            "calibration/",
            "• verify_calibration.py",
            "• calibrate_zero_and_dir.py",
            "",
            "全程无力矩手掰标定",
            "限位偏置 + 方向验证",
            "→ joint_calibration.yaml",
        ]),
        (565, 130, 240, 250, C["blue"], C["blue_bg"], "3. 分级安全采集", [
            "excitation/",
            "• run_excitation.py",
            "  L2单关节→L3单肢体",
            "  →L4半身→L5全机",
            "• SafetyGuard 200Hz 守护",
            "• 3×0xFD 急停确认",
            "→ raw_hardware_log.npz",
        ]),
        (835, 130, 220, 250, C["indigo"], C["indigo_bg"], "4. 200Hz 对齐质检", [
            "excitation/",
            "• resample_to_pace.py",
            "",
            "截取纯 Chirp 有效段",
            "均匀重采样 dt=0.005 s",
            "兼容 pace-sim2real-mjlab",
            "→ chirp_data.pt",
        ]),
        (1085, 130, 225, 250, C["purple"], C["purple_bg"], "5. GPU CMA-ES 拟合", [
            "pace_fit/",
            "• run_pace_fit.py",
            "  桥接 mjlab.sysid",
            "  RTX 4060 128~256 envs",
            "拟合 (Ja, d, fc, bias, Δt)",
            "自动出波形 & 相图",
            "→ summary.json",
        ]),
        (1340, 130, 215, 250, C["emerald"], C["emerald_bg"], "6. 验收与回灌导出", [
            "evaluation/ & export/",
            "• evaluate_run.py",
            "  RMSE & 贴界门禁",
            "• export_identified.py",
            "→ identified_pace.yaml",
            "→ v038_pace_export.json",
            "→ 回灌 mjlab_pikachu",
        ]),
    ]

    for i, (x, y, w, h, col, bg, title, lines) in enumerate(nodes):
        rrect(draw, (x, y, x + w, y + h), radius=12, fill=C["white"], outline=col, width=2.0, shadow=True)
        rrect(draw, (x + 10, y + 10, x + w - 10, y + 46), radius=7, fill=bg)
        text_centered(draw, x + w / 2, y + 28, title, font(13, "bold"), col)
        ly = y + 60
        for ln in lines:
            if ln:
                draw.text((s(x + 16), s(ly)), ln, font=font(11, "bold" if ln.startswith("→") else "regular"), fill=col if ln.startswith("→") else C["ink"])
            ly += 24
        if i < len(nodes) - 1:
            nx = nodes[i + 1][0]
            arrow(draw, (x + w + 2, y + h / 2), (nx - 2, y + h / 2), color=C["subtle"], width=2.2, head=8)

    # Middle: Shared SSOT & Core Library Layer
    rrect(draw, (45, 420, 1555, 620), radius=12, fill=C["white"], outline=C["blue_bd"], width=1.6, shadow=True)
    rrect(draw, (60, 432, 1540, 466), radius=8, fill=C["slate_bg"])
    draw.text((s(74), s(439)), "底层共享 SSOT 配置层 & 公共核心模块（02-real2sim-pace/common/ + configs/）", font=font(13.5, "bold"), fill=C["ink"])

    mods = [
        ("configs/ (SSOT 真源)", "robot_topology.yaml\nnominal_actuators.yaml\npace_v038.yaml\njoint_calibration.yaml", C["amber"]),
        ("common/config.py", "交叉校验 4 份 YAML\n按组/ID/MJCF名解析\nDM3507 独立量程保护", C["blue"]),
        ("common/kinematics_map.py", "Motor ↔ URDF 双向换算\n双限位/单限位偏置解算\n开机零点自检 + 耦合防撞", C["teal"]),
        ("common/safety_guard.py", "200Hz 实时 8 重护栏\n兼容达妙 ID 叠加状态位\n越界/超温/断联 3×0xFD", C["rose"]),
        ("common/trajectory.py", "五段式余弦缓启停轨迹\n与 mjlab.sysid 完全同源\nSTL Safe Box 双重钳位", C["indigo"]),
        ("common/hardware_io.py", "DMCanFDRig (双USB2CANFD)\nMockOfflineRig (二阶物理)\n零硬件端到端离线验证", C["emerald"]),
    ]
    mx = 62
    mw = 236
    for mtitle, mdesc, mcol in mods:
        rrect(draw, (mx, 480, mx + mw, 604), radius=9, fill=C["bg"], outline=mcol, width=1.4)
        draw.text((s(mx + 12), s(490)), mtitle, font=font(11.5, "bold"), fill=mcol)
        ly = 516
        for ln in mdesc.split("\n"):
            draw.text((s(mx + 12), s(ly)), ln, font=font(10.5, "regular"), fill=C["ink"])
            ly += 20
        mx += mw + 15

    # Bottom: Closed-loop return banner to Stage 03 / 04 / 05
    rrect(draw, (45, 650, 1555, 825), radius=12, fill=C["emerald_bg"], outline=C["emerald"], width=1.8, shadow=True)
    draw.text((s(70), s(666)), "Real2Sim → Sim2Real 闭环去向（辨识通过验收后自动驱动下游 3 个阶段）", font=font(14, "bold"), fill=C["emerald"])

    dests = [
        ("回灌上游训练 (mjlab_pikachu)", "将 v038_pace_export.json 中的实测 (Ja, d, fc, bias, delay)\n注入 PaceDCMotorCfg 重训 23-DoF 策略，\n从根源消除 Sim2Real 摩擦、惯量与通信延迟差。"),
        ("Stage 04 离线验收 (04-sim2sim-onnx)", "把 configs/actuators/identified_pace.yaml 注入原生 MuJoCo\n独立验证环境，检验 ONNX 策略在真实动力学下的稳定性\n（上真机前的强制红线）。"),
        ("Stage 05 真机部署 (05-real-deploy)", "直接复用已验证的 joint_calibration.yaml（方向 + 限位偏置零点）\n与 STL 安全软限位配置，实现 Stage 02 到 Stage 05\n零重复标定、无缝安全衔接。"),
    ]
    dx = 68
    dw = 472
    for dtitle, dbody in dests:
        rrect(draw, (dx, 704, dx + dw, 808), radius=9, fill=C["white"], outline=C["emerald_bd"], width=1.2)
        draw.text((s(dx + 14), s(714)), dtitle, font=font(12, "bold"), fill=C["ink"])
        y_t = 740
        for ln in dbody.split("\n"):
            draw.text((s(dx + 14), s(y_t)), ln, font=font(10.8, "regular"), fill=C["muted"])
            y_t += 20
        dx += dw + 24

    save_canvas(img, "06_pace_real2sim_architecture.png")


def main() -> int:
    os.environ.setdefault("MUJOCO_GL", "egl")
    cfg = load_pace_config()
    mj_model = _build_v038_render_model(cfg)
    make_diagram_01_hanging_rig(cfg, mj_model)
    make_diagram_02_joint_axes(cfg, mj_model)
    make_diagram_03_zero_calibration()
    make_diagram_04_joint_limits(cfg)
    make_diagram_05_safety_stages()
    make_diagram_06_architecture()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
