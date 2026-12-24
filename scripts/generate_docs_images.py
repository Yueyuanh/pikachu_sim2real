#!/usr/bin/env python3
"""
生成 Pikachu 23-DoF Sim2Real 仓库的 4 张高分辨率工程架构与拓扑配图。
采用 2x 超采样 (3200px 宽渲染后 Lanczos 降采样至 1600px) + Noto Sans CJK SC，
确保中英文与十六进制 CAN ID 排版清晰锐利。

用法：
    python3 scripts/generate_docs_images.py
"""

from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Sequence

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
OUT_DIR = ROOT / "docs" / "images"
OUT_DIR.mkdir(parents=True, exist_ok=True)

FONT_BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
FONT_MED = "/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc"
FONT_REG = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
CJK_SC_INDEX = 2  # Noto Sans CJK SC

SCALE = 2  # 2x supersampling

# 统一现代工程配色板
C = {
    "bg": "#F8FAFC",
    "white": "#FFFFFF",
    "border": "#CBD5E1",
    "border_light": "#E2E8F0",
    "shadow": "#E2E8F0",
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
    path = {"bold": FONT_BOLD, "medium": FONT_MED, "regular": FONT_REG}[weight]
    return ImageFont.truetype(path, s(size), index=CJK_SC_INDEX)


def new_canvas(w: int, h: int, title: str, subtitle: str):
    img = Image.new("RGB", (s(w), s(h)), C["bg"])
    draw = ImageDraw.Draw(img)
    # 顶部细装饰条
    draw.rectangle([0, 0, s(w), s(8)], fill=C["blue"])
    draw.rectangle([s(w * 0.65), 0, s(w), s(8)], fill=C["teal"])
    # 标题区
    draw.text((s(48), s(28)), title, font=font(28, "bold"), fill=C["ink"])
    draw.text((s(48), s(68)), subtitle, font=font(14, "regular"), fill=C["muted"])
    # 分割线
    draw.line([s(48), s(98), s(w - 48), s(98)], fill=C["border_light"], width=s(1.5))
    return img, draw


def save_canvas(img: Image.Image, filename: str):
    w, h = img.size
    out = img.resize((w // SCALE, h // SCALE), Image.Resampling.LANCZOS)
    path = OUT_DIR / filename
    out.save(path, format="PNG", optimize=True)
    print(f"[OK] Saved {path} ({out.size[0]}x{out.size[1]})")


def rrect(
    draw: ImageDraw.ImageDraw,
    box: tuple[float, float, float, float],
    radius: float = 12,
    fill: str = "#FFFFFF",
    outline: str | None = None,
    width: float = 1.5,
    shadow: bool = False,
):
    x1, y1, x2, y2 = box
    if shadow:
        draw.rounded_rectangle(
            [s(x1 + 3), s(y1 + 4), s(x2 + 3), s(y2 + 4)],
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


def pill(
    draw: ImageDraw.ImageDraw,
    x: float,
    y: float,
    text: str,
    bg: str,
    fg: str = "#FFFFFF",
    size: int = 12,
    pad_x: float = 10,
    pad_y: float = 4,
) -> float:
    f = font(size, "bold")
    bb = draw.textbbox((0, 0), text, font=f)
    tw = (bb[2] - bb[0]) / SCALE
    th = (bb[3] - bb[1]) / SCALE
    w = tw + pad_x * 2
    h = th + pad_y * 2 + 2
    rrect(draw, (x, y, x + w, y + h), radius=h / 2, fill=bg)
    draw.text((s(x + pad_x), s(y + pad_y - 1)), text, font=f, fill=fg)
    return w


def draw_text_lines(
    draw: ImageDraw.ImageDraw,
    x: float,
    y: float,
    lines: Sequence[str],
    size: int = 13,
    weight: str = "regular",
    fill: str = "#334155",
    line_gap: float = 22,
    bullet: str | None = None,
):
    f = font(size, weight)
    for i, line in enumerate(lines):
        txt = f"{bullet} {line}" if bullet else line
        draw.text((s(x), s(y + i * line_gap)), txt, font=f, fill=fill)


def arrow(
    draw: ImageDraw.ImageDraw,
    pts: Sequence[tuple[float, float]],
    color: str = "#475569",
    width: float = 2.5,
    head: float = 10,
    dashed: bool = False,
):
    spts = [(s(x), s(y)) for x, y in pts]
    for i in range(len(spts) - 1):
        p1, p2 = spts[i], spts[i + 1]
        if not dashed:
            draw.line([p1, p2], fill=color, width=s(width))
        else:
            dx, dy = p2[0] - p1[0], p2[1] - p1[1]
            dist = math.hypot(dx, dy)
            if dist == 0:
                continue
            dash_len, gap_len = s(8), s(6)
            step = dash_len + gap_len
            n = int(dist // step) + 1
            for k in range(n):
                t0 = min(1.0, (k * step) / dist)
                t1 = min(1.0, (k * step + dash_len) / dist)
                if t1 > t0:
                    draw.line(
                        [(p1[0] + dx * t0, p1[1] + dy * t0), (p1[0] + dx * t1, p1[1] + dy * t1)],
                        fill=color,
                        width=s(width),
                    )
    # 箭头
    (x1, y1), (x2, y2) = spts[-2], spts[-1]
    ang = math.atan2(y2 - y1, x2 - x1)
    hl = s(head)
    a1 = ang + math.radians(152)
    a2 = ang - math.radians(152)
    draw.polygon(
        [
            (x2, y2),
            (x2 + hl * math.cos(a1), y2 + hl * math.sin(a1)),
            (x2 + hl * math.cos(a2), y2 + hl * math.sin(a2)),
        ],
        fill=color,
    )


def arrow_label(
    draw: ImageDraw.ImageDraw,
    cx: float,
    cy: float,
    text: str,
    bg: str = "#FFFFFF",
    bd: str = "#CBD5E1",
    fg: str = "#0F172A",
    size: int = 11,
):
    f = font(size, "bold")
    bb = draw.textbbox((0, 0), text, font=f)
    tw = (bb[2] - bb[0]) / SCALE
    th = (bb[3] - bb[1]) / SCALE
    w, h = tw + 16, th + 10
    rrect(draw, (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), radius=6, fill=bg, outline=bd, width=1.2)
    draw.text((s(cx - tw / 2), s(cy - th / 2 - 2)), text, font=f, fill=fg)


def stage_card(
    draw: ImageDraw.ImageDraw,
    x: float,
    y: float,
    w: float,
    h: float,
    badge: str,
    title: str,
    accent: str,
    bg_tint: str,
    bullets: Sequence[str],
    output_text: str,
):
    rrect(draw, (x, y, x + w, y + h), radius=14, fill=C["white"], outline=accent, width=2.0, shadow=True)
    # 顶部色块头
    rrect(draw, (x + 2, y + 2, x + w - 2, y + 48), radius=12, fill=bg_tint)
    draw.rectangle([s(x + 2), s(y + 34), s(x + w - 2), s(y + 48)], fill=bg_tint)
    bw = pill(draw, x + 12, y + 12, badge, bg=accent, size=11)
    draw.text((s(x + 20 + bw), s(y + 13)), title, font=font(15, "bold"), fill=C["ink"])
    draw_text_lines(draw, x + 16, y + 60, bullets, size=12.5, fill=C["muted"], line_gap=22, bullet="•")
    # 底部产物栏
    rrect(draw, (x + 12, y + h - 38, x + w - 12, y + h - 10), radius=8, fill=C["slate_bg"])
    draw.text((s(x + 20), s(y + h - 32)), output_text, font=font(11.5, "medium"), fill=C["dark"])


# =============================================================================
# 图 1：双仓协同 Sim2Real 全链路部署架构
# =============================================================================
def draw_fig1():
    img, draw = new_canvas(
        1600,
        940,
        "Pikachu 23-DoF · 双仓协同 Sim2Real 全链路部署架构",
        "上游训练仓 pikachu_playground/mjlab_pikachu  ↔  本仓 pikachu_sim2real（从电机标定 → PACE 仿真对齐 → 部署同源 ONNX 验证 → 真机闭环）",
    )

    # 左侧：上游训练仓容器
    rrect(draw, (48, 120, 418, 760), radius=16, fill=C["indigo_bg"], outline=C["indigo_bd"], width=2.0)
    pill(draw, 68, 138, "上游训练仓", bg=C["indigo"], size=12)
    draw.text((s(164), s(139)), "mjlab_pikachu", font=font(18, "bold"), fill=C["ink"])
    draw.text((s(68), s(172)), "路径: pikachu_playground/mjlab_pikachu", font=font(11.5, "regular"), fill=C["subtle"])

    # 上游内部卡片 1：初版/重训 RL
    rrect(draw, (68, 206, 398, 395), radius=12, fill=C["white"], outline=C["indigo_bd"], width=1.5, shadow=True)
    draw.text((s(84), s(220)), "1. 全身 23-DoF RL 策略训练", font=font(15, "bold"), fill=C["indigo"])
    draw_text_lines(
        draw,
        84,
        252,
        [
            "基于 mjlab (MuJoCo) 完成初版训练",
            "全身 20 电机 + 3 舵机联合策略控制",
            "接入本仓回灌的 PACE 物理参数重训",
            "（电枢惯量、摩擦、延迟、PMSM 包络）",
        ],
        size=12.5,
        fill=C["muted"],
        line_gap=24,
        bullet="•",
    )

    # 上游内部卡片 2：同环境 Sim2Sim
    rrect(draw, (68, 420, 398, 565), radius=12, fill=C["white"], outline=C["indigo_bd"], width=1.5, shadow=True)
    draw.text((s(84), s(434)), "2. 同仿真环境 Sim2Sim 初验", font=font(15, "bold"), fill=C["indigo"])
    draw_text_lines(
        draw,
        84,
        466,
        [
            "在 mjlab 内部验证步态、抗扰与收敛",
            "确认策略奖励与关节运动范围合理",
            "（已完成初版模型训练与同环境验证）",
        ],
        size=12.5,
        fill=C["muted"],
        line_gap=24,
        bullet="•",
    )

    # 上游内部卡片 3：标准化交付物
    rrect(draw, (68, 590, 398, 738), radius=12, fill=C["white"], outline=C["indigo"], width=1.8, shadow=True)
    draw.text((s(84), s(604)), "3. 向本仓导出部署包", font=font(15, "bold"), fill=C["ink"])
    draw_text_lines(
        draw,
        84,
        636,
        [
            "policy.onnx（23-DoF 策略权重）",
            "policy_meta.yaml（观测/关节序/Kp/Kd）",
            "scene.xml / MJCF 资产快照",
        ],
        size=12.5,
        fill=C["dark"],
        line_gap=25,
        bullet="→",
    )

    # 右侧：本仓 pikachu_sim2real 大容器
    rrect(draw, (480, 120, 1552, 760), radius=16, fill="#FFFFFF", outline=C["blue_bd"], width=2.0)
    pill(draw, 502, 138, "本仓库主线", bg=C["blue"], size=12)
    draw.text((s(600), s(139)), "pikachu_sim2real（Python 先跑通 · 5 阶段硬件到真机闭环）", font=font(18, "bold"), fill=C["ink"])

    # 上排：Stage 01 -> Stage 02 (Real2Sim 辨识线)
    stage_card(
        draw,
        504,
        192,
        482,
        228,
        "Stage 01",
        "01-motors · 电机底层与总线摸底",
        C["blue"],
        C["blue_bg"],
        [
            "双路普通 USB2CAN（腿 10 + 臂头 10）与 3 颗德晟舵机联调",
            "校验 DM3507 (12.566/50/5) 与 DM4310/P (12.5/30/10) 量程",
            "实测单路 10 电机串口刷新率 (150~200Hz)、延迟与 udev 绑定",
            "由空载电参数 (R, L, λ) 计算 PMSM 转矩-转速包络",
        ],
        "产物: nominal_actuators.yaml · 通信延迟基线 · 零点与方向确认",
    )

    stage_card(
        draw,
        1038,
        192,
        490,
        228,
        "Stage 02",
        "02-real2sim-pace · PACE 仿真对齐",
        C["teal"],
        C["teal_bg"],
        [
            "整机安全悬空下发 0.1~2.0 Hz Chirp 扫频激励并高频采集",
            "在原生 MuJoCo 复放同一轨迹，运行 CMA-ES 白盒参数拟合",
            "辨识 23 关节 (Ja, d, fc, Δt, q_bias) 与 3 舵机等效带宽",
            "输出 Sim vs Real 轨迹与 Δq-Δdq 相图验收报告",
        ],
        "产物: identified_pace.yaml · export_to_mjlab 校准参数包",
    )

    # 下排：Stage 03 -> Stage 04 -> Stage 05 (Sim2Real 部署线)
    stage_card(
        draw,
        504,
        494,
        312,
        242,
        "Stage 03",
        "03-model-bridge",
        C["purple"],
        C["purple_bg"],
        [
            "导入 mjlab policy.onnx 与快照",
            "自动校验 23-DoF 输入/输出维度",
            "锁定 mjlab ↔ real 关节置换表",
            "核对四元数 wxyz 与 PD 增益",
        ],
        "产物: 契约通过的策略部署包",
    )

    stage_card(
        draw,
        856,
        494,
        322,
        242,
        "Stage 04",
        "04-sim2sim-onnx",
        C["amber"],
        C["amber_bg"],
        [
            "脱离 mjlab，原生 MuJoCo 验收",
            "直接复用真机同源 policy_core",
            "注入 Stage 02 真实延迟与摩擦",
            "未通过此关严禁真机通电试跑",
        ],
        "产物: 独立 ONNX 闭环验收报告",
    )

    stage_card(
        draw,
        1218,
        494,
        310,
        242,
        "Stage 05",
        "05-real-deploy",
        C["rose"],
        C["rose_bg"],
        [
            "Python 50Hz ONNX + 双路 USB2CAN",
            "20 颗达妙控制 + 3 颗舵机只读",
            "7 态 FSM + 使能全程保护",
            "日志回流复盘 Sim2Real",
        ],
        "产物: 真机稳定行走 + 遥测日志",
    )

    # 内部箭头
    arrow(draw, [(986, 306), (1036, 306)], color=C["blue"], width=2.8)
    arrow(draw, [(816, 615), (854, 615)], color=C["purple"], width=2.8)
    arrow(draw, [(1178, 615), (1216, 615)], color=C["amber"], width=2.8)

    # 跨仓箭头 1：Stage 02 -> 上游 mjlab（Real2Sim 回灌）
    arrow(draw, [(1283, 420), (1283, 456), (448, 456), (448, 295), (400, 295)], color=C["teal"], width=2.8)
    arrow_label(draw, 760, 456, "Real2Sim 回灌：PACE 辨识参数包 (Ja, d, fc, Δt, 包络) → mjlab_pikachu 重训", bg=C["teal_bg"], bd=C["teal"], fg=C["teal"], size=11.5)

    # 跨仓箭头 2：上游 mjlab -> Stage 03（Sim2Real 策略交付）
    arrow(draw, [(398, 664), (502, 664)], color=C["indigo"], width=2.8)
    arrow_label(draw, 450, 636, "ONNX 交付", bg=C["indigo_bg"], bd=C["indigo"], fg=C["indigo"], size=11)

    # Stage 02 -> Stage 04 虚线箭头（注入真实物理参数供验收）
    arrow(draw, [(1088, 420), (1088, 492)], color=C["teal"], width=2.2, dashed=True)
    arrow_label(draw, 1164, 474, "注入真实延迟/摩擦", bg="#FFFFFF", bd=C["teal_bd"], fg=C["teal"], size=10.5)

    # Stage 05 -> Stage 02 虚线闭环（真机遥测回流）
    arrow(draw, [(1528, 615), (1544, 615), (1544, 306), (1530, 306)], color=C["rose"], width=2.2, dashed=True)
    arrow_label(draw, 1480, 456, "实机遥测回流", bg=C["rose_bg"], bd=C["rose_bd"], fg=C["rose"], size=10.5)

    # 底部：全局单一真源 (SSOT) 底座条
    rrect(draw, (48, 792, 1552, 904), radius=14, fill=C["dark"], outline=C["blue"], width=2.0, shadow=True)
    pill(draw, 72, 812, "全局单一真源 SSOT", bg=C["blue"], size=12)
    draw.text((s(236), s(813)), "configs/  ——  一套配置贯通 01~05 全阶段，根除关节序错位、方向反转与量程混用", font=font(16, "bold"), fill="#FFFFFF")

    ssot_items = [
        ("robot_topology.yaml", "23-DoF 关节映射 / 双路 CAN + 舵机 / 零点方向"),
        ("nominal_actuators.yaml", "DM4310P / DM4310 / DM3507 标定电参数与 MIT 量程"),
        ("identified_pace.yaml", "PACE 辨识输出 (Ja, d, fc, Δt, q_bias)"),
        ("deploy_safety.yaml", "50/150/50Hz 频率、HI13 IMU 与安全看门狗"),
    ]
    for i, (k, desc) in enumerate(ssot_items):
        bx = 72 + i * 368
        rrect(draw, (bx, 848, bx + 352, 890), radius=8, fill="#334155")
        draw.text((s(bx + 12), s(852)), k, font=font(11.5, "bold"), fill="#93C5FD")
        draw.text((s(bx + 12), s(870)), desc, font=font(10.5, "regular"), fill="#E2E8F0")

    save_canvas(img, "01_cross_repo_sim2real_pipeline.png")


# =============================================================================
# 图 2：Pikachu 23-DoF 关节拓扑与双路 USB2CANFD 总线分配图
# =============================================================================
def draw_fig2():
    img, draw = new_canvas(
        1600,
        980,
        "Pikachu 23-DoF 关节拓扑、执行器选型与双路普通 USB2CAN 总线分配",
        "20 颗达妙 PMSM 电机（2 × 普通 USB2CAN 921600 串口，每路 10 颗）+ 3 颗德晟 DSPower 舵机 + HiPNUC HI13 · 无外置减速比",
    )

    # 顶层主控节点
    rrect(draw, (500, 118, 1100, 184), radius=12, fill=C["dark"], outline=C["blue"], width=2.0, shadow=True)
    draw.text((s(536), s(130)), "Host 主控机 · Python 运行时 (Stage 01 / 02 / 05)", font=font(16, "bold"), fill="#FFFFFF")
    draw.text((s(536), s(156)), "串口 USB2CAN 双线程驱动  +  onnxruntime (50Hz)  +  DSPower  +  HI13 IMU", font=font(12, "regular"), fill="#CBD5E1")

    # 三路物理总线卡片
    buses = [
        (48, 234, 480, 326, C["blue"], C["blue_bg"], "USB2CAN #1 · /dev/can_lower", "达妙普通 USB2CAN (921600) · 腿部 10 颗电机", "TX: 0x11~0x15, 0x21~0x25  |  目标 150~200 Hz"),
        (560, 234, 1040, 326, C["teal"], C["teal_bg"], "USB2CAN #2 · /dev/can_upper", "达妙普通 USB2CAN (921600) · 臂 8 + 头 2 电机", "TX: 0x31~0x34, 0x41~0x44, 0x51~0x52  |  150~200 Hz"),
        (1072, 234, 1552, 326, C["amber"], C["amber_bg"], "DSPower Bus · /dev/ds_ttl", "德晟串口总线智能舵机 v4.01 (115200) · 3 颗舵机", "SYNC WRITE 0x83 同步下发  |  50 Hz (+ HI13 /dev/usb_imu)"),
    ]
    for x1, y1, x2, y2, acc, bg, t1, t2, t3 in buses:
        rrect(draw, (x1, y1, x2, y2), radius=12, fill=bg, outline=acc, width=2.0, shadow=True)
        draw.text((s(x1 + 18), s(y1 + 12)), t1, font=font(15, "bold"), fill=acc)
        draw.text((s(x1 + 18), s(y1 + 38)), t2, font=font(12.5, "medium"), fill=C["ink"])
        draw.text((s(x1 + 18), s(y1 + 62)), t3, font=font(11.5, "regular"), fill=C["muted"])

    # 主控 -> 三路总线连线
    arrow(draw, [(660, 184), (660, 208), (264, 208), (264, 232)], color=C["blue"], width=2.4)
    arrow(draw, [(800, 184), (800, 232)], color=C["teal"], width=2.4)
    arrow(draw, [(940, 184), (940, 208), (1312, 208), (1312, 232)], color=C["amber"], width=2.4)

    # 电机型号颜色映射
    m_color = {
        "DM4310P": (C["indigo"], C["indigo_bg"]),
        "DM4310": (C["blue"], C["blue_bg"]),
        "DM3507": (C["rose"], C["rose_bg"]),
        "SERVO": (C["amber"], C["amber_bg"]),
    }

    def draw_joint_group(
        x: float,
        y: float,
        w: float,
        h: float,
        header: str,
        sub: str,
        accent: str,
        rows: list[tuple[str, str, str]],
    ):
        rrect(draw, (x, y, x + w, y + h), radius=12, fill=C["white"], outline=accent, width=1.8, shadow=True)
        rrect(draw, (x + 2, y + 2, x + w - 2, y + 46), radius=10, fill=C["slate_bg"])
        draw.rectangle([s(x + 2), s(y + 34), s(x + w - 2), s(y + 46)], fill=C["slate_bg"])
        draw.text((s(x + 14), s(y + 10)), header, font=font(14.5, "bold"), fill=accent)
        draw.text((s(x + 14), s(y + 29)), sub, font=font(10.5, "regular"), fill=C["subtle"])
        ry = y + 58
        for jname, model, can_str in rows:
            fg, bg = m_color[model]
            rrect(draw, (x + 12, ry, x + w - 12, ry + 42), radius=8, fill=C["bg"], outline=C["border_light"], width=1.0)
            draw.text((s(x + 22), s(ry + 11)), jname, font=font(13, "bold"), fill=C["ink"])
            # 型号徽章
            rrect(draw, (x + w - 186, ry + 8, x + w - 106, ry + 34), radius=6, fill=bg, outline=fg, width=1.0)
            draw.text((s(x + w - 178), s(ry + 12)), model, font=font(11, "bold"), fill=fg)
            # CAN ID
            draw.text((s(x + w - 98), s(ry + 12)), can_str, font=font(11.5, "medium"), fill=C["dark"])
            ry += 50

    # 中部：腿部（左/右）挂在 can_lower 下
    draw_joint_group(
        48, 366, 360, 320,
        "左腿 · 5 DoF (/dev/can_lower)", "普通 USB2CAN #1 · real_idx 0~4", C["blue"],
        [
            ("left_hip_pitch", "DM4310P", "0x11 / 0xA1"),
            ("left_hip_roll", "DM4310", "0x12 / 0xA2"),
            ("left_hip_yaw", "DM4310", "0x13 / 0xA3"),
            ("left_knee", "DM4310", "0x14 / 0xA4"),
            ("left_ankle_pitch", "DM4310", "0x15 / 0xA5"),
        ],
    )
    draw_joint_group(
        426, 366, 360, 320,
        "右腿 · 5 DoF (/dev/can_lower)", "普通 USB2CAN #1 · real_idx 5~9", C["blue"],
        [
            ("right_hip_pitch", "DM4310P", "0x21 / 0xB1"),
            ("right_hip_roll", "DM4310", "0x22 / 0xB2"),
            ("right_hip_yaw", "DM4310", "0x23 / 0xB3"),
            ("right_knee", "DM4310", "0x24 / 0xB4"),
            ("right_ankle_pitch", "DM4310", "0x25 / 0xB5"),
        ],
    )

    # 右侧：手臂（左/右）+ 头部 + 3舵机
    draw_joint_group(
        814, 366, 360, 270,
        "左臂 · 4 DoF (/dev/can_upper)", "普通 USB2CAN #2 · real_idx 10~13", C["teal"],
        [
            ("left_arm_pitch", "DM4310P", "0x31 / 0xC1"),
            ("left_arm_roll", "DM4310", "0x32 / 0xC2"),
            ("left_arm_yaw", "DM3507", "0x33 / 0xC3"),
            ("left_elbow", "DM4310", "0x34 / 0xC4"),
        ],
    )
    draw_joint_group(
        1192, 366, 360, 270,
        "右臂 · 4 DoF (/dev/can_upper)", "普通 USB2CAN #2 · real_idx 14~17", C["teal"],
        [
            ("right_arm_pitch", "DM4310P", "0x41 / 0xD1"),
            ("right_arm_roll", "DM4310", "0x42 / 0xD2"),
            ("right_arm_yaw", "DM3507", "0x43 / 0xD3"),
            ("right_elbow", "DM4310", "0x44 / 0xD4"),
        ],
    )

    # 头部 2 DoF (can_upper)
    draw_joint_group(
        814, 654, 360, 168,
        "头部 · 2 DoF (/dev/can_upper)", "普通 USB2CAN #2 · real_idx 18~19", C["teal"],
        [
            ("head_pitch", "DM4310", "0x51 / 0xE1"),
            ("head_roll", "DM4310", "0x52 / 0xE2"),
        ],
    )

    # 舵机 3 DoF (servo_bus)
    draw_joint_group(
        1192, 654, 360, 218,
        "德晟舵机 · 3 DoF (/dev/ds_ttl)", "DSPower v4.01 · real_idx 20~22 (待补名/ID)", C["amber"],
        [
            ("servo_joint_1", "SERVO", "ID: TBD"),
            ("servo_joint_2", "SERVO", "ID: TBD"),
            ("servo_joint_3", "SERVO", "ID: TBD"),
        ],
    )

    # 总线到分组连线
    arrow(draw, [(228, 326), (228, 364)], color=C["blue"], width=2.2)
    arrow(draw, [(380, 326), (380, 346), (606, 346), (606, 364)], color=C["blue"], width=2.2)
    arrow(draw, [(800, 326), (800, 346), (994, 346), (994, 364)], color=C["teal"], width=2.2)
    arrow(draw, [(960, 326), (960, 340), (1372, 340), (1372, 364)], color=C["teal"], width=2.2)
    arrow(draw, [(1490, 326), (1490, 348), (1568, 348), (1568, 740), (1554, 740)], color=C["amber"], width=2.2, dashed=True)

    # 左下角：三款电机实测电参数 & MIT 关键差异提醒卡片
    rrect(draw, (48, 704, 786, 940), radius=14, fill=C["white"], outline=C["rose_bd"], width=1.8, shadow=True)
    pill(draw, 66, 720, "实测标定参数 & 避坑提醒", bg=C["rose"], size=11.5)
    draw.text((s(262), s(721)), "来源: 01-motors/calibration 固定空载标定截图", font=font(12, "regular"), fill=C["subtle"])

    specs = [
        ("DM4310P × 4", C["indigo"], "R=584.6 mΩ | L=155.0 uH | λ=4.48 mWb | 减速比 10:1 | MIT: 12.5 / 30 / 10"),
        ("DM4310  × 14", C["blue"], "R=639.8 mΩ | L=161.0 uH | λ=4.52 mWb | 减速比 10:1 | MIT: 12.5 / 30 / 10"),
        ("DM3507  × 2", C["rose"], "R=1059 mΩ | L=240.9 uH | λ=2.84 mWb | 减速比 7:1  | MIT: 12.566 / 50 / 5 ⚠"),
        ("SERVO   × 3", C["amber"], "德晟 DSPower v4.01 (位置环，SYNC WRITE 0x83)，Stage 02 辨识延迟与带宽"),
    ]
    sy = 758
    for tag, col, desc in specs:
        rrect(draw, (66, sy, 184, sy + 32), radius=6, fill=col)
        draw.text((s(76), s(sy + 7)), tag, font=font(11.5, "bold"), fill="#FFFFFF")
        draw.text((s(198), s(sy + 7)), desc, font=font(12, "medium"), fill=C["ink"])
        sy += 43

    # 右下角总结条
    rrect(draw, (814, 886, 1552, 940), radius=10, fill=C["dark"])
    draw.text(
        (s(834), s(903)),
        "⚠ 上电前必查：通过 udev (KERNELS) 固定 /dev/can_lower 与 /dev/can_upper，且两条 10 节点 CAN 末端开 120 Ω 电阻！",
        font=font(12.5, "bold"),
        fill="#FCD34D",
    )

    save_canvas(img, "02_pikachu_23dof_topology.png")


# =============================================================================
# 图 3：PACE 悬空激励与 Real2Sim 系统辨识对齐流程图
# =============================================================================
def draw_fig3():
    img, draw = new_canvas(
        1600,
        900,
        "Stage 02 · PACE 悬空 Chirp 激励与 Real2Sim 系统辨识闭环",
        "依据 PACE (Bjelonic et al., IJRR 2026) · 无需先有稳定步态策略，基于固定基座扫频与 CMA-ES 实现白盒动力学对齐",
    )

    # 左栏：真机悬空激励采集
    rrect(draw, (48, 128, 468, 754), radius=16, fill=C["blue_bg"], outline=C["blue"], width=2.0, shadow=True)
    pill(draw, 68, 146, "STEP 1 · 真机数据采集", bg=C["blue"], size=12)
    draw.text((s(68), s(184)), "固定基座安全悬空激励", font=font(18, "bold"), fill=C["ink"])

    # 悬空 Chirp 波形小图
    rrect(draw, (68, 224, 448, 376), radius=10, fill=C["white"], outline=C["blue_bd"], width=1.4)
    draw.text((s(84), s(234)), "Chirp 扫频目标轨迹  q_cmd(t)  [0.1 Hz → 2.0 Hz]", font=font(12, "bold"), fill=C["blue"])
    # 坐标轴
    ax0, ay0, ax1, ay1 = 90, 354, 430, 266
    draw.line([s(ax0), s((ay0 + ay1) / 2), s(ax1), s((ay0 + ay1) / 2)], fill=C["border"], width=s(1.2))
    draw.line([s(ax0), s(ay0), s(ax0), s(ay1)], fill=C["border"], width=s(1.2))
    pts = []
    for i in range(180):
        t = i / 179.0
        freq = 0.6 + 5.5 * (t**1.6)
        val = math.sin(2 * math.pi * freq * t) * (0.85 - 0.15 * t)
        px = ax0 + t * (ax1 - ax0)
        py = (ay0 + ay1) / 2 - val * 34
        pts.append((s(px), s(py)))
    draw.line(pts, fill=C["blue"], width=s(2.4))

    draw_text_lines(
        draw,
        68,
        396,
        [
            "机身固定在悬空工装上，四肢自由摆动无摔机风险",
            "按肢体分组（腿 10 / 臂 8 / 头 2 / 舵机 3）小幅激励",
            "双路普通 USB2CAN @ 150~200Hz + 德晟舵机同步记录",
            "无须力矩传感器，仅需关节编码器位置/速度反馈",
        ],
        size=12.5,
        fill=C["dark"],
        line_gap=26,
        bullet="•",
    )

    rrect(draw, (68, 520, 448, 616), radius=10, fill=C["white"], outline=C["border"], width=1.2)
    draw.text((s(84), s(532)), "采集数据集 (02-real2sim-pace/datasets/)", font=font(13, "bold"), fill=C["ink"])
    draw_text_lines(
        draw,
        84,
        560,
        [
            "输入指令: q_cmd(t), Kp, Kd, 采样时间戳 t",
            "实测反馈: q_real(t), dq_real(t), tau_est(t), T_mos",
        ],
        size=12,
        fill=C["muted"],
        line_gap=22,
        bullet="→",
    )

    rrect(draw, (68, 636, 448, 734), radius=10, fill=C["amber_bg"], outline=C["amber_bd"], width=1.2)
    draw.text((s(84), s(648)), "23-DoF 异构执行器分层处理", font=font(13, "bold"), fill=C["amber"])
    draw_text_lines(
        draw,
        84,
        676,
        [
            "20 颗达妙电机：MIT PD 闭环 + PMSM 电参数包络",
            "3 颗舵机：辨识位置响应等效带宽、限速与通信延迟",
        ],
        size=12,
        fill=C["dark"],
        line_gap=22,
        bullet="•",
    )

    # 中栏上：MuJoCo 仿真复放
    rrect(draw, (536, 128, 1054, 396), radius=16, fill=C["white"], outline=C["teal"], width=2.0, shadow=True)
    pill(draw, 556, 146, "STEP 2 · 仿真同源复放", bg=C["teal"], size=12)
    draw.text((s(736), s(147)), "MuJoCo 悬空仿真回放", font=font(17, "bold"), fill=C["ink"])
    draw_text_lines(
        draw,
        556,
        192,
        [
            "直接加载上游 mjlab_pikachu 导出的同一套 MJCF 模型",
            "固定机身基座（Weld / Fixed Base），消除飘移误差",
            "注入候选参数 θ = {Ja, d, fc, Δt, q_bias} 与电参数饱和",
            "逐帧喂入与真机完全相同的 q_cmd(t)， rollout 得到：",
        ],
        size=13,
        fill=C["muted"],
        line_gap=28,
        bullet="•",
    )
    rrect(draw, (556, 316, 1034, 374), radius=10, fill=C["teal_bg"], outline=C["teal_bd"], width=1.2)
    draw.text((s(578), s(335)), "仿真响应轨迹:  q_sim(t; θ),  dq_sim(t; θ)   (无漂移可逐点比对)", font=font(13, "bold"), fill=C["teal"])

    # 中栏下：CMA-ES 参数辨识优化器
    rrect(draw, (536, 466, 1054, 754), radius=16, fill=C["indigo_bg"], outline=C["indigo"], width=2.0, shadow=True)
    pill(draw, 556, 484, "STEP 3 · CMA-ES 白盒拟合", bg=C["indigo"], size=12)
    draw.text((s(758), s(485)), "最小物理参数集优化", font=font(17, "bold"), fill=C["ink"])

    rrect(draw, (556, 526, 1034, 578), radius=10, fill=C["white"], outline=C["indigo_bd"], width=1.2)
    draw.text((s(584), s(542)), "目标函数:  min_θ  Σ_t || q_real(t) - q_sim(t; θ) ||²", font=font(14.5, "bold"), fill=C["indigo"])

    params = [
        ("Ja", "电枢惯量", "转子惯量×n² + 传动等效"),
        ("d", "粘滞阻尼", "与角速度成正比机械耗散"),
        ("fc", "库伦摩擦", "减速器静/动干摩擦力矩"),
        ("Δt", "通信延迟", "普通 USB2CAN + Python 链路"),
        ("q_bias", "零点偏置", "编码器安装微偏角补偿"),
    ]
    for i, (sym, name, desc) in enumerate(params):
        col = i % 2
        row = i // 2
        px = 556 + col * 244
        py = 594 + row * 48
        w_box = 232 if i < 4 else 476
        rrect(draw, (px, py, px + w_box, py + 40), radius=8, fill=C["white"], outline=C["border_light"], width=1.0)
        rrect(draw, (px + 6, py + 7, px + 56, py + 33), radius=6, fill=C["indigo"])
        draw.text((s(px + 12), s(py + 11)), sym, font=font(11.5, "bold"), fill="#FFFFFF")
        draw.text((s(px + 64), s(py + 6)), name, font=font(11.5, "bold"), fill=C["ink"])
        draw.text((s(px + 64), s(py + 22)), desc, font=font(10, "regular"), fill=C["subtle"])

    # 右栏：相图验收 & 参数回灌
    rrect(draw, (1122, 128, 1552, 754), radius=16, fill=C["white"], outline=C["emerald"], width=2.0, shadow=True)
    pill(draw, 1142, 146, "STEP 4 · 验收与回灌", bg=C["emerald"], size=12)
    draw.text((s(1142), s(184)), "Δq - Δdq 相图对齐校验", font=font(18, "bold"), fill=C["ink"])

    # 相图示意图 (复现 PACE Fig.1c)
    rrect(draw, (1142, 224, 1532, 466), radius=12, fill=C["bg"], outline=C["border"], width=1.2)
    cx, cy = 1337, 344
    draw.line([s(1170), s(cy), s(1504), s(cy)], fill=C["border"], width=s(1.4))
    draw.line([s(cx), s(248), s(cx), s(440)], fill=C["border"], width=s(1.4))
    draw.text((s(1438), s(cy + 6)), "Δq [rad]", font=font(11, "medium"), fill=C["subtle"])
    draw.text((s(cx + 8), s(244)), "Δdq [rad/s]", font=font(11, "medium"), fill=C["subtle"])

    # 未校准大椭圆轨迹（浅灰/红虚环）
    pts_raw = []
    for i in range(90):
        ang = i / 89.0 * 2 * math.pi
        rx = 120 * math.cos(ang) + 18 * math.sin(3 * ang)
        ry = 68 * math.sin(ang) + 12 * math.cos(2 * ang)
        pts_raw.append((s(cx + rx), s(cy - ry)))
    draw.line(pts_raw, fill="#94A3B8", width=s(2.4))

    # PACE 校准后紧贴原点（亮绿/橙色）
    pts_pace = []
    for i in range(90):
        ang = i / 89.0 * 2 * math.pi
        rx = 26 * math.cos(ang) + 5 * math.sin(4 * ang)
        ry = 16 * math.sin(ang) + 4 * math.cos(3 * ang)
        pts_pace.append((s(cx + rx), s(cy - ry)))
    draw.line(pts_pace, fill=C["emerald"], width=s(3.0))
    draw.ellipse([s(cx - 4), s(cy - 4), s(cx + 4), s(cy + 4)], fill=C["rose"])

    # 图例
    draw.line([s(1162), s(450), s(1188), s(450)], fill="#94A3B8", width=s(3))
    draw.text((s(1194), s(442)), "未校准模型 (误差大)", font=font(11, "regular"), fill=C["muted"])
    draw.line([s(1338), s(450), s(1364), s(450)], fill=C["emerald"], width=s(3))
    draw.text((s(1370), s(442)), "PACE 校准后 (贴近原点)", font=font(11, "bold"), fill=C["emerald"])

    # 验收指标
    rrect(draw, (1142, 486, 1532, 606), radius=10, fill=C["emerald_bg"], outline=C["emerald_bd"], width=1.2)
    draw.text((s(1158), s(498)), "对齐验收标准 (02-real2sim-pace/evaluation/)", font=font(12.5, "bold"), fill=C["emerald"])
    draw_text_lines(
        draw,
        1158,
        526,
        [
            "所有关节时域跟踪曲线相位重合（无明显滞后）",
            "Δq - Δdq 相图显著收缩至原点附近",
            "未见过的验证增益 (另一组 Kp/Kd) 仍保持低误差",
        ],
        size=11.5,
        fill=C["dark"],
        line_gap=23,
        bullet="✓",
    )

    # 双出口产物
    rrect(draw, (1142, 624, 1532, 734), radius=10, fill=C["dark"])
    draw.text((s(1158), s(636)), "标准化参数出口", font=font(13, "bold"), fill="#6EE7B7")
    draw_text_lines(
        draw,
        1158,
        662,
        [
            "→ 回灌 mjlab_pikachu：更新仿真物理后重训策略",
            "→ 写入 configs/actuators/identified_pace.yaml",
            "→ 注入 04-sim2sim-onnx 供 ONNX 离线验收",
        ],
        size=11.5,
        fill="#E2E8F0",
        line_gap=22,
    )

    # 步骤间连接箭头
    arrow(draw, [(468, 262), (534, 262)], color=C["blue"], width=2.8)
    arrow_label(draw, 501, 232, "q_cmd", bg="#FFFFFF", bd=C["blue_bd"], fg=C["blue"], size=10.5)
    arrow(draw, [(468, 568), (534, 568)], color=C["indigo"], width=2.8)
    arrow_label(draw, 501, 540, "q_real", bg="#FFFFFF", bd=C["indigo_bd"], fg=C["indigo"], size=10.5)

    # 仿真 <-> CMA-ES 双向迭代箭头
    arrow(draw, [(720, 396), (720, 464)], color=C["teal"], width=2.6)
    arrow_label(draw, 650, 430, "q_sim(θ)", bg=C["teal_bg"], bd=C["teal_bd"], fg=C["teal"], size=11)
    arrow(draw, [(870, 466), (870, 398)], color=C["indigo"], width=2.6)
    arrow_label(draw, 954, 430, "迭代更新 θ", bg=C["indigo_bg"], bd=C["indigo_bd"], fg=C["indigo"], size=11)

    # CMA-ES -> 验收
    arrow(draw, [(1054, 610), (1120, 610)], color=C["emerald"], width=2.8)
    arrow_label(draw, 1087, 582, "θ*", bg=C["emerald_bg"], bd=C["emerald"], fg=C["emerald"], size=11.5)

    # 底部提示栏
    rrect(draw, (48, 788, 1552, 862), radius=12, fill=C["slate_bg"], outline=C["border"], width=1.4)
    draw.text(
        (s(70), s(806)),
        "PACE 核心优势：先在安全悬空工装上通过白盒物理辨识消除绝大部分 Reality Gap，再回灌 mjlab_pikachu 结合 PMSM 能耗模型重训，",
        font=font(13.5, "bold"),
        fill=C["ink"],
    )
    draw.text(
        (s(70), s(832)),
        "大幅减少盲目调大域随机化带来的动作僵硬与能量浪费，实现 23-DoF 全身策略高成功率 Zero-shot 上真机。",
        font=font(12.5, "regular"),
        fill=C["muted"],
    )

    save_canvas(img, "03_pace_real2sim_loop.png")


# =============================================================================
# 图 4：部署同源 Python ONNX 实时架构与 7 态安全状态机
# =============================================================================
def draw_fig4():
    img, draw = new_canvas(
        1600,
        920,
        "Stage 04~05 · 部署同源 Python ONNX 实时架构与 7 态安全状态机",
        "一份 policy_core 同时驱动 MuJoCo 独立验收与真机 23-DoF 闭环 · 严格解耦策略推理、双路普通 USB2CAN 与安全看门狗",
    )

    # ==================== 左侧：部署同源运行时架构 ====================
    rrect(draw, (48, 122, 926, 876), radius=16, fill=C["white"], outline=C["blue_bd"], width=2.0, shadow=True)
    pill(draw, 70, 140, "部署同源架构", bg=C["blue"], size=12)
    draw.text((s(188), s(141)), "Python 先跑通（预留后续升级 USB2CANFD / C++ 接口边界）", font=font(16, "bold"), fill=C["ink"])

    # 1. 上游契约输入
    rrect(draw, (72, 188, 902, 260), radius=12, fill=C["purple_bg"], outline=C["purple_bd"], width=1.5)
    draw.text((s(92), s(200)), "03-model-bridge · 策略契约入口", font=font(14, "bold"), fill=C["purple"])
    draw.text(
        (s(92), s(226)),
        "policy.onnx  +  policy_meta.yaml  +  configs/robot_topology.yaml  →  verify_contract.py 锁定 23-DoF 签名",
        font=font(12, "medium"),
        fill=C["dark"],
    )

    # 2. 核心共享层 policy_core
    rrect(draw, (72, 294, 902, 476), radius=14, fill=C["amber_bg"], outline=C["amber"], width=2.2, shadow=True)
    pill(draw, 92, 310, "核心复用层 · 04-sim2sim-onnx/policy_core", bg=C["amber"], size=12)
    draw.text((s(398), s(311)), "Sim2Sim 与真机 100% 共用同一份代码", font=font(14.5, "bold"), fill=C["ink"])

    core_blocks = [
        ("① 状态观测构建", ["real→sim 23关节置换", "IMU 四元数 wxyz", "重力投影 + 历史帧"]),
        ("② ONNX Runtime", ["50 Hz 策略前向推理", "CPUExecutionProvider", "输出 23 维目标动作"]),
        ("③ 动作后处理", ["action_scale + clip", "PACE 位置软限位饱和", "sim→real 23关节还原"]),
    ]
    for i, (bt, blines) in enumerate(core_blocks):
        bx = 92 + i * 268
        rrect(draw, (bx, 350, bx + 252, 458), radius=10, fill=C["white"], outline=C["amber_bd"], width=1.4)
        draw.text((s(bx + 14), s(360)), bt, font=font(13, "bold"), fill=C["ink"])
        draw_text_lines(draw, bx + 14, 386, blines, size=11.5, fill=C["muted"], line_gap=21, bullet="•")
        if i < 2:
            arrow(draw, [(bx + 252, 404), (bx + 266, 404)], color=C["amber"], width=2.2, head=8)

    arrow(draw, [(487, 260), (487, 292)], color=C["purple"], width=2.6)

    # 3. 双后端分叉：左 04-sim2sim-onnx / 右 05-real-deploy
    # 左后端：原生 MuJoCo 验收
    rrect(draw, (72, 534, 390, 852), radius=14, fill=C["teal_bg"], outline=C["teal"], width=1.8, shadow=True)
    pill(draw, 90, 550, "Stage 04 · 离线验收后端", bg=C["teal"], size=11.5)
    draw.text((s(90), s(584)), "04-sim2sim-onnx (MuJoCo)", font=font(15, "bold"), fill=C["ink"])
    draw_text_lines(
        draw,
        90,
        618,
        [
            "脱离 mjlab 框架独立运行",
            "注入 Stage 02 辨识的通信延迟 Δt",
            "注入 20 电机真实阻尼/摩擦 (Ja, d, fc)",
            "注入 3 颗舵机等效响应带宽与限速",
            "校验四元数、重力投影与关节序一致",
            "未通过此关严禁真机通电试跑！",
        ],
        size=12,
        fill=C["dark"],
        line_gap=25,
        bullet="•",
    )
    rrect(draw, (90, 788, 372, 834), radius=8, fill=C["white"], outline=C["teal_bd"], width=1.2)
    draw.text((s(104), s(802)), "拦截 90% 索引/四元数/缩放工程 Bug", font=font(11.5, "bold"), fill=C["teal"])

    # 右后端：真机多总线实时执行
    rrect(draw, (422, 534, 902, 852), radius=14, fill=C["blue_bg"], outline=C["blue"], width=2.0, shadow=True)
    pill(draw, 440, 550, "Stage 05 · 真机硬件后端", bg=C["blue"], size=11.5)
    draw.text((s(614), s(551)), "05-real-deploy (23-DoF)", font=font(15, "bold"), fill=C["ink"])

    hw_threads = [
        ("下肢 · 目标 200 Hz", C["blue"], "USB2CANFD_D #1 (/dev/dmcan_lower) → 腿部 10 电机 MIT"),
        ("上肢和头部 · 目标 200 Hz", C["teal"], "USB2CANFD_D #2 (/dev/dmcan_upper) → 臂 8 + 头 2 电机"),
        ("servo_bus 线程 · 50 Hz", C["amber"], "德晟 DSPower (/dev/ds_ttl) → 3 颗舵机只读，扭矩关闭"),
        ("HI13 IMU + Telemetry 线程", C["indigo"], "HiPNUC HI13 (/dev/usb_imu) 采样 + 日志回流"),
    ]
    hy = 594
    for title, col, desc in hw_threads:
        rrect(draw, (440, hy, 884, hy + 54), radius=9, fill=C["white"], outline=col, width=1.4)
        draw.rectangle([s(440), s(hy + 6), s(447), s(hy + 48)], fill=col)
        draw.text((s(458), s(hy + 7)), title, font=font(12.5, "bold"), fill=col)
        draw.text((s(458), s(hy + 29)), desc, font=font(11.5, "regular"), fill=C["muted"])
        hy += 62

    # policy_core -> 双后端连线
    arrow(draw, [(310, 476), (310, 504), (231, 504), (231, 532)], color=C["teal"], width=2.6)
    arrow_label(draw, 231, 504, "先过离线仿真", bg=C["teal_bg"], bd=C["teal"], fg=C["teal"], size=10.5)
    arrow(draw, [(662, 476), (662, 532)], color=C["blue"], width=2.6)
    arrow_label(draw, 662, 504, "验收通过后切真机", bg=C["blue_bg"], bd=C["blue"], fg=C["blue"], size=10.5)

    # ==================== 右侧：7 态安全状态机 FSM ====================
    rrect(draw, (966, 122, 1552, 876), radius=16, fill=C["white"], outline=C["rose_bd"], width=2.0, shadow=True)
    pill(draw, 988, 140, "真机安全守卫", bg=C["rose"], size=12)
    draw.text((s(1108), s(141)), "部署主流程与急停保护", font=font(16, "bold"), fill=C["ink"])

    fsm_states = [
        ("1. IDLE（上电自检）", C["subtle"], C["slate_bg"], "20 电机无错在线 + 3 舵机应答 + IMU 正常", "电机保持失能状态，等待操作员确认"),
        ("2. ZERO_CHECK（零点复核）", C["blue"], C["blue_bg"], "手动微摆核对 23 关节零点与正方向", "确保与 mjlab MJCF 正方向 100% 一致"),
        ("3. DAMPING（纯阻尼兜底）", C["teal"], C["teal_bg"], "下发 Kp=0, Kd>0 柔和阻尼保护态", "现场确认后从 IDLE 进入，先测急停"),
        ("4. STAND_UP（平滑起立）", C["indigo"], C["indigo_bg"], "3 s 五次曲线平稳过渡到双足站姿", "保持吊装，确认双足到位后验收"),
        ("5. RL_POLICY（双足闭环）", C["emerald"], C["emerald_bg"], "按住 RB 手动接管，原始增益 50 Hz", "开启 PACE 位置软限位饱和 + 日志"),
    ]
    fy = 186
    for i, (st, acc, bg, l1, l2) in enumerate(fsm_states):
        rrect(draw, (992, fy, 1344, fy + 82), radius=12, fill=bg, outline=acc, width=1.8, shadow=True)
        draw.text((s(1008), s(fy + 11)), st, font=font(14, "bold"), fill=acc)
        draw.text((s(1008), s(fy + 38)), l1, font=font(11.5, "regular"), fill=C["dark"])
        draw.text((s(1008), s(fy + 57)), l2, font=font(11.5, "regular"), fill=C["muted"])
        if i < len(fsm_states) - 1:
            arrow(draw, [(1168, fy + 82), (1168, fy + 104)], color=C["muted"], width=2.2, head=8)
        fy += 106

    # E_STOP 急停态卡片（右侧贯通）
    rrect(draw, (1374, 186, 1530, 700), radius=14, fill=C["rose_bg"], outline=C["rose"], width=2.4, shadow=True)
    pill(draw, 1398, 204, "7. E_STOP", bg=C["rose"], size=13)
    draw.text((s(1400), s(242)), "紧急保护态", font=font(15, "bold"), fill=C["rose"])
    draw.text((s(1388), s(272)), "失能反馈目标 <20 ms", font=font(11.5, "bold"), fill=C["ink"])
    draw.text((s(1388), s(292)), "物理停机另行实测", font=font(11.5, "bold"), fill=C["ink"])
    draw.line([s(1388), s(324), s(1516), s(324)], fill=C["rose_bd"], width=s(1.2))
    draw.text((s(1388), s(338)), "触发条件（任一）：", font=font(11.5, "bold"), fill=C["rose"])
    triggers = [
        "物理 / 软件急停",
        "机身倾角 > 55°",
        "|q_des-q| > 1.2 rad",
        "MOS 温 ≥ 70°C",
        "线圈温 ≥ 80°C",
        "CAN 丢帧 > 40ms",
        "舵机超时 > 100ms",
        "NaN / 越界动作",
    ]
    draw_text_lines(draw, 1388, 366, triggers, size=11, fill=C["dark"], line_gap=26, bullet="!")

    draw.text((s(1388), s(604)), "6. DAMPING_LATCHED", font=font(9.5, "bold"), fill=C["rose"])
    draw.text((s(1388), s(626)), "软保护：锁存阻尼", font=font(11, "regular"), fill=C["dark"])
    draw.text((s(1388), s(648)), "1.5 s 后请求失能", font=font(11, "regular"), fill=C["dark"])

    # 各状态指向 E_STOP 的紧急跳转线
    for row_idx in range(1, 5):
        yy = 186 + row_idx * 106 + 41
        arrow(draw, [(1344, yy), (1372, yy)], color=C["rose"], width=1.8, head=7, dashed=True)

    # 底部实机安全提示
    rrect(draw, (992, 730, 1530, 852), radius=12, fill=C["dark"])
    draw.text((s(1010), s(744)), "L1/L2 向导可选 · 固件与手柄现场证据须齐备", font=font(12.5, "bold"), fill="#FDA4AF")
    draw_text_lines(
        draw,
        1010,
        772,
        [
            "① 常规 L3 吊装测试　先测急停，再逐轴微动，最后验证静态站姿 Kp ×0.5",
            "② L4 手动接管　双足策略原始 Kp、Kd ×1.0，舵机关闭扭矩，保持防护",
            "③ 异步增量日志　RB 与链路保护；各总线独立停机并核实失能回读",
        ],
        size=11.5,
        fill="#E2E8F0",
        line_gap=23,
    )

    save_canvas(img, "04_onnx_deploy_and_fsm.png")


def draw_fig5():
    """Large-font, human-friendly 6-step Visual PACE Workflow diagram (2x3 card layout)."""
    w, h = 1600, 1080
    img = Image.new("RGB", (s(w), s(h)), C["bg"])
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, s(w), s(10)], fill=C["blue"])
    draw.rectangle([s(w * 0.62), 0, s(w), s(10)], fill=C["teal"])
    draw.text((s(48), s(28)), "Pikachu V038 · Real2Sim PACE 可视化 6 步全流程", font=font(34, "bold"), fill=C["ink"])
    draw.text(
        (s(48), s(78)),
        "无需敲命令行：在浏览器打开 PACE 平台 (:8088)，先连数字孪生 (:8082) 跑通全流程，再一键切换实机！",
        font=font(19, "medium"),
        fill=C["muted"],
    )
    draw.line([s(48), s(114), s(w - 48), s(114)], fill=C["border"], width=s(2))

    # Mode Banner
    rrect(draw, (48, 132, 780, 214), radius=14, fill=C["blue_bg"], outline=C["blue"], width=2.5)
    draw.text((s(70), s(144)), "模式 1 · 数字孪生仿真联调 (:8082)", font=font(22, "bold"), fill=C["blue"])
    draw.text((s(70), s(178)), "直连 8082 孪生接口桥，3D 画面实时联动，可注入摩擦/延迟验证拟合精度", font=font(16, "regular"), fill=C["ink"])

    draw.text((s(792), s(156)), "⇄", font=font(32, "bold"), fill=C["muted"])

    rrect(draw, (828, 132, 1552, 214), radius=14, fill=C["amber_bg"], outline=C["amber"], width=2.5)
    draw.text((s(850), s(144)), "模式 2 · 实机硬件采集 (双 USB2CANFD)", font=font(22, "bold"), fill=C["amber"])
    draw.text((s(850), s(178)), "复用 100% 相同控制接口与 8 重护栏，网页勾选 7 项现场安全即可执行", font=font(16, "regular"), fill=C["ink"])

    # 2x3 large readable step cards
    cards = [
        ("步骤 1 · 连接与标定核对", [
            "• 填 8082 一键检测数字孪生连通",
            "• 仿真模式可注入真实摩擦/延迟真值",
            "• 一键同步孪生方向与零点至 PACE",
        ], C["blue"], C["blue_bg"]),
        ("步骤 2 · 方案配置与几何预检", [
            "• 下拉选分级：L2 单关节 → L3 肢体 → L4 半身",
            "• 可手动检查中性位起扫的 STL 净空 (≥5 mm)",
            "• 实机模式网页勾选 7 项安全并签发",
        ], C["teal"], C["teal_bg"]),
        ("步骤 3 · 一键采集 (训练 + 验证)", [
            "• 仅所选关节慢进中性位，采集不扫描 STL",
            "• L3/L4 训练 Kp ×1，扫频 20–60 s",
            "• 网页实时看目标/实测曲线与 QC 结论",
        ], C["indigo"], C["indigo_bg"]),
        ("步骤 4 · PACE 辨识拟合 (CMA-ES)", [
            "• 选中通过 QC 的训练集录包点击拟合",
            "• 自动辨识：惯量、阻尼、摩擦、零偏、延迟",
            "• 网页实时看收敛曲线与 5 参数结果表",
        ], C["purple"], C["purple_bg"]),
        ("步骤 5 · 独立跨增益验证门禁", [
            "• 用 1–2 组不同增益的历史录包独立验证",
            "• 每组每关节 RMSE ≤ 0.035 rad（约 2°）",
            "• 曲线叠加对比「实测 vs 预测」是否重合",
        ], C["emerald"], C["emerald_bg"]),
        ("步骤 6 · 安全导出与回灌", [
            "• 仿真结果仅导演练目录 (标 SIMULATED)",
            "• 实机验收通过后一键回灌 identified_pace",
            "• 直接喂给 mjlab 重训与 Stage 04 验收",
        ], C["rose"], C["rose_bg"]),
    ]

    card_w, card_h = 476, 260
    gap_x, gap_y = 38, 34
    start_x, start_y = 48, 246
    for idx, (title, lines, color, bg) in enumerate(cards):
        row = idx // 3
        col = idx % 3
        x1 = start_x + col * (card_w + gap_x)
        y1 = start_y + row * (card_h + gap_y)
        x2, y2 = x1 + card_w, y1 + card_h
        rrect(draw, (x1, y1, x2, y2), radius=16, fill=C["white"], outline=color, width=2.5, shadow=True)
        rrect(draw, (x1 + 14, y1 + 14, x2 - 14, y1 + 66), radius=10, fill=bg)
        draw.text((s(x1 + 26), s(y1 + 25)), title, font=font(23, "bold"), fill=color)
        draw_text_lines(draw, x1 + 24, y1 + 88, lines, size=18, weight="regular", fill=C["ink"], line_gap=48)
        if col < 2:
            draw.text((s(x2 + 6), s(y1 + card_h / 2 - 18)), "→", font=font(28, "bold"), fill=C["subtle"])

    # Bottom Safety & Red-line Box
    rrect(draw, (48, 842, 1552, 1036), radius=16, fill=C["dark"])
    draw.text((s(76), s(860)), "三大核心保障（仿真与实机完全一致）", font=font(22, "bold"), fill="#38BDF8")
    draw_text_lines(
        draw,
        76,
        904,
        [
            "1. 现场确认进位和扫频路径。当前角预写 → 1.5s 柔和接入 → ≥3s 慢进中性位 → 保持 → 扫频 → 回中性 → 阻尼刹车 → 失能",
            "2. 随时可停：8088 平台与 8082 孪生均常驻红色急停按钮；超温、过速、超限、跟踪发散或断联自动秒停失能",
            "3. 严格防污染：仿真演练数据自动标记 SIMULATED，代码硬拦截禁止覆盖实机 identified_pace.yaml 真源",
        ],
        size=18,
        fill="#F1F5F9",
        line_gap=40,
    )
    save_canvas(img, "05_twin_first_pace.png")


def draw_fig8_pace_web_arch():
    """Large-font dual-mode architecture diagram showing :8088 Web <-> :8082 Twin & Real Hardware."""
    w, h = 1600, 920
    img = Image.new("RGB", (s(w), s(h)), C["bg"])
    draw = ImageDraw.Draw(img)
    draw.rectangle([0, 0, s(w), s(10)], fill=C["teal"])
    draw.rectangle([s(w * 0.5), 0, s(w), s(10)], fill=C["blue"])
    draw.text((s(48), s(28)), "双模式同接口架构：为何仿真跑通后能无缝切到实机？", font=font(34, "bold"), fill=C["ink"])
    draw.text(
        (s(48), s(78)),
        "PACE 平台 (:8088) 只调用一套标准电机接口 (BaseRigInterface)，底层一键切换「8082 数字孪生」或「真实电机」",
        font=font(19, "medium"),
        fill=C["muted"],
    )
    draw.line([s(48), s(114), s(w - 48), s(114)], fill=C["border"], width=s(2))

    # Left: Browser Web UI (:8088)
    rrect(draw, (48, 150, 468, 760), radius=18, fill=C["white"], outline=C["blue"], width=3, shadow=True)
    rrect(draw, (64, 168, 452, 234), radius=12, fill=C["blue"])
    draw.text((s(86), s(184)), "PACE 可视化平台 (:8088)", font=font(24, "bold"), fill="#FFFFFF")
    draw_text_lines(
        draw,
        74,
        262,
        [
            "用户全程在浏览器点击操作：",
            "",
            "• 一键切换 仿真 / 实机 模式",
            "• 可视化选阶段、分组、扫频参数",
            "• 网页勾选 7 项实机安全检查",
            "• 实时看目标/实测跟踪波形",
            "• 一键运行 CMA-ES 辨识拟合",
            "• 一键跨增益验证与参数导出",
            "• 顶部常驻红色 3×0xFD 急停",
        ],
        size=19,
        fill=C["ink"],
        line_gap=48,
    )

    # Arrow 1
    draw.text((s(482), s(425)), "══▶", font=font(30, "bold"), fill=C["blue"])

    # Middle: Shared Core Contract
    rrect(draw, (550, 150, 1020, 760), radius=18, fill=C["white"], outline=C["purple"], width=3, shadow=True)
    rrect(draw, (566, 168, 1004, 234), radius=12, fill=C["purple"])
    draw.text((s(588), s(184)), "唯一共用核心层 (100% 同代码)", font=font(24, "bold"), fill="#FFFFFF")
    draw_text_lines(
        draw,
        578,
        262,
        [
            "同一套控制契约 BaseRigInterface：",
            "  open / switch_mit_mode",
            "  enable_joints / send_mit_robot",
            "  refresh_all / disable_all",
            "",
            "同一套安全与采集流水线：",
            "• 可手动检查 STL 净空，采集不自动扫描",
            "• 8 重实时护栏 (温/速/力/差/超时)",
            "• 200 Hz 重采样 + QC 质检门禁",
            "• MuJoCo CMA-ES 拟合 + 跨增益验收",
        ],
        size=18,
        fill=C["ink"],
        line_gap=44,
    )

    # Arrows right (top & bottom)
    draw.text((s(1036), s(280)), "══▶", font=font(30, "bold"), fill=C["teal"])
    draw.text((s(1036), s(580)), "══▶", font=font(30, "bold"), fill=C["amber"])

    # Right Top: Mode 1 Digital Twin (:8082)
    rrect(draw, (1108, 150, 1552, 434), radius=18, fill=C["teal_bg"], outline=C["teal"], width=3, shadow=True)
    rrect(draw, (1124, 166, 1536, 224), radius=10, fill=C["teal"])
    draw.text((s(1144), s(180)), "模式 1 · 数字孪生 (:8082)", font=font(23, "bold"), fill="#FFFFFF")
    draw_text_lines(
        draw,
        1132,
        244,
        [
            "TwinRemotePaceRig → 接口桥 :8083",
            "• 实时驱动 8082 的 3D 机器人运动",
            "• 真实 V038 质量/惯量/重力 + 1ms 步长",
            "• 严格模拟 DM4310P/4310/3507 量程",
            "• 支持注入自定义摩擦/阻尼/延迟真值",
        ],
        size=17,
        fill=C["ink"],
        line_gap=36,
    )

    # Right Bottom: Mode 2 Real Robot (USB2CANFD_D)
    rrect(draw, (1108, 476, 1552, 760), radius=18, fill=C["amber_bg"], outline=C["amber"], width=3, shadow=True)
    rrect(draw, (1124, 492, 1536, 550), radius=10, fill=C["amber"])
    draw.text((s(1144), s(506)), "模式 2 · 实机硬件 (CANFD)", font=font(23, "bold"), fill="#FFFFFF")
    draw_text_lines(
        draw,
        1132,
        570,
        [
            "DMCanFDRig → 双路 USB2CANFD_D",
            "• lower ch0/1 (双腿 10) + upper (双臂 8)",
            "• 实测方向与零点偏置双向自动换算",
            "• 上电前核对固件 PMAX/VMAX/TMAX",
            "• 验收通过后一键回灌实机参数真源",
        ],
        size=17,
        fill=C["ink"],
        line_gap=36,
    )

    # Bottom footer
    rrect(draw, (48, 796, 1552, 876), radius=12, fill=C["dark"])
    draw.text(
        (s(76), s(822)),
        "启动方式：终端 1 运行 python3 digital_twin/launch.py  (开 :8082)   |   终端 2 运行 python3 02-real2sim-pace/launch_web.py  (开 :8088)",
        font=font(19, "bold"),
        fill="#E2E8F0",
    )

    out_path = ROOT / "02-real2sim-pace" / "docs" / "images" / "08_pace_web_architecture.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out = img.resize((img.size[0] // SCALE, img.size[1] // SCALE), Image.Resampling.LANCZOS)
    out.save(out_path, format="PNG", optimize=True)
    print(f"[OK] Saved {out_path} ({out.size[0]}x{out.size[1]})")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--figure", choices=("all", "twin-first"), default="all")
    args = parser.parse_args()
    if args.figure == "all":
        draw_fig1()
        draw_fig2()
        draw_fig3()
        draw_fig4()
    draw_fig5()
    draw_fig8_pace_web_arch()
