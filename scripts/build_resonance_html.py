"""Build self-contained HTML resonance analysis report from data.json.

Reads docs/resonance_report/data.json and writes docs/resonance_report/index.html.
Zero external CDN dependencies — all charts, animations, and interactivity run offline.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs/resonance_report"
DATA_PATH = OUT / "data.json"
HTML_PATH = OUT / "index.html"

HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Pikachu V038 整机固有频率与腿部共振深度分析报告</title>
<style>
  :root {
    --bg: #f6f8fb;
    --card: #ffffff;
    --ink: #0f172a;
    --muted: #475569;
    --subtle: #64748b;
    --line: #e2e8f0;
    --navy: #0b1220;
    --navy2: #111c30;
    --blue: #0284c7;
    --teal: #0d9488;
    --amber: #d97706;
    --coral: #e11d48;
    --mint: #059669;
    --violet: #7c3aed;
    --shadow: 0 10px 30px rgba(15, 23, 42, 0.06);
    --radius: 14px;
  }
  * { box-sizing: border-box; }
  html { scroll-behavior: smooth; }
  body {
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Noto Sans CJK SC", "PingFang SC", "Microsoft YaHei", sans-serif;
    background: var(--bg);
    color: var(--ink);
    line-height: 1.65;
  }
  code, .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size: 0.92em; }
  a { color: var(--blue); text-decoration: none; }
  a:hover { text-decoration: underline; }

  /* Hero */
  .hero {
    background: radial-gradient(1100px 420px at 85% 0%, rgba(14,165,233,0.22), transparent 60%),
                radial-gradient(900px 380px at 10% 100%, rgba(251,191,36,0.14), transparent 55%),
                linear-gradient(135deg, #0b1220 0%, #10203a 100%);
    color: #f1f5f9;
    padding: 52px 24px 44px;
    border-bottom: 1px solid #1e293b;
  }
  .container { max-width: 1200px; margin: 0 auto; }
  .eyebrow {
    display: inline-flex; align-items: center; gap: 8px;
    font-size: 12px; font-weight: 700; letter-spacing: 0.08em; text-transform: uppercase;
    color: #38bdf8; background: rgba(56,189,248,0.12); border: 1px solid rgba(56,189,248,0.3);
    padding: 5px 12px; border-radius: 999px;
  }
  .hero h1 { font-size: clamp(28px, 4vw, 42px); margin: 16px 0 12px; line-height: 1.22; letter-spacing: -0.02em; }
  .hero p.lead { max-width: 820px; font-size: 16.5px; color: #cbd5e1; margin: 0 0 28px; }
  .kpi-grid { display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 14px; }
  .kpi {
    background: rgba(15, 23, 42, 0.65); border: 1px solid rgba(148, 163, 184, 0.22);
    border-radius: 12px; padding: 16px 18px; backdrop-filter: blur(8px);
  }
  .kpi .label { font-size: 12px; color: #94a3b8; margin-bottom: 6px; }
  .kpi .val { font-size: 28px; font-weight: 800; line-height: 1.1; }
  .kpi .val.teal { color: #38bdf8; }
  .kpi .val.amber { color: #fbbf24; }
  .kpi .val.coral { color: #fb7185; }
  .kpi .val.mint { color: #34d399; }
  .kpi .sub { font-size: 12.5px; color: #cbd5e1; margin-top: 6px; }

  /* Sticky Nav */
  .subnav {
    position: sticky; top: 0; z-index: 40;
    background: rgba(255,255,255,0.92); backdrop-filter: blur(10px);
    border-bottom: 1px solid var(--line);
  }
  .subnav .container { display: flex; gap: 6px; overflow-x: auto; padding: 10px 16px; }
  .subnav a {
    white-space: nowrap; font-size: 13px; font-weight: 600; color: var(--muted);
    padding: 6px 12px; border-radius: 8px; transition: 0.15s;
  }
  .subnav a:hover { background: #e0f2fe; color: var(--blue); text-decoration: none; }

  /* Sections */
  main { padding: 28px 24px 72px; }
  section { margin: 0 auto 32px; max-width: 1200px; scroll-margin-top: 68px; }
  .card {
    background: var(--card); border: 1px solid var(--line); border-radius: var(--radius);
    padding: 26px 28px; box-shadow: var(--shadow);
  }
  .sec-head { display: flex; align-items: baseline; justify-content: space-between; gap: 16px; flex-wrap: wrap; margin-bottom: 16px; }
  .sec-num { font-size: 12px; font-weight: 800; color: var(--blue); letter-spacing: 0.08em; text-transform: uppercase; }
  h2 { font-size: 24px; margin: 4px 0 6px; letter-spacing: -0.01em; }
  h3 { font-size: 17px; margin: 18px 0 8px; color: var(--ink); }
  .sec-desc { color: var(--muted); font-size: 14.5px; margin: 0; }

  /* Plain-language callout */
  .plain {
    background: linear-gradient(90deg, #f0f9ff 0%, #f8fafc 100%);
    border-left: 4px solid var(--blue); border-radius: 0 10px 10px 0;
    padding: 13px 16px; margin: 14px 0 18px; font-size: 14.2px; color: #1e293b;
  }
  .plain.warn { background: linear-gradient(90deg, #fffbeb 0%, #f8fafc 100%); border-left-color: var(--amber); }
  .plain.danger { background: linear-gradient(90deg, #fff1f2 0%, #f8fafc 100%); border-left-color: var(--coral); }
  .plain.good { background: linear-gradient(90deg, #ecfdf5 0%, #f8fafc 100%); border-left-color: var(--mint); }
  .plain strong.tag {
    display: inline-block; font-size: 11.5px; font-weight: 800; letter-spacing: 0.04em;
    padding: 2px 7px; border-radius: 4px; margin-right: 6px; vertical-align: 1px;
    background: #0284c7; color: #fff;
  }
  .plain.warn strong.tag { background: #d97706; }
  .plain.danger strong.tag { background: #e11d48; }
  .plain.good strong.tag { background: #059669; }

  /* Grids */
  .grid-2 { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 20px; }
  .grid-3 { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 16px; }
  @media (max-width: 960px) {
    .kpi-grid { grid-template-columns: repeat(2, minmax(0, 1fr)); }
    .grid-2, .grid-3 { grid-template-columns: 1fr; }
  }

  /* Controls */
  .toolbar {
    display: flex; flex-wrap: wrap; align-items: center; gap: 10px 14px;
    background: #f8fafc; border: 1px solid var(--line); border-radius: 10px;
    padding: 10px 14px; margin-bottom: 14px; font-size: 13.5px;
  }
  .toolbar label { font-weight: 600; color: var(--muted); display: inline-flex; align-items: center; gap: 6px; }
  select, button.btn {
    font-family: inherit; font-size: 13px; font-weight: 600;
    padding: 6px 11px; border-radius: 7px; border: 1px solid #cbd5e1;
    background: #fff; color: var(--ink); cursor: pointer; transition: 0.15s;
  }
  select:focus, button.btn:hover { border-color: var(--blue); outline: none; }
  button.btn.active { background: var(--blue); color: #fff; border-color: var(--blue); }
  input[type="range"] { accent-color: var(--blue); cursor: pointer; }

  /* Video */
  .video-wrap {
    background: #0b1220; border-radius: 12px; overflow: hidden; border: 1px solid #1e293b;
    box-shadow: 0 14px 36px rgba(11,18,32,0.22);
  }
  .video-wrap video { width: 100%; display: block; aspect-ratio: 16 / 9; }
  .chapter-btns { display: grid; grid-template-columns: repeat(4, minmax(0, 1fr)); gap: 10px; margin-top: 12px; }
  @media (max-width: 780px) { .chapter-btns { grid-template-columns: repeat(2, minmax(0, 1fr)); } }
  .chapter-btn {
    text-align: left; padding: 10px 12px; border-radius: 10px;
    border: 1px solid var(--line); background: #f8fafc; cursor: pointer; transition: 0.15s;
  }
  .chapter-btn:hover, .chapter-btn.active { border-color: var(--blue); background: #e0f2fe; }
  .chapter-btn .ct { font-size: 11px; font-weight: 800; color: var(--blue); }
  .chapter-btn .cn { font-size: 13.5px; font-weight: 700; color: var(--ink); margin-top: 2px; }
  .chapter-btn .cd { font-size: 12px; color: var(--subtle); margin-top: 2px; }

  /* Charts */
  .chart-box {
    border: 1px solid var(--line); border-radius: 10px; padding: 12px; background: #fff;
    overflow: hidden;
  }
  .chart-title { font-size: 13.5px; font-weight: 700; color: var(--ink); margin-bottom: 6px; display: flex; justify-content: space-between; align-items: center; }
  .chart-title span.meta { font-size: 12px; font-weight: 500; color: var(--subtle); }
  svg.chart { width: 100%; height: auto; display: block; }
  canvas#legSimCanvas { width: 100%; height: auto; display: block; border-radius: 10px; background: #0b1220; }

  /* Tables */
  .table-wrap { overflow-x: auto; }
  table { width: 100%; border-collapse: collapse; font-size: 13px; }
  th, td { padding: 8px 10px; border-bottom: 1px solid var(--line); text-align: right; white-space: nowrap; }
  th { background: #f8fafc; color: var(--muted); font-weight: 700; position: sticky; top: 0; }
  th:first-child, td:first-child { text-align: left; font-weight: 600; }
  tr:hover td { background: #f8fafc; }
  .pill {
    display: inline-block; font-size: 11px; font-weight: 700; padding: 2px 7px; border-radius: 999px;
  }
  .pill.ok { background: #dcfce7; color: #166534; }
  .pill.warn { background: #fef3c7; color: #92400e; }
  .pill.bad { background: #ffe4e6; color: #9f1239; }

  /* Legend */
  .legend { display: flex; flex-wrap: wrap; gap: 14px; font-size: 12.5px; color: var(--muted); margin-top: 8px; }
  .legend i { display: inline-block; width: 12px; height: 4px; border-radius: 2px; vertical-align: middle; margin-right: 5px; }
  .legend i.dot { width: 9px; height: 9px; border-radius: 50%; }

  /* Action Cards */
  .rec-card { border: 1px solid var(--line); border-radius: 12px; padding: 16px 18px; background: #fff; }
  .rec-card .prio { font-size: 11px; font-weight: 800; padding: 2px 8px; border-radius: 999px; display: inline-block; margin-bottom: 8px; }
  .rec-card .prio.p0 { background: #ffe4e6; color: #9f1239; }
  .rec-card .prio.p1 { background: #fef3c7; color: #92400e; }
  .rec-card .prio.p2 { background: #e0f2fe; color: #075985; }
  .rec-card h4 { margin: 0 0 6px; font-size: 15.5px; }
  .rec-card p { margin: 0; font-size: 13.5px; color: var(--muted); }

  footer { text-align: center; color: var(--subtle); font-size: 12.5px; padding: 20px 24px 48px; }
</style>
</head>
<body>

<header class="hero">
  <div class="container">
    <div class="eyebrow">PIKACHU V038 · REAL2SIM PACE 辨识参数 · 共振专项分析</div>
    <h1>机器人共振风险、整机固有频率与开/闭环控制分析报告</h1>
    <p class="lead">
      本报告基于仓库唯一真源 <code>configs/actuators/identified_pace.yaml</code>（18 关节 PACE 实机辨识参数）、
      <code>digital_twin/configs/pd_tuning_profile.yaml</code>（实机 Round-3 PD 增益）以及 MuJoCo V038 完整装配模型（<code>12.330 kg</code>，含 <code>2.067 kg</code> 头壳），
      系统回答三个工程问题：<b>① 整机会在哪些频率发抖？② 为什么腿部最容易共振且左右腿不一样？③ 开环、闭环 PD 和通信延迟分别把稳定性推向何方？</b>
    </p>
    <div class="kpi-grid">
      <div class="kpi">
        <div class="label">完整站立最低振荡模态 (训练 PD)</div>
        <div class="val teal">1.37 Hz</div>
        <div class="sub">阻尼比 ζ = 0.57 · 装上 2.07 kg 头壳后从 1.72 Hz 跌落 20%</div>
      </div>
      <div class="kpi">
        <div class="label">髋俯仰 → 膝关节耦合共振峰</div>
        <div class="val amber">3.03 Hz</div>
        <div class="sub">3 Hz 激励下膝角放大 11×；左膝比右膝摆幅大 28%</div>
      </div>
      <div class="kpi">
        <div class="label">脚底 2 N×40 ms 冲击位移 (开环 vs 闭环)</div>
        <div class="val coral">10.3 → 2.7 mm</div>
        <div class="sub">开环飘摆失稳风险极高；闭环训练 PD 压降 74%</div>
      </div>
      <div class="kpi">
        <div class="label">辨识最大左右不对称项</div>
        <div class="val mint">3.07× / 13.6×</div>
        <div class="sub">右膝粘性阻尼是左膝 3.07×；右踝摩擦是左踝 13.6×</div>
      </div>
    </div>
  </div>
</header>

<nav class="subnav">
  <div class="container">
    <a href="#sec-tldr">0. 一分钟结论</a>
    <a href="#sec-video">1. MuJoCo 实染动画</a>
    <a href="#sec-sim">2. 互动共振模拟器</a>
    <a href="#sec-params">3. 辨识参数与不对称</a>
    <a href="#sec-modes">4. 整机固有频率与极点</a>
    <a href="#sec-bode">5. 开环 vs 闭环 Bode</a>
    <a href="#sec-delay">6. 延迟稳定性边界</a>
    <a href="#sec-time">7. 时域冲击与结构挠曲</a>
    <a href="#sec-fft">8. Pre-train FFT 实证</a>
    <a href="#sec-action">9. 落地改进清单</a>
  </div>
</nav>

<main>
  <!-- 0. TL;DR -->
  <section id="sec-tldr">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Executive Summary</div>
          <h2>先说人话：这台机器人最容易在什么时候“抖起来”？</h2>
        </div>
      </div>
      <div class="grid-3">
        <div class="plain warn" style="margin:0;">
          <strong class="tag">风险 1</strong><b>走路节奏撞上整机低频 (1.1–1.7 Hz)</b><br>
          装上 2.07 kg 头壳后，整机最软的摇晃频率从 1.72 Hz 掉到 <b>1.37 Hz</b>。这正好踩在双足慢走（每秒 1~1.6 步）的脚下——相当于推秋千每次都推在点上，头重脚轻感会明显放大。
        </div>
        <div class="plain danger" style="margin:0;">
          <strong class="tag">风险 2</strong><b>腿部 3.0 Hz 耦合共振 + 左右腿“步调不一”</b><br>
          即使你只摇动髋俯仰，<b>3.03 Hz 附近</b>膝关节也会被剧烈带偏（比 1 Hz 时大 11 倍）。更要命的是辨识发现<b>右膝阻尼是左膝 3.07 倍</b>，导致同频激励下左腿振幅大 28%、左右相位不同，直行容易越走越偏。
        </div>
        <div class="plain" style="margin:0;">
          <strong class="tag">风险 3</strong><b>闭环刚度高 + 20 ms 延迟 = 尖锐振铃</b><br>
          开环（无 PD）像没装避震的板车，受撞击就飘 10.3 mm；闭环 PD 能把位移压到 1~2.7 mm，但 <b>Kp 开得越高，遇到 50 Hz 策略 20 ms 延迟时相位裕度掉得越快</b>，一旦掉破 0° 就会自己高频颤抖（自激振荡）。
        </div>
      </div>
    </div>
  </section>

  <!-- 1. VIDEO -->
  <section id="sec-video">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 01 · MuJoCo Rendered Video</div>
          <h2>4 场景实染动画：亲眼看清开环、闭环、耦合共振与结构弯曲</h2>
          <p class="sec-desc">直接基于 V038 完整装配 MuJoCo 模型（12.33 kg，EGL 物理渲染 + 同步波形叠加），点击下方卡片一键跳到对应场景。</p>
        </div>
      </div>
      <div class="video-wrap">
        <video id="resVideo" controls preload="metadata" playsinline>
          <source src="resonance-analysis.mp4" type="video/mp4">
          你的浏览器不支持 MP4 视频播放，请直接打开同目录下的 <code>resonance-analysis.mp4</code>。
        </video>
      </div>
      <div class="chapter-btns">
        <button class="chapter-btn active" onclick="seekVideo(0, this)">
          <div class="ct">00:00 – 00:05 · 场景 01</div>
          <div class="cn">开环 vs 闭环脚底冲击</div>
          <div class="cd">2 N×40 ms：开环 10.3 mm vs PD 2.7 mm</div>
        </button>
        <button class="chapter-btn" onclick="seekVideo(5, this)">
          <div class="ct">00:05 – 00:10 · 场景 02</div>
          <div class="cn">3.0 Hz 髋→膝非对称共振</div>
          <div class="cd">左膝 (b=0.108) vs 右膝 (b=0.333)</div>
        </button>
        <button class="chapter-btn" onclick="seekVideo(10, this)">
          <div class="ct">00:10 – 00:15 · 场景 03</div>
          <div class="cn">整机站立主导低频模态</div>
          <div class="cd">12.33 kg 含头壳 · 1.1–1.4 Hz 晃动</div>
        </button>
        <button class="chapter-btn" onclick="seekVideo(15, this)">
          <div class="ct">00:15 – 00:20 · 场景 04</div>
          <div class="cn">假设小腿侧弯振型</div>
          <div class="cd">10.68 Hz（假设灵敏度，非实测）</div>
        </button>
      </div>
      <div class="plain good">
        <strong class="tag">怎么看这个视频</strong>
        为了让微小的振动肉眼可见，3D 画面中的偏移做了适度放大（场景 01 放大 6×、02 放大 3×、03 放大 4×、04 放大 35×），但<b>右侧实时曲线和数值是 100% 真实未放大的物理量</b>。场景 04 的小腿弯曲属于基于 3D 打印材料（PETG-CF/PA12）的假设灵敏度，用于提醒“脚着地冲击高频分量”潜在风险。
      </div>
    </div>
  </section>

  <!-- 2. INTERACTIVE SIMULATOR -->
  <section id="sec-sim">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 02 · Interactive Lab</div>
          <h2>互动式双腿共振模拟器：自己拖动频率，感受“共振爆发”</h2>
          <p class="sec-desc">使用真实辨识的左/右膝转动惯量（含电机转子 <code>armature</code>）与粘性阻尼 <code>b</code>，实时解算带延迟的二阶弹簧-阻尼微分方程。</p>
        </div>
      </div>
      <div class="toolbar">
        <label>激励频率 <input type="range" id="simFreq" min="0.2" max="12.0" step="0.1" value="3.0" style="width:150px;"> <span class="mono" id="simFreqVal" style="min-width:52px;color:var(--blue);font-weight:800;">3.0 Hz</span></label>
        <label>控制模式
          <select id="simCtrl">
            <option value="open">开环 (Kp=0, Kd=0)</option>
            <option value="train" selected>闭环 · 训练 PD (Kp=8.71, Kd=0.554)</option>
            <option value="bench">闭环 · 实机 R3 PD (Kp=13.0, Kd=0.50)</option>
            <option value="twin">闭环 · 孪生高刚度 PD (Kp=45.0, Kd=2.2)</option>
          </select>
        </label>
        <label>控制延迟
          <select id="simDelay">
            <option value="0" selected>0 ms (理想)</option>
            <option value="10">10 ms (CAN/通信)</option>
            <option value="20">20 ms (50 Hz 策略周期)</option>
            <option value="30">30 ms (恶劣延迟)</option>
          </select>
        </label>
        <button class="btn" onclick="resetLegSim()">重置</button>
        <button class="btn active" id="simPlayBtn" onclick="toggleLegSim()">暂停</button>
      </div>
      <canvas id="legSimCanvas" width="1140" height="360"></canvas>
      <div class="plain" id="simInsight">
        <strong class="tag">实时解说</strong>
        当前位于 <b>3.0 Hz</b> 附近——你可以试着把控制模式切到「实机 R3 PD」，再把延迟切到「<b>20 ms</b>」或「<b>30 ms</b>」，就能立刻看到左腿（阻尼小）出现剧烈振铃甚至发散，而右腿（阻尼大）相对稳住但相位滞后不同！
      </div>
    </div>
  </section>

  <!-- 3. IDENTIFIED PARAMS & ASYMMETRY -->
  <section id="sec-params">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 03 · Identified Parameters & Asymmetry</div>
          <h2>辨识参数体检：左右腿根本不是“对称双胞胎”</h2>
          <p class="sec-desc">数据来源：<code>configs/actuators/identified_pace.yaml</code>（L3 四肢辨识于 2026-12-21）。共振频率看 <code>√(Kp/J)</code>，能不能刹住震动看阻尼 <code>b</code>，低速会不会发卡看静摩擦 <code>f</code>。</p>
        </div>
      </div>
      <div class="grid-2">
        <div class="chart-box">
          <div class="chart-title">腿部粘性阻尼 b (N·m·s/rad)：左腿 vs 右腿 <span class="meta">右膝是左膝 3.07×</span></div>
          <svg id="chartDamping" class="chart" viewBox="0 0 540 250"></svg>
          <div class="legend">
            <span><i style="background:#f59e0b"></i>左腿 (left)</span>
            <span><i style="background:#0284c7"></i>右腿 (right)</span>
          </div>
        </div>
        <div class="chart-box">
          <div class="chart-title">腿部静/库仑摩擦 f (N·m)：左腿 vs 右腿 <span class="meta">右踝是左踝 13.61×</span></div>
          <svg id="chartFriction" class="chart" viewBox="0 0 540 250"></svg>
          <div class="legend">
            <span><i style="background:#f59e0b"></i>左腿 (left)</span>
            <span><i style="background:#0284c7"></i>右腿 (right)</span>
          </div>
        </div>
      </div>
      <div class="chart-box" style="margin-top:16px;">
        <div class="chart-title">腿部等效转子惯量 armature (kg·m²)：左腿 vs 右腿 <span class="meta">左髋横滚 1.91× · 左髋偏航 1.54×</span></div>
        <svg id="chartArmature" class="chart" viewBox="0 0 1100 220"></svg>
      </div>

      <div class="plain warn">
        <strong class="tag">人话解读</strong>
        为什么左右腿电机型号一样，辨识出的参数却差这么多？两个常见原因：① <b>机械装配公差</b>（轴承预紧、线束拖拽、3D 打印件同心度差导致一侧更紧/阻尼更高）；② <b>辨识激励幅值与信噪比</b>（比如 <code>hip_roll</code> 行程窄，静摩擦和阻尼容易相互耦合）。但不管原因是什么，在<b>共振动力学</b>上这直接导致：<b>左腿更“弹”、右腿更“闷”</b>。走路时两边同时发指令，右腿跟得慢半拍、幅度小一截，不仅容易左右晃，还会持续攒出偏航角（与 HANDOVER 里直行右偏现象高度呼应）。
      </div>

      <div class="table-wrap" style="margin-top:14px;">
        <table id="asymTable"></table>
      </div>
    </div>
  </section>

  <!-- 4. WHOLE-BODY MODES -->
  <section id="sec-modes">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 04 · Whole-Body Natural Frequencies</div>
          <h2>整机固有频率与 s 平面极点图：谁在晃、在几赫兹晃？</h2>
          <p class="sec-desc">在 MuJoCo 接触约束切空间内对全部 11 种构型做精确线性化特征值分解（误差 &lt; 10⁻⁹），直观看到极点在复平面上的位置。</p>
        </div>
      </div>
      <div class="toolbar">
        <label>选择分析工况
          <select id="modeCaseSel"></select>
        </label>
        <span id="modeCaseSummary" style="color:var(--muted); font-size:13px;"></span>
      </div>
      <div class="grid-2">
        <div class="chart-box">
          <div class="chart-title">s 平面极点分布图 (实部 σ vs 虚部 ω/2π) <span class="meta">越靠右越不稳定，越靠上频率越高</span></div>
          <svg id="chartSPole" class="chart" viewBox="0 0 540 330"></svg>
          <div class="legend">
            <span><i class="dot" style="background:#e11d48"></i>失稳极点 (σ &gt; 0)</span>
            <span><i class="dot" style="background:#d97706"></i>欠阻尼振荡 (ζ &lt; 0.5)</span>
            <span><i class="dot" style="background:#0284c7"></i>良好阻尼振荡 (ζ ≥ 0.5)</span>
            <span><i class="dot" style="background:#64748b"></i>过阻尼实极点</span>
          </div>
        </div>
        <div class="chart-box">
          <div class="chart-title">关键工况最低振荡频率 vs 步态危险带 <span class="meta">装头壳导致主频下降 20%</span></div>
          <svg id="chartModeCompare" class="chart" viewBox="0 0 540 330"></svg>
        </div>
      </div>

      <div class="plain">
        <strong class="tag">怎么读极点图</strong>
        把复平面想象成机器人的“情绪体检表”：<b>纵轴</b>是振动频率（Hz），越往上抖得越快；<b>横轴</b>是衰减速度（实部 σ），<b>必须在 0 线左边才是稳定的</b>，越靠左停得越快，一旦跑到 0 线右边就会像倒立的扫把一样自己倒下去。你可以切换「完整站立 · 开环」看看右边冒出多少红点（<b>10 个失稳极点</b>），再切到「完整站立 · 训练 PD」看看它们是如何被拉回左边（只剩 1 个需要外环平衡的整体倾倒趋势）。
      </div>

      <div class="table-wrap" style="margin-top:12px;">
        <table id="modesTable"></table>
      </div>
    </div>
  </section>

  <!-- 5. OPEN VS CLOSED BODE -->
  <section id="sec-bode">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 05 · Open-Loop vs Closed-Loop Bode Analysis</div>
          <h2>开环 vs 闭环频响分析（Bode 图）：共振峰到底长在哪？</h2>
          <p class="sec-desc">用两种视角看同一条腿：① <b>闭环指令传递</b>（你发正弦指令，关节跟得有多响、滞后多少）；② <b>外力扰动导纳</b>（外界踢它 1 N·m，它会被踢偏多少）。</p>
        </div>
      </div>
      <div class="toolbar">
        <label>传递通道
          <select id="bodePairSel">
            <option value="hip_pitch->knee" selected>hip_pitch → knee（最危险跨关节耦合！）</option>
            <option value="hip_pitch->hip_pitch">hip_pitch → hip_pitch（髋俯仰自身）</option>
            <option value="knee->knee">knee → knee（膝关节自身）</option>
            <option value="knee->hip_pitch">knee → hip_pitch（膝反作用髋）</option>
            <option value="hip_roll->hip_roll">hip_roll → hip_roll（侧向横滚）</option>
            <option value="hip_yaw->hip_yaw">hip_yaw → hip_yaw（偏航扭转）</option>
            <option value="ankle_pitch->ankle_pitch">ankle_pitch → ankle_pitch（脚踝俯仰）</option>
          </select>
        </label>
        <label>视角
          <button class="btn active" id="bodeModeCl" onclick="setBodeMode('cl')">闭环指令跟踪 T(jω)</button>
          <button class="btn" id="bodeModeAdm" onclick="setBodeMode('adm')">外力扰动导纳 q/τ (含开环!)</button>
        </label>
        <label>对比腿侧
          <select id="bodeSideSel">
            <option value="both" selected>左右对比 (Train PD)</option>
            <option value="left_all">左腿 · 全控制方案对比</option>
            <option value="right_all">右腿 · 全控制方案对比</option>
          </select>
        </label>
      </div>
      <div class="grid-2">
        <div class="chart-box">
          <div class="chart-title">幅频响应 Magnitude (dB) <span class="meta" id="bodePeakMeta"></span></div>
          <svg id="chartBodeMag" class="chart" viewBox="0 0 540 270"></svg>
        </div>
        <div class="chart-box">
          <div class="chart-title">相频响应 Phase (deg) <span class="meta">滞后越接近 -180° 越容易反相自激</span></div>
          <svg id="chartBodePhase" class="chart" viewBox="0 0 540 270"></svg>
        </div>
      </div>
      <div id="bodeLegend" class="legend"></div>

      <div class="grid-2" style="margin-top:16px;">
        <div class="plain good" style="margin:0;">
          <strong class="tag">开环控制的特点</strong>
          切到「外力扰动导纳」可以看到，<b>开环 (Kp=0, Kd=0)</b> 在 0.1~1 Hz 低频段比闭环软出 <b>20~35 dB（10~55 倍！）</b>，任何一点重心晃动或地板不平都会把它推偏很远；好处是它没有人为的相位超前放大，不存在高频“控制器自己跟自己打架”。
        </div>
        <div class="plain warn" style="margin:0;">
          <strong class="tag">闭环控制的特点</strong>
          <b>闭环 PD</b> 在低频牢牢钉住位置（导纳大幅降低），但它引入了虚拟弹簧——弹簧配质量必然造出新的固有峰（训练 PD 约 <b>2.8~3.2 Hz</b>，实机 R3 PD 约 <b>3.5~4.5 Hz</b>，孪生高刚度 PD 直接推到 <b>6~8 Hz</b>）。一旦 RL 策略输出的高频抖动或着地冲击刚好落在峰上，就会被放大。
        </div>
      </div>
    </div>
  </section>

  <!-- 6. DELAY STABILITY -->
  <section id="sec-delay">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 06 · Control & Communication Delay</div>
          <h2>延迟才是隐形杀手：为什么仿真稳如老狗，实机却容易高频颤？</h2>
          <p class="sec-desc">虽然底层 CAN 实测延迟仅 ~0.7 ms，但 <b>50 Hz RL 策略本身就有 20 ms 决策周期</b>，德晟舵机还有 ~20 ms 通信延迟。延迟不改变幅值，却会按 <code>−ωτ</code> 疯狂吃掉相位裕度！</p>
        </div>
      </div>
      <div class="toolbar">
        <label>选择腿部关节
          <select id="delayJointSel"></select>
        </label>
        <span id="delayJointMeta" style="font-size:13px; color:var(--muted);"></span>
      </div>
      <div class="grid-2">
        <div class="chart-box">
          <div class="chart-title">相位裕度 PM vs 延迟 τ (ms) <span class="meta">低于 0° 即自激失稳 · 建议 &gt; 45°</span></div>
          <svg id="chartDelayPM" class="chart" viewBox="0 0 540 270"></svg>
          <div class="legend">
            <span><i style="background:#0284c7"></i>训练 PD (Train)</span>
            <span><i style="background:#d97706"></i>实机 R3 PD (Bench)</span>
            <span><i style="background:#e11d48"></i>0° 失稳红线</span>
          </div>
        </div>
        <div class="chart-box">
          <div class="chart-title">Kp × 延迟 相位裕度安全热力图 (deg) <span class="meta">越红越危险</span></div>
          <svg id="chartDelayHeat" class="chart" viewBox="0 0 540 270"></svg>
        </div>
      </div>
      <div class="plain danger">
        <strong class="tag">硬核提醒</strong>
        请重点看 <b>左膝 (left_knee) / 左踝 (left_ankle_pitch)</b> 与高刚度挡位：很多同学调试时觉得“关节发软就把 Kp 拧大”，在 <b>0 ms 延迟</b>下确实跟得更紧，但如果这个指令走的是 <b>50 Hz 外环策略 (20 ms 周期)</b> 或存在 <b>10~20 ms 总线抖动</b>，热力图右上角瞬间翻红——你会听到电机发出“嗡嗡/哒哒”的高频共振声，MOS 温度飙升。<b>正确做法：底层高频 (200~1000 Hz) 做 MIT PD 环，且不要无脑把 Kp 顶到 45。</b>
      </div>
    </div>
  </section>

  <!-- 7. TIME DOMAIN & FLEXIBILITY -->
  <section id="sec-time">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 07 · Time-Domain & Structural Sensitivity</div>
          <h2>时域铁证：冲击、阶跃振铃、3 Hz 耦合放大与材料柔度</h2>
          <p class="sec-desc">频域说的每一句话，这里全部用 MuJoCo <code>implicitfast (dt=0.5 ms)</code> 时域仿真一一验证。</p>
        </div>
      </div>
      <div class="grid-2">
        <div class="chart-box">
          <div class="chart-title">左脚底受冲击 (2 N × 40 ms) 位移对照 <span class="meta">开环 10.27 mm vs PD 2.71 mm</span></div>
          <svg id="chartImpulse" class="chart" viewBox="0 0 540 250"></svg>
          <div class="legend">
            <span><i style="background:#e11d48"></i>开环 (10.27 mm)</span>
            <span><i style="background:#0284c7"></i>训练 PD (2.71 mm)</span>
            <span><i style="background:#d97706"></i>实机 R3 PD (1.95 mm)</span>
            <span><i style="background:#059669"></i>孪生默认 PD (0.94 mm)</span>
          </div>
        </div>
        <div class="chart-box">
          <div class="chart-title">膝关节阶跃响应 (0° → 10°)：延迟 + 左右差 <span class="meta">20 ms 延迟明显放大超调</span></div>
          <svg id="chartStep" class="chart" viewBox="0 0 540 250"></svg>
          <div class="legend">
            <span><i style="background:#0284c7"></i>训练 PD · 0 ms</span>
            <span><i style="background:#7c3aed"></i>训练 PD · 20 ms</span>
            <span><i style="background:#d97706"></i>实机 R3 · 20 ms (左)</span>
            <span><i style="background:#e11d48"></i>孪生 Kp=45 · 20 ms</span>
          </div>
        </div>
      </div>

      <div class="chart-box" style="margin-top:16px;">
        <div class="chart-title">髋俯仰 ±5° 正弦激励 → 膝关节耦合输出 (1 Hz / 3 Hz / 6 Hz) <span class="meta">3.0 Hz 左膝暴涨 11×（0.047° → 0.515°）</span></div>
        <svg id="chartSine" class="chart" viewBox="0 0 1100 240"></svg>
        <div class="legend">
          <span><i style="background:#94a3b8"></i>1.0 Hz 左膝 (峰 0.047°)</span>
          <span><i style="background:#e11d48"></i>3.0 Hz 左膝 (峰 0.515°)</span>
          <span><i style="background:#0284c7"></i>3.0 Hz 右膝 (峰 0.402°)</span>
          <span><i style="background:#059669"></i>6.0 Hz 左膝 (峰 0.282°)</span>
        </div>
      </div>

      <h3 style="margin-top:22px;">结构柔性敏感度（假设分析 · 非实测材料值）</h3>
      <p class="sec-desc" style="margin-bottom:10px;">如果 3D 打印的大腿（PETG-CF）和小腿（PA12）在 10 N 侧向/前向力下各自挠曲 0.1 / 0.3 / 1.0 mm，腿部结构固有频率会落到什么位置？</p>
      <div class="table-wrap">
        <table id="flexTable"></table>
      </div>
      <div class="plain warn">
        <strong class="tag">关键区分</strong>
        <b>1.3~4 Hz</b> 是“刚体 + 虚拟弹簧 PD”造成的低频共振，改 PD 增益和策略就能治；<b>10~30 Hz</b> 是“打印件大小腿真弯了”的结构共振，光调软件很难根治，如果脚着地砰砰响、或者感觉小腿发酥发颤，必须靠<b>台架挂砝码测挠度</b>确认真实刚度，再考虑加肋筋、换铝件或加低通滤波。
      </div>
    </div>
  </section>

  <!-- 8. PRE-TRAIN FFT -->
  <section id="sec-fft">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 08 · Pre-train Rollout FFT Verification</div>
          <h2>Pre-train 历史回放 FFT 频谱分析：理论共振峰真的被撞上了吗？</h2>
          <p class="sec-desc">直接读取上游 <code>mjlab_pikachu/evaluation/pikachu_v038_preview/results/*/metrics.csv</code>（50 Hz 采样，去趋势 + Hann 窗，4× 补零 FFT），把真实步态谐波直接叠加在理论共振区上。</p>
        </div>
      </div>
      <div class="toolbar">
        <label>回放工况
          <select id="fftCaseSel"></select>
        </label>
        <label>信号通道
          <select id="fftChanSel"></select>
        </label>
        <span id="fftMeta" style="font-size:13px; color:var(--muted);"></span>
      </div>
      <div class="chart-box">
        <div class="chart-title">单边幅值频谱 (FFT Amplitude Spectrum) <span class="meta">竖向色带为本报告理论预测的危险频段</span></div>
        <svg id="chartFFT" class="chart" viewBox="0 0 1100 290"></svg>
        <div class="legend">
          <span><i style="background:#0284c7"></i>实测 FFT 幅值谱</span>
          <span><i style="background:#d97706"></i>理论整机低频 (1.37 Hz)</span>
          <span><i style="background:#e11d48"></i>理论髋→膝耦合峰 (3.03 Hz)</span>
          <span><i style="background:#7c3aed"></i>假设小腿侧弯 (10.68 Hz)</span>
        </div>
      </div>
      <div class="plain danger">
        <strong class="tag">实证铁证</strong>
        不用猜了，历史回放直接撞中了三个点：① <b>双足前进 0.20 m/s</b> 基频 <b>1.001 Hz</b>，其 3 次谐波 <b>3.052 Hz</b> 精准踩中理论髋→膝耦合峰（<b>3.03 Hz</b>）；② <b>四足前进 0.20 m/s</b> 基频 <b>1.514 Hz</b>，其 2 次谐波 <b>3.027 Hz</b> 直接成为机身倾角主峰；③ <b>双足左移 (p80)</b> 的 4 次谐波爬到了 <b>10.571 Hz</b>，距离假设小腿侧弯模态（<b>10.68 Hz</b>）仅差 0.11 Hz！
      </div>
      <div class="table-wrap" style="margin-top:12px;">
        <table id="fftTable"></table>
      </div>
    </div>
  </section>

  <!-- 9. ACTIONABLE RECOMMENDATIONS -->
  <section id="sec-action">
    <div class="card">
      <div class="sec-head">
        <div>
          <div class="sec-num">Chapter 08 · Engineering Action Plan</div>
          <h2>落地改进清单：下一步最该做的 6 件事</h2>
        </div>
      </div>
      <div class="grid-3">
        <div class="rec-card">
          <span class="prio p0">P0 · 立即核查</span>
          <h4>1. 排查左右膝阻尼 (3.07×) 与右踝摩擦 (13.6×)</h4>
          <p>断电手掰对比左右膝和左右踝，重点排查轴承预紧、过线拖拽与电机同心度；同时复核 <code>identified_pace.yaml</code> 中 <code>hip_roll</code> 小行程下的参数耦合。</p>
        </div>
        <div class="rec-card">
          <span class="prio p0">P0 · 立即注意</span>
          <h4>2. 带头壳 (12.33 kg) 训练必须保留</h4>
          <p>去头壳训练会把最低模态高估 25%（1.72 vs 1.37 Hz）。当前 E05 恢复带头训练方向完全正确，切忌用去头壳权重直接上满配真机。</p>
        </div>
        <div class="rec-card">
          <span class="prio p1">P1 · 控制调参</span>
          <h4>3. 避开 3.0 Hz 步态倍频 &amp; 慎抬 Kp</h4>
          <p>将双足目标步频尽量远离 1.37 Hz 基频与 3.0 Hz 耦合峰；实机高频 MIT PD 环务必跑在 ≥200 Hz（推荐 500–1000 Hz），不要让 50 Hz 外环硬抗高 Kp。</p>
        </div>
        <div class="rec-card">
          <span class="prio p1">P1 · 策略侧抑制</span>
          <h4>4. 对 2.5–3.5 Hz 动作加平滑/低通</h4>
          <p>可在 RL 动作输出端或奖励函数中加入一阶低通 / <code>action_rate</code> 惩罚，避免策略在 3 Hz 耦合峰附近反复抽搐激励膝关节。</p>
        </div>
        <div class="rec-card">
          <span class="prio p2">P2 · 硬件实测</span>
          <h4>5. 台架实测大小腿 10 N 挠曲度</h4>
          <p>用数显百分表在固定躯干下分别对 PETG-CF 大腿和 PA12 小腿施加 10 N 侧向/前向力，把第 7 章“假设值”替换成真实刚度，确认是否需要加筋。</p>
        </div>
        <div class="rec-card">
          <span class="prio p2">P2 · 闭环复测</span>
          <h4>6. 补测带 2.07 kg 头壳的实机扫频</h4>
          <p>当前实机 PD 辨识数据中头部仍为名义值（<code>armature=0.0024</code>）。后续装稳头壳后补测一次 <code>head_pitch/roll</code> 扫频，消除最后一块未知惯量。</p>
        </div>
      </div>
    </div>
  </section>
</main>

<footer>
  Pikachu V038 共振分析报告 · 生成日期：2026-12-21 · 数据来源：<code>configs/actuators/identified_pace.yaml</code>、<code>digital_twin/configs/pd_tuning_profile.yaml</code>、MuJoCo 3.11.0 离线仿真（未操作真机）
</footer>

<script>
const REPORT_DATA = __REPORT_DATA_JSON__;
const FFT_DATA = __FFT_DATA_JSON__;

// Helpers
const SVG_NS = "http://www.w3.org/2000/svg";
function el(tag, attrs = {}, text = null) {
  const n = document.createElementNS(SVG_NS, tag);
  for (const [k, v] of Object.entries(attrs)) n.setAttribute(k, v);
  if (text !== null) n.textContent = text;
  return n;
}
function clear(id) {
  const s = document.getElementById(id);
  while (s.firstChild) s.removeChild(s.firstChild);
  return s;
}
const SHORT_PART = {
  hip_pitch: "髋俯仰", hip_roll: "髋横滚", hip_yaw: "髋偏航", knee: "膝", ankle_pitch: "踝俯仰"
};

// Video chapter seek
function seekVideo(sec, btn) {
  const v = document.getElementById("resVideo");
  v.currentTime = sec;
  v.play().catch(() => {});
  document.querySelectorAll(".chapter-btn").forEach(b => b.classList.remove("active"));
  btn.classList.add("active");
}

// =========================================================================
// 2. Interactive Canvas Double-Leg Resonance Simulator
// =========================================================================
const simCanvas = document.getElementById("legSimCanvas");
const simCtx = simCanvas.getContext("2d");
let simRunning = true;
let simT = 0;
const simDt = 0.002;
// State: left/right knee angle/vel + delay ring buffer
const BUF_LEN = 25; // 50 ms at 2 ms
let simState = null;

function getSimParams() {
  const ctrl = document.getElementById("simCtrl").value;
  const delayMs = Number(document.getElementById("simDelay").value);
  const freq = Number(document.getElementById("simFreq").value);
  const lJ = REPORT_DATA.delay_stability.joints.left_knee;
  const rJ = REPORT_DATA.delay_stability.joints.right_knee;
  let lkp = 0, lkd = 0, rkp = 0, rkd = 0;
  if (ctrl === "train") { lkp = 8.71; lkd = 0.554; rkp = 8.71; rkd = 0.554; }
  else if (ctrl === "bench") { lkp = 13.0; lkd = 0.50; rkp = 13.0; rkd = 0.50; }
  else if (ctrl === "twin") { lkp = 45.0; lkd = 2.20; rkp = 45.0; rkd = 2.20; }
  return {
    ctrl, delayMs, freq,
    delaySteps: Math.round(delayMs / (simDt * 1000)),
    L: { J: lJ.J_eff_kgm2, b: lJ.b_phys, kp: lkp, kd: lkd },
    R: { J: rJ.J_eff_kgm2, b: rJ.b_phys, kp: rkp, kd: rkd },
  };
}

function resetLegSim() {
  simT = 0;
  simState = {
    L: { q: 0, v: 0, qBuf: new Array(BUF_LEN).fill(0), vBuf: new Array(BUF_LEN).fill(0), hist: [] },
    R: { q: 0, v: 0, qBuf: new Array(BUF_LEN).fill(0), vBuf: new Array(BUF_LEN).fill(0), hist: [] },
    cmdHist: [],
  };
}
resetLegSim();

function toggleLegSim() {
  simRunning = !simRunning;
  const btn = document.getElementById("simPlayBtn");
  btn.textContent = simRunning ? "暂停" : "继续";
  btn.classList.toggle("active", simRunning);
}

function stepSide(s, p, cmd, delaySteps) {
  const qDel = delaySteps > 0 ? s.qBuf[BUF_LEN - 1 - delaySteps] : s.q;
  const vDel = delaySteps > 0 ? s.vBuf[BUF_LEN - 1 - delaySteps] : s.v;
  let tau;
  if (p.kp === 0) {
    // Open-loop torque excitation equivalent to ~0.35 Nm so user still sees pendulum sway
    tau = 0.35 * (cmd / 0.12);
  } else {
    // Closed-loop command + gravity-free inertial coupling proxy
    tau = p.kp * (cmd - qDel) - p.kd * vDel;
  }
  tau = Math.max(-10, Math.min(10, tau));
  const acc = (tau - p.b * s.v) / p.J;
  s.v += acc * simDt;
  s.q += s.v * simDt;
  // Soft clamp for numerical sanity if user picks unstable high Kp + 30 ms delay
  if (Math.abs(s.q) > 1.2) { s.q = Math.sign(s.q) * 1.2; s.v *= -0.2; }
  s.qBuf.push(s.q); s.qBuf.shift();
  s.vBuf.push(s.v); s.vBuf.shift();
}

function drawLegWidget(ctx, cx, cy, angleRad, label, color, ampDeg, damping) {
  // Thigh fixed visual + moving shin
  const thighLen = 68, shinLen = 78;
  ctx.save();
  ctx.translate(cx, cy);
  // Hip joint
  ctx.fillStyle = "#334155";
  ctx.beginPath(); ctx.arc(0, 0, 10, 0, Math.PI * 2); ctx.fill();
  // Thigh tilted slightly forward
  const thA = 0.32;
  const kx = Math.sin(thA) * thighLen;
  const ky = Math.cos(thA) * thighLen;
  ctx.strokeStyle = "#64748b"; ctx.lineWidth = 10; ctx.lineCap = "round";
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(kx, ky); ctx.stroke();
  // Reference vertical shin ghost
  const sx0 = kx - Math.sin(0.28) * shinLen;
  const sy0 = ky + Math.cos(0.28) * shinLen;
  ctx.strokeStyle = "rgba(148,163,184,0.22)"; ctx.lineWidth = 6;
  ctx.beginPath(); ctx.moveTo(kx, ky); ctx.lineTo(sx0, sy0); ctx.stroke();
  // Moving shin
  const shA = 0.28 + angleRad * 1.6;
  const fx = kx - Math.sin(shA) * shinLen;
  const fy = ky + Math.cos(shA) * shinLen;
  ctx.strokeStyle = color; ctx.lineWidth = 9;
  ctx.beginPath(); ctx.moveTo(kx, ky); ctx.lineTo(fx, fy); ctx.stroke();
  // Foot
  ctx.strokeStyle = "#e2e8f0"; ctx.lineWidth = 7;
  ctx.beginPath(); ctx.moveTo(fx - 12, fy); ctx.lineTo(fx + 22, fy); ctx.stroke();
  // Knee dot
  ctx.fillStyle = color;
  ctx.beginPath(); ctx.arc(kx, ky, 8, 0, Math.PI * 2); ctx.fill();
  // Text
  ctx.fillStyle = "#f1f5f9"; ctx.font = "bold 15px sans-serif"; ctx.textAlign = "center";
  ctx.fillText(label, 0, -24);
  ctx.fillStyle = "#94a3b8"; ctx.font = "12px monospace";
  ctx.fillText(`b=${damping.toFixed(3)} · ${ampDeg.toFixed(1)}°`, 0, 182);
  ctx.restore();
}

function updateSimLoop() {
  const p = getSimParams();
  document.getElementById("simFreqVal").textContent = p.freq.toFixed(1) + " Hz";
  if (simRunning) {
    for (let i = 0; i < 4; i++) {
      simT += simDt;
      const cmd = 0.12 * Math.sin(2 * Math.PI * p.freq * simT); // ~6.9 deg
      stepSide(simState.L, p.L, cmd, p.delaySteps);
      stepSide(simState.R, p.R, cmd, p.delaySteps);
      if (i === 0) {
        simState.L.hist.push(simState.L.q * 180 / Math.PI);
        simState.R.hist.push(simState.R.q * 180 / Math.PI);
        simState.cmdHist.push(cmd * 180 / Math.PI);
        if (simState.L.hist.length > 260) {
          simState.L.hist.shift(); simState.R.hist.shift(); simState.cmdHist.shift();
        }
      }
    }
  }
  const W = simCanvas.width, H = simCanvas.height;
  simCtx.clearRect(0, 0, W, H);
  simCtx.fillStyle = "#0b1220";
  simCtx.fillRect(0, 0, W, H);

  // Subtle grid
  simCtx.strokeStyle = "rgba(148,163,184,0.1)"; simCtx.lineWidth = 1;
  for (let x = 440; x < W - 20; x += 60) { simCtx.beginPath(); simCtx.moveTo(x, 30); simCtx.lineTo(x, H - 35); simCtx.stroke(); }
  for (let y = 60; y < H - 35; y += 55) { simCtx.beginPath(); simCtx.moveTo(440, y); simCtx.lineTo(W - 20, y); simCtx.stroke(); }

  const lMax = Math.max(0.1, ...simState.L.hist.slice(-100).map(Math.abs));
  const rMax = Math.max(0.1, ...simState.R.hist.slice(-100).map(Math.abs));
  drawLegWidget(simCtx, 125, 115, simState.L.q, "左膝 (低阻尼)", "#fbbf24", lMax, p.L.b);
  drawLegWidget(simCtx, 315, 115, simState.R.q, "右膝 (高阻尼 3.07×)", "#38bdf8", rMax, p.R.b);

  // Live waveform area
  const x0 = 445, x1 = W - 28, yMid = H / 2 - 4, span = 128;
  simCtx.strokeStyle = "#334155"; simCtx.lineWidth = 1.5;
  simCtx.beginPath(); simCtx.moveTo(x0, yMid); simCtx.lineTo(x1, yMid); simCtx.stroke();

  const scaleDeg = Math.max(12, lMax * 1.15, rMax * 1.15);
  const drawTrace = (arr, col, lw, dash = []) => {
    if (arr.length < 2) return;
    simCtx.save();
    simCtx.setLineDash(dash);
    simCtx.strokeStyle = col; simCtx.lineWidth = lw;
    simCtx.beginPath();
    arr.forEach((v, i) => {
      const px = x0 + (i / 259) * (x1 - x0);
      const py = yMid - Math.max(-1, Math.min(1, v / scaleDeg)) * span;
      if (i === 0) simCtx.moveTo(px, py); else simCtx.lineTo(px, py);
    });
    simCtx.stroke();
    simCtx.restore();
  };
  drawTrace(simState.cmdHist, "rgba(148,163,184,0.5)", 1.8, [5, 5]);
  drawTrace(simState.L.hist, "#fbbf24", 2.8);
  drawTrace(simState.R.hist, "#38bdf8", 2.8);

  simCtx.fillStyle = "#cbd5e1"; simCtx.font = "bold 13px sans-serif"; simCtx.textAlign = "left";
  simCtx.fillText(`实时波形 (纵轴 ±${scaleDeg.toFixed(0)}°) · 虚线=目标指令  黄=左膝  蓝=右膝`, x0, 26);

  const ratio = lMax / Math.max(rMax, 0.1);
  const warnTag = (p.delayMs >= 20 && (p.ctrl === "twin" || (p.ctrl === "bench" && lMax > 18)))
    ? "⚠ 已出现明显延迟振铃/接近失稳！请对比降低 Kp 或缩短延迟。"
    : (p.ctrl === "open"
      ? "开环无弹簧约束，低频摇摆极大，高频则因惯量自然衰减。"
      : `当前 ${p.freq.toFixed(1)} Hz 下左/右膝幅值比 ≈ ${ratio.toFixed(2)}×（右膝阻尼更高、相位更滞后）。`);
  document.getElementById("simInsight").innerHTML = `<strong class="tag">实时解说</strong>${warnTag}`;

  requestAnimationFrame(updateSimLoop);
}
["simCtrl", "simDelay"].forEach(id => document.getElementById(id).addEventListener("change", resetLegSim));
requestAnimationFrame(updateSimLoop);

// =========================================================================
// 3. Identified Parameter Charts & Table
// =========================================================================
function renderGroupedBars(svgId, labels, leftVals, rightVals, unit, width = 540, height = 250) {
  const svg = clear(svgId);
  const pad = { l: 56, r: 20, t: 22, b: 42 };
  const pw = width - pad.l - pad.r, ph = height - pad.t - pad.b;
  const maxV = Math.max(...leftVals, ...rightVals) * 1.2;
  for (let i = 0; i <= 4; i++) {
    const y = pad.t + ph - (i / 4) * ph;
    svg.appendChild(el("line", { x1: pad.l, x2: width - pad.r, y1: y, y2: y, stroke: "#e2e8f0" }));
    svg.appendChild(el("text", { x: pad.l - 8, y: y + 4, "text-anchor": "end", fill: "#64748b", "font-size": 11 }, (maxV * i / 4).toFixed(maxV < 0.1 ? 3 : 2)));
  }
  const grp = pw / labels.length;
  const bw = Math.min(28, grp * 0.34);
  labels.forEach((lbl, i) => {
    const cx = pad.l + grp * i + grp / 2;
    const hL = (leftVals[i] / maxV) * ph;
    const hR = (rightVals[i] / maxV) * ph;
    svg.appendChild(el("rect", { x: cx - bw - 2, y: pad.t + ph - hL, width: bw, height: hL, rx: 4, fill: "#f59e0b" }));
    svg.appendChild(el("rect", { x: cx + 2, y: pad.t + ph - hR, width: bw, height: hR, rx: 4, fill: "#0284c7" }));
    svg.appendChild(el("text", { x: cx - bw / 2 - 2, y: pad.t + ph - hL - 5, "text-anchor": "middle", fill: "#b45309", "font-size": 10 }, leftVals[i].toFixed(maxV < 0.1 ? 3 : 2)));
    svg.appendChild(el("text", { x: cx + bw / 2 + 2, y: pad.t + ph - hR - 5, "text-anchor": "middle", fill: "#0369a1", "font-size": 10 }, rightVals[i].toFixed(maxV < 0.1 ? 3 : 2)));
    svg.appendChild(el("text", { x: cx, y: height - 18, "text-anchor": "middle", fill: "#334155", "font-size": 12, "font-weight": 600 }, lbl));
  });
}

(function initParams() {
  const asym = REPORT_DATA.identified_params.leg_asymmetry;
  const labels = asym.map(a => SHORT_PART[a.part]);
  renderGroupedBars("chartDamping", labels, asym.map(a => a.damping_L), asym.map(a => a.damping_R), "N·m·s/rad");
  renderGroupedBars("chartFriction", labels, asym.map(a => a.friction_L), asym.map(a => a.friction_R), "N·m");
  renderGroupedBars("chartArmature", labels, asym.map(a => a.armature_L), asym.map(a => a.armature_R), "kg·m²", 1100, 220);

  const tbl = document.getElementById("asymTable");
  tbl.innerHTML = `<thead><tr>
    <th>关节</th><th>左惯量 (kg·m²)</th><th>右惯量</th><th>R/L</th>
    <th>左阻尼 (N·m·s)</th><th>右阻尼</th><th>R/L</th>
    <th>左摩擦 (N·m)</th><th>右摩擦</th><th>R/L</th><th>零偏 L / R (°)</th>
  </tr></thead><tbody>` + asym.map(a => {
    const badge = (r) => {
      const m = Math.max(r, 1 / r);
      const cls = m >= 2.5 ? "bad" : (m >= 1.5 ? "warn" : "ok");
      return `<span class="pill ${cls}">${r.toFixed(2)}×</span>`;
    };
    return `<tr>
      <td>${SHORT_PART[a.part]} (${a.part})</td>
      <td class="mono">${a.armature_L.toFixed(5)}</td><td class="mono">${a.armature_R.toFixed(5)}</td><td>${badge(a.armature_ratio_R_L)}</td>
      <td class="mono">${a.damping_L.toFixed(4)}</td><td class="mono">${a.damping_R.toFixed(4)}</td><td>${badge(a.damping_ratio_R_L)}</td>
      <td class="mono">${a.friction_L.toFixed(4)}</td><td class="mono">${a.friction_R.toFixed(4)}</td><td>${badge(a.friction_ratio_R_L)}</td>
      <td class="mono">${a.bias_deg_L.toFixed(2)}° / ${a.bias_deg_R.toFixed(2)}°</td>
    </tr>`;
  }).join("") + `</tbody>`;
})();

// =========================================================================
// 4. Whole-Body Modes & s-Plane Pole Map
// =========================================================================
function initModes() {
  const sel = document.getElementById("modeCaseSel");
  const modes = REPORT_DATA.whole_body_modes;
  Object.entries(modes).forEach(([k, v]) => {
    const opt = document.createElement("option");
    opt.value = k; opt.textContent = `${v.label} (${v.mass_kg} kg)`;
    sel.appendChild(opt);
  });
  sel.value = "full_stand_train";
  sel.addEventListener("change", () => renderModeCase(sel.value));
  renderModeCase(sel.value);
  renderModeCompare();
}

function renderModeCase(key) {
  const c = REPORT_DATA.whole_body_modes[key];
  const unst = c.modes.filter(m => m.kind.startsWith("unstable")).length;
  const osc = c.modes.filter(m => m.kind === "osc").sort((a, b) => a.fn_hz - b.fn_hz);
  document.getElementById("modeCaseSummary").innerHTML =
    `总质量 <b>${c.mass_kg} kg</b> · 广义自由度 <b>${c.dof_reduced}</b> · 失稳极点 <b style="color:${unst ? "#e11d48" : "#059669"}">${unst}</b> · 最低振荡 <b>${osc[0] ? osc[0].fn_hz + " Hz (ζ=" + osc[0].zeta.toFixed(2) + ")" : "无"}</b>`;

  const svg = clear("chartSPole");
  const W = 540, H = 330, pad = { l: 50, r: 24, t: 22, b: 38 };
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  const sigMin = -25, sigMax = 8, fMax = 10;
  const X = s => pad.l + ((Math.max(sigMin, Math.min(sigMax, s)) - sigMin) / (sigMax - sigMin)) * pw;
  const Y = f => pad.t + ph - (Math.min(fMax, Math.max(0, f)) / fMax) * ph;

  // Unstable shading
  svg.appendChild(el("rect", { x: X(0), y: pad.t, width: X(sigMax) - X(0), height: ph, fill: "rgba(225,29,72,0.08)" }));
  svg.appendChild(el("text", { x: X(0) + 8, y: pad.t + 16, fill: "#e11d48", "font-size": 11, "font-weight": 700 }, "失稳区 (σ > 0)"));

  // Grid
  [-20, -15, -10, -5, 0, 5].forEach(s => {
    svg.appendChild(el("line", { x1: X(s), x2: X(s), y1: pad.t, y2: H - pad.b, stroke: s === 0 ? "#e11d48" : "#e2e8f0", "stroke-width": s === 0 ? 1.8 : 1 }));
    svg.appendChild(el("text", { x: X(s), y: H - 18, "text-anchor": "middle", fill: "#64748b", "font-size": 11 }, s));
  });
  [0, 2, 4, 6, 8, 10].forEach(f => {
    svg.appendChild(el("line", { x1: pad.l, x2: W - pad.r, y1: Y(f), y2: Y(f), stroke: "#e2e8f0" }));
    svg.appendChild(el("text", { x: pad.l - 8, y: Y(f) + 4, "text-anchor": "end", fill: "#64748b", "font-size": 11 }, f + "Hz"));
  });
  svg.appendChild(el("text", { x: W / 2, y: H - 3, "text-anchor": "middle", fill: "#475569", "font-size": 11 }, "衰减率 σ (1/s)"));

  // Plot poles
  c.modes.forEach(m => {
    const col = m.kind.startsWith("unstable") ? "#e11d48" : (m.kind === "stable_real" ? "#64748b" : (m.zeta < 0.5 ? "#d97706" : "#0284c7"));
    svg.appendChild(el("circle", { cx: X(m.sigma), cy: Y(m.fd_hz), r: m.kind.startsWith("unstable") ? 6 : 4.8, fill: col, stroke: "#fff", "stroke-width": 1.2 }));
  });

  // Table
  const rows = c.modes.slice(0, 12);
  document.getElementById("modesTable").innerHTML = `<thead><tr>
    <th>类型</th><th>固有频率 fn (Hz)</th><th>阻尼频率 fd (Hz)</th><th>实部 σ (1/s)</th><th>阻尼比 ζ</th><th>腿部能量占比</th><th>主要参与关节</th>
  </tr></thead><tbody>` + rows.map(m => {
    const badge = m.kind.startsWith("unstable")
      ? `<span class="pill bad">失稳</span>`
      : (m.kind === "stable_real" ? `<span class="pill ok">过阻尼</span>` : (m.zeta < 0.5 ? `<span class="pill warn">欠阻尼振荡</span>` : `<span class="pill ok">良好振荡</span>`));
    const top = m.top_joints.slice(0, 2).map(j => `${j.name} (${(j.rel_amp * 100).toFixed(0)}%)`).join(" · ");
    return `<tr>
      <td>${badge}</td><td class="mono">${m.fn_hz.toFixed(2)}</td><td class="mono">${m.fd_hz.toFixed(2)}</td>
      <td class="mono">${m.sigma.toFixed(2)}</td><td class="mono">${m.zeta.toFixed(3)}</td>
      <td class="mono">${(m.leg_energy_share * 100).toFixed(0)}%</td><td style="text-align:left;font-size:12px;">${top}</td>
    </tr>`;
  }).join("") + `</tbody>`;
}

function renderModeCompare() {
  const svg = clear("chartModeCompare");
  const W = 540, H = 330, pad = { l: 138, r: 24, t: 26, b: 38 };
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  const fMax = 5.0;
  const X = f => pad.l + (f / fMax) * pw;
  // Gait danger bands
  svg.appendChild(el("rect", { x: X(1.0), y: pad.t, width: X(1.8) - X(1.0), height: ph, fill: "rgba(217,119,6,0.12)" }));
  svg.appendChild(el("text", { x: X(1.4), y: pad.t - 8, "text-anchor": "middle", fill: "#b45309", "font-size": 10.5, "font-weight": 700 }, "步态基频带"));
  svg.appendChild(el("rect", { x: X(2.6), y: pad.t, width: X(3.4) - X(2.6), height: ph, fill: "rgba(225,29,72,0.10)" }));
  svg.appendChild(el("text", { x: X(3.0), y: pad.t - 8, "text-anchor": "middle", fill: "#be123c", "font-size": 10.5, "font-weight": 700 }, "3Hz 耦合峰"));

  [0, 1, 2, 3, 4, 5].forEach(f => {
    svg.appendChild(el("line", { x1: X(f), x2: X(f), y1: pad.t, y2: H - pad.b, stroke: "#e2e8f0" }));
    svg.appendChild(el("text", { x: X(f), y: H - 16, "text-anchor": "middle", fill: "#64748b", "font-size": 11 }, f + "Hz"));
  });

  const keys = [
    ["full_stand_open", "完整站立·开环", "#e11d48"],
    ["full_stand_train", "完整站立·训练PD", "#0284c7"],
    ["shell_off_stand_train", "去头壳无尾·训练PD", "#059669"],
    ["full_stand_bench", "完整站立·实机R3", "#d97706"],
    ["full_squat_train", "完整蹲姿·训练PD", "#7c3aed"],
    ["full_crawl_train", "完整四足·训练PD", "#0d9488"],
    ["fixture_train", "悬空吊装·训练PD", "#475569"],
  ];
  const rh = ph / keys.length;
  keys.forEach(([k, lbl, col], i) => {
    const cy = pad.t + rh * i + rh / 2;
    const osc = REPORT_DATA.whole_body_modes[k].modes.filter(m => m.kind === "osc").sort((a, b) => a.fn_hz - b.fn_hz).slice(0, 3);
    svg.appendChild(el("text", { x: pad.l - 10, y: cy + 4, "text-anchor": "end", fill: "#334155", "font-size": 11.5, "font-weight": 600 }, lbl));
    svg.appendChild(el("line", { x1: pad.l, x2: W - pad.r, y1: cy, y2: cy, stroke: "#f1f5f9", "stroke-width": 8 }));
    osc.forEach((m, j) => {
      if (m.fn_hz > fMax) return;
      svg.appendChild(el("circle", { cx: X(m.fn_hz), cy, r: j === 0 ? 7 : 4.5, fill: col, opacity: j === 0 ? 1 : 0.6 }));
      if (j === 0) svg.appendChild(el("text", { x: X(m.fn_hz), y: cy - 10, "text-anchor": "middle", fill: col, "font-size": 10, "font-weight": 700 }, m.fn_hz.toFixed(2)));
    });
  });
}
initModes();

// =========================================================================
// 5. Bode Plot (Open-loop vs Closed-loop)
// =========================================================================
let bodeMode = "cl";
function setBodeMode(m) {
  bodeMode = m;
  document.getElementById("bodeModeCl").classList.toggle("active", m === "cl");
  document.getElementById("bodeModeAdm").classList.toggle("active", m === "adm");
  renderBode();
}

function drawLineChart(svgId, xs, series, opts = {}) {
  const svg = clear(svgId);
  const W = opts.W || 540, H = opts.H || 270;
  const pad = { l: 54, r: 20, t: 18, b: 36 };
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  const logX = !!opts.logX;
  const xMin = opts.xMin ?? xs[0], xMax = opts.xMax ?? xs[xs.length - 1];
  const allY = series.flatMap(s => s.y);
  const yMin = opts.yMin ?? Math.min(...allY);
  const yMax = opts.yMax ?? Math.max(...allY);
  const X = v => logX
    ? pad.l + ((Math.log10(v) - Math.log10(xMin)) / (Math.log10(xMax) - Math.log10(xMin))) * pw
    : pad.l + ((v - xMin) / (xMax - xMin)) * pw;
  const Y = v => pad.t + ph - ((Math.max(yMin, Math.min(yMax, v)) - yMin) / (yMax - yMin || 1)) * ph;

  // Grid Y
  for (let i = 0; i <= 4; i++) {
    const val = yMin + (yMax - yMin) * (i / 4);
    const py = Y(val);
    svg.appendChild(el("line", { x1: pad.l, x2: W - pad.r, y1: py, y2: py, stroke: "#e2e8f0" }));
    svg.appendChild(el("text", { x: pad.l - 8, y: py + 4, "text-anchor": "end", fill: "#64748b", "font-size": 10.5 }, val.toFixed(Math.abs(val) < 10 && opts.decimals !== 0 ? (opts.decimals ?? 1) : 0)));
  }
  // Grid X
  const xTicks = opts.xTicks || (logX ? [0.1, 0.3, 1, 3, 10, 30] : [0, 0.5, 1.0, 1.5, 2.0]);
  xTicks.forEach(tx => {
    if (tx < xMin || tx > xMax) return;
    const px = X(tx);
    svg.appendChild(el("line", { x1: px, x2: px, y1: pad.t, y2: H - pad.b, stroke: "#e2e8f0" }));
    svg.appendChild(el("text", { x: px, y: H - 15, "text-anchor": "middle", fill: "#64748b", "font-size": 10.5 }, tx + (opts.xUnit || "")));
  });
  if (opts.yZeroLine && yMin < 0 && yMax > 0) {
    svg.appendChild(el("line", { x1: pad.l, x2: W - pad.r, y1: Y(0), y2: Y(0), stroke: "#e11d48", "stroke-dasharray": "4,4", "stroke-width": 1.3 }));
  }
  if (opts.hLine !== undefined) {
    svg.appendChild(el("line", { x1: pad.l, x2: W - pad.r, y1: Y(opts.hLine), y2: Y(opts.hLine), stroke: opts.hLineColor || "#e11d48", "stroke-dasharray": "5,4", "stroke-width": 1.4 }));
  }
  // Series
  series.forEach(s => {
    const pts = xs.map((x, i) => `${X(x).toFixed(1)},${Y(s.y[i]).toFixed(1)}`).join(" ");
    svg.appendChild(el("polyline", { fill: "none", stroke: s.color, "stroke-width": s.width || 2.2, "stroke-dasharray": s.dash || "", points: pts }));
  });
}

function renderBode() {
  const pair = document.getElementById("bodePairSel").value;
  const sideMode = document.getElementById("bodeSideSel").value;
  const f = REPORT_DATA.leg_bode.freq_hz;
  const src = bodeMode === "cl" ? REPORT_DATA.leg_bode.closed_loop[pair] : REPORT_DATA.leg_bode.admittance[pair];
  let magSeries = [], phSeries = [], legend = [];

  if (sideMode === "both") {
    magSeries = [
      { y: src.left.train.db, color: "#f59e0b" },
      { y: src.right.train.db, color: "#0284c7" },
    ];
    phSeries = [
      { y: src.left.train.phase_deg, color: "#f59e0b" },
      { y: src.right.train.phase_deg, color: "#0284c7" },
    ];
    legend = [["#f59e0b", "左腿 · 训练 PD"], ["#0284c7", "右腿 · 训练 PD"]];
    if (bodeMode === "adm") {
      magSeries.push({ y: src.left.open.db, color: "#e11d48", dash: "5,3" });
      phSeries.push({ y: src.left.open.phase_deg, color: "#e11d48", dash: "5,3" });
      legend.push(["#e11d48", "左腿 · 开环 (无PD)"]);
    }
    document.getElementById("bodePeakMeta").textContent = `左峰 ${src.left.train.peak_hz}Hz (${src.left.train.peak_db}dB) · 右峰 ${src.right.train.peak_hz}Hz (${src.right.train.peak_db}dB)`;
  } else {
    const s = sideMode === "left_all" ? src.left : src.right;
    if (bodeMode === "adm") {
      magSeries.push({ y: s.open.db, color: "#e11d48", dash: "5,3" });
      phSeries.push({ y: s.open.phase_deg, color: "#e11d48", dash: "5,3" });
      legend.push(["#e11d48", "开环 (无PD)"]);
    }
    magSeries.push(
      { y: s.train.db, color: "#0284c7" },
      { y: s.bench.db, color: "#d97706" },
      { y: s.twin.db, color: "#059669" },
    );
    phSeries.push(
      { y: s.train.phase_deg, color: "#0284c7" },
      { y: s.bench.phase_deg, color: "#d97706" },
      { y: s.twin.phase_deg, color: "#059669" },
    );
    legend.push(["#0284c7", "训练 PD"], ["#d97706", "实机 R3 PD"], ["#059669", "孪生默认 PD"]);
    document.getElementById("bodePeakMeta").textContent = `训练峰 ${s.train.peak_hz}Hz · 实机峰 ${s.bench.peak_hz}Hz · 孪生峰 ${s.twin.peak_hz}Hz`;
  }
  drawLineChart("chartBodeMag", f, magSeries, { logX: true, xMin: 0.1, xMax: 30, xUnit: "Hz", decimals: 0 });
  drawLineChart("chartBodePhase", f, phSeries, { logX: true, xMin: 0.1, xMax: 30, xUnit: "Hz", decimals: 0 });
  document.getElementById("bodeLegend").innerHTML = legend.map(([c, t]) => `<span><i style="background:${c}"></i>${t}</span>`).join("");
}
document.getElementById("bodePairSel").addEventListener("change", renderBode);
document.getElementById("bodeSideSel").addEventListener("change", renderBode);
renderBode();

// =========================================================================
// 6. Delay Stability Curves & Heatmap
// =========================================================================
function initDelay() {
  const sel = document.getElementById("delayJointSel");
  Object.keys(REPORT_DATA.delay_stability.joints).forEach(k => {
    const o = document.createElement("option"); o.value = k; o.textContent = k; sel.appendChild(o);
  });
  sel.value = "left_knee";
  sel.addEventListener("change", () => renderDelay(sel.value));
  renderDelay(sel.value);
}

function renderDelay(jname) {
  const ds = REPORT_DATA.delay_stability;
  const j = ds.joints[jname];
  document.getElementById("delayJointMeta").innerHTML =
    `等效惯量 J=<b>${j.J_eff_kgm2}</b> (转子占比 ${j.armature_share_pct}%) · 物理阻尼 b=<b>${j.b_phys}</b> · 训练 PD 临界延迟 <b style="color:#0284c7">${j.train_pd.tau_crit_ms} ms</b> · 实机 R3 临界延迟 <b style="color:#d97706">${j.bench_pd.tau_crit_ms} ms</b>`;

  drawLineChart("chartDelayPM", ds.delays_ms, [
    { y: j.pm_vs_delay_train, color: "#0284c7", width: 2.6 },
    { y: j.pm_vs_delay_bench, color: "#d97706", width: 2.6 },
  ], { xMin: 0, xMax: 40, xTicks: ds.delays_ms, xUnit: "ms", yMin: -60, yMax: 120, yZeroLine: true, decimals: 0 });

  // Heatmap
  const svg = clear("chartDelayHeat");
  const W = 540, H = 270, pad = { l: 56, r: 16, t: 22, b: 36 };
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  const rows = ds.kp_grid.length, cols = ds.delays_ms.length;
  const cw = pw / cols, ch = ph / rows;

  ds.kp_grid.forEach((kpv, r) => {
    const ry = pad.t + ph - (r + 1) * ch;
    svg.appendChild(el("text", { x: pad.l - 8, y: ry + ch / 2 + 4, "text-anchor": "end", fill: "#475569", "font-size": 10.5 }, `Kp=${kpv}`));
    ds.delays_ms.forEach((dm, c) => {
      const pm = j.heatmap_pm[r][c];
      let bg = "#059669", fg = "#fff";
      if (pm < 0) { bg = "#e11d48"; }
      else if (pm < 25) { bg = "#f97316"; }
      else if (pm < 45) { bg = "#fbbf24"; fg = "#451a03"; }
      else if (pm < 65) { bg = "#34d399"; fg = "#064e3b"; }
      svg.appendChild(el("rect", { x: pad.l + c * cw + 1, y: ry + 1, width: cw - 2, height: ch - 2, rx: 3, fill: bg }));
      svg.appendChild(el("text", { x: pad.l + c * cw + cw / 2, y: ry + ch / 2 + 4, "text-anchor": "middle", fill: fg, "font-size": 10, "font-weight": 700 }, Math.round(pm) + "°"));
    });
  });
  ds.delays_ms.forEach((dm, c) => {
    svg.appendChild(el("text", { x: pad.l + c * cw + cw / 2, y: H - 15, "text-anchor": "middle", fill: "#64748b", "font-size": 10.5 }, dm + "ms"));
  });
}
initDelay();

// =========================================================================
// 7. Time-Domain Charts & Flex Table
// =========================================================================
(function initTimeDomain() {
  const imp = REPORT_DATA.time_domain.impulse;
  drawLineChart("chartImpulse", imp.open.t, [
    { y: imp.open.foot_mm, color: "#e11d48", width: 2.3 },
    { y: imp.train.foot_mm, color: "#0284c7", width: 2.3 },
    { y: imp.bench.foot_mm, color: "#d97706", width: 2.1 },
    { y: imp.twin.foot_mm, color: "#059669", width: 2.1 },
  ], { xMin: 0, xMax: 2.0, xTicks: [0, 0.4, 0.8, 1.2, 1.6, 2.0], xUnit: "s", decimals: 1 });

  const st = REPORT_DATA.time_domain.step;
  drawLineChart("chartStep", st.train_0ms.t, [
    { y: st.train_0ms.left_deg, color: "#0284c7", width: 2.1 },
    { y: st.train_20ms.left_deg, color: "#7c3aed", width: 2.2 },
    { y: st.bench_20ms.left_deg, color: "#d97706", width: 2.2 },
    { y: st.twin_20ms.left_deg, color: "#e11d48", width: 2.2 },
  ], { xMin: 0, xMax: 1.5, xTicks: [0, 0.3, 0.6, 0.9, 1.2, 1.5], xUnit: "s", hLine: 10, hLineColor: "#94a3b8", decimals: 0 });

  const sn = REPORT_DATA.time_domain.sine_coupling;
  drawLineChart("chartSine", sn["3.0Hz"].t, [
    { y: sn["1.0Hz"].left_knee_deg, color: "#94a3b8", width: 2.0 },
    { y: sn["3.0Hz"].left_knee_deg, color: "#e11d48", width: 2.4 },
    { y: sn["3.0Hz"].right_knee_deg, color: "#0284c7", width: 2.2 },
    { y: sn["6.0Hz"].left_knee_deg, color: "#059669", width: 2.0 },
  ], { W: 1100, H: 240, xMin: 0, xMax: 3.0, xTicks: [0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0], xUnit: "s", decimals: 2 });

  // Flex table (stand + PD)
  const flex = REPORT_DATA.flex_sensitivity.filter(r => r.pose === "stand" && r.control === "PD");
  const tbl = document.getElementById("flexTable");
  if (flex.length) {
    tbl.innerHTML = `<thead><tr>
      <th>方向</th><th>大腿假设挠曲 (10 N)</th><th>小腿假设挠曲 (10 N)</th><th>最低结构模态 (Hz)</th><th>主导部位</th><th>大腿能量占比</th>
    </tr></thead><tbody>` + flex.slice(0, 18).map(r => {
      const cls = r.fn_hz < 12 ? "bad" : (r.fn_hz < 20 ? "warn" : "ok");
      return `<tr>
        <td>${r.direction === "sagittal" ? "前后 (sagittal)" : "侧向 (lateral)"}</td>
        <td class="mono">${r.thigh_mm.toFixed(1)} mm</td><td class="mono">${r.shin_mm.toFixed(1)} mm</td>
        <td><span class="pill ${cls}">${r.fn_hz.toFixed(2)} Hz</span></td>
        <td class="mono">${r.main}</td><td class="mono">${(r.thigh_share * 100).toFixed(0)}%</td>
      </tr>`;
    }).join("") + `</tbody>`;
  }
})();

// =========================================================================
// 8. Pre-train FFT Spectrum Analysis
// =========================================================================
function initFFT() {
  if (!FFT_DATA || !Object.keys(FFT_DATA).length) return;
  const caseSel = document.getElementById("fftCaseSel");
  const chanSel = document.getElementById("fftChanSel");
  Object.entries(FFT_DATA).forEach(([k, v]) => {
    const o = document.createElement("option");
    o.value = k; o.textContent = v.label;
    caseSel.appendChild(o);
  });
  caseSel.value = FFT_DATA.biped_forward_020_verified ? "biped_forward_020_verified" : Object.keys(FFT_DATA)[0];

  function populateChannels() {
    const prev = chanSel.value || "left_knee";
    chanSel.innerHTML = "";
    const chs = FFT_DATA[caseSel.value].channels;
    Object.entries(chs).forEach(([k, v]) => {
      const o = document.createElement("option");
      o.value = k; o.textContent = `${v.label} (${k})`;
      chanSel.appendChild(o);
    });
    chanSel.value = chs[prev] ? prev : Object.keys(chs)[0];
  }
  populateChannels();
  caseSel.addEventListener("change", () => { populateChannels(); renderFFT(); });
  chanSel.addEventListener("change", renderFFT);
  renderFFT();

  // Summary table across all cases
  const tbl = document.getElementById("fftTable");
  tbl.innerHTML = `<thead><tr>
    <th>回放工况</th><th>时长 / 采样</th><th>左膝峰值 (Hz)</th><th>左髋俯仰峰值 (Hz)</th><th>机身倾角峰值 (Hz)</th><th>撞击危险区提示</th>
  </tr></thead><tbody>` + Object.values(FFT_DATA).map(c => {
    const fmt = (ch) => (ch?.peaks || []).slice(0, 3).map(p => p.freq_hz.toFixed(2)).join(", ") || "-";
    const allP = [
      ...(c.channels.left_knee?.peaks || []),
      ...(c.channels.left_hip_pitch?.peaks || []),
      ...(c.channels.tilt_deg?.peaks || []),
    ].map(p => p.freq_hz);
    const hit3 = allP.some(f => Math.abs(f - 3.03) <= 0.15);
    const hit10 = allP.some(f => Math.abs(f - 10.68) <= 0.45);
    const hit1 = allP.some(f => Math.abs(f - 1.37) <= 0.2);
    const badges = [];
    if (hit3) badges.push(`<span class="pill bad">撞 3.03 Hz 耦合峰</span>`);
    if (hit10) badges.push(`<span class="pill warn">逼近 10.68 Hz 侧弯</span>`);
    if (hit1) badges.push(`<span class="pill warn">近 1.37 Hz 整机频</span>`);
    if (!badges.length) badges.push(`<span class="pill ok">无直接重合</span>`);
    return `<tr>
      <td>${c.label}</td>
      <td class="mono">${c.duration_s}s @ ${c.fs_hz}Hz</td>
      <td class="mono">${fmt(c.channels.left_knee)}</td>
      <td class="mono">${fmt(c.channels.left_hip_pitch)}</td>
      <td class="mono">${fmt(c.channels.tilt_deg)}</td>
      <td style="text-align:left;">${badges.join(" ")}</td>
    </tr>`;
  }).join("") + `</tbody>`;
}

function renderFFT() {
  const c = FFT_DATA[document.getElementById("fftCaseSel").value];
  const ch = c.channels[document.getElementById("fftChanSel").value];
  const freqs = c.freq_grid_hz;
  const amp = ch.amp;
  const top = ch.peaks || [];
  document.getElementById("fftMeta").innerHTML =
    `N=<b>${c.n_samples}</b> · 时长 <b>${c.duration_s}s</b> · 主峰 <b>${top[0] ? top[0].freq_hz.toFixed(2) + " Hz" : "-"}</b>` +
    (top[1] ? ` / 次峰 <b>${top[1].freq_hz.toFixed(2)} Hz</b>` : "");

  const svg = clear("chartFFT");
  const W = 1100, H = 290, pad = { l: 58, r: 22, t: 24, b: 36 };
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  const fMax = 15.0;
  const yMax = Math.max(...amp, 1e-6) * 1.18;
  const X = f => pad.l + (f / fMax) * pw;
  const Y = v => pad.t + ph - (v / yMax) * ph;

  // Theoretical resonance overlay bands
  const bands = [
    [1.17, 1.57, "rgba(217,119,6,0.14)", "#b45309", "1.37Hz"],
    [2.83, 3.23, "rgba(225,29,72,0.14)", "#be123c", "3.03Hz"],
    [10.2, 11.15, "rgba(124,58,237,0.12)", "#6d28d9", "10.68Hz"],
  ];
  bands.forEach(([f0, f1, fill, tc, txt]) => {
    svg.appendChild(el("rect", { x: X(f0), y: pad.t, width: X(f1) - X(f0), height: ph, fill }));
    svg.appendChild(el("text", { x: X((f0 + f1) / 2), y: pad.t - 7, "text-anchor": "middle", fill: tc, "font-size": 10.5, "font-weight": 700 }, txt));
  });

  // Grid
  for (let i = 0; i <= 4; i++) {
    const val = yMax * i / 4;
    svg.appendChild(el("line", { x1: pad.l, x2: W - pad.r, y1: Y(val), y2: Y(val), stroke: "#e2e8f0" }));
    svg.appendChild(el("text", { x: pad.l - 8, y: Y(val) + 4, "text-anchor": "end", fill: "#64748b", "font-size": 10.5 }, val.toFixed(yMax < 0.05 ? 4 : (yMax < 1 ? 2 : 1))));
  }
  for (let f = 0; f <= 15; f += 1) {
    svg.appendChild(el("line", { x1: X(f), x2: X(f), y1: pad.t, y2: H - pad.b, stroke: f % 5 === 0 ? "#cbd5e1" : "#f1f5f9" }));
    svg.appendChild(el("text", { x: X(f), y: H - 15, "text-anchor": "middle", fill: "#64748b", "font-size": 10.5 }, f + "Hz"));
  }

  // Area + line
  const linePts = freqs.map((f, i) => `${X(f).toFixed(1)},${Y(amp[i]).toFixed(1)}`).join(" ");
  const areaPts = `${X(freqs[0]).toFixed(1)},${Y(0).toFixed(1)} ${linePts} ${X(freqs[freqs.length - 1]).toFixed(1)},${Y(0).toFixed(1)}`;
  svg.appendChild(el("polygon", { fill: "rgba(2,132,199,0.16)", points: areaPts }));
  svg.appendChild(el("polyline", { fill: "none", stroke: "#0284c7", "stroke-width": 2.3, points: linePts }));

  // Peak markers
  top.slice(0, 3).forEach((p) => {
    if (p.freq_hz > fMax) return;
    svg.appendChild(el("circle", { cx: X(p.freq_hz), cy: Y(p.amp), r: 5, fill: "#e11d48", stroke: "#fff", "stroke-width": 1.3 }));
    svg.appendChild(el("text", { x: X(p.freq_hz), y: Y(p.amp) - 9, "text-anchor": "middle", fill: "#be123c", "font-size": 11, "font-weight": 700 }, `${p.freq_hz.toFixed(2)}Hz`));
  });
}
initFFT();
</script>
</body>
</html>
"""


def main() -> None:
    if not DATA_PATH.exists():
        raise FileNotFoundError(f"Missing {DATA_PATH}; run generate_resonance_analysis.py first")
    raw = DATA_PATH.read_text(encoding="utf-8")
    # Compact JSON for fast load
    data = json.loads(raw)
    compact = json.dumps(data, ensure_ascii=False, separators=(",", ":"))
    fft_path = OUT / "fft_data.json"
    fft_compact = json.dumps(json.loads(fft_path.read_text(encoding="utf-8")), ensure_ascii=False, separators=(",", ":")) if fft_path.exists() else "{}"
    html = (
        HTML_TEMPLATE
        .replace("__REPORT_DATA_JSON__", compact)
        .replace("__FFT_DATA_JSON__", fft_compact)
    )
    HTML_PATH.write_text(html, encoding="utf-8")
    print(f"Saved {HTML_PATH} ({HTML_PATH.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
