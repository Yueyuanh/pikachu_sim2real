(() => {
  if (window.__PIKACHU_R2S_INSTALLED__) return;
  window.__PIKACHU_R2S_INSTALLED__ = true;

  const ASSETS = __R2S_ASSETS__;
  const BRIDGE_LABEL = "rollout_ui_bridge";
  const PALETTE = [
    "#38bdf8", "#f59e0b", "#34d399", "#f472b6", "#a78bfa",
    "#fb7185", "#22d3ee", "#facc15", "#4ade80", "#c084fc"
  ];

  // Inject CSS
  const styleEl = document.createElement("style");
  styleEl.textContent = ASSETS.css;
  document.head.appendChild(styleEl);

  // Inject HTML
  const mount = document.createElement("div");
  mount.innerHTML = ASSETS.html;
  document.body.appendChild(mount);

  const dock = mount.querySelector("[data-r2s-dock]");
  const reopenBtn = mount.querySelector("[data-r2s-reopen]");
  const badgeEl = mount.querySelector("[data-r2s-badge]");
  const metaEl = mount.querySelector("[data-r2s-meta]");
  const tabsWrap = mount.querySelector("[data-r2s-tabs]");
  const playBtn = mount.querySelector("[data-r2s-play]");
  const jointsBtn = mount.querySelector("[data-r2s-joints-btn]");
  const showDesChk = mount.querySelector("[data-r2s-show-des]");
  const tallBtn = mount.querySelector("[data-r2s-tall]");
  const minBtn = mount.querySelector("[data-r2s-min]");
  const drawer = mount.querySelector("[data-r2s-drawer]");
  const quickWrap = mount.querySelector("[data-r2s-quick]");
  const jointGrid = mount.querySelector("[data-r2s-joint-grid]");
  const legendEl = mount.querySelector("[data-r2s-legend]");
  const canvasWrap = mount.querySelector("[data-r2s-canvas-wrap]");
  const canvas = mount.querySelector("[data-r2s-canvas]");
  const tooltip = mount.querySelector("[data-r2s-tooltip]");
  const ctx = canvas.getContext("2d");

  const state = {
    data: null,
    dataSeq: -1,
    cursorSeq: -1,
    cursorTime: 0,
    paused: false,
    tab: "q",
    selectedJoints: [11, 16, 8],
    showDes: true,
    minimized: false,
    hoverX: null,
    hoverY: null,
    dragging: false,
    barHitboxes: [],
    bridgeSeq: 0,
  };

  function hideBridgeFolder() {
    const marker = document.getElementById("pikachu-r2s-bridge-marker");
    if (!marker) return;
    let cur = marker.parentElement;
    for (let i = 0; i < 8 && cur; i++) {
      if (cur.className && String(cur.className).includes("Folder")) {
        cur.style.display = "none";
        return;
      }
      cur = cur.parentElement;
    }
  }

  function findBridgeInput() {
    const inputs = document.querySelectorAll("input[type='text'], textarea");
    for (const el of inputs) {
      if (el.getAttribute("aria-label") === BRIDGE_LABEL) return el;
      const lbl = el.closest("div")?.parentElement?.querySelector("label");
      if (lbl && lbl.textContent && lbl.textContent.trim() === BRIDGE_LABEL) return el;
    }
    const marker = document.getElementById("pikachu-r2s-bridge-marker");
    if (marker) {
      let cur = marker.parentElement;
      for (let i = 0; i < 6 && cur; i++) {
        const inp = cur.querySelector("input[type='text']");
        if (inp) return inp;
        cur = cur.parentElement;
      }
    }
    return null;
  }

  function sendBridge(obj) {
    const inp = findBridgeInput();
    if (!inp) return;
    state.bridgeSeq += 1;
    const payload = JSON.stringify({ ...obj, _seq: state.bridgeSeq });
    const proto = Object.getOwnPropertyDescriptor(window.HTMLInputElement.prototype, "value");
    if (proto && proto.set) {
      proto.set.call(inp, payload);
    } else {
      inp.value = payload;
    }
    inp.dispatchEvent(new Event("input", { bubbles: true }));
    inp.dispatchEvent(new Event("change", { bubbles: true }));
  }

  function buildJointGrid() {
    jointGrid.innerHTML = "";
    const motors = (state.data && state.data.motors) || ASSETS.motors || [];
    const rmses = (state.data && state.data.per_joint_q_rmse_deg) || [];
    motors.forEach((m) => {
      const label = document.createElement("label");
      label.className = "r2s-joint-item";
      const chk = document.createElement("input");
      chk.type = "checkbox";
      chk.checked = state.selectedJoints.includes(m.idx);
      chk.dataset.jidx = String(m.idx);
      chk.addEventListener("change", () => {
        const idx = m.idx;
        if (chk.checked) {
          if (!state.selectedJoints.includes(idx)) state.selectedJoints.push(idx);
        } else {
          state.selectedJoints = state.selectedJoints.filter((x) => x !== idx);
        }
        updateJointBtnLabel();
        render();
      });
      const nameSpan = document.createElement("span");
      nameSpan.textContent = `${m.short}`;
      const rmseSpan = document.createElement("span");
      rmseSpan.className = "r2s-joint-rmse";
      if (rmses[m.idx] !== undefined) {
        rmseSpan.textContent = `${Number(rmses[m.idx]).toFixed(1)}°`;
      }
      label.appendChild(chk);
      label.appendChild(nameSpan);
      label.appendChild(rmseSpan);
      jointGrid.appendChild(label);
    });
    updateJointBtnLabel();
  }

  function updateJointBtnLabel() {
    jointsBtn.textContent = `关节 (${state.selectedJoints.length}/23)`;
  }

  function selectTop3() {
    if (!state.data || !state.data.per_joint_q_rmse_deg) return;
    const arr = state.data.per_joint_q_rmse_deg.slice(0, 20).map((v, i) => ({ i, v }));
    arr.sort((a, b) => b.v - a.v);
    state.selectedJoints = arr.slice(0, 3).map((x) => x.i);
    buildJointGrid();
  }

  tabsWrap.addEventListener("click", (e) => {
    const btn = e.target.closest("[data-tab]");
    if (!btn) return;
    state.tab = btn.dataset.tab;
    tabsWrap.querySelectorAll(".r2s-tab").forEach((b) => b.classList.toggle("active", b === btn));
    render();
  });

  quickWrap.addEventListener("click", (e) => {
    const btn = e.target.closest("[data-group]");
    if (!btn) return;
    const grp = btn.dataset.group;
    const motors = (state.data && state.data.motors) || ASSETS.motors || [];
    if (grp === "top3") {
      selectTop3();
    } else if (grp === "none") {
      state.selectedJoints = [];
      buildJointGrid();
    } else {
      state.selectedJoints = motors.filter((m) => m.group === grp).map((m) => m.idx);
      buildJointGrid();
    }
    render();
  });

  jointsBtn.addEventListener("click", () => {
    drawer.hidden = !drawer.hidden;
  });

  showDesChk.addEventListener("change", () => {
    state.showDes = Boolean(showDesChk.checked);
    render();
  });

  playBtn.addEventListener("click", () => {
    sendBridge({ action: "toggle_play" });
  });

  tallBtn.addEventListener("click", () => {
    const isTall = dock.classList.toggle("tall");
    tallBtn.textContent = isTall ? "紧凑" : "加高";
    resizeCanvas();
    render();
  });

  minBtn.addEventListener("click", () => {
    state.minimized = true;
    dock.hidden = true;
    reopenBtn.hidden = false;
  });

  reopenBtn.addEventListener("click", () => {
    state.minimized = false;
    dock.hidden = false;
    reopenBtn.hidden = true;
    resizeCanvas();
    render();
  });

  window.addEventListener("keydown", (e) => {
    if (e.target && ["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName)) return;
    if (e.code === "Space") {
      e.preventDefault();
      sendBridge({ action: "toggle_play" });
    }
  });

  function resizeCanvas() {
    const rect = canvasWrap.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(rect.width * dpr);
    canvas.height = Math.round(rect.height * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }
  window.addEventListener("resize", () => {
    resizeCanvas();
    render();
  });

  function seekAtCanvasX(clientX) {
    if (!state.data || !state.data.t || state.data.t.length < 2) return;
    if (state.tab === "bars") return;
    const rect = canvas.getBoundingClientRect();
    const padL = 48, padR = 14;
    const frac = Math.max(0, Math.min(1, (clientX - rect.left - padL) / Math.max(1, rect.width - padL - padR)));
    const tMax = state.data.t[state.data.t.length - 1];
    const tVal = frac * tMax;
    state.cursorTime = tVal;
    sendBridge({ action: "seek", t: Number(tVal.toFixed(4)) });
    render();
  }

  canvas.addEventListener("mousedown", (e) => {
    if (state.tab === "bars") {
      const rect = canvas.getBoundingClientRect();
      const x = e.clientX - rect.left;
      const y = e.clientY - rect.top;
      for (const hb of state.barHitboxes) {
        if (x >= hb.x && x <= hb.x + hb.w && y >= hb.y && y <= hb.y + hb.h) {
          state.selectedJoints = [hb.idx];
          state.tab = "q";
          tabsWrap.querySelectorAll(".r2s-tab").forEach((b) => b.classList.toggle("active", b.dataset.tab === "q"));
          buildJointGrid();
          render();
          return;
        }
      }
      return;
    }
    state.dragging = true;
    seekAtCanvasX(e.clientX);
  });

  window.addEventListener("mousemove", (e) => {
    if (state.dragging) {
      seekAtCanvasX(e.clientX);
    }
  });

  window.addEventListener("mouseup", () => {
    state.dragging = false;
  });

  canvas.addEventListener("mousemove", (e) => {
    const rect = canvas.getBoundingClientRect();
    state.hoverX = e.clientX - rect.left;
    state.hoverY = e.clientY - rect.top;
    render();
  });

  canvas.addEventListener("mouseleave", () => {
    state.hoverX = null;
    state.hoverY = null;
    tooltip.hidden = true;
    render();
  });

  function buildSeries() {
    const d = state.data;
    if (!d) return { t: [], series: [], unit: "" };
    const motors = d.motors || ASSETS.motors || [];
    const series = [];

    if (state.tab === "q" || state.tab === "dq" || state.tab === "tau") {
      const unit = state.tab === "q" ? "°" : (state.tab === "dq" ? "rad/s" : "Nm");
      const rKey = state.tab + "_real";
      const sKey = state.tab + "_sim";
      const idxs = state.selectedJoints.length ? state.selectedJoints : [11, 16];
      idxs.forEach((j, k) => {
        const col = PALETTE[k % PALETTE.length];
        const m = motors[j] || { short: `J${j}` };
        series.push({ label: `${m.short} Real`, color: col, style: "solid", vals: d[rKey].map((row) => row[j]) });
        series.push({ label: `${m.short} Sim`, color: col, style: "dashed", vals: d[sKey].map((row) => row[j]) });
        if (state.tab === "q" && state.showDes && d.q_des_sim) {
          series.push({ label: `${m.short} q_des`, color: col, style: "dotted", vals: d.q_des_sim.map((row) => row[j]) });
        }
      });
      return { t: d.t, series, unit };
    }

    if (state.tab === "rpy" || state.tab === "pg" || state.tab === "gyro") {
      const axes = state.tab === "rpy" ? ["Roll", "Pitch", "Yaw"] : (state.tab === "pg" ? ["gx", "gy", "gz"] : ["ωx", "ωy", "ωz"]);
      const unit = state.tab === "rpy" ? "°" : (state.tab === "pg" ? "" : "rad/s");
      const cols = ["#38bdf8", "#f59e0b", "#34d399"];
      const rKey = state.tab + "_real";
      const sKey = state.tab + "_sim";
      axes.forEach((ax, i) => {
        series.push({ label: `${ax} Real`, color: cols[i], style: "solid", vals: d[rKey].map((row) => row[i]) });
        series.push({ label: `${ax} Sim`, color: cols[i], style: "dashed", vals: d[sKey].map((row) => row[i]) });
      });
      return { t: d.t, series, unit };
    }

    if (state.tab === "l0") {
      if (!d.l0 || !d.l0.t || !d.l0.t.length) return { t: d.t, series: [], unit: "°" };
      const idxs = state.selectedJoints.length ? state.selectedJoints : [11, 16];
      idxs.forEach((j, k) => {
        const col = PALETTE[k % PALETTE.length];
        const m = motors[j] || { short: `J${j}` };
        series.push({ label: `${m.short} 实机 q_des`, color: col, style: "solid", vals: d.l0.q_des_real.map((row) => row[j]) });
        series.push({ label: `${m.short} ONNX q_des`, color: col, style: "dashed", vals: d.l0.q_des_onnx.map((row) => row[j]) });
      });
      return { t: d.l0.t, series, unit: "°" };
    }

    return { t: d.t, series: [], unit: "" };
  }

  function renderBars(w, h) {
    const d = state.data;
    state.barHitboxes = [];
    if (!d || !d.per_joint_q_rmse_deg) return;
    const motors = d.motors || ASSETS.motors || [];
    const rmses = d.per_joint_q_rmse_deg;
    const tauRmses = d.per_joint_tau_rmse_nm || [];
    const n = Math.min(23, rmses.length);
    const padL = 44, padR = 14, padT = 16, padB = 54;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const maxVal = Math.max(5.0, ...rmses.slice(0, 20)) * 1.15;

    // Grid
    ctx.strokeStyle = "rgba(148,163,184,0.18)";
    ctx.fillStyle = "#94a3b8";
    ctx.font = "10px monospace";
    for (let g = 0; g <= 4; g++) {
      const y = padT + (plotH * g) / 4;
      const val = maxVal * (1 - g / 4);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(w - padR, y);
      ctx.stroke();
      ctx.fillText(val.toFixed(1) + "°", 4, y + 3);
    }

    const gap = 4;
    const bw = Math.max(6, (plotW - gap * (n - 1)) / n);
    let hovered = null;
    for (let i = 0; i < n; i++) {
      const val = Number(rmses[i] || 0);
      const bh = Math.min(plotH, (val / maxVal) * plotH);
      const x = padL + i * (bw + gap);
      const y = padT + plotH - bh;
      const isServo = i >= 20;
      const isSel = state.selectedJoints.includes(i);
      const fill = isServo ? "#64748b" : (val > 5 ? "#f43f5e" : (val > 2.5 ? "#f59e0b" : "#38bdf8"));
      ctx.fillStyle = fill;
      ctx.fillRect(x, y, bw, bh);
      if (isSel) {
        ctx.strokeStyle = "#ffffff";
        ctx.lineWidth = 1.5;
        ctx.strokeRect(x - 0.5, y - 0.5, bw + 1, bh + 1);
      }
      state.barHitboxes.push({ idx: i, x, y: padT, w: bw, h: plotH + padB });

      // Value label
      ctx.fillStyle = "#e2e8f0";
      ctx.font = "9px monospace";
      ctx.textAlign = "center";
      ctx.fillText(val.toFixed(1), x + bw / 2, Math.max(padT + 9, y - 3));

      // Rotated label
      ctx.save();
      ctx.translate(x + bw / 2, padT + plotH + 6);
      ctx.rotate(-Math.PI / 4);
      ctx.textAlign = "right";
      ctx.fillStyle = isServo ? "#94a3b8" : "#cbd5e1";
      ctx.font = "10px sans-serif";
      const lbl = (motors[i] && motors[i].short) || `J${i}`;
      ctx.fillText(lbl, 0, 0);
      ctx.restore();

      if (state.hoverX !== null && state.hoverX >= x && state.hoverX <= x + bw) {
        hovered = { i, lbl, q: val, tau: Number(tauRmses[i] || 0) };
      }
    }
    ctx.textAlign = "left";
    legendEl.innerHTML =
      '<span class="r2s-leg-item">点击任意柱子立即切换到该关节波形 · <span style="color:#38bdf8">蓝 &lt;2.5°</span> · <span style="color:#f59e0b">橙 2.5~5°</span> · <span style="color:#f43f5e">红 &gt;5°</span> · <span style="color:#94a3b8">灰 舵机</span></span>';

    if (hovered) {
      tooltip.hidden = false;
      tooltip.textContent = `${hovered.lbl} (#${hovered.i})\nq RMSE: ${hovered.q.toFixed(2)}°\nτ RMSE: ${hovered.tau.toFixed(2)} Nm\n(点击查看曲线)`;
    } else {
      tooltip.hidden = true;
    }
  }

  function render() {
    if (state.minimized || !state.data) return;
    const rect = canvasWrap.getBoundingClientRect();
    const w = rect.width;
    const h = rect.height;
    if (w <= 0 || h <= 0) return;

    ctx.clearRect(0, 0, w, h);

    if (state.tab === "bars") {
      renderBars(w, h);
      return;
    }

    const { t, series, unit } = buildSeries();
    if (!t || t.length < 2 || !series.length) {
      ctx.fillStyle = "#94a3b8";
      ctx.font = "12px sans-serif";
      ctx.fillText("暂无可绘制曲线（请至少勾选一个关节或切换标签）", 20, h / 2);
      legendEl.innerHTML = "";
      return;
    }

    // Legend
    legendEl.innerHTML =
      series
        .slice(0, 12)
        .map(
          (s) =>
            `<span class="r2s-leg-item"><span class="r2s-swatch ${s.style}" style="background:${s.color};color:${s.color}"></span>${s.label}</span>`
        )
        .join("") +
      '<span class="r2s-leg-item" style="margin-left:auto;color:#94a3b8">实线=实机 Real · 虚线=仿真 Sim · 点击拖动跳转 3D 帧</span>';

    const padL = 48, padR = 14, padT = 12, padB = 22;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const tMax = Math.max(1e-4, t[t.length - 1]);

    let yMin = Infinity, yMax = -Infinity;
    for (const s of series) {
      for (const v of s.vals) {
        if (Number.isFinite(v)) {
          if (v < yMin) yMin = v;
          if (v > yMax) yMax = v;
        }
      }
    }
    if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
      yMin = -1; yMax = 1;
    }
    const span = Math.max(1e-2, yMax - yMin);
    yMin -= span * 0.1;
    yMax += span * 0.1;

    const xOf = (tv) => padL + (tv / tMax) * plotW;
    const yOf = (yv) => padT + (1 - (yv - yMin) / (yMax - yMin)) * plotH;

    // Warmup shaded region (first 0.05s)
    const wX = xOf(Math.min(0.05, tMax));
    ctx.fillStyle = "rgba(148,163,184,0.08)";
    ctx.fillRect(padL, padT, wX - padL, plotH);

    // Grid lines
    ctx.strokeStyle = "rgba(148,163,184,0.16)";
    ctx.lineWidth = 1;
    ctx.fillStyle = "#94a3b8";
    ctx.font = "10px monospace";
    for (let g = 0; g <= 4; g++) {
      const y = padT + (plotH * g) / 4;
      const val = yMax - ((yMax - yMin) * g) / 4;
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(w - padR, y);
      ctx.stroke();
      ctx.fillText(val.toFixed(1) + unit, 4, y + 3);
    }
    for (let g = 0; g <= 5; g++) {
      const tv = (tMax * g) / 5;
      const x = xOf(tv);
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + plotH);
      ctx.stroke();
      ctx.fillText(`${tv.toFixed(2)}s`, x - 12, h - 6);
    }

    // Curves
    for (const s of series) {
      ctx.save();
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.style === "solid" ? 2.0 : (s.style === "dashed" ? 1.8 : 1.3);
      if (s.style === "dashed") ctx.setLineDash([6, 4]);
      else if (s.style === "dotted") {
        ctx.setLineDash([2, 3]);
        ctx.globalAlpha = 0.65;
      }
      ctx.beginPath();
      let started = false;
      for (let i = 0; i < t.length; i++) {
        const v = s.vals[i];
        if (!Number.isFinite(v)) continue;
        const x = xOf(t[i]);
        const y = yOf(v);
        if (!started) {
          ctx.moveTo(x, y);
          started = true;
        } else {
          ctx.lineTo(x, y);
        }
      }
      ctx.stroke();
      ctx.restore();
    }

    // Live 3D playback cursor
    const cx = xOf(Math.max(0, Math.min(tMax, state.cursorTime)));
    ctx.save();
    ctx.strokeStyle = "#f43f5e";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, padT);
    ctx.lineTo(cx, padT + plotH);
    ctx.stroke();
    ctx.fillStyle = "#f43f5e";
    ctx.beginPath();
    ctx.arc(cx, padT + 4, 4, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    // Hover readout
    if (state.hoverX !== null && state.hoverX >= padL && state.hoverX <= w - padR) {
      const ht = ((state.hoverX - padL) / plotW) * tMax;
      let idx = 0;
      while (idx + 1 < t.length && t[idx + 1] < ht) idx++;
      ctx.save();
      ctx.strokeStyle = "rgba(226,232,240,0.4)";
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(state.hoverX, padT);
      ctx.lineTo(state.hoverX, padT + plotH);
      ctx.stroke();
      ctx.restore();
      const lines = [`t = +${t[idx].toFixed(3)} s`];
      series.slice(0, 8).forEach((s) => {
        lines.push(`${s.label}: ${Number(s.vals[idx]).toFixed(2)}${unit}`);
      });
      tooltip.hidden = false;
      tooltip.textContent = lines.join("\n");
    } else {
      tooltip.hidden = true;
    }
  }

  function pollDomBridges() {
    hideBridgeFolder();

    const dataEl = document.getElementById("pikachu-rollout-data");
    if (dataEl) {
      const seq = Number(dataEl.getAttribute("data-seq") || "-1");
      if (seq !== state.dataSeq) {
        try {
          const parsed = JSON.parse(dataEl.getAttribute("data-payload") || "null");
          if (parsed) {
            const firstLoad = state.data === null;
            state.data = parsed;
            state.dataSeq = seq;
            badgeEl.textContent = parsed.mode || "L1";
            badgeEl.dataset.mode = parsed.mode || "L1";
            const m = parsed.metrics || {};
            metaEl.textContent = `${parsed.policy || ""} · t0=${Number(m.t0_s || 0).toFixed(2)}s · qRMSE ${Number(m.q_rmse_dm20_deg || 0).toFixed(2)}° · 倾角差 ${Number(m.grav_angle_rmse_deg || 0).toFixed(2)}° · τRMSE ${Number(m.tau_rmse_dm20_nm || 0).toFixed(2)}Nm`;
            if (firstLoad) selectTop3();
            else buildJointGrid();
            resizeCanvas();
            render();
          }
        } catch (_err) {
          /* ignore partial DOM update */
        }
      }
    }

    const curEl = document.getElementById("pikachu-rollout-cursor");
    if (curEl) {
      const cseq = Number(curEl.getAttribute("data-seq") || "-1");
      if (cseq !== state.cursorSeq) {
        state.cursorSeq = cseq;
        const ct = Number(curEl.getAttribute("data-t") || "0");
        const paused = curEl.getAttribute("data-paused") === "1";
        const wantShow = curEl.getAttribute("data-show") !== "0";
        state.cursorTime = ct;
        state.paused = paused;
        playBtn.textContent = paused ? "播放" : "暂停";
        if (!wantShow && !state.minimized) {
          dock.hidden = true;
          reopenBtn.hidden = false;
        } else if (wantShow && !state.minimized) {
          dock.hidden = false;
          reopenBtn.hidden = true;
        }
        render();
      }
    }
  }

  resizeCanvas();
  setInterval(pollDomBridges, 40);
})();
