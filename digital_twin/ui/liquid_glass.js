(() => {
  'use strict';
  const ASSETS = __TWIN_LIQUID_GLASS_ASSETS__;

  window.__pikachuTwinCleanup?.();

  // 1. Inject Apple Liquid Glass stylesheet
  const style = document.getElementById('pikachu-twin-lg-css') || document.createElement('style');
  style.id = 'pikachu-twin-lg-css';
  style.textContent = ASSETS.css;
  document.head.append(style);

  // 2. Mount floating telemetry HUD + bottom oscilloscope dock
  let root = document.getElementById('pikachu-twin-hud');
  if (!root) {
    root = document.createElement('div');
    root.id = 'pikachu-twin-hud';
    document.body.append(root);
  }
  root.innerHTML = ASSETS.html;

  const stack = root.querySelector('[data-lg-stack]');
  const hideBtn = root.querySelector('[data-lg-hide]');
  const showBtn = root.querySelector('[data-lg-show]');
  let hudHidden = false;

  const chartDock = root.querySelector('[data-lg-chart-dock]');
  const chartReopen = root.querySelector('[data-lg-chart-reopen]');
  const chartMinBtn = root.querySelector('[data-lg-chart-min]');
  const paramChecksWrap = root.querySelector('[data-lg-param-checks]');
  const legendStrip = root.querySelector('[data-lg-legend]');
  const seriesCountEl = root.querySelector('[data-lg-series-count]');
  const normBtn = root.querySelector('[data-lg-norm-btn]');
  const winSel = root.querySelector('[data-lg-win-sel]');
  const pauseBtn = root.querySelector('[data-lg-pause-btn]');
  const clearBtn = root.querySelector('[data-lg-clear-btn]');
  const tallBtn = root.querySelector('[data-lg-tall-btn]');
  const canvasWrap = root.querySelector('[data-lg-canvas-wrap]');
  const canvas = root.querySelector('[data-lg-canvas]');
  const tooltip = root.querySelector('[data-lg-tooltip]');

  // Left-panel live 20-motor monitor & multi-select DOM elements
  const motorMinBtn = root.querySelector('[data-lg-motor-min]');
  const motorBody = root.querySelector('[data-lg-motor-body]');
  const motorTabs = root.querySelector('[data-lg-motor-tabs]');
  const motorTbody = root.querySelector('[data-lg-motor-tbody]');
  const motorSummaryEl = root.querySelector('[data-lg-motor-summary]');
  const selectAllCb = root.querySelector('[data-lg-select-all]');
  const selCountEl = root.querySelector('[data-lg-sel-count]');
  const selClearBtn = root.querySelector('[data-lg-sel-clear]');
  let motorFilter = 'all';
  let motorCollapsed = false;
  let lastMotorsPayload = null;

  motorMinBtn?.addEventListener('click', () => {
    motorCollapsed = !motorCollapsed;
    if (motorBody) motorBody.hidden = motorCollapsed;
    motorMinBtn.textContent = motorCollapsed ? '+' : '−';
  });

  motorTabs?.addEventListener('click', (ev) => {
    const btn = ev.target.closest('[data-mfilter]');
    if (!btn) return;
    motorFilter = btn.dataset.mfilter || 'all';
    motorTabs.querySelectorAll('[data-mfilter]').forEach(b => {
      b.dataset.active = b === btn ? 'true' : 'false';
    });
    updateLeftRowVisibility();
    if (lastMotorsPayload) renderLeftMotorTable(lastMotorsPayload);
  });

  let chartCollapsed = true;

  function setHudHidden(hidden) {
    hudHidden = !!hidden;
    if (stack) stack.hidden = hudHidden;
    if (showBtn) showBtn.hidden = !hudHidden;
    if (chartDock) chartDock.hidden = hudHidden || chartCollapsed;
    if (chartReopen) chartReopen.hidden = hudHidden || !chartCollapsed;
    document.querySelectorAll('[data-pikachu-panel]').forEach(p => {
      p.dataset.uiHidden = hudHidden ? 'true' : 'false';
    });
  }

  hideBtn?.addEventListener('click', () => setHudHidden(true));
  showBtn?.addEventListener('click', () => setHudHidden(false));

  function setChartCollapsed(collapsed) {
    chartCollapsed = !!collapsed;
    if (chartDock) chartDock.hidden = hudHidden || chartCollapsed;
    if (chartReopen) chartReopen.hidden = hudHidden || !chartCollapsed;
    if (!chartCollapsed) requestAnimationFrame(drawChart);
  }
  chartMinBtn?.addEventListener('click', () => setChartCollapsed(true));
  chartReopen?.addEventListener('click', () => setChartCollapsed(false));

  function onKeyDown(ev) {
    const tag = (ev.target && ev.target.tagName) || '';
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;
    if (ev.code === 'KeyZ' && !ev.ctrlKey && !ev.metaKey && !ev.altKey) {
      setHudHidden(!hudHidden);
    }
  }
  window.addEventListener('keydown', onKeyDown);

  // 3. Apply Liquid Glass dataset hooks onto Viser's floating Mantine panel
  let rafPending = false;
  function markPanels() {
    rafPending = false;
    document.querySelectorAll('.mantine-Paper-root').forEach(panel => {
      if (panel.style.zIndex !== '10') return;
      panel.dataset.pikachuPanel = '';
      panel.dataset.uiHidden = hudHidden ? 'true' : 'false';
      panel.querySelectorAll('.mantine-Paper-root').forEach(section => {
        if (!section.firstElementChild?.classList.contains('mantine-Paper-root')) return;
        section.dataset.pikachuSection = '';
        const hdrText = (section.firstElementChild.textContent || '').trim();
        if (hdrText.includes('快捷联调与紧急急停')) {
          section.dataset.pikachuPinned = 'true';
        }
        if (section.children.length === 3) {
          section.children[1].dataset.pikachuFolderBody = '';
          section.children[2].dataset.pikachuFolderSpacer = '';
        }
      });
    });
  }
  const observer = new MutationObserver(() => {
    if (!rafPending) {
      rafPending = true;
      requestAnimationFrame(markPanels);
    }
  });
  observer.observe(document.body, { childList: true, subtree: true });
  markPanels();

  // =========================================================================
  // 4. Bottom Multi-Curve Real-Time Oscilloscope Engine
  // =========================================================================
  const MOTORS = Array.isArray(ASSETS.motors) ? ASSETS.motors : [];
  const PALETTE = [
    '#38bdf8', '#fbbf24', '#34d399', '#fb7185', '#a78bfa',
    '#f97316', '#2dd4bf', '#60a5fa', '#e879f9', '#facc15',
    '#4ade80', '#f43f5e', '#818cf8', '#22d3ee', '#fb923c',
    '#a3e635', '#c084fc', '#f472b6', '#3b82f6', '#10b981',
    '#eab308', '#ef4444', '#06b6d4', '#8b5cf6',
  ];
  const PARAM_META = {
    q: { label: 'q', unit: '°' },
    dq: { label: 'dq', unit: 'r/s' },
    tau: { label: 'τ', unit: 'Nm' },
    t_mos: { label: 'T', unit: '°C' },
  };
  const IMU_META = [
    { key: 'imu_roll', idx: 0, label: 'IMU Roll', unit: '°', color: '#ff6b6b' },
    { key: 'imu_pitch', idx: 1, label: 'IMU Pitch', unit: '°', color: '#4ecdc4' },
    { key: 'imu_yaw', idx: 2, label: 'IMU Yaw', unit: '°', color: '#ffe66d' },
  ];

  const MAX_BUF = 720;
  const buf = []; // [{t, q:[20], dq:[20], tau:[20], t_mos:[20], imu:[3]}]
  const selectedParams = new Set(['q']);
  // Default select left_hip_pitch (0), left_knee (3), right_hip_pitch (5)
  const selectedMotors = new Set(MOTORS.length >= 6 ? [0, 3, 5] : MOTORS.map((_, i) => i).slice(0, 3));
  let plotWindowSec = 10.0;
  let plotPaused = false;
  let plotNormalized = false;
  let hoverX = null;

  // Left-panel motor multi-select state & table sync
  const motorCheckboxes = new Map();
  const leftMotorRows = [];

  function isGroupVisible(group) {
    return (
      motorFilter === 'all' ||
      (motorFilter === 'upper_r'
        ? (group === 'arm_r' || group === 'head')
        : group === motorFilter)
    );
  }

  function syncMotorCheckboxes() {
    let visCount = 0;
    let visChecked = 0;
    leftMotorRows.forEach((ref) => {
      const checked = selectedMotors.has(ref.idx);
      ref.cb.checked = checked;
      ref.tr.dataset.selected = checked ? 'true' : 'false';
      if (isGroupVisible(ref.group)) {
        visCount++;
        if (checked) visChecked++;
      }
    });
    if (selectAllCb) {
      selectAllCb.checked = visCount > 0 && visChecked === visCount;
      selectAllCb.indeterminate = visChecked > 0 && visChecked < visCount;
    }
    if (selCountEl) {
      selCountEl.textContent = `曲线 ${selectedMotors.size}`;
    }
  }

  function updateLeftRowVisibility() {
    leftMotorRows.forEach((ref) => {
      ref.tr.hidden = !isGroupVisible(ref.group);
    });
    syncMotorCheckboxes();
  }

  function syncParamCheckboxes() {
    if (!paramChecksWrap) return;
    paramChecksWrap.querySelectorAll('input[type="checkbox"]').forEach(cb => {
      cb.checked = selectedParams.has(cb.value);
    });
  }

  selectAllCb?.addEventListener('change', () => {
    const targetOn = !!selectAllCb.checked;
    leftMotorRows.forEach((ref) => {
      if (!isGroupVisible(ref.group)) return;
      if (targetOn) selectedMotors.add(ref.idx);
      else selectedMotors.delete(ref.idx);
    });
    syncMotorCheckboxes();
    drawChart();
  });

  selClearBtn?.addEventListener('click', () => {
    selectedMotors.clear();
    syncMotorCheckboxes();
    drawChart();
  });

  paramChecksWrap?.addEventListener('change', (ev) => {
    const cb = ev.target;
    if (!cb || cb.tagName !== 'INPUT') return;
    if (cb.checked) selectedParams.add(cb.value);
    else selectedParams.delete(cb.value);
    drawChart();
  });

  normBtn?.addEventListener('click', () => {
    plotNormalized = !plotNormalized;
    normBtn.dataset.active = plotNormalized ? 'true' : 'false';
    normBtn.textContent = plotNormalized ? '归一化 %' : '原始值';
    drawChart();
  });

  winSel?.addEventListener('change', () => {
    plotWindowSec = Math.max(2, Number(winSel.value) || 10);
    drawChart();
  });

  pauseBtn?.addEventListener('click', () => {
    plotPaused = !plotPaused;
    pauseBtn.dataset.active = plotPaused ? 'true' : 'false';
    pauseBtn.textContent = plotPaused ? '继续' : '暂停';
  });

  clearBtn?.addEventListener('click', () => {
    buf.length = 0;
    drawChart();
  });

  tallBtn?.addEventListener('click', () => {
    if (!chartDock) return;
    const tall = chartDock.dataset.tall !== 'true';
    chartDock.dataset.tall = tall ? 'true' : 'false';
    tallBtn.dataset.active = tall ? 'true' : 'false';
    tallBtn.textContent = tall ? '标准高' : '加高';
    setTimeout(drawChart, 200);
  });

  canvas?.addEventListener('mousemove', (ev) => {
    const rect = canvas.getBoundingClientRect();
    hoverX = ev.clientX - rect.left;
    drawChart();
  });
  canvas?.addEventListener('mouseleave', () => {
    hoverX = null;
    if (tooltip) tooltip.hidden = true;
    drawChart();
  });

  function buildActiveSeries() {
    const list = [];
    let colorIdx = 0;
    const motorIndices = Array.from(selectedMotors).sort((a, b) => a - b);
    const paramOrder = ['q', 'dq', 'tau', 't_mos'];
    for (const p of paramOrder) {
      if (!selectedParams.has(p)) continue;
      const pm = PARAM_META[p];
      for (const mIdx of motorIndices) {
        const m = MOTORS[mIdx];
        if (!m) continue;
        list.push({
          key: `${p}:${mIdx}`,
          label: `${m.id} ${m.short || m.name}·${pm.label}`,
          unit: pm.unit,
          color: PALETTE[colorIdx++ % PALETTE.length],
          getter: (pt) => (pt[p] && pt[p][mIdx] !== undefined ? pt[p][mIdx] : 0),
        });
      }
    }
    if (selectedParams.has('imu')) {
      for (const im of IMU_META) {
        list.push({
          key: im.key,
          label: im.label,
          unit: im.unit,
          color: im.color,
          getter: (pt) => (pt.imu && pt.imu[im.idx] !== undefined ? pt.imu[im.idx] : 0),
        });
      }
    }
    return list;
  }

  function drawChart() {
    if (!canvas || !canvasWrap || chartCollapsed || hudHidden) return;
    const rect = canvasWrap.getBoundingClientRect();
    if (rect.width < 20 || rect.height < 20) return;

    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.floor(rect.width);
    const h = Math.floor(rect.height);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
    }

    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const series = buildActiveSeries();
    if (seriesCountEl) seriesCountEl.textContent = `${series.length} 条曲线`;

    // Filter samples within time window
    const tLatest = buf.length > 0 ? buf[buf.length - 1].t : 0;
    const tMin = tLatest - plotWindowSec;
    const pts = buf.filter(pt => pt.t >= tMin);

    // Update compact legend chips with latest values
    if (legendStrip) {
      const lastPt = pts.length > 0 ? pts[pts.length - 1] : null;
      if (series.length === 0) {
        legendStrip.innerHTML = '<span style="font-size:10.5px;color:var(--lg-muted)">请在左侧「20 电机实时状态」勾选要叠加显示的电机</span>';
      } else {
        const chips = series.slice(0, 24).map(s => {
          const val = lastPt ? s.getter(lastPt) : 0;
          return `<span class="lg-leg-chip"><span class="lg-leg-swatch" style="background:${s.color}"></span><span>${s.label}</span><span class="lg-leg-val">${val >= 0 ? '+' : ''}${val.toFixed(1)}${s.unit}</span></span>`;
        });
        if (series.length > 24) {
          chips.push(`<span class="lg-leg-chip">+${series.length - 24} 条</span>`);
        }
        legendStrip.innerHTML = chips.join('');
      }
    }

    const padL = 48, padR = 12, padT = 12, padB = 22;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);

    // Background grid
    ctx.strokeStyle = 'rgba(148, 178, 220, 0.16)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = 0; i <= 4; i++) {
      const y = padT + (plotH * i) / 4;
      ctx.moveTo(padL, y);
      ctx.lineTo(w - padR, y);
    }
    for (let i = 0; i <= 5; i++) {
      const x = padL + (plotW * i) / 5;
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + plotH);
    }
    ctx.stroke();

    if (series.length === 0 || pts.length < 2) {
      ctx.fillStyle = 'rgba(200, 218, 244, 0.55)';
      ctx.font = '11.5px -apple-system, BlinkMacSystemFont, sans-serif';
      ctx.fillText(series.length === 0 ? '未勾选任何曲线参数' : '等待实时遥测数据流入…', padL + 12, padT + plotH / 2);
      return;
    }

    // Compute per-series or global Y bounds
    let gMin = Infinity, gMax = -Infinity;
    const perRange = new Map();
    for (const s of series) {
      let sMin = Infinity, sMax = -Infinity;
      for (const pt of pts) {
        const v = s.getter(pt);
        if (v < sMin) sMin = v;
        if (v > sMax) sMax = v;
      }
      if (!isFinite(sMin) || !isFinite(sMax)) { sMin = -1; sMax = 1; }
      if (Math.abs(sMax - sMin) < 1e-3) { sMin -= 1; sMax += 1; }
      const margin = (sMax - sMin) * 0.08;
      perRange.set(s.key, [sMin - margin, sMax + margin]);
      if (sMin < gMin) gMin = sMin;
      if (sMax > gMax) gMax = sMax;
    }
    if (!isFinite(gMin) || !isFinite(gMax) || Math.abs(gMax - gMin) < 1e-3) {
      gMin = -10; gMax = 10;
    } else {
      const m = (gMax - gMin) * 0.08;
      gMin -= m; gMax += m;
    }

    // Zero reference line (in raw mode)
    if (!plotNormalized && gMin < 0 && gMax > 0) {
      const zy = padT + plotH * (1 - (0 - gMin) / (gMax - gMin));
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.30)';
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(padL, zy);
      ctx.lineTo(w - padR, zy);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Y-axis tick labels
    ctx.fillStyle = 'rgba(210, 224, 245, 0.72)';
    ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (let i = 0; i <= 4; i++) {
      const frac = 1 - i / 4;
      const y = padT + (plotH * i) / 4;
      const lbl = plotNormalized
        ? `${Math.round(frac * 100)}%`
        : (gMin + frac * (gMax - gMin)).toFixed(1);
      ctx.fillText(lbl, padL - 6, y);
    }

    // X-axis relative time labels
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let i = 0; i <= 5; i++) {
      const x = padL + (plotW * i) / 5;
      const dt = -plotWindowSec * (1 - i / 5);
      ctx.fillText(dt === 0 ? 'now' : `${dt.toFixed(0)}s`, x, padT + plotH + 5);
    }

    // Draw each overlaid curve
    ctx.lineWidth = 1.75;
    ctx.lineJoin = 'round';
    for (const s of series) {
      const [y0, y1] = plotNormalized ? perRange.get(s.key) : [gMin, gMax];
      const span = Math.max(1e-6, y1 - y0);
      ctx.strokeStyle = s.color;
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const pt = pts[i];
        const x = padL + ((pt.t - tMin) / plotWindowSec) * plotW;
        const normY = (s.getter(pt) - y0) / span;
        const y = padT + plotH * (1 - Math.max(0, Math.min(1, normY)));
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    // Hover crosshair + tooltip
    if (hoverX !== null && hoverX >= padL && hoverX <= w - padR && tooltip) {
      const targetT = tMin + ((hoverX - padL) / plotW) * plotWindowSec;
      let nearest = pts[0];
      let bestDist = Infinity;
      for (const pt of pts) {
        const d = Math.abs(pt.t - targetT);
        if (d < bestDist) { bestDist = d; nearest = pt; }
      }
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.45)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(hoverX, padT);
      ctx.lineTo(hoverX, padT + plotH);
      ctx.stroke();

      const rel = nearest.t - tLatest;
      const rows = [`t = ${rel.toFixed(2)}s`];
      for (const s of series.slice(0, 10)) {
        const v = s.getter(nearest);
        rows.push(`<span style="color:${s.color}">●</span> ${s.label}: ${v >= 0 ? '+' : ''}${v.toFixed(2)}${s.unit}`);
      }
      if (series.length > 10) rows.push(`… 共 ${series.length} 条`);
      tooltip.innerHTML = rows.join('<br/>');
      tooltip.hidden = false;
    }
  }

  window.addEventListener('resize', drawChart);

  // 5. External Plot Config API (synced from right sidebar checkboxes)
  window.__pikachuTwinPlotConfig = (cfg) => {
    if (!cfg) return;
    if (typeof cfg.visible === 'boolean') {
      setChartCollapsed(!cfg.visible);
    }
    if (Array.isArray(cfg.params)) {
      selectedParams.clear();
      cfg.params.forEach(p => selectedParams.add(p));
      syncParamCheckboxes();
    }
    if (Array.isArray(cfg.groups)) {
      selectedMotors.clear();
      const gset = new Set(cfg.groups);
      MOTORS.forEach((m, i) => {
        if (gset.has(m.group) || (gset.has('upper_r') && (m.group === 'arm_r' || m.group === 'head'))) {
          selectedMotors.add(i);
        }
      });
      syncMotorCheckboxes();
    }
    if (typeof cfg.normalized === 'boolean') {
      plotNormalized = cfg.normalized;
      if (normBtn) {
        normBtn.dataset.active = plotNormalized ? 'true' : 'false';
        normBtn.textContent = plotNormalized ? '归一化 %' : '原始值';
      }
    }
    if (typeof cfg.window_sec === 'number' && cfg.window_sec > 0) {
      plotWindowSec = cfg.window_sec;
      if (winSel) winSel.value = String(Math.round(cfg.window_sec));
    }
    drawChart();
  };

  // Pre-build 20 selectable rows in left status panel for zero-flicker in-place updates
  if (motorTbody && MOTORS.length > 0) {
    motorTbody.innerHTML = '';
    MOTORS.forEach((m, idx) => {
      const tr = document.createElement('tr');
      tr.dataset.group = m.group || '';
      tr.title = `点击勾选/取消 ${m.id} ${m.name} 实时曲线`;
      tr.innerHTML =
        `<td class="lg-col-chk"><input type="checkbox" /></td>` +
        `<td><span class="lg-mdot" data-st="sim"></span>${m.id}</td>` +
        `<td>${m.short || m.name}</td>` +
        `<td>+0.0°</td>` +
        `<td>+0.0</td>` +
        `<td>+0.00</td>` +
        `<td>-</td>`;
      motorTbody.append(tr);
      const cells = tr.querySelectorAll('td');
      const cb = cells[0].querySelector('input[type="checkbox"]');
      motorCheckboxes.set(idx, cb);

      const toggleRow = (checked) => {
        if (checked) selectedMotors.add(idx);
        else selectedMotors.delete(idx);
        syncMotorCheckboxes();
        drawChart();
      };
      cb.addEventListener('change', (ev) => {
        ev.stopPropagation();
        toggleRow(cb.checked);
      });
      tr.addEventListener('click', (ev) => {
        if (ev.target === cb) return;
        toggleRow(!selectedMotors.has(idx));
      });

      leftMotorRows.push({
        idx,
        group: m.group || '',
        tr,
        cb,
        dot: cells[1].querySelector('.lg-mdot'),
        cQ: cells[3],
        cDq: cells[4],
        cTau: cells[5],
        cTemp: cells[6],
      });
    });
    updateLeftRowVisibility();
  }

  function renderLeftMotorTable(mData) {
    if (!mData || leftMotorRows.length === 0) return;
    lastMotorsPayload = mData;
    if (motorSummaryEl && mData.summary) {
      motorSummaryEl.textContent = mData.summary;
    }
    const rows = mData.rows || [];
    for (let i = 0; i < leftMotorRows.length; i++) {
      const ref = leftMotorRows[i];
      const show = isGroupVisible(ref.group);
      ref.tr.hidden = !show;
      if (!show || !rows[i]) continue;
      // Row compact tuple: [status_code ('on'|'off'|'err'|'sim'), q_deg, dq, tau, t_mos, t_rot, err]
      const [st, q, dq, tau, tm, trt, err] = rows[i];
      if (ref.dot) ref.dot.dataset.st = st;
      ref.cQ.textContent = `${q >= 0 ? '+' : ''}${q.toFixed(1)}°`;
      ref.cDq.textContent = `${dq >= 0 ? '+' : ''}${dq.toFixed(1)}`;
      ref.cTau.textContent = `${tau >= 0 ? '+' : ''}${tau.toFixed(2)}`;
      if (st === 'err') {
        ref.cTemp.innerHTML = `<span class="lg-merr">E0x${Number(err).toString(16).toUpperCase()}</span>`;
      } else if (st === 'on') {
        ref.cTemp.textContent = `${Math.round(tm)}/${Math.round(trt)}°`;
      } else {
        ref.cTemp.textContent = '-';
      }
    }
  }

  // 6. Lightweight state update API called from Python via RunJavascriptMessage
  window.__pikachuTwinUpdate = (s) => {
    if (!root || !s) return;
    const q = (sel) => root.querySelector(sel);
    const dot = q('[data-lg-dot]');
    if (dot) dot.dataset.tone = s.safety_tone || 'pass';
    const mode = q('[data-lg-mode]');
    if (mode) mode.textContent = s.mode_label || '';
    const fps = q('[data-lg-fps]');
    if (fps) fps.textContent = `${s.fps || 0} Hz`;
    const exp = q('[data-lg-exp]');
    if (exp) exp.textContent = s.subtitle || '';

    const imuSrc = q('[data-lg-imu-src]');
    if (imuSrc) imuSrc.textContent = s.imu_src || 'offline';
    const roll = q('[data-lg-roll]');
    if (roll) roll.textContent = s.roll || '+0.0°';
    const pitch = q('[data-lg-pitch]');
    if (pitch) pitch.textContent = s.pitch || '+0.0°';
    const yaw = q('[data-lg-yaw]');
    if (yaw) yaw.textContent = s.yaw || '+0.0°';
    const tiltBar = q('[data-lg-tilt-bar]');
    if (tiltBar) {
      const pct = Math.max(0, Math.min(100, (Number(s.tilt_deg || 0) / 60.0) * 100.0));
      tiltBar.style.width = `${pct.toFixed(1)}%`;
      tiltBar.dataset.warn = Number(s.tilt_deg || 0) > 35 ? 'true' : 'false';
    }

    const hwMeta = q('[data-lg-hw-meta]');
    if (hwMeta) hwMeta.textContent = s.hw_meta || '0/20 · 0°C';
    if (s.channels) {
      for (const [key, pair] of Object.entries(s.channels)) {
        const el = q(`[data-lg-ch="${key}"]`);
        if (el) {
          el.textContent = `${pair[0]}/${pair[1]}`;
          el.dataset.full = pair[0] >= pair[1] && pair[1] > 0 ? 'true' : 'false';
        }
      }
    }

    const safety = q('[data-lg-safety]');
    if (safety) {
      safety.dataset.tone = s.safety_tone || 'pass';
      safety.textContent = s.safety_text || '安全监看正常';
    }
    const pace = q('[data-lg-pace]');
    if (pace) pace.textContent = s.pace_badge || '';
    const height = q('[data-lg-height]');
    if (height) height.textContent = s.base_z || '';

    if (s.motors && !motorCollapsed) {
      renderLeftMotorTable(s.motors);
    }

    // Append real-time telemetry sample for bottom oscilloscope
    if (s.plot && !plotPaused) {
      buf.push(s.plot);
      if (buf.length > MAX_BUF) buf.splice(0, buf.length - MAX_BUF);
      drawChart();
    }
  };

  window.__pikachuTwinCleanup = () => {
    observer.disconnect();
    window.removeEventListener('keydown', onKeyDown);
    window.removeEventListener('resize', drawChart);
  };

  requestAnimationFrame(drawChart);
})();
