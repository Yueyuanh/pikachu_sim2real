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
  const clearAlertBtn = root.querySelector('[data-lg-clear-alert]');
  clearAlertBtn?.addEventListener('click', () => {
    dragSeq++;
    sendDragWire(`CLEAR_ALERT,${dragSeq}`);
  });
  let hudHidden = false;

  const chartDock = root.querySelector('[data-lg-chart-dock]');
  const chartBadge = root.querySelector('.lg-chart-badge');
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

  // Left-panel live 23-joint monitor & multi-select DOM elements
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
  let dragWireInput = null;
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
        if (hdrText.includes('设零组') && section.children.length >= 2) {
          let gridHost = section.children[1];
          while (gridHost && gridHost.children.length === 1 && gridHost.firstElementChild.children.length >= 2) {
            gridHost = gridHost.firstElementChild;
          }
          if (gridHost && gridHost.children.length >= 2) {
            gridHost.dataset.pikachuZeroGrid = 'true';
          }
        }
        if (section.children.length === 3) {
          section.children[1].dataset.pikachuFolderBody = '';
          section.children[2].dataset.pikachuFolderSpacer = '';
        }
      });
      // Locate & hide internal mouse-drag bridge input (__pd_drag_wire)
      panel.querySelectorAll('label').forEach(lbl => {
        if ((lbl.textContent || '').trim() !== '__pd_drag_wire') return;
        const row = lbl.closest('.mantine-Box-root, .mantine-Flex-root, .mantine-InputWrapper-root') || lbl.parentElement;
        if (row) {
          row.dataset.pikachuHiddenWire = 'true';
          const inp = row.querySelector('input');
          if (inp) dragWireInput = inp;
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
  // Fixed, unique signature color per joint: each joint ALWAYS keeps its own color!
  const MOTOR_COLORS = [
    '#38bdf8', // 0x11 left_hip_pitch    (Sky)
    '#60a5fa', // 0x12 left_hip_roll     (Azure)
    '#818cf8', // 0x13 left_hip_yaw      (Indigo)
    '#22d3ee', // 0x14 left_knee         (Cyan)
    '#3b82f6', // 0x15 left_ankle_pitch  (Royal Blue)
    '#34d399', // 0x21 right_hip_pitch   (Emerald)
    '#4ade80', // 0x22 right_hip_roll    (Green)
    '#2dd4bf', // 0x23 right_hip_yaw     (Teal)
    '#a3e635', // 0x24 right_knee        (Lime)
    '#10b981', // 0x25 right_ankle_pitch (Jade)
    '#fb923c', // 0x31 left_arm_pitch    (Tangerine)
    '#fbbf24', // 0x32 left_arm_roll     (Amber)
    '#f59e0b', // 0x33 left_arm_yaw      (Gold)
    '#f97316', // 0x34 left_elbow        (Orange)
    '#fb7185', // 0x41 right_arm_pitch   (Rose)
    '#e879f9', // 0x42 right_arm_roll    (Fuchsia)
    '#c084fc', // 0x43 right_arm_yaw     (Violet)
    '#f43f5e', // 0x44 right_elbow       (Crimson)
    '#facc15', // 0x51 head_pitch        (Yellow)
    '#f472b6', // 0x52 head_roll         (Pink)
  ];
  function colorForMotor(mIdx) {
    const m = MOTORS[mIdx];
    if (m && m.color) return m.color;
    return MOTOR_COLORS[mIdx % MOTOR_COLORS.length];
  }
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

  const MAX_BUF = 3600; // ~3.3 minutes continuous history at 18 Hz (never dropped during view pause)
  const buf = []; // [{t, q:[23], dq:[23], tau:[23], t_mos:[23], imu:[3]}]
  let pausedBuf = null; // Fallback snapshot if paused longer than MAX_BUF
  let pausedEndT = null; // Frozen right-edge timestamp while inspecting paused view
  let plotPanStart = null; // { clientX, endT } for dragging time-axis while paused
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
    return motorFilter === 'all' || group === motorFilter;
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
    if (chartBadge) {
      chartBadge.textContent = plotPaused ? 'PAUSED' : 'LIVE';
      chartBadge.dataset.paused = plotPaused ? 'true' : 'false';
    }
    if (plotPaused) {
      pausedEndT = buf.length > 0 ? buf[buf.length - 1].t : 0;
      pausedBuf = buf.slice();
    } else {
      pausedEndT = null;
      pausedBuf = null;
      plotPanStart = null;
    }
    drawChart();
  });

  clearBtn?.addEventListener('click', () => {
    buf.length = 0;
    pausedEndT = null;
    if (pausedBuf) pausedBuf = [];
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

  canvas?.addEventListener('mousedown', (ev) => {
    if (!plotPaused || ev.button !== 0 || buf.length < 2) return;
    const endT = pausedEndT !== null ? pausedEndT : buf[buf.length - 1].t;
    plotPanStart = { clientX: ev.clientX, endT };
  });
  function onPlotMouseUp() {
    plotPanStart = null;
  }
  window.addEventListener('mouseup', onPlotMouseUp);
  canvas?.addEventListener('mousemove', (ev) => {
    const rect = canvas.getBoundingClientRect();
    if (plotPaused && plotPanStart && buf.length >= 2) {
      const plotW = Math.max(10, rect.width - 60);
      const dx = ev.clientX - plotPanStart.clientX;
      const dtShift = -(dx / plotW) * plotWindowSec;
      const tMinAvail = buf[0].t + Math.min(plotWindowSec, buf[buf.length - 1].t - buf[0].t);
      const tMaxAvail = buf[buf.length - 1].t;
      pausedEndT = Math.max(tMinAvail, Math.min(tMaxAvail, plotPanStart.endT + dtShift));
    }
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
    const motorIndices = Array.from(selectedMotors).sort((a, b) => a - b);
    const paramOrder = ['q', 'dq', 'tau', 't_mos'];
    for (const p of paramOrder) {
      if (!selectedParams.has(p)) continue;
      const pm = PARAM_META[p];
      for (const mIdx of motorIndices) {
        const m = MOTORS[mIdx];
        if (!m || (p === 'tau' && m.servo)) continue;
        // Every joint keeps its own deterministic signature color!
        const baseColor = colorForMotor(mIdx);
        list.push({
          key: `${p}:${mIdx}`,
          label: `${m.id} ${m.short || m.name}·${pm.label}`,
          unit: pm.unit,
          color: baseColor,
          dashed: false,
          hasDes: p === 'q',
          desGetter: p === 'q' ? (pt) => (pt.q_des && pt.q_des[mIdx] !== undefined ? pt.q_des[mIdx] : null) : null,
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

    // Filter samples within time window (buf always records continuously; pause freezes view window)
    let srcBuf = buf;
    let tLatest = buf.length > 0 ? buf[buf.length - 1].t : 0;
    if (plotPaused) {
      if (pausedEndT !== null && buf.length > 0 && buf[0].t <= pausedEndT) {
        srcBuf = buf;
        tLatest = pausedEndT;
      } else if (pausedBuf && pausedBuf.length > 0) {
        srcBuf = pausedBuf;
        tLatest = pausedBuf[pausedBuf.length - 1].t;
      }
    }
    const tMin = tLatest - plotWindowSec;
    const pts = srcBuf.filter(pt => pt.t >= tMin && pt.t <= tLatest + 1e-6);

    // Update compact legend chips with latest values
    if (legendStrip) {
      const lastPt = pts.length > 0 ? pts[pts.length - 1] : null;
      if (series.length === 0) {
        legendStrip.innerHTML = '<span style="font-size:10.5px;color:var(--lg-muted)">请在左侧「23 关节实时状态」勾选要叠加显示的关节</span>';
      } else {
        const chips = series.slice(0, 24).map(s => {
          const val = lastPt ? s.getter(lastPt) : 0;
          if (!Number.isFinite(val)) return `<span class="lg-leg-chip">${s.label} —</span>`;
          const desVal = (lastPt && lastPt.show_des && s.desGetter) ? s.desGetter(lastPt) : null;
          if (desVal !== null) {
            return (
              `<span class="lg-leg-chip">` +
              `<span class="lg-leg-swatch" style="background:${s.color}"></span>` +
              `<span>${s.label}</span>` +
              `<span class="lg-leg-val">实${val >= 0 ? '+' : ''}${val.toFixed(1)} / 设${desVal >= 0 ? '+' : ''}${desVal.toFixed(1)}${s.unit}</span>` +
              `</span>`
            );
          }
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

    // Compute per-series or global Y bounds (include dashed setpoint q_des when shown)
    let gMin = Infinity, gMax = -Infinity;
    const perRange = new Map();
    for (const s of series) {
      let sMin = Infinity, sMax = -Infinity;
      for (const pt of pts) {
        const v = s.getter(pt);
        if (!Number.isFinite(v)) continue;
        if (v < sMin) sMin = v;
        if (v > sMax) sMax = v;
        if (pt.show_des && s.desGetter) {
          const vd = s.desGetter(pt);
          if (vd !== null) {
            if (vd < sMin) sMin = vd;
            if (vd > sMax) sMax = vd;
          }
        }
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

    // Draw each overlaid curve: dashed setpoint (q_des) first, then solid actual (q) on top
    ctx.lineJoin = 'round';
    for (const s of series) {
      const [y0, y1] = plotNormalized ? perRange.get(s.key) : [gMin, gMax];
      const span = Math.max(1e-6, y1 - y0);

      // Dashed target setpoint curve (when show_des is active, e.g. Sim PD / Real PD / In-Air / Replay)
      if (s.desGetter) {
        ctx.save();
        ctx.strokeStyle = s.color;
        ctx.globalAlpha = 0.78;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        let started = false;
        for (let i = 0; i < pts.length; i++) {
          const pt = pts[i];
          if (!pt.show_des) { started = false; continue; }
          const vd = s.desGetter(pt);
          if (vd === null) { started = false; continue; }
          if (i > 0 && (pt._gap || (pt.t - pts[i - 1].t) > 0.6 || pt.t < pts[i - 1].t)) {
            started = false;
          }
          const x = padL + ((pt.t - tMin) / plotWindowSec) * plotW;
          const normY = (vd - y0) / span;
          const y = padT + plotH * (1 - Math.max(0, Math.min(1, normY)));
          if (!started) { ctx.moveTo(x, y); started = true; }
          else ctx.lineTo(x, y);
        }
        ctx.stroke();
        ctx.restore();
      }

      // Solid actual measured/simulated curve
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 2.0;
      ctx.setLineDash([]);
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const pt = pts[i];
        const x = padL + ((pt.t - tMin) / plotWindowSec) * plotW;
        const value = s.getter(pt);
        if (!Number.isFinite(value)) continue;
        const normY = (value - y0) / span;
        const y = padT + plotH * (1 - Math.max(0, Math.min(1, normY)));
        const isBreak = i === 0 || !Number.isFinite(s.getter(pts[i - 1])) || pt._gap || (pt.t - pts[i - 1].t) > 0.6 || pt.t < pts[i - 1].t;
        if (isBreak) ctx.moveTo(x, y);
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
        if (!Number.isFinite(v)) continue;
        const vd = (nearest.show_des && s.desGetter) ? s.desGetter(nearest) : null;
        if (vd !== null) {
          rows.push(`<span style="color:${s.color}">●</span> ${s.label}: 实${v >= 0 ? '+' : ''}${v.toFixed(2)} / 设${vd >= 0 ? '+' : ''}${vd.toFixed(2)}${s.unit}`);
        } else {
          rows.push(`<span style="color:${s.color}">●</span> ${s.label}: ${v >= 0 ? '+' : ''}${v.toFixed(2)}${s.unit}`);
        }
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
    if (Array.isArray(cfg.motor_indices)) {
      selectedMotors.clear();
      cfg.motor_indices.forEach(i => {
        if (i >= 0 && i < MOTORS.length) selectedMotors.add(i);
      });
      syncMotorCheckboxes();
    } else if (Array.isArray(cfg.groups)) {
      selectedMotors.clear();
      const gset = new Set(cfg.groups);
      MOTORS.forEach((m, i) => {
        if (gset.has(m.group)) {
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

  // Pre-build 23 selectable rows in left status panel for zero-flicker in-place updates
  if (motorTbody && MOTORS.length > 0) {
    motorTbody.innerHTML = '';
    MOTORS.forEach((m, idx) => {
      const tr = document.createElement('tr');
      tr.dataset.group = m.group || '';
      tr.title = `点击勾选/取消 ${m.id} ${m.name} 实时曲线`;
      const mColor = colorForMotor(idx);
      tr.innerHTML =
        `<td class="lg-col-chk"><input type="checkbox" /></td>` +
        `<td><span class="lg-mcolor" style="background:${mColor}"></span><span class="lg-mdot" data-st="sim"></span>${m.id}</td>` +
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
      const [st, q, dq, tau, tm, rotor, err, ticks, alarm, preview] = rows[i];
      if (ref.dot) ref.dot.dataset.st = st;
      const signed = (v, digits) => Number.isFinite(v)
        ? `${v >= 0 ? '+' : ''}${v.toFixed(digits)}` : '—';
      ref.cQ.textContent = Number.isFinite(q) ? (preview ? '≈' : '') + signed(q, 1) + '°'
        : (Number.isFinite(ticks) ? `${ticks}计` : '—');
      ref.cQ.title = preview ? `相对预览 · 原始计数 ${ticks} · 未标定` : '';
      ref.cDq.textContent = signed(dq, 1);
      ref.cTau.textContent = signed(tau, 2);
      ref.cTemp.title = alarm || '';
      if (st === 'err') {
        ref.cTemp.textContent = err ? `E0x${err.toString(16).toUpperCase()}` : '告警';
      } else if (st === 'on') {
        ref.cTemp.textContent = Number.isFinite(rotor)
          ? `${Math.round(tm)}/${Math.round(rotor)}°` : `${Math.round(tm)}°`;
      } else {
        ref.cTemp.textContent = '—';
      }
      ref.cTemp.classList.toggle('lg-merr', st === 'err');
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
    if (hwMeta) hwMeta.textContent = s.hw_meta || '0/23';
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
    const toneVal = s.safety_tone || 'pass';
    if (safety) {
      safety.dataset.tone = toneVal;
      safety.textContent = s.safety_text || '安全监看正常';
    }
    if (clearAlertBtn) {
      clearAlertBtn.hidden = toneVal === 'pass';
    }
    const pace = q('[data-lg-pace]');
    if (pace) pace.textContent = s.pace_badge || '';
    const height = q('[data-lg-height]');
    if (height) height.textContent = s.base_z || '';

    if (s.motors && !motorCollapsed) {
      renderLeftMotorTable(s.motors);
    }

    if (typeof s.drag_mode === 'boolean') {
      dragModeActive = s.drag_mode;
      if (!dragModeActive && dragState) endDirectDrag();
    }
    if (Array.isArray(s.drag_bodies)) {
      dragBodies = s.drag_bodies;
    }

    // Always record continuous telemetry into buf (never drop frames while plot view is paused!)
    if (s.plot && !s.plot.sim_paused) {
      if (buf.length > 0 && s.plot.t < buf[buf.length - 1].t - 0.05) {
        buf.length = 0;
        if (plotPaused) pausedEndT = null;
      }
      buf.push(s.plot);
      if (buf.length > MAX_BUF) buf.splice(0, buf.length - MAX_BUF);
      if (!plotPaused) {
        drawChart();
      }
    }
  };

  // =========================================================================
  // 7. mjswan / MuJoCo-Style Direct Mouse Drag on Robot Limbs (SIM_PD_TUNE)
  // =========================================================================
  let dragModeActive = false;
  let dragBodies = []; // [[bid, x, y, z, r], ...]
  let dragState = null; // { bid, hit:[3], planeNormal:[3], pointerId, savedCamEnabled }
  let dragSeq = 0;
  let lastDragSendMs = 0;
  const nativeInputSetter = Object.getOwnPropertyDescriptor(window.HTMLInputElement.prototype, 'value')?.set;

  function sendDragWire(payloadStr) {
    if (!dragWireInput || !dragWireInput.isConnected) markPanels();
    if (!dragWireInput || !nativeInputSetter) return;
    nativeInputSetter.call(dragWireInput, payloadStr);
    dragWireInput.dispatchEvent(new Event('input', { bubbles: true }));
    dragWireInput.dispatchEvent(new Event('change', { bubbles: true }));
  }

  function getViserCanvas() {
    const viewer = window.__viserMutable;
    if (viewer?.canvas) return viewer.canvas;
    const all = document.querySelectorAll('canvas');
    for (const c of all) {
      if (!c.closest('#pikachu-twin-hud')) return c;
    }
    return null;
  }

  function screenToWorldRay(clientX, clientY) {
    const viewer = window.__viserMutable;
    const cam = viewer?.camera;
    const cvs = getViserCanvas();
    if (!cam || !cvs || !cam.position?.clone) return null;
    const rect = cvs.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return null;
    const ndcX = ((clientX - rect.left) / rect.width) * 2 - 1;
    const ndcY = -((clientY - rect.top) / rect.height) * 2 + 1;
    const pNear = cam.position.clone().set(ndcX, ndcY, -1).unproject(cam);
    const pFar = cam.position.clone().set(ndcX, ndcY, 1).unproject(cam);
    const rd = pFar.sub(pNear).normalize();
    const camDir = cam.position.clone();
    if (typeof cam.getWorldDirection === 'function') cam.getWorldDirection(camDir);
    else camDir.copy(rd);
    return { ro: [pNear.x, pNear.y, pNear.z], rd: [rd.x, rd.y, rd.z], camDir: [camDir.x, camDir.y, camDir.z] };
  }

  function pickRobotBody(ray) {
    if (!ray || dragBodies.length === 0) return null;
    const [rox, roy, roz] = ray.ro;
    const [rdx, rdy, rdz] = ray.rd;
    let bestT = Infinity;
    let bestBid = -1;
    let bestHit = null;
    for (let i = 0; i < dragBodies.length; i++) {
      const [bid, cx, cy, cz, rad] = dragBodies[i];
      const ocx = rox - cx, ocy = roy - cy, ocz = roz - cz;
      const b = ocx * rdx + ocy * rdy + ocz * rdz;
      const c = ocx * ocx + ocy * ocy + ocz * ocz - rad * rad;
      const disc = b * b - c;
      if (disc < 0) continue;
      const sqrtD = Math.sqrt(disc);
      let t = -b - sqrtD;
      if (t <= 0) t = -b + sqrtD;
      if (t > 0 && t < bestT) {
        bestT = t;
        bestBid = bid;
        bestHit = [rox + rdx * t, roy + rdy * t, roz + rdz * t];
      }
    }
    return bestBid >= 0 ? { bid: bestBid, hit: bestHit } : null;
  }

  function intersectDragPlane(ray, planePt, planeN) {
    const denom = ray.rd[0] * planeN[0] + ray.rd[1] * planeN[1] + ray.rd[2] * planeN[2];
    if (Math.abs(denom) < 1e-5) return null;
    const t = (
      (planePt[0] - ray.ro[0]) * planeN[0] +
      (planePt[1] - ray.ro[1]) * planeN[1] +
      (planePt[2] - ray.ro[2]) * planeN[2]
    ) / denom;
    if (!isFinite(t) || t < 0) return null;
    return [ray.ro[0] + ray.rd[0] * t, ray.ro[1] + ray.rd[1] * t, ray.ro[2] + ray.rd[2] * t];
  }

  function endDirectDrag() {
    if (!dragState) return;
    const viewer = window.__viserMutable;
    if (viewer?.cameraControl) {
      viewer.cameraControl.enabled = dragState.savedCamEnabled;
    }
    const cvs = getViserCanvas();
    if (cvs) cvs.style.cursor = '';
    dragState = null;
    dragSeq++;
    sendDragWire(`0,${dragSeq}`);
  }

  function onPointerDown(ev) {
    if (!dragModeActive || ev.button !== 0 || ev.altKey || ev.ctrlKey || ev.metaKey) return;
    const cvs = getViserCanvas();
    if (!cvs || ev.target !== cvs) return;
    const ray = screenToWorldRay(ev.clientX, ev.clientY);
    const pick = pickRobotBody(ray);
    if (!pick) return;

    ev.preventDefault();
    ev.stopImmediatePropagation();
    const viewer = window.__viserMutable;
    const savedCamEnabled = viewer?.cameraControl ? viewer.cameraControl.enabled : true;
    if (viewer?.cameraControl) viewer.cameraControl.enabled = false;
    cvs.style.cursor = 'grabbing';
    dragState = {
      bid: pick.bid,
      hit: pick.hit,
      planeNormal: ray.camDir,
      pointerId: ev.pointerId,
      savedCamEnabled,
    };
    dragSeq++;
    lastDragSendMs = performance.now();
    const h = pick.hit;
    sendDragWire(
      `2,${dragSeq},${pick.bid},${h[0].toFixed(4)},${h[1].toFixed(4)},${h[2].toFixed(4)},${h[0].toFixed(4)},${h[1].toFixed(4)},${h[2].toFixed(4)}`
    );
  }

  function onPointerMove(ev) {
    const cvs = getViserCanvas();
    if (dragState) {
      ev.preventDefault();
      ev.stopImmediatePropagation();
      const nowMs = performance.now();
      if (nowMs - lastDragSendMs < 28) return;
      const ray = screenToWorldRay(ev.clientX, ev.clientY);
      const tgt = ray ? intersectDragPlane(ray, dragState.hit, dragState.planeNormal) : null;
      if (!tgt) return;
      lastDragSendMs = nowMs;
      dragSeq++;
      const h = dragState.hit;
      sendDragWire(
        `1,${dragSeq},${dragState.bid},${h[0].toFixed(4)},${h[1].toFixed(4)},${h[2].toFixed(4)},${tgt[0].toFixed(4)},${tgt[1].toFixed(4)},${tgt[2].toFixed(4)}`
      );
      return;
    }
    if (dragModeActive && cvs && ev.target === cvs && ev.buttons === 0) {
      const ray = screenToWorldRay(ev.clientX, ev.clientY);
      const pick = pickRobotBody(ray);
      cvs.style.cursor = pick ? 'grab' : '';
    } else if (cvs && cvs.style.cursor === 'grab') {
      cvs.style.cursor = '';
    }
  }

  function onPointerUp(ev) {
    if (!dragState) return;
    ev.preventDefault();
    ev.stopImmediatePropagation();
    endDirectDrag();
  }

  window.addEventListener('pointerdown', onPointerDown, true);
  window.addEventListener('pointermove', onPointerMove, true);
  window.addEventListener('pointerup', onPointerUp, true);
  window.addEventListener('pointercancel', onPointerUp, true);
  window.addEventListener('blur', endDirectDrag);

  window.__pikachuTwinCleanup = () => {
    endDirectDrag();
    observer.disconnect();
    window.removeEventListener('keydown', onKeyDown);
    window.removeEventListener('resize', drawChart);
    window.removeEventListener('mouseup', onPlotMouseUp);
    window.removeEventListener('pointerdown', onPointerDown, true);
    window.removeEventListener('pointermove', onPointerMove, true);
    window.removeEventListener('pointerup', onPointerUp, true);
    window.removeEventListener('pointercancel', onPointerUp, true);
    window.removeEventListener('blur', endDirectDrag);
  };

  requestAnimationFrame(drawChart);
})();
