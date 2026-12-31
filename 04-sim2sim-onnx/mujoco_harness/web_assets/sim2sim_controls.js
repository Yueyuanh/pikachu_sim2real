(() => {
  'use strict';
  window.__pikachuControlsCleanup?.();
  const assets = __SIM2SIM_ASSETS__;
  const root = document.createElement('div');
  root.id = 'pikachu-sim2sim-ui';
  root.innerHTML = assets.html;
  const style = document.createElement('style');
  style.textContent = assets.css;
  document.head.append(style);
  document.body.append(root);
  const hud = root.querySelector('.sw-hud');
  const safetyMonitor = root.querySelector('.sw-safety-monitor');
  const fsmMonitor = root.querySelector('.sw-fsm-monitor');
  const fsmBody = root.querySelector('[data-fsm-body]');
  const launcher = root.querySelector('[data-hints-open]');
  const chartDock = root.querySelector('[data-chart-dock]');
  const chartReopen = root.querySelector('[data-chart-reopen]');
  const chartBadge = root.querySelector('[data-chart-badge]');
  const chartCount = root.querySelector('[data-chart-count]');
  const chartMinBtn = root.querySelector('[data-chart-min]');
  const paramChecksWrap = root.querySelector('[data-param-checks]');
  const motorDrawerBtn = root.querySelector('[data-motor-drawer-btn]');
  const motorDrawer = root.querySelector('[data-motor-drawer]');
  const drawerQuick = root.querySelector('[data-drawer-quick]');
  const motorGrid = root.querySelector('[data-motor-grid]');
  const legendStrip = root.querySelector('[data-chart-legend]');
  const normBtn = root.querySelector('[data-norm-btn]');
  const winSel = root.querySelector('[data-win-sel]');
  const pauseBtn = root.querySelector('[data-pause-btn]');
  const clearBtn = root.querySelector('[data-clear-btn]');
  const tallBtn = root.querySelector('[data-tall-btn]');
  const canvas = root.querySelector('[data-chart-canvas]');
  const tooltip = root.querySelector('[data-chart-tooltip]');
  const held = new Set(), keyboardHeld = new Set(), pointers = new Map();
  const driveKeys = new Set(['KeyW', 'KeyS', 'KeyA', 'KeyD', 'KeyQ', 'KeyE']);
  let input = null, seq = 0, sendUntil = 0, generation = null, stamp = null;
  let lastSeen = 0, connected = false, blocked = true, state = {};
  let hintsVisible = true, uiVisible = true, panel = null;
  let pendingHints = null;
  let chartVisible = false, pendingCharts = null, chartFrame = null;

  const readout = (name, text) => root.querySelectorAll(`[data-readout="${name}"]`).forEach(el => { el.textContent = text; });
  const signed = v => `${Number(v) < -0.005 ? '' : '+'}${Number(v || 0).toFixed(2)}`;
  function scheduleChart() {
    if (chartFrame !== null) return;
    chartFrame = requestAnimationFrame(() => {
      chartFrame = null;
      drawChart();
    });
  }
  function syncChartVisibility() {
    if (uiVisible && chartVisible && chartDock.hidden) scheduleChart();
    if (chartDock) chartDock.hidden = !uiVisible || !chartVisible;
    if (chartReopen) chartReopen.hidden = !uiVisible || chartVisible;
  }
  function setChartVisible(visible, notifyBackend = false) {
    chartVisible = Boolean(visible);
    syncChartVisibility();
    if (notifyBackend) {
      pendingCharts = chartVisible;
      send({action:'charts_watch', values:chartVisible});
      const cb = [...document.querySelectorAll('input[type="checkbox"]')].find(el =>
        [...(el.labels || [])].some(label => label.textContent.trim().includes('展开底部实时曲线'))
      );
      if (cb && cb.checked !== chartVisible) cb.click();
    }
  }
  function showHints(visible) {
    hintsVisible = visible;
    hud.hidden = !uiVisible || !visible;
    safetyMonitor.hidden = !uiVisible || !state.watch_safety;
    if (fsmMonitor) fsmMonitor.hidden = !uiVisible || !state.watch_fsm || !state.fsm_html;
    launcher.hidden = uiVisible;
    syncChartVisibility();
    if (panel) {
      panel.dataset.uiHidden = String(!uiVisible);
      panel.dataset.hudHidden = String(!visible);
    }
  }
  function showUI(visible) {
    uiVisible = visible;
    showHints(hintsVisible);
  }
  function toggleHints(visible) {
    pendingHints = visible;
    showHints(visible);
    const control = [...document.querySelectorAll('input[type="checkbox"]')].find(el => [...(el.labels || [])].some(label => label.textContent.trim() === '显示左上角提示'));
    if (control && control.checked !== visible) control.click();
  }
  root.querySelector('[data-hints-close]').onclick = () => toggleHints(false);
  root.querySelector('[data-safety-close]').onclick = () => send({action:'safety_watch', values:false});
  root.querySelector('[data-fsm-close]')?.addEventListener('click', () => send({action:'fsm_watch', values:false}));
  launcher.onclick = () => showUI(true);
  function send(extra = {}) {
    if (!input || !document.contains(input)) return false;
    const value = JSON.stringify({keys:[...held], seq:++seq, ...extra});
    Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value').set.call(input, value);
    input.dispatchEvent(new Event('input', {bubbles:true}));
    return true;
  }
  function paintKeys() {
    root.querySelectorAll('[data-key]').forEach(el => {
      el.dataset.pressed = String(held.has(el.dataset.key));
      el.setAttribute('aria-pressed', el.dataset.pressed);
    });
  }
  function clearHeld() {
    held.clear(); keyboardHeld.clear(); pointers.clear();
    sendUntil = 0;
    paintKeys();
  }
  function stop() {
    const active = held.size || performance.now() <= sendUntil;
    clearHeld();
    if (active) send({stop:true});
  }
  function updateHeld() {
    held.clear();
    for (const key of keyboardHeld) held.add(key);
    for (const key of pointers.values()) held.add(key);
    sendUntil = performance.now() + 1100;
    paintKeys();
    send();
  }
  function action(name, values) {
    if (!connected) return;
    stop();
    send({action:name, values});
  }
  function editable(target) {
    return target instanceof Element && (target.isContentEditable || target.closest(
      'input:not([type="checkbox"],[type="radio"],[type="range"],[type="button"]),textarea,select,[role="textbox"],[role="combobox"]'
    ));
  }
  function keydown(e) {
    if (e.defaultPrevented || e.ctrlKey || e.metaKey || e.altKey || editable(e.target)) return;
    if (e.code === 'KeyZ') {
      if (e.repeat) return;
      e.preventDefault(); e.stopPropagation();
      showUI(!uiVisible);
      return;
    }
    if (e.code === 'KeyR') {
      e.preventDefault(); e.stopPropagation();
      if (!e.repeat) action('reset');
      return;
    }
    if (!driveKeys.has(e.code) && e.code !== 'KeyF') return;
    e.preventDefault(); e.stopPropagation();
    if (!connected || blocked) return;
    if (e.code === 'KeyF') {
      if (!e.repeat) { stop(); send({posture:'toggle'}); }
    } else if (!e.repeat && !keyboardHeld.has(e.code)) {
      keyboardHeld.add(e.code);
      updateHeld();
    }
  }
  function keyup(e) {
    if (!keyboardHeld.delete(e.code)) return;
    updateHeld();
  }
  root.querySelectorAll('[data-key]').forEach(button => {
    button.addEventListener('pointerdown', e => {
      if (!connected || blocked || e.button !== 0) return;
      e.preventDefault();
      button.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, button.dataset.key);
      updateHeld();
    });
    const release = e => { if (pointers.delete(e.pointerId)) updateHeld(); };
    button.addEventListener('pointerup', release);
    button.addEventListener('pointercancel', release);
    button.addEventListener('lostpointercapture', release);
    button.addEventListener('contextmenu', e => e.preventDefault());
  });
  const visibility = () => { if (document.hidden) stop(); };
  const focusin = e => {
    if (editable(e.target) && keyboardHeld.size) {
      keyboardHeld.clear();
      updateHeld();
    }
  };
  const hintsChange = e => {
    if (e.target instanceof HTMLInputElement) {
      const labels = [...(e.target.labels || [])].map(l => l.textContent.trim());
      if (labels.includes('显示左上角提示')) {
        pendingHints = e.target.checked;
        showHints(pendingHints);
      } else if (labels.some(t => t.includes('展开底部实时曲线'))) {
        pendingCharts = e.target.checked;
        setChartVisible(pendingCharts, false);
      }
    }
  };
  window.addEventListener('keydown', keydown, true);
  window.addEventListener('keyup', keyup, true);
  window.addEventListener('blur', stop);
  document.addEventListener('visibilitychange', visibility);
  document.addEventListener('focusin', focusin);
  document.addEventListener('change', hintsChange, true);

  function hideFolder(marker, title) {
    if (!marker) return;
    for (let p = marker.parentElement; p && p !== document.body; p = p.parentElement) {
      if (p.firstElementChild?.textContent.trim() === title) p.dataset.pikachuSource = title;
    }
  }
  function stylePanel(marker) {
    if (panel && !document.contains(panel)) panel = null;
    for (let p = marker?.parentElement; p && p !== document.body; p = p.parentElement) {
      if (p.classList.contains('mantine-Paper-root') && p.style.zIndex === '10') {
        panel = p;
        break;
      }
    }
    if (!panel) return;
    panel.dataset.pikachuPanel = '';
    panel.querySelectorAll('.mantine-Paper-root').forEach(p => {
      if (p.firstElementChild?.classList.contains('mantine-Paper-root')) {
        p.dataset.pikachuSection = '';
        if (p.children.length === 3) {
          p.children[1].dataset.pikachuFolderBody = '';
          p.children[2].dataset.pikachuFolderSpacer = '';
        }
      }
    });
    const header = [...panel.querySelectorAll('div')].find(p => p.style.display === 'flex' && p.style.userSelect === 'none');
    if (header) {
      header.dataset.pikachuHeader = '';
      if (!header.querySelector('[data-ui-close]')) {
        const close = document.createElement('button');
        close.type = 'button'; close.dataset.uiClose = '';
        close.textContent = '×'; close.title = '隐藏界面 · Z';
        close.setAttribute('aria-label', '隐藏控制面板和提示');
        close.onmousedown = close.ontouchstart = e => e.stopPropagation();
        close.onclick = e => { e.stopPropagation(); showUI(false); };
        header.append(close);
      }
    }
    panel.querySelectorAll('.mantine-ScrollArea-viewport').forEach(viewport => {
      viewport.firstElementChild?.firstElementChild?.setAttribute('data-pikachu-panel-content', '');
    });
    panel.querySelectorAll('.mantine-ScrollArea-root').forEach(scroll => {
      for (let size = scroll; size && size !== panel; size = size.parentElement) {
        if (size.style.maxHeight) {
          size.dataset.pikachuPanelScroll = '';
          break;
        }
      }
    });
    showHints(hintsVisible);
  }
  function renderStatus(marker) {
    if (marker.dataset.stamp !== stamp) {
      stamp = marker.dataset.stamp;
      lastSeen = performance.now();
      try { state = JSON.parse(marker.dataset.state || '{}'); } catch { state = {}; }
    }
    connected = Boolean(input && lastSeen && performance.now() - lastSeen < 1500);
    blocked = marker.dataset.blocked === '1' || Boolean(state.paused);
    if (!connected || blocked || (generation !== null && generation !== marker.dataset.generation)) stop();
    generation = marker.dataset.generation;
    const vx = Number(marker.dataset.vx || 0), vy = Number(marker.dataset.vy || 0), wz = Number(marker.dataset.wz || 0);
    readout('xy', `vx ${signed(vx)} · vy ${signed(vy)} m/s`);
    readout('yaw', `wz ${signed(wz)} rad/s`);
    readout('release', state.slider_enabled ? '松开恢复滑条设定' : '按住移动 · 松开回零');
    readout('posture', state.label || '等待姿态');
    if (pendingHints === state.hints) pendingHints = null;
    showHints(pendingHints ?? state.hints !== false);
    if (typeof state.watch_charts === 'boolean') {
      if (pendingCharts === state.watch_charts) pendingCharts = null;
      const targetChart = pendingCharts ?? state.watch_charts;
      if (targetChart !== chartVisible) setChartVisible(targetChart, false);
    }
    renderSafety();
    renderGamepad();
    if (fsmBody && state.fsm_html && fsmBody.dataset.lastHtml !== state.fsm_html) {
      fsmBody.innerHTML = state.fsm_html;
      fsmBody.dataset.lastHtml = state.fsm_html;
    }
    root.querySelectorAll('[data-key]').forEach(el => { el.disabled = !connected || blocked; });
    const message = !connected ? '连接中断，运动输入已停止。' : state.latched ? `阻尼保护：${state.reason || '已锁存'}。请在面板中明确重置并解除锁存。` : state.error ? `仿真暂停：${state.error}` : '';
    const alert = root.querySelector('[data-alert]');
    alert.hidden = !message; alert.textContent = message;
  }
  const BTN_LABELS = {0:'A',1:'B',3:'X',4:'Y',6:'LB',7:'RB',8:'LT',9:'RT',10:'SEL',11:'STR'};
  const onPadRefreshClick = ev => {
    const btn = ev.target?.closest?.('[data-pad-refresh]');
    if (!btn) return;
    ev.preventDefault();
    if (!input || !document.contains(input)) {
      const label = [...document.querySelectorAll('label')].find(e => e.textContent.trim() === 'sim2sim keyboard transport');
      input = label?.closest('.mantine-Flex-root')?.querySelector('input') || null;
    }
    send({action:'gamepad_refresh'});
    btn.textContent = '刷新中…';
    btn.disabled = true;
    setTimeout(() => { btn.textContent = '刷新'; btn.disabled = false; }, 450);
  };
  document.addEventListener('click', onPadRefreshClick);
  function renderGamepad() {
    const gamepadSidebar = document.getElementById('pikachu-gamepad-sidebar');
    if (!gamepadSidebar) return;
    const pad = state.gamepad || {}, live = connected && Boolean(pad.connected);
    const axes = pad.axes || [], buttons = pad.buttons || [];
    gamepadSidebar.dataset.stale = String(!live);
    const tone = !live ? 'off' : !pad.enabled ? 'muted' : pad.active ? 'active' : pad.armed ? 'ready' : 'warn';
    const pillText = !live ? '未连接' : !pad.enabled ? '已连接 · 已禁用' : pad.active ? '已连接 · 控制中' : pad.armed ? '已连接 · 就绪' : '已连接 · 请回中';
    const pill = gamepadSidebar.querySelector('[data-pad-pill]');
    if (pill) pill.dataset.tone = tone;
    const pillTextEl = gamepadSidebar.querySelector('[data-pad-pill-text]');
    if (pillTextEl) pillTextEl.textContent = pillText;
    const led = gamepadSidebar.querySelector('[data-pad-led]');
    if (led) led.dataset.tone = tone;
    const statusText = live
      ? `${pad.name || '手柄'} · ${pad.enabled ? (pad.active ? '摇杆控制中' : pad.armed ? '已就绪' : '请回中') : '控制关闭'}`
      : (pad.error ? `未连接：${pad.error}` : '接收机未连接');
    gamepadSidebar.querySelector('[data-pad-status]').textContent = statusText;
    const devEl = gamepadSidebar.querySelector('[data-pad-device]');
    if (devEl) {
      devEl.textContent = live
        ? `${pad.path || 'js'} · ${pad.axes_count ?? axes.length}轴/${pad.buttons_count ?? buttons.length}键`
        : '点击「刷新」重扫';
    }
    gamepadSidebar.querySelector('[data-pad-battery]').textContent = pad.battery == null ? '电量：未提供' : `电量：${pad.battery}%`;
    gamepadSidebar.querySelectorAll('[data-pad-button]').forEach(el => { el.dataset.pressed = String(live && Boolean(buttons[Number(el.dataset.padButton)])); });
    const pressedIds = live ? buttons.map((v, i) => (v ? `B${i}` : '')).filter(Boolean) : [];
    const pressedNamed = live ? buttons.map((v, i) => (v && BTN_LABELS[i] ? BTN_LABELS[i] : '')).filter(Boolean) : [];
    const pressedEl = gamepadSidebar.querySelector('[data-pad-pressed]');
    if (pressedEl) {
      pressedEl.textContent = live
        ? (pressedIds.length ? `按下：${pressedIds.join('、')}${pressedNamed.length ? `（${pressedNamed.join(' · ')}）` : ''}` : '按下：无')
        : '按下：—';
    }
    const hat = {up:Number(axes[7] || 0) < -.5, down:Number(axes[7] || 0) > .5, left:Number(axes[6] || 0) < -.5, right:Number(axes[6] || 0) > .5};
    gamepadSidebar.querySelectorAll('[data-pad-hat]').forEach(el => { el.dataset.pressed = String(live && hat[el.dataset.padHat]); });
    for (const [side, x, y, cx, cy] of [['left',0,1,88,76], ['right',2,3,206,108]]) {
      const dx = live ? Number(axes[x] || 0) * 8 : 0;
      const dy = live ? Number(axes[y] || 0) * 8 : 0;
      const el = gamepadSidebar.querySelector(`[data-pad-stick="${side}"]`);
      el?.setAttribute('transform', `translate(${dx} ${dy})`);
      const vec = gamepadSidebar.querySelector(`[data-pad-vec="${side}"]`);
      if (vec) {
        vec.setAttribute('x2', String(cx + dx));
        vec.setAttribute('y2', String(cy + dy));
      }
    }
    if (typeof pad.deadzone === 'number') {
      const dzR = (Math.max(0, Math.min(0.45, pad.deadzone)) * 22).toFixed(2);
      gamepadSidebar.querySelectorAll('.pad-deadzone').forEach(el => el.setAttribute('r', dzR));
    }
    const axL = gamepadSidebar.querySelector('[data-pad-axes-l]');
    const axR = gamepadSidebar.querySelector('[data-pad-axes-r]');
    if (axL) axL.textContent = live ? `${signed(axes[0])} / ${signed(axes[1])}` : '—';
    if (axR) axR.textContent = live ? `${signed(axes[2])} / ${signed(axes[3])}` : '—';
    const axLegacy = gamepadSidebar.querySelector('[data-pad-axes]');
    if (axLegacy) axLegacy.textContent = live ? `左 ${signed(axes[0])}, ${signed(axes[1])}　右 ${signed(axes[2])}, ${signed(axes[3])}` : '轴：—';
  }
  function renderSafety() {
    if (safetyMonitor.hidden) return;
    const safety = state.safety;
    safetyMonitor.dataset.stale = String(!connected);
    const status = safetyMonitor.querySelector('[data-safety-status]');
    status.textContent = !connected ? '连接中断 · 读数已过期' : !safety ? '等待读数' : safety.latched ? '阻尼已锁存' : safety.enabled ? '安全检测已开启' : '仅监测 · 自动急停未使能';
    if (!safety) return;
    const stages = safetyMonitor.querySelector('[data-safety-stages]');
    stages.replaceChildren();
    const stageLabels = {pending:'待检', pass:'通过', warning:'注意', trip:'超限'};
    for (const [key, label] of [['health','数据'],['imu','IMU'],['motor','电机'],['output','输出']]) {
      const el = document.createElement('span'), value = safety.stages[key] || 'pending';
      el.dataset.tone = value; el.textContent = `${label} · ${stageLabels[value] || '待检'}`; stages.append(el);
    }
    const rows = safetyMonitor.querySelector('[data-safety-rows]');
    rows.replaceChildren();
    const number = value => Number.isFinite(value) ? Number(value.toFixed(2)).toString() : '—';
    for (const row of safety.rows) {
      const el = document.createElement('div'); el.className = 'sw-safety-row'; el.dataset.rule = row.key;
      const label = document.createElement('span'); label.textContent = `${row.label} · ${row.unit}`;
      const value = document.createElement('b'); value.textContent = number(row.value);
      value.dataset.tone = row.value === null ? 'pending' : row.trip !== null && row.value >= row.trip ? 'trip' : row.value >= row.warning ? 'warning' : 'pass';
      const thresholds = document.createElement('span'); thresholds.textContent = row.trip === null ? `${number(row.warning)} / 仅观察` : `${number(row.warning)} / ${number(row.trip)} / ${number(row.hard)}`;
      el.append(label, value, thresholds);
      if (row.duration !== null) {
        const timer = document.createElement('small'); timer.textContent = `连续 ${number(row.elapsed)} / ${number(row.duration)} s${row.joint ? ` · ${row.joint}` : ''}`; el.append(timer);
      }
      rows.append(el);
    }
    safetyMonitor.querySelector('[data-safety-reason]').textContent = safety.latched ? safety.reason : '当前值与阈值同单位 · 连续超限按仿真时间累计';
  }

  // =========================================================================
  // Real-Time Multi-Curve Oscilloscope Dock (ported from digital_twin)
  // =========================================================================
  const MOTORS = Array.isArray(assets.motors) ? assets.motors : [];
  const MOTOR_COLORS = [
    '#38bdf8', '#60a5fa', '#818cf8', '#22d3ee', '#3b82f6',
    '#34d399', '#4ade80', '#2dd4bf', '#a3e635', '#10b981',
    '#fb923c', '#fbbf24', '#f59e0b', '#f97316',
    '#fb7185', '#e879f9', '#c084fc', '#f43f5e',
    '#facc15', '#f472b6', '#38d9a9', '#94a3b8', '#cbd5e1',
  ];
  const colorForMotor = idx => MOTOR_COLORS[idx % MOTOR_COLORS.length];
  const PARAM_META = {
    q: { label: 'q', unit: '°' },
    dq: { label: 'dq', unit: 'rad/s' },
    tau: { label: 'τ', unit: 'Nm' },
  };
  const BODY_SERIES = {
    gyro: { labels: ['ωx', 'ωy', 'ωz'], unit: 'rad/s', colors: ['#ff8080', '#4ee4d2', '#ffe66d'] },
    rpy: { labels: ['Roll', 'Pitch', 'Yaw'], unit: '°', colors: ['#fb923c', '#38bdf8', '#c084fc'] },
    acc: { labels: ['ax', 'ay', 'az'], unit: 'm/s²', colors: ['#fb7185', '#34d399', '#60a5fa'] },
    vel: { labels: ['vx', 'vy', 'vz'], unit: 'm/s', colors: ['#f9a8d4', '#bef264', '#a5b4fc'] },
    height: { labels: ['机身高度'], unit: 'm', colors: ['#f8fafc'] },
  };
  const MODES = {
    biped: { label: '双足', name: 'biped', color: '#439cff' },
    transition_down: { label: '趴下', name: 'down', color: '#fbab35' },
    crawl: { label: '四足', name: 'crawl', color: '#21c599' },
    transition_up: { label: '起立', name: 'up', color: '#b58aff' },
    damping: { label: '保护阻尼', name: '', color: '#f65d77' },
  };
  const modelKey = root.querySelector('[data-model-key]');
  modelKey.innerHTML = '<b>控制阶段</b>' + Object.entries(MODES).map(([mode, m]) =>
    `<span data-mode="${mode}" style="--mode-color:${m.color}">${m.label} ${m.name}</span>`
  ).join('');

  const MAX_BUF = 3600;
  const telBuf = [];
  let pausedBuf = null, pausedEndT = null, plotPanStart = null;
  let plotWindowSec = Number(winSel.value), plotPaused = false, plotNormalized = false, hoverX = null;
  const selectedParams = new Set();
  for (const cb of paramChecksWrap.querySelectorAll('input')) {
    const field = cb.value;
    const group = cb.closest('.sw-axes');
    if (!group) {
      cb.addEventListener('change', () => {
        if (cb.checked) selectedParams.add(field);
        else selectedParams.delete(field);
        drawChart();
      });
      continue;
    }
    const meta = BODY_SERIES[field];
    const axes = field === 'rpy' ? ['横滚', '俯仰', '偏航'] : ['X', 'Y', 'Z'];
    const keys = axes.map((_, i) => `${field}:${i}`);
    const buttons = axes.map((axis, i) => {
      const btn = document.createElement('button');
      btn.textContent = axis;
      btn.title = `${cb.parentElement.textContent} · ${axis} (${meta.labels[i]})`;
      btn.setAttribute('aria-label', btn.title);
      btn.style.setProperty('--axis-color', meta.colors[i]);
      btn.addEventListener('click', () => {
        if (!selectedParams.delete(keys[i])) selectedParams.add(keys[i]);
        syncAxes();
        drawChart();
      });
      group.append(btn);
      return btn;
    });
    function syncAxes() {
      const active = keys.map(key => selectedParams.has(key));
      cb.checked = active.every(Boolean);
      cb.indeterminate = !cb.checked && active.some(Boolean);
      buttons.forEach((btn, i) => btn.setAttribute('aria-pressed', String(active[i])));
    }
    function selectGroup() {
      for (const key of keys) {
        if (cb.checked) selectedParams.add(key);
        else selectedParams.delete(key);
      }
      syncAxes();
    }
    selectGroup();
    cb.addEventListener('change', () => { selectGroup(); drawChart(); });
  }
  const defaultNames = new Set(['left_hip_pitch_joint', 'left_knee_joint', 'head_pitch_joint']);
  const selectedMotors = new Set();
  MOTORS.forEach((m, i) => { if (defaultNames.has(m.name)) selectedMotors.add(i); });
  if (selectedMotors.size === 0) MOTORS.slice(0, 3).forEach((_, i) => selectedMotors.add(i));

  const motorInputs = new Map();
  function updateMotorDrawerLabel() {
    if (motorDrawerBtn) motorDrawerBtn.textContent = `选择电机 (${selectedMotors.size}/${MOTORS.length || 23})`;
    motorInputs.forEach((cb, idx) => { cb.checked = selectedMotors.has(idx); });
  }
  if (motorGrid && MOTORS.length > 0) {
    motorGrid.innerHTML = '';
    MOTORS.forEach((m, idx) => {
      const lbl = document.createElement('label');
      lbl.className = 'sw-mchk';
      lbl.title = `${m.id} ${m.name}`;
      lbl.innerHTML =
        `<input type="checkbox" />` +
        `<span class="sw-mcolor" style="background:${colorForMotor(idx)}"></span>` +
        `<code>${m.id}</code><span>${m.short || m.name}</span>`;
      const cb = lbl.querySelector('input');
      cb.checked = selectedMotors.has(idx);
      cb.addEventListener('change', () => {
        if (cb.checked) selectedMotors.add(idx);
        else selectedMotors.delete(idx);
        updateMotorDrawerLabel();
        drawChart();
      });
      motorInputs.set(idx, cb);
      motorGrid.append(lbl);
    });
  }
  updateMotorDrawerLabel();

  chartMinBtn?.addEventListener('click', () => setChartVisible(false, true));
  chartReopen?.addEventListener('click', () => setChartVisible(true, true));
  motorDrawerBtn?.addEventListener('click', () => {
    if (!motorDrawer) return;
    motorDrawer.hidden = !motorDrawer.hidden;
    motorDrawerBtn.dataset.active = String(!motorDrawer.hidden);
  });
  drawerQuick?.addEventListener('click', ev => {
    const btn = ev.target.closest('[data-mgroup]');
    if (!btn) return;
    const g = btn.dataset.mgroup;
    selectedMotors.clear();
    if (g === 'all') MOTORS.forEach((_, i) => selectedMotors.add(i));
    else if (g !== 'none') MOTORS.forEach((m, i) => { if (m.group === g) selectedMotors.add(i); });
    updateMotorDrawerLabel();
    drawChart();
  });
  normBtn?.addEventListener('click', () => {
    plotNormalized = !plotNormalized;
    normBtn.dataset.active = String(plotNormalized);
    normBtn.textContent = plotNormalized ? '归一化 %' : '原始值';
    drawChart();
  });
  winSel?.addEventListener('change', () => {
    plotWindowSec = Math.max(2, Number(winSel.value) || 10);
    drawChart();
  });
  pauseBtn?.addEventListener('click', () => {
    plotPaused = !plotPaused;
    pauseBtn.dataset.active = String(plotPaused);
    pauseBtn.textContent = plotPaused ? '继续' : '暂停';
    if (chartBadge) {
      chartBadge.textContent = plotPaused ? 'PAUSED' : 'LIVE';
      chartBadge.dataset.paused = String(plotPaused);
    }
    if (plotPaused) {
      pausedEndT = telBuf.length > 0 ? telBuf[telBuf.length - 1].t : 0;
      pausedBuf = telBuf.slice();
    } else {
      pausedEndT = null; pausedBuf = null; plotPanStart = null;
    }
    drawChart();
  });
  clearBtn?.addEventListener('click', () => {
    telBuf.length = 0; pausedEndT = null;
    if (pausedBuf) pausedBuf = [];
    drawChart();
  });
  tallBtn?.addEventListener('click', () => {
    if (!chartDock) return;
    const tall = chartDock.dataset.tall !== 'true';
    chartDock.dataset.tall = String(tall);
    tallBtn.dataset.active = String(tall);
    tallBtn.textContent = tall ? '标准高' : '加高';
    setTimeout(drawChart, 200);
  });
  canvas?.addEventListener('mousedown', ev => {
    if (!plotPaused || ev.button !== 0 || pausedBuf.length < 2) return;
    plotPanStart = { clientX: ev.clientX, endT: pausedEndT };
  });
  const onPlotMouseUp = () => { plotPanStart = null; };
  window.addEventListener('mouseup', onPlotMouseUp);
  canvas?.addEventListener('mousemove', ev => {
    const rect = canvas.getBoundingClientRect();
    if (plotPaused && plotPanStart && pausedBuf.length >= 2) {
      const plotW = Math.max(10, rect.width - 60);
      const dtShift = -((ev.clientX - plotPanStart.clientX) / plotW) * plotWindowSec;
      const tMinAvail = pausedBuf[0].t + Math.min(plotWindowSec, pausedBuf[pausedBuf.length - 1].t - pausedBuf[0].t);
      const tMaxAvail = pausedBuf[pausedBuf.length - 1].t;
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
    for (const [field, meta] of Object.entries(BODY_SERIES)) {
      meta.labels.forEach((label, i) => {
        const key = field === 'height' ? field : `${field}:${i}`;
        if (!selectedParams.has(key)) return;
        list.push({
          key, label, unit: meta.unit, color: meta.colors[i],
          digits: field === 'rpy' || field === 'acc' ? 2 : 3,
          getter: pt => field === 'height' ? pt.height : pt[field][i],
        });
      });
    }
    const motorIndices = Array.from(selectedMotors).sort((a, b) => a - b);
    for (const p of ['q', 'dq', 'tau']) {
      if (!selectedParams.has(p)) continue;
      const pm = PARAM_META[p];
      for (const mIdx of motorIndices) {
        const m = MOTORS[mIdx];
        if (!m) continue;
        list.push({
          key: `${p}:${mIdx}`,
          label: `${m.id} ${m.short || m.name}·${pm.label}`,
          unit: pm.unit,
          color: colorForMotor(mIdx),
          desGetter: p === 'q' ? (pt => (pt.q_des && pt.q_des[mIdx] !== undefined ? pt.q_des[mIdx] : null)) : null,
          getter: pt => (pt[p] && pt[p][mIdx] !== undefined ? pt[p][mIdx] : NaN),
        });
      }
    }
    return list;
  }

  // Only shade intervals covered by telemetry. A switch can fall between two samples.
  function modeBands(samples, from, to) {
    const bands = [];
    function add(mode, start, end) {
      start = Math.max(from, start);
      end = Math.min(to, end);
      if (!MODES[mode] || end <= start) return;
      const last = bands.at(-1);
      if (last && last.mode === mode && last.end === start) last.end = end;
      else bands.push({ mode, start, end });
    }
    for (let i = 1; i < samples.length; i++) {
      const prev = samples[i - 1], pt = samples[i];
      if (prev.t >= to) break;
      if (pt.t <= from || pt._gap) continue;
      const boundary = Math.max(prev.t, pt.mode_since);
      add(prev.mode, prev.t, boundary);
      add(pt.mode, boundary, pt.t);
    }
    return bands;
  }

  function drawChart() {
    if (!canvas || !chartVisible || !uiVisible) return;
    const rect = canvas.getBoundingClientRect();
    if (rect.width < 20 || rect.height < 20) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const w = Math.floor(rect.width), h = Math.floor(rect.height);
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, w, h);

    const series = buildActiveSeries();
    if (chartCount) chartCount.textContent = `${series.length} 条曲线`;

    const srcBuf = plotPaused ? pausedBuf : telBuf;
    const tLatest = pausedEndT ?? srcBuf.at(-1)?.t ?? 0;
    const tMin = tLatest - plotWindowSec;
    const pts = srcBuf.filter(pt => pt.t >= tMin && pt.t <= tLatest);
    const lastPt = pts.at(-1);
    const title = lastPt ? `${lastPt.version.toUpperCase()} · 控制阶段` : '控制阶段';
    if (modelKey.firstChild.textContent !== title) modelKey.firstChild.textContent = title;
    for (const chip of modelKey.querySelectorAll('[data-mode]')) {
      chip.toggleAttribute('data-active', chip.dataset.mode === lastPt?.mode);
      chip.hidden = chip.dataset.mode === 'damping' && !pts.some(pt => pt.mode === 'damping');
    }
    if (tooltip) tooltip.hidden = true;

    if (legendStrip) {
      if (series.length === 0) {
        legendStrip.innerHTML = '<span style="font-size:10.5px;color:var(--sw-muted)">请勾选整机或电机参数</span>';
      } else {
        const chips = series.slice(0, 24).map(s => {
          const val = lastPt ? s.getter(lastPt) : NaN;
          if (!Number.isFinite(val)) return `<span class="sw-leg-chip"><span class="sw-leg-swatch" style="background:${s.color}"></span><span>${s.label}</span><span class="sw-leg-val">—</span></span>`;
          const desVal = (lastPt && s.desGetter) ? s.desGetter(lastPt) : null;
          if (desVal !== null && Number.isFinite(desVal)) {
            return `<span class="sw-leg-chip"><span class="sw-leg-swatch" style="background:${s.color}"></span><span>${s.label}</span><span class="sw-leg-val">实${val >= 0 ? '+' : ''}${val.toFixed(1)} / 设${desVal >= 0 ? '+' : ''}${desVal.toFixed(1)}${s.unit}</span></span>`;
          }
          return `<span class="sw-leg-chip"><span class="sw-leg-swatch" style="background:${s.color}"></span><span>${s.label}</span><span class="sw-leg-val">${val >= 0 ? '+' : ''}${val.toFixed(s.digits ?? 2)}${s.unit}</span></span>`;
        });
        if (series.length > 24) chips.push(`<span class="sw-leg-chip">+${series.length - 24} 条</span>`);
        legendStrip.innerHTML = chips.join('');
      }
    }

    const padL = 48, padR = 12, padT = 24, padB = 22;
    const plotW = Math.max(10, w - padL - padR), plotH = Math.max(10, h - padT - padB);
    const xAt = t => padL + ((t - tMin) / plotWindowSec) * plotW;
    const bands = modeBands(srcBuf, tMin, tLatest);
    ctx.save();
    ctx.font = '600 11px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    for (const { mode, start, end } of bands) {
      const { color, label } = MODES[mode];
      const x = xAt(start), width = xAt(end) - x;
      ctx.fillStyle = color + '24';
      ctx.fillRect(x, padT, width, plotH);
      ctx.fillStyle = color + '48';
      ctx.fillRect(x, 4, width, padT - 4);
      ctx.fillStyle = color;
      ctx.fillRect(x, 4, width, 3);
      if (width > ctx.measureText(label).width + 10) {
        ctx.fillStyle = '#f8fafc';
        ctx.fillText(label, x + width / 2, 16);
      }
    }
    ctx.restore();
    ctx.strokeStyle = 'rgba(148, 178, 220, 0.16)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let i = 0; i <= 4; i++) { const y = padT + (plotH * i) / 4; ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); }
    for (let i = 0; i <= 5; i++) { const x = padL + (plotW * i) / 5; ctx.moveTo(x, padT); ctx.lineTo(x, padT + plotH); }
    ctx.stroke();

    if (series.length === 0 || pts.length < 2) {
      ctx.fillStyle = 'rgba(200, 218, 244, 0.55)';
      ctx.font = '11.5px -apple-system, BlinkMacSystemFont, sans-serif';
      ctx.fillText(series.length === 0 ? '未勾选任何曲线参数' : '等待实时遥测数据流入…', padL + 12, padT + plotH / 2);
      return;
    }

    let gMin = Infinity, gMax = -Infinity;
    const perRange = new Map();
    for (const s of series) {
      let sMin = Infinity, sMax = -Infinity;
      for (const pt of pts) {
        const v = s.getter(pt);
        if (Number.isFinite(v)) { if (v < sMin) sMin = v; if (v > sMax) sMax = v; }
        if (s.desGetter) {
          const vd = s.desGetter(pt);
          if (vd !== null && Number.isFinite(vd)) { if (vd < sMin) sMin = vd; if (vd > sMax) sMax = vd; }
        }
      }
      if (!isFinite(sMin) || !isFinite(sMax)) { sMin = -1; sMax = 1; }
      if (Math.abs(sMax - sMin) < 1e-3) { sMin -= 1; sMax += 1; }
      const margin = (sMax - sMin) * 0.08;
      perRange.set(s.key, [sMin - margin, sMax + margin]);
      if (sMin < gMin) gMin = sMin;
      if (sMax > gMax) gMax = sMax;
    }
    if (!isFinite(gMin) || !isFinite(gMax) || Math.abs(gMax - gMin) < 1e-3) { gMin = -10; gMax = 10; }
    else { const m = (gMax - gMin) * 0.08; gMin -= m; gMax += m; }

    if (!plotNormalized && gMin < 0 && gMax > 0) {
      const zy = padT + plotH * (1 - (0 - gMin) / (gMax - gMin));
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.30)';
      ctx.setLineDash([4, 4]);
      ctx.beginPath(); ctx.moveTo(padL, zy); ctx.lineTo(w - padR, zy); ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.fillStyle = 'rgba(210, 224, 245, 0.72)';
    ctx.font = '10px ui-monospace, SFMono-Regular, Menlo, monospace';
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (let i = 0; i <= 4; i++) {
      const frac = 1 - i / 4;
      const y = padT + (plotH * i) / 4;
      const digits = gMax - gMin < 0.1 ? 3 : gMax - gMin < 1 ? 2 : 1;
      ctx.fillText(plotNormalized ? `${Math.round(frac * 100)}%` : (gMin + frac * (gMax - gMin)).toFixed(digits), padL - 6, y);
    }
    ctx.textAlign = 'center'; ctx.textBaseline = 'top';
    for (let i = 0; i <= 5; i++) {
      const x = padL + (plotW * i) / 5;
      const dt = -plotWindowSec * (1 - i / 5);
      const tick = plotPaused ? `${(tLatest + dt).toFixed(1)}s` : dt === 0 ? 'now' : `${dt.toFixed(0)}s`;
      ctx.textAlign = i === 5 ? 'right' : 'center';
      ctx.fillText(tick, x, padT + plotH + 5);
    }

    ctx.lineJoin = 'round';
    for (const s of series) {
      const [y0, y1] = plotNormalized ? perRange.get(s.key) : [gMin, gMax];
      const span = Math.max(1e-6, y1 - y0);
      if (s.desGetter) {
        ctx.save();
        ctx.strokeStyle = s.color; ctx.globalAlpha = 0.75; ctx.lineWidth = 1.5; ctx.setLineDash([6, 4]);
        ctx.beginPath();
        let started = false;
        for (let i = 0; i < pts.length; i++) {
          const pt = pts[i], vd = s.desGetter(pt);
          if (vd === null || !Number.isFinite(vd)) { started = false; continue; }
          if (pt._gap) started = false;
          const x = xAt(pt.t);
          const y = padT + plotH * (1 - Math.max(0, Math.min(1, (vd - y0) / span)));
          if (!started) { ctx.moveTo(x, y); started = true; } else ctx.lineTo(x, y);
        }
        ctx.stroke(); ctx.restore();
      }
      ctx.strokeStyle = s.color; ctx.lineWidth = 2.0; ctx.setLineDash([]);
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const pt = pts[i], v = s.getter(pt);
        if (!Number.isFinite(v)) continue;
        const x = xAt(pt.t);
        const y = padT + plotH * (1 - Math.max(0, Math.min(1, (v - y0) / span)));
        const isBreak = i === 0 || !Number.isFinite(s.getter(pts[i - 1])) || pt._gap;
        if (isBreak) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    if (hoverX !== null && hoverX >= padL && hoverX <= w - padR && tooltip) {
      const targetT = tMin + ((hoverX - padL) / plotW) * plotWindowSec;
      const band = bands.find(b => hoverX >= xAt(b.start) && (hoverX < xAt(b.end) || b.end === tLatest));
      if (!band) return;
      let nearest = null, bestDist = Infinity;
      for (const pt of pts) {
        if (pt.mode !== band.mode || pt.t < band.start || pt.t > band.end) continue;
        const d = Math.abs(pt.t - targetT);
        if (d < bestDist) { bestDist = d; nearest = pt; }
      }
      if (!nearest) return;
      ctx.strokeStyle = 'rgba(255, 255, 255, 0.45)'; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(hoverX, padT); ctx.lineTo(hoverX, padT + plotH); ctx.stroke();
      const m = MODES[band.mode];
      const rows = [`<span style="color:${m.color}">■</span> ${m.label} ${m.name} · ${nearest.t.toFixed(2)}s`];
      for (const s of series.slice(0, 10)) {
        const v = s.getter(nearest);
        if (!Number.isFinite(v)) continue;
        const vd = s.desGetter ? s.desGetter(nearest) : null;
        if (vd !== null && Number.isFinite(vd)) {
          rows.push(`<span style="color:${s.color}">●</span> ${s.label}: 实${v >= 0 ? '+' : ''}${v.toFixed(2)} / 设${vd >= 0 ? '+' : ''}${vd.toFixed(2)}${s.unit}`);
        } else {
          rows.push(`<span style="color:${s.color}">●</span> ${s.label}: ${v >= 0 ? '+' : ''}${v.toFixed(s.digits ?? 2)}${s.unit}`);
        }
      }
      if (series.length > 10) rows.push(`… 共 ${series.length} 条`);
      tooltip.innerHTML = rows.join('<br/>');
      tooltip.style.left = hoverX > w / 2 ? '10px' : 'auto';
      tooltip.style.right = hoverX > w / 2 ? 'auto' : '10px';
      tooltip.hidden = false;
    }
  }
  window.addEventListener('resize', drawChart);

  window.__pikachuSimTelemetry = pkt => {
    if (!pkt || typeof pkt.t !== 'number') return;
    const prev = telBuf.at(-1);
    if (prev && (pkt.run !== prev.run || pkt.t < prev.t)) telBuf.length = 0;
    else if (prev && pkt.t === prev.t) return; // Simulation paused.
    else if (prev) pkt._gap = pkt.t - prev.t > 0.6;
    telBuf.push(pkt);
    if (telBuf.length > MAX_BUF) telBuf.splice(0, telBuf.length - MAX_BUF);
    if (chartVisible && uiVisible && !plotPaused) scheduleChart();
  };
  showHints(true);
  const timer = setInterval(() => {
    const marker = document.getElementById('pikachu-keyboard-status');
    const transport = document.getElementById('pikachu-keyboard-transport');
    stylePanel(transport);
    hideFolder(transport, '键盘传输');
    if (!input || !document.contains(input)) {
      const label = [...document.querySelectorAll('label')].find(e => e.textContent.trim() === 'sim2sim keyboard transport');
      input = label?.closest('.mantine-Flex-root')?.querySelector('input') || null;
    }
    if (marker) renderStatus(marker);
    else { connected = false; blocked = true; stop(); renderSafety(); renderGamepad(); }
    if (connected && !blocked && (held.size || performance.now() < sendUntil)) send();
  }, 100);
  window.__pikachuControlsCleanup = () => {
    stop(); clearInterval(timer);
    delete window.__pikachuSimTelemetry;
    if (chartFrame !== null) cancelAnimationFrame(chartFrame);
    window.removeEventListener('keydown', keydown, true);
    window.removeEventListener('keyup', keyup, true);
    window.removeEventListener('blur', stop);
    window.removeEventListener('resize', drawChart);
    window.removeEventListener('mouseup', onPlotMouseUp);
    document.removeEventListener('click', onPadRefreshClick);
    document.removeEventListener('visibilitychange', visibility);
    document.removeEventListener('focusin', focusin);
    document.removeEventListener('change', hintsChange, true);
    document.querySelectorAll('[data-pikachu-source]').forEach(el => {
      delete el.dataset.pikachuSource;
    });
    panel?.querySelectorAll('[data-ui-close]').forEach(el => el.remove());
    document.querySelectorAll('[data-pikachu-panel], [data-pikachu-section], [data-pikachu-header], [data-pikachu-panel-content], [data-pikachu-panel-scroll], [data-pikachu-folder-body], [data-pikachu-folder-spacer]').forEach(el => {
      for (const key of ['pikachuPanel', 'pikachuSection', 'pikachuHeader', 'pikachuPanelContent', 'pikachuPanelScroll', 'pikachuFolderBody', 'pikachuFolderSpacer', 'uiHidden', 'hudHidden']) delete el.dataset[key];
    });
    root.remove(); style.remove();
  };
})();
