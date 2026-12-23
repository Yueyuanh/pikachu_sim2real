'use strict';

/* =====================================================================
 * Pikachu V038 · Real2Sim BAM Workbench — frontend controller
 *  - Visually & structurally aligned with PACE main workbench (app.js)
 *  - Supports head_pitch / head_roll 0-deg lock when identifying head_yaw
 *  - Two-stage delay search + nested warm start + error phase plot
 * ===================================================================== */

const MODEL_META = {
  m1: '基础摩擦 (库仑 + 粘性)',
  m2: '低速 Stribeck',
  m3: '负载相关摩擦',
  m4: '低速 + 负载摩擦',
  m5: '方向相关负载',
  m6: '二次负载摩擦',
};
const PARAM_DESC = {
  gain: '等效位置环增益 (1/rad)',
  delay_ms: '总指令延迟 (ms)',
  friction_base: '基础库仑摩擦 (Nm)',
  friction_viscous: '粘性阻尼系数 (Nm·s/rad)',
  friction_stribeck: '低速 Stribeck 峰值 (Nm)',
  dtheta_stribeck: 'Stribeck 特征速度 (rad/s)',
  alpha: 'Stribeck 衰减指数',
  load_friction_base: '负载摩擦系数',
  load_friction_stribeck: '负载 Stribeck 系数',
  load_friction_motor: '电机侧负载系数',
  load_friction_external: '外载侧负载系数',
  load_friction_motor_stribeck: '电机侧 Stribeck 系数',
  load_friction_external_stribeck: '外载侧 Stribeck 系数',
  load_friction_motor_quad: '电机侧二次负载系数',
  load_friction_external_quad: '外载侧二次负载系数',
};
const CURVE_COLORS = {
  m1: '#dc2626', m2: '#9333ea', m3: '#d97706',
  m4: '#0891b2', m5: '#475569', m6: '#db2777',
};
const WAVES = { chirp: '扫频', sine: '正弦', step: '双向阶跃', stair: '分段阶梯' };
const GATE_DEG = 2.0;

const el = id => document.getElementById(id);
const val = id => el(id)?.value ?? '';
const esc = s => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const degFmt = x => (x == null || !Number.isFinite(x)) ? '—' : x === 0 ? '0' : Math.abs(x) < 1e-4 ? x.toExponential(3) : x.toFixed(5);
const wait = ms => new Promise(r => setTimeout(r, ms));

const loads = (() => { try { return JSON.parse(localStorage.getItem('bam.loads') || '{}'); } catch { return {}; } })();
const uiPrefs = (() => { try { return JSON.parse(localStorage.getItem('bam.ui.v2') || '{}'); } catch { return {}; } })();
const saveUi = patch => {
  Object.assign(uiPrefs, patch);
  try { localStorage.setItem('bam.ui.v2', JSON.stringify(uiPrefs)); } catch { /* ignore */ }
};

let page = 1;
let real = false;
let info = null;
let busy = false;
let cancelled = false;
let checked = false;
let exported = false;
let fit = null;
let validation = null;
let result = null;          // currently displayed run (live or loaded)
let historyItems = [];
let recentMap = {};
let savedProfiles = {};
let dsFilter = 'scope';
let logEntries = [];
const modelChecked = { m1: true, m2: true, m3: true, m4: true, m5: true, m6: true };

const source = () => real ? 'HARDWARE' : 'SIMULATED';
const selected = () => info?.joints?.find(j => j.id === +val('sel-joint')) || null;
const loadFor = j => loads[source() + j.id] || (j.loaded ? 'mounted' : 'free');
const isHeadYaw = () => selected()?.name === 'head_yaw';

/* ---------------- RPC & UI feedback ---------------- */
async function rpc(action, params = {}) {
  const r = await fetch('/api/bam', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action, ...params }),
  });
  const data = await r.json().catch(() => ({}));
  if (!r.ok || data.ok === false) throw new Error(data.error || `请求失败 (HTTP ${r.status})`);
  return data;
}

function toast(msg, tone = 'info', ms = 4200) {
  const box = el('toasts');
  if (!box) return;
  const node = document.createElement('div');
  node.className = `toast ${tone}`;
  node.textContent = msg;
  box.appendChild(node);
  setTimeout(() => { node.classList.add('out'); setTimeout(() => node.remove(), 260); }, tone === 'err' ? Math.max(ms, 6500) : ms);
}

function log(text, level = 'info') {
  const ts = new Date().toLocaleTimeString();
  const entry = { ts, msg: String(text), level };
  logEntries.push(entry);
  if (logEntries.length > 200) logEntries.shift();
  const last = el('log-last');
  last.textContent = `[${ts}] ${entry.msg}`;
  last.className = `log-last log-${level === 'info' ? '' : level}`;
  const box = el('log-box');
  const line = document.createElement('div');
  line.className = `log-line ${level === 'info' ? '' : 'log-' + level}`;
  line.textContent = `[${ts}] ${entry.msg}`;
  box.prepend(line);
  while (box.children.length > 200) box.lastChild.remove();
}

function setBox(id, html, tone = '') {
  const node = el(id);
  if (!node) return;
  node.innerHTML = html;
  node.className = 'status-box' + (tone ? ` status-${tone}` : '');
}

function setJobBar(state, title, msg, pct = null) {
  const wrap = el('job-bar-wrap');
  wrap.className = `jobbar ${state}`;
  el('job-title').textContent = title;
  el('job-msg').textContent = msg;
  if (pct == null) {
    el('job-pct').textContent = '';
    el('job-progress').style.width = state === 'ok' ? '100%' : '0%';
  } else {
    const p = Math.max(0, Math.min(100, Math.round(pct)));
    el('job-pct').textContent = `${p}%`;
    el('job-progress').style.width = `${p}%`;
  }
  el('btn-job-stop').classList.toggle('hidden', state !== 'running');
}

function toggleLogDock() {
  const d = el('log-dock');
  const open = d.classList.toggle('open');
  el('log-toggle-ico').textContent = open ? '▼' : '▲';
  document.body.style.paddingBottom = open ? '260px' : '44px';
}

function toggleGuide() {
  if (window.matchMedia('(max-width: 1440px)').matches) {
    document.body.classList.toggle('guide-shown');
  } else {
    const hidden = document.body.classList.toggle('guide-hidden');
    saveUi({ guideHidden: hidden });
    requestAnimationFrame(redrawVisibleCharts);
  }
}

/* ---------------- Context Guide ---------------- */
const GUIDE = {
  1: {
    title: '步骤 1 · 连接与标定',
    html: `
      <p><b>干嘛的：</b>确认数字孪生桥已连通，选定 DSPower 舵机及其实际装配状态（带机构 / 空载）。</p>
      <h4>头部 0° 锁定（head_yaw）</h4>
      <ul>
        <li>辨识 <code>head_yaw</code> 时允许将上游 <code>head_pitch / head_roll</code> 锁定在 0°。</li>
        <li>仿真下点击一键置零锁定；实机须先托稳头部、确认归零路径净空并勾选安全确认。</li>
        <li>实机采集结束<strong>不会自动失能头部</strong>，防止突然坠落；手动释放前请务必先托住头部。</li>
      </ul>
      <div class="g-ok">正常表现：顶栏徽标绿灯、目标舵机装配正确。</div>`,
  },
  2: {
    title: '步骤 2 · 方案与预检',
    html: `
      <p>配置训练与验证两条不同轨迹，并在正式采集前完成软限位与连接预检。</p>
      <ul>
        <li>仿真推荐：<code>M2</code> 真值、扫频训练 + 正弦验证，单包 6 s。</li>
        <li>实机推荐：双向阶跃 + 分段阶梯，单包 8–15 s（每段 1000 ms）。</li>
        <li>频率、延迟与回灌参数来源收纳在「高级仿真参数」中。</li>
      </ul>
      <div class="g-warn"><b>安全红线：</b>DS-R003E 规格勾选无过流保护；实机必须填写经确认的电流中止阈值。</div>`,
  },
  3: {
    title: '步骤 3 · 采集数据',
    html: `
      <p>支持分别采集训练/验证包，或点击「一次采集并自动选型」连续跑完采集 → 拟合 → 独立验证。</p>
      <ul>
        <li>实机每次启动须重新勾选角度比例与现场安全确认。</li>
        <li>保持页面处于前台；实机心跳失联超过 1.2 s 会自动中止并尝试失能该舵机。</li>
        <li>右侧历史表支持点「波形」立即预览或点「删除」清理无效录包。</li>
      </ul>
      <div class="g-ok">完成后左图显示目标（蓝虚线）与采集（绿实线）波形及跟踪 RMSE。</div>`,
  },
  4: {
    title: '步骤 4 · BAM 拟合',
    html: `
      <p>使用同一份训练包依次拟合 <code>M1–M6</code> 六个嵌套摩擦模型。</p>
      <ul>
        <li>先用 M1 执行 0–100 ms 两阶段延迟搜索（10 ms 粗搜 + 5 ms 细搜）。</li>
        <li><code>M2–M6</code> 同时尝试冷启动与父模型精确嵌入热启动，取训练 RMSE 最优解。</li>
        <li>表格中的「初始 RMSE」严格使用固定独立初值计算，用于真实衡量优化幅度。</li>
      </ul>
      <div class="g-ok">正常表现：拟合 RMSE 明显低于初始 RMSE，状态为「收敛 / 满秩」。</div>`,
  },
  5: {
    title: '步骤 5 · 独立验证',
    html: `
      <p>拿另一份未参与训练的录包检验泛化误差，按“误差 + 简洁性”自动推荐最佳模型。</p>
      <ul>
        <li>门槛：已收敛、训练满列秩，且训练与验证 RMSE 均 ≤ <code>2.0°</code>。</li>
        <li>验证误差在最优值 <code>1.01×</code> 以内时，优先推荐参数更少的模型。</li>
        <li>右侧<b>误差相图</b>对比初始（橙点）与推荐模型（蓝点）的 <code>Δq-Δq̇</code> 收敛情况。</li>
      </ul>
      <div class="g-warn">在竖直 <code>head_yaw</code> 等零重力工况下，外载摩擦项缺少激励而被判定「参数不可区分」属正常物理现象。</div>`,
  },
  6: {
    title: '步骤 6 · 导出回灌',
    html: `
      <p>将通过验收的模型写入独立 BAM 配置文件，不污染达妙 PACE 参数或设备寄存器。</p>
      <ul>
        <li>仿真写入：<code>configs/actuators/bam_simulated.yaml</code></li>
        <li>实机写入：<code>configs/actuators/identified_bam.yaml</code></li>
        <li>默认选中推荐模型，也可下拉切换为其他验收通过的候选模型。</li>
      </ul>
      <div class="g-ok">回灌后可在步骤 2「高级仿真参数」中选择对应来源进行闭环仿真复核。</div>`,
  },
};

function renderGuide() {
  const g = GUIDE[page];
  el('guide-title').textContent = g.title;
  el('guide-body').innerHTML = g.html;
}

/* ---------------- Render helpers ---------------- */
function setConnBadge(tone, text) {
  el('conn-badge').className = `badge badge-${tone}`;
  el('conn-badge-text').textContent = text;
}

function renderHeadLockCard() {
  const card = el('head-lock-card');
  const show = isHeadYaw();
  card.classList.toggle('hidden', !show);
  el('ctx-head-dt').classList.toggle('hidden', !show);
  el('ctx-head').classList.toggle('hidden', !show);
  if (!show) return;

  const hl = info?.head_lock;
  if (!hl) {
    el('head-lock-badge').className = 'badge badge-muted';
    el('head-lock-badge-text').textContent = '未知';
    setBox('head-lock-detail', '等待读取头部关节状态…');
    el('ctx-head').textContent = '—';
    return;
  }

  const locked = !!hl.locked;
  card.classList.toggle('locked', locked);
  el('head-lock-badge').className = `badge ${locked ? 'badge-ok' : (hl.other_pd_active ? 'badge-err' : 'badge-warn')}`;
  el('head-lock-badge-text').textContent = locked ? '已锁 0°' : (hl.other_pd_active ? '其他 PD 占用' : '未锁定');
  el('ctx-head').textContent = locked ? '已锁 0°' : '未锁定';

  const tone = locked ? 'ok' : (hl.other_pd_active ? 'err' : (hl.can_connected ? 'info' : 'warn'));
  const angles = `pitch <b>${Number(hl.pitch_deg || 0).toFixed(1)}°</b> · roll <b>${Number(hl.roll_deg || 0).toFixed(1)}°</b>`;
  setBox('head-lock-detail', `${esc(hl.message)}<br/><span class="muted">${angles}</span>`, tone);

  if (real) {
    const canLock = !busy && !locked && !hl.other_pd_active && hl.can_connected && info?.mode === 'sync_mirror' && info?.writable;
    el('btn-hw-head-lock').disabled = !canLock;
    el('btn-hw-head-unlock').disabled = busy || (!locked && !hl.other_pd_active);
    el('head-lock-arm-box').classList.toggle('hidden', locked);
  } else {
    el('btn-sim-head-lock').disabled = busy || info?.mode !== 'in_air' || locked;
    el('btn-sim-head-unlock').disabled = busy || !locked;
  }
}

function renderAxesTable() {
  if (!info) return;
  el('axes-tbody').innerHTML = info.joints.map(j => {
    const rec = recentMap[source() + j.id + loadFor(j)];
    const recHtml = rec?.model
      ? `<span class="badge badge-ok">${esc(rec.model.toUpperCase())} · ${degFmt(rec.rmse)}°</span>`
      : (rec ? `<span class="badge badge-warn">未通过</span>` : '<span class="muted">—</span>');
    const fbHtml = (j.alarm || j.status_text)
      ? `<span class="badge badge-err">${esc(j.status_text || j.alarm)}</span> <button class="btn btn-xs btn-danger-soft" onclick="clearAlarm(${j.id})">解除保护</button>`
      : j.online
        ? (j.held ? '<span class="badge badge-info">保持中</span>' : '<span class="badge badge-ok">在线</span>')
        : `<span class="badge badge-muted">离线${j.error ? ' · ' + esc(j.error) : ''}</span>`;
    const calInfo = j.calibration
      ? `已保存 (ticks ${j.calibration.anchor_ticks}, ${j.calibration.offset_deg}°)`
      : '已记录';
    const calHtml = j.calibrated
      ? `<span class="badge badge-ok">${esc(calInfo)}</span>`
      : '<span class="badge badge-warn">待标定</span>';
    const curCls = j.id === +val('sel-joint') ? ' class="row-selected"' : '';
    return `<tr${curCls}>
      <td><b>${j.id}</b></td>
      <td><code>${esc(j.name)}</code></td>
      <td><select class="bam-inline-select" aria-label="ID ${j.id} 装配" data-axis="${j.id}">
        <option value="mounted">${j.loaded ? '带头' : '带尾巴'}</option>
        <option value="free">空载</option>
      </select></td>
      <td class="bam-num">${j.limits.map(v => v.toFixed(0) + '°').join(' ～ ')}</td>
      <td>${fbHtml}</td>
      <td>${calHtml}</td>
      <td>${recHtml}</td>
    </tr>`;
  }).join('');

  for (const field of document.querySelectorAll('[data-axis]')) {
    const j = info.joints.find(x => x.id === +field.dataset.axis);
    field.value = loadFor(j);
    field.disabled = busy;
    field.onchange = () => {
      el('sel-joint').value = field.dataset.axis;
      el('sel-load').value = field.value;
      onLoadChanged();
    };
  }
}

function renderHwReqs() {
  if (!real || !info) return;
  const j = selected();
  const hl = info.head_lock || {};
  const otherHeld = info.joints.filter(x => x.held && x.id !== j?.id);
  const calDetail = j?.calibration
    ? ` (ticks=${j.calibration.anchor_ticks}, offset=${j.calibration.offset_deg}°)`
    : '';
  const holdItem = otherHeld.length
    ? ['bad', `其他舵机（ID ${otherHeld.map(x => x.id).join(', ')}）正在保持扭矩，请先在 3D 视图关闭`]
    : j?.held
      ? ['ok', `目标舵机 ID ${j.id} 已处于单轴保持扭矩`]
      : ['ok', `启动采集时将自动在当前位置开启 ID ${j?.id ?? '?'} 单轴保持（无需去 3D 页手动开启）`];
  const items = [
    [info.mode === 'sync_mirror' ? 'ok' : 'bad',
      info.mode === 'sync_mirror'
        ? '数字孪生处于同步镜像模式 (sync_mirror)'
        : `待在 3D 视图切换为同步镜像模式（当前：${info.mode}）`],
    [info.writable ? 'ok' : 'bad',
      info.writable
        ? '本机孪生桥已开放舵机写入权限'
        : '本机孪生桥未开放舵机写入权限（请检查本地启动参数或标定文件错误）'],
    [j?.online ? 'ok' : 'bad',
      j?.online
        ? `目标舵机 ID ${j.id} 在线`
        : `目标舵机 ID ${j?.id ?? '?'} 离线${j?.error ? '（' + j.error + '）' : '，请检查串口与供电'}`],
    ...(j?.alarm || j?.status_text ? [['bad', `存在保护状态：${j.status_text || j.alarm}`, j.id]] : []),
    [j?.calibrated ? 'ok' : 'bad',
      j?.calibrated
        ? `零点标定已从 dspower_calibration.yaml 加载${calDetail}`
        : `目标舵机 ID ${j?.id ?? '?'} 尚未标定，请到 3D 视图「关节标定」保存一次`],
    holdItem,
  ];
  if (isHeadYaw()) {
    items.push([hl.locked ? 'ok' : 'opt', hl.locked ? 'head_pitch / head_roll 已锁定在 0°' : '可选：使能锁定 head_pitch / head_roll 于 0°（更稳更安全）']);
  }
  el('hw-req-list').innerHTML = items.map(([c, t, clearId]) => {
    const btn = clearId ? ` <a onclick="clearAlarm(${clearId})">解除保护</a>` : '';
    return `<li class="${c}"><span class="ri">${c === 'ok' ? '✓' : c === 'bad' ? '✕' : '!'}</span><span>${esc(t)}${btn}</span></li>`;
  }).join('');
}

function renderReadiness() {
  const j = selected();
  const hl = info?.head_lock || {};
  const otherHeld = (info?.joints || []).filter(x => x.held && x.id !== j?.id);
  const modeOk = info && info.mode === (real ? 'sync_mirror' : 'in_air');
  const waveOk = val('sel-wave') && val('sel-wave') !== val('sel-other');
  const items = [
    [!!info && modeOk, info ? (modeOk ? `连接模式匹配 (${info.mode})` : `模式不匹配：当前 ${info.mode}，请先在 3D 页切换`) : '未连接孪生桥', 1],
    [checked, checked ? '参数与软限位预检已通过' : '请先在步骤 2 运行预检', 2],
    [waveOk, waveOk ? `轨迹组合：${WAVES[val('sel-wave')]} / ${WAVES[val('sel-other')]}` : '训练与验证轨迹不能相同', 2],
  ];
  if (real) {
    const calDetail = j?.calibration
      ? ` (ticks=${j.calibration.anchor_ticks}, offset=${j.calibration.offset_deg}°)`
      : '';
    items.push([!!j?.online, j?.online ? `目标舵机 ID ${j.id} 在线` : `目标舵机 ID ${j?.id ?? '?'} 离线${j?.error ? '（' + j.error + '）' : ''}`, 1]);
    if (j?.alarm || j?.status_text) {
      items.push([false, `存在保护：${j.status_text || j.alarm}`, 1]);
    }
    items.push([!!j?.calibrated, j?.calibrated ? `已加载零点标定${calDetail}` : `目标舵机 ID ${j?.id ?? '?'} 未标定，请去 3D 视图保存`, 1]);
    items.push([!otherHeld.length, otherHeld.length
      ? `请先关闭其他已保持舵机：ID ${otherHeld.map(x => x.id).join(', ')}`
      : (j?.held ? `目标舵机 ID ${j.id} 已开启单轴保持扭矩` : `启动采集时自动开启 ID ${j?.id ?? '?'} 保持扭矩，结束自动释放`), 1]);
    items.push([+(val('in-current')) > 0, +(val('in-current')) > 0 ? `电流中止阈值：${val('in-current')} mA` : '请填写现场电流中止阈值 (mA)', 2]);
    if (isHeadYaw()) {
      items.push([!!hl.locked ? 'ok' : 'opt', hl.locked ? 'head_pitch / head_roll 已锁定在 0°' : '建议先在步骤 1 锁定 head_pitch / head_roll 于 0°', 1]);
    }
  }
  el('collect-readiness').innerHTML = items.map(([ok, txt, step]) => {
    const cls = ok === true || ok === 'ok' ? 'ok' : (ok === 'opt' ? 'opt' : 'bad');
    const ico = cls === 'ok' ? '✓' : (cls === 'opt' ? '!' : '✕');
    const jump = cls === 'bad' ? ` <a onclick="gotoStep(${step})">去步骤 ${step}</a>` : '';
    return `<li class="${cls}"><span class="ri">${ico}</span><span>${esc(txt)}${jump}</span></li>`;
  }).join('');

  const loadTxt = el('sel-load').selectedOptions[0]?.text || '';
  el('collect-summary').innerHTML = [
    `<span>对象 <b>${esc(j?.name || '—')}</b></span>`,
    `<span>装配 <b>${esc(loadTxt)}</b></span>`,
    `<span>幅度 <b>±${esc(val('in-amplitude'))}°</b></span>`,
    `<span>单包 <b>${esc(val('in-duration'))} s</b></span>`,
    real ? `<span><b>5 段/包 · 1000 ms/段</b></span>` : `<span>真值 <b>${esc(val('sel-model').toUpperCase())}</b></span>`,
  ].join('');
}

function renderPairStatus() {
  const trainId = val('sel-train');
  const valId = val('sel-validation');
  const findItem = id => historyItems.find(x => x.run === id);
  const tr = findItem(trainId);
  const va = findItem(valId);
  el('pair-status').innerHTML = `
    <div class="pair-item ${tr ? 'have' : ''}">
      <div class="pi-title">训练集 ${tr ? '✓ 已就绪' : '· 待采集'}</div>
      <div class="pi-val">${tr ? `${esc(WAVES[tr.settings.wave] || tr.settings.wave)} · ${tr.count} 帧 · ${tr.run.slice(0, 8)}` : '点击「采集训练集」或下方连采'}</div>
    </div>
    <div class="pair-item ${va ? 'have' : ''}">
      <div class="pi-title">验证集 ${va ? '✓ 已就绪' : '· 待采集'}</div>
      <div class="pi-val">${va ? `${esc(WAVES[va.settings.wave] || va.settings.wave)} · ${va.count} 帧 · ${va.run.slice(0, 8)}` : '点击「采集验证集」或下方连采'}</div>
    </div>`;
}

function setDsFilter(f) {
  dsFilter = f;
  document.querySelectorAll('#ds-filter button').forEach(b => b.classList.toggle('active', b.dataset.f === f));
  renderHistoryTable();
}

function renderHistoryTable() {
  const j = selected();
  const list = dsFilter === 'all'
    ? historyItems
    : historyItems.filter(r => r.source === source() && r.settings.id === j?.id && r.settings.load === val('sel-load'));
  if (!list.length) {
    el('history-tbody').innerHTML = '<tr><td colspan="5" class="empty">暂无符合当前筛选条件的录包</td></tr>';
    return;
  }
  el('history-tbody').innerHTML = list.map(r => {
    const s = r.settings;
    const jObj = info?.joints?.find(x => x.id === s.id);
    const loadTxt = s.load === 'mounted' ? (jObj?.loaded ? '带头' : '带尾') : '空载';
    const srcTag = r.source === 'HARDWARE' ? '<span class="badge badge-warn">实机</span>' : `<span class="badge badge-info">${esc((s.model || '').toUpperCase())}</span>`;
    return `<tr>
      <td class="small">${esc(new Date(r.time * 1000).toLocaleTimeString())}</td>
      <td><code>${esc(jObj?.name || 'ID ' + s.id)}</code> · ${loadTxt}</td>
      <td>${srcTag} ${esc(WAVES[s.wave] || s.wave)} ±${s.amplitude}°</td>
      <td class="bam-num">${r.count}</td>
      <td class="ta-r"><div class="row-actions">
        <button class="btn btn-xs btn-ghost" onclick="previewHistory('${r.run}')">波形</button>
        <button class="btn btn-xs btn-danger-soft" onclick="deleteHistory('${r.run}')">删除</button>
      </div></td>
    </tr>`;
  }).join('');
}

function renderFitTables() {
  const tbody = el('fit-scores-tbody');
  const detailsWrap = el('fit-params-details');
  if (!fit) {
    tbody.innerHTML = '<tr><td colspan="8" class="empty">尚未执行拟合</td></tr>';
    detailsWrap.innerHTML = '<p class="hint-sm">完成拟合后在此展开查看 M1–M6 参数。</p>';
    el('fit-delays-note').textContent = '';
    el('fit-meta').textContent = '请选择一份训练包并点击「拟合 M1–M6」。';
    el('fit-meta').className = 'status-box mt-10';
    return;
  }
  const ds = (fit.candidate_delays || []).map(d => d + 'ms').join(' / ');
  el('fit-delays-note').textContent = ds ? `候选延迟：${ds}` : '';
  const bestM = Object.keys(fit.candidates).reduce((a, b) =>
    fit.candidates[a].fit.rmse <= fit.candidates[b].fit.rmse ? a : b);
  setBox('fit-meta',
    `已完成 M1–M6 拟合 · 候选延迟 <b>${esc(ds || '—')}</b> · 训练最低 RMSE <b>${bestM.toUpperCase()} (${degFmt(fit.candidates[bestM].fit.rmse)}°)</b>${fit.zero_gravity ? ' · <span class="muted">当前为零重力工况，外载项可能无激励</span>' : ''}`,
    'ok');

  tbody.innerHTML = Object.entries(fit.candidates).map(([m, c]) => {
    const nParams = Object.keys(c.parameters).length - 1;
    const fullRank = c.rank === nParams;
    let statusBadge = '<span class="badge badge-ok">收敛 · 满秩</span>';
    if (!c.converged) statusBadge = '<span class="badge badge-err">未收敛</span>';
    else if (!fullRank) statusBadge = '<span class="badge badge-warn">参数难区分</span>';
    return `<tr>
      <td>
        <label class="bam-curve-tag" style="color:${CURVE_COLORS[m]}">
          <input type="checkbox" ${modelChecked[m] ? 'checked' : ''} onchange="toggleModelCurve('${m}', this.checked)" />
          <span>${m.toUpperCase()}</span>
        </label>
        <span class="bam-model-sub">${MODEL_META[m]}</span>
      </td>
      <td class="bam-num">${c.parameters.delay_ms} ms</td>
      <td class="bam-num">${c.evaluations}</td>
      <td class="bam-num">${degFmt(c.initial_rmse)}°</td>
      <td class="bam-num"><b>${degFmt(c.fit.rmse)}°</b></td>
      <td class="bam-num">${degFmt(c.fit.mae)}°</td>
      <td class="bam-num">${degFmt(c.fit.peak)}°</td>
      <td>${statusBadge}</td>
    </tr>`;
  }).join('');

  detailsWrap.innerHTML = Object.entries(fit.candidates).map(([m, c]) => {
    const lines = Object.entries(c.parameters).map(([k, v]) => {
      if (k === 'delay_ms') return `${k} = ${v} ms`;
      return `${k} = ${Number(c.initial[k].toPrecision(6))} → ${Number(v.toPrecision(8))}`;
    });
    if (c.weak?.length) lines.push('', `弱激励/不可区分参数：${c.weak.join(', ')}`);
    if (fit.zero_gravity && ['m3', 'm4', 'm5', 'm6'].includes(m) && c.rank < Object.keys(c.parameters).length - 1) {
      lines.push('物理说明：当前关节重力矩 ≈ 0，外载相关项缺少激励。');
    }
    return `<details${m === bestM ? ' open' : ''}><summary><b style="color:${CURVE_COLORS[m]}">${m.toUpperCase()}</b> · ${MODEL_META[m]}（${Object.keys(c.parameters).length - 2} 个摩擦参 · 秩 ${c.rank}/${Object.keys(c.parameters).length - 1}）</summary><pre>${esc(lines.join('\n'))}</pre></details>`;
  }).join('');
}

function renderValidationUI() {
  const verdict = el('val-verdict');
  const tbody = el('val-scores-tbody');
  el('zero-g-note').hidden = !validation?.zero_gravity;
  if (!fit || !validation) {
    verdict.classList.add('hidden');
    tbody.innerHTML = '<tr><td colspan="7" class="empty">尚未执行独立验证</td></tr>';
    return;
  }

  const m = validation.recommended;
  const trk = validation.tracking_rmse;
  if (m) {
    const sc = validation.scores[m];
    const improve = Number.isFinite(trk) && trk > 1e-6
      ? ` · 相对目标跟踪 ${degFmt(trk)}° 解释度 ${Math.max(0, (1 - sc.rmse / trk) * 100).toFixed(1)}%`
      : '';
    verdict.className = 'verdict pass mt-14';
    verdict.innerHTML = `<div class="v-big">PASS · 推荐 ${m.toUpperCase()}</div>
      <div class="v-meta">
        <span><b>${esc(selected()?.name || '')}</b> · 验证 RMSE <b>${degFmt(sc.rmse)}°</b>（门限 ≤ ${GATE_DEG.toFixed(1)}°）· 延迟 <b>${fit.candidates[m].parameters.delay_ms} ms</b></span>
        <span>${MODEL_META[m]}${improve}</span>
      </div>`;
  } else {
    verdict.className = 'verdict fail mt-14';
    verdict.innerHTML = `<div class="v-big">FAIL</div>
      <div class="v-meta"><span>暂无同时满足“收敛 + 满列秩 + 训练与验证 RMSE ≤ ${GATE_DEG.toFixed(1)}°”的模型。</span><span>请检查采集数据质量、轨迹幅频或查看下方各模型拦截原因。</span></div>`;
  }

  tbody.innerHTML = Object.entries(fit.candidates).map(([k, c]) => {
    const sc = validation.scores[k];
    const pct = Math.min(100, (sc.rmse / (GATE_DEG * 1.5)) * 100);
    const isRec = k === m;
    let badge = `<span class="badge badge-muted">${esc(sc.reason)}</span>`;
    if (isRec) badge = '<span class="badge badge-ok">★ 推荐</span>';
    else if (sc.eligible) badge = '<span class="badge badge-teal">通过</span>';
    else if (sc.reason.includes('未收敛')) badge = '<span class="badge badge-err">未收敛</span>';
    else if (sc.reason.includes('超限')) badge = '<span class="badge badge-err">超限</span>';
    else badge = '<span class="badge badge-warn">不可区分</span>';

    return `<tr class="${isRec ? 'bam-row-rec' : ''}">
      <td>
        <label class="bam-curve-tag" style="color:${CURVE_COLORS[k]}">
          <input type="checkbox" ${modelChecked[k] ? 'checked' : ''} onchange="toggleModelCurve('${k}', this.checked)" />
          <span>${k.toUpperCase()}</span>
        </label>
        <span class="bam-model-sub">${MODEL_META[k]}</span>
      </td>
      <td class="bam-num">${c.parameters.delay_ms} ms</td>
      <td class="bam-num">${degFmt(c.fit.rmse)}°</td>
      <td class="bam-num"><b>${degFmt(sc.rmse)}°</b></td>
      <td><div class="bar-cell"><div class="bar-fill ${sc.rmse > GATE_DEG ? 'bad' : ''}" style="width:${pct.toFixed(1)}%"></div><div class="bar-limit-bam"></div></div></td>
      <td class="bam-num">${degFmt(sc.peak)}°</td>
      <td>${badge}</td>
    </tr>`;
  }).join('');
}

function renderExportPanel() {
  const sel = el('sel-export-model');
  const tbody = el('export-params-tbody');
  const btn = el('btn-export');
  btn.className = `btn ${real ? 'btn-success' : 'btn-secondary'} btn-lg`;
  btn.textContent = real ? '写入实机 BAM 配置 (identified_bam.yaml)' : '写入仿真演练配置 (bam_simulated.yaml)';
  el('profiles-file-label').textContent = real ? 'configs/actuators/identified_bam.yaml' : 'configs/actuators/bam_simulated.yaml';

  // Render saved profiles overview
  const prof = savedProfiles[source()] || {};
  const profRows = [];
  for (const [jname, loadsObj] of Object.entries(prof)) {
    for (const [ld, entry] of Object.entries(loadsObj || {})) {
      profRows.push(`<tr>
        <td><code>${esc(jname)}</code></td>
        <td>${ld === 'mounted' ? '带机构' : '空载'}</td>
        <td><span class="badge badge-ok">${esc((entry.model || '').toUpperCase())}</span></td>
        <td class="bam-num">${entry.parameters?.delay_ms ?? '—'} ms</td>
        <td class="bam-num">${Number(entry.inertia || 0).toFixed(5)}</td>
        <td class="bam-num">${degFmt(entry.rmse_deg)}°</td>
        <td>${entry.servo_id ?? '—'}</td>
      </tr>`);
    }
  }
  el('profiles-tbody').innerHTML = profRows.length ? profRows.join('') : '<tr><td colspan="7" class="empty">当前来源尚无已回灌的 BAM 配置</td></tr>';

  if (!fit || !validation?.passed) {
    sel.replaceChildren(new Option('暂无合格模型', ''));
    setBox('export-meta', '请先在步骤 4–5 完成拟合与独立验证。');
    tbody.innerHTML = '<tr><td colspan="4" class="empty">待验证通过后显示参数明细</td></tr>';
    return;
  }

  const eligibleModels = Object.keys(validation.scores).filter(m => validation.scores[m].eligible);
  const prev = sel.value;
  sel.replaceChildren(...eligibleModels.map(m => new Option(
    `${m.toUpperCase()}${m === validation.recommended ? ' ★ 推荐' : ''} · 验证 RMSE ${degFmt(validation.scores[m].rmse)}°`,
    m
  )));
  sel.value = eligibleModels.includes(prev) ? prev : validation.recommended;

  const chosen = sel.value;
  const cand = fit.candidates[chosen];
  const sc = validation.scores[chosen];
  const loadTxt = el('sel-load').selectedOptions[0]?.text || '';
  el('approve-label').textContent = `确认仅更新 ${selected()?.name || ''} · ${loadTxt}（其他关节与装配保留）`;
  setBox('export-meta',
    `目标文件：<code>configs/actuators/${real ? 'identified_bam' : 'bam_simulated'}.yaml</code> · 关节 <b>${esc(selected()?.name || '')}</b> (${esc(loadTxt)}) · 模型 <b>${chosen.toUpperCase()}</b> · 验证 RMSE <b>${degFmt(sc.rmse)}°</b>`,
    'info');

  tbody.innerHTML = Object.entries(cand.parameters).map(([k, v]) => {
    const initStr = k === 'delay_ms' ? '—' : Number(cand.initial[k].toPrecision(6));
    const endStr = k === 'delay_ms' ? `${v} ms` : Number(v.toPrecision(8));
    return `<tr>
      <td><code>${esc(k)}</code></td>
      <td class="bam-num">${initStr}</td>
      <td class="bam-num"><b>${endStr}</b></td>
      <td class="small muted">${esc(PARAM_DESC[k] || '')}</td>
    </tr>`;
  }).join('');
}

function render() {
  const j = selected();
  const hl = info?.head_lock || {};
  const loadTxt = el('sel-load').selectedOptions[0]?.text || '';
  el('ctx-mode').textContent = real ? '实机硬件' : '数字孪生';
  el('ctx-target').textContent = j ? `${j.name} (${loadTxt})` : '未连接';
  el('ctx-train').textContent = val('sel-train') ? val('sel-train').slice(0, 8) : '待采集';
  el('ctx-val').textContent = val('sel-validation') ? val('sel-validation').slice(0, 8) : '待采集';
  el('ctx-fit').textContent = validation?.recommended ? `${validation.recommended.toUpperCase()} · ${degFmt(validation.scores[validation.recommended].rmse)}°` : (fit ? '六组完成' : '待拟合');

  // Stepper 4-state
  const otherHeld = (info?.joints || []).filter(x => x.held && x.id !== j?.id);
  const stepDone = [
    !!j && (!real || (j.online && j.calibrated && !otherHeld.length)),
    checked,
    !!val('sel-train') && !!val('sel-validation'),
    !!fit,
    !!validation?.passed,
    exported,
  ];
  const stepWarn = [
    real && !!j && !(j.online && j.calibrated && !otherHeld.length),
    false,
    false,
    false,
    !!validation && !validation.passed,
    false,
  ];
  const notes = [
    stepDone[0] ? (isHeadYaw() && hl.locked ? '已连接 · 头部已锁 0°' : '已连接') : '核对关节和装配',
    checked ? '预检通过' : '设置轨迹和时长',
    stepDone[2] ? '两包已就绪' : (val('sel-train') || val('sel-validation') ? '已采 1 包' : '训练包与验证包'),
    fit ? '6 模型完成' : '延迟搜索与摩擦',
    validation?.recommended ? `推荐 ${validation.recommended.toUpperCase()}` : (validation ? '未通过' : '误差相图与选型'),
    exported ? '已写入 YAML' : '写入独立配置',
  ];
  document.querySelectorAll('#stepper-list li').forEach((li, i) => {
    li.className = '';
    if (page === i + 1) li.classList.add('current');
    if (busy && page === i + 1) li.classList.add('running');
    else if (stepDone[i]) li.classList.add('done');
    else if (stepWarn[i]) li.classList.add('warn');
    el(`st-note-${i + 1}`).textContent = notes[i];
  });

  renderHeadLockCard();
  renderHwReqs();
  renderReadiness();
  renderPairStatus();
  renderExportPanel();

  el('btn-fit').disabled = busy || !val('sel-train');
  el('btn-validate').disabled = busy || !fit || !val('sel-validation');
  el('btn-export').disabled = busy || !validation?.passed || !el('cb-approve').checked || !val('sel-export-model');

  redrawVisibleCharts();
}

function gotoStep(n) {
  page = Math.max(1, Math.min(6, n));
  document.querySelectorAll('section.panel').forEach(sec => sec.classList.toggle('active', +sec.dataset.panel === page));
  renderGuide();
  render();
}

/* ---------------- Charts (HiDPI Canvas matching PACE app.js) ---------------- */
function drawTimeSeries(canvasId, rows, duration, centerDeg, ampFallback, seriesList, emptyText) {
  const cv = el(canvasId);
  if (!cv) return;
  const W = cv.clientWidth, H = cv.clientHeight;
  if (!W || !H) return;
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
    cv.width = Math.round(W * dpr);
    cv.height = Math.round(H * dpr);
  }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);

  if (!rows || !rows.length) {
    ctx.fillStyle = '#94a3b8';
    ctx.font = '13px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(emptyText, W / 2, H / 2);
    ctx.textAlign = 'left';
    return;
  }

  const span = Math.max(0.5, duration || rows.at(-1)[0] || 6);
  const mid = centerDeg || 0;
  let halfRange = ampFallback || 5;
  for (const r of rows) {
    halfRange = Math.max(halfRange, Math.abs(r[1] - mid), Math.abs(r[2] - mid));
  }
  for (const s of seriesList) {
    for (const v of s.data) if (Number.isFinite(v)) halfRange = Math.max(halfRange, Math.abs(v - mid));
  }
  halfRange *= 1.18;

  const pad = { l: 50, r: 16, t: 22, b: 26 };
  const sx = t => pad.l + (W - pad.l - pad.r) * (t / span);
  const sy = a => pad.t + (H - pad.t - pad.b) * (1 - (a - mid) / halfRange) / 2;

  ctx.strokeStyle = '#eef1f5';
  ctx.lineWidth = 1;
  ctx.font = '10.5px sans-serif';
  ctx.fillStyle = '#64748b';
  for (let i = 0; i <= 4; i++) {
    const a = mid + halfRange * (1 - i / 2);
    const yp = Math.round(sy(a)) + 0.5;
    const t = span * (i / 4);
    const xp = Math.round(sx(t)) + 0.5;
    ctx.beginPath(); ctx.moveTo(pad.l, yp); ctx.lineTo(W - pad.r, yp); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(xp, pad.t); ctx.lineTo(xp, H - pad.b); ctx.stroke();
    ctx.textAlign = 'right';
    ctx.fillText(a.toFixed(1) + '°', pad.l - 6, yp + 3.5);
    ctx.textAlign = 'center';
    ctx.fillText(t.toFixed(1) + 's', xp, H - 8);
  }
  ctx.textAlign = 'left';

  const drawLine = (color, dash, getter, lw = 1.7) => {
    ctx.beginPath();
    ctx.setLineDash(dash);
    ctx.strokeStyle = color;
    ctx.lineWidth = lw;
    rows.forEach((r, i) => {
      const y = getter(r, i);
      if (i === 0) ctx.moveTo(sx(r[0]), sy(y));
      else ctx.lineTo(sx(r[0]), sy(y));
    });
    ctx.stroke();
    ctx.setLineDash([]);
  };

  drawLine('#2563eb', [5, 4], r => r[1], 1.5);
  drawLine('#0d9488', [], r => r[2], 2.0);
  seriesList.forEach((s, idx) => drawLine(s.color, idx ? [8 - (idx % 3) * 2, 3] : [], (_, i) => s.data[i], 1.6));
}

function redrawPhaseChart() {
  const cv = el('chart-phase');
  const badge = el('phase-improvement');
  if (!cv) return;
  const W = cv.clientWidth, H = cv.clientHeight;
  if (!W || !H) return;
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
    cv.width = Math.round(W * dpr);
    cv.height = Math.round(H * dpr);
  }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);

  if (!result?.samples?.length || !validation || !validation.recommended || result.run !== val('sel-validation')) {
    badge.className = 'badge badge-muted';
    badge.textContent = '待验证';
    ctx.fillStyle = '#94a3b8';
    ctx.font = '13px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('执行独立验证后显示 Δq-Δq̇ 误差相图', W / 2, H / 2);
    ctx.textAlign = 'left';
    return;
  }

  const m = validation.recommended;
  const sc = validation.scores[m];
  const rows = result.samples;
  const pred = sc.predicted;
  const initPred = sc.initial_predicted;
  const errQ = [], errDq = [], initQ = [], initDq = [];
  for (let i = 0; i < rows.length; i++) {
    const dt = i > 0 ? Math.max(1e-3, rows[i][0] - rows[i - 1][0]) : 0.02;
    const eq = pred[i] - rows[i][2];
    errQ.push(eq);
    errDq.push(i > 0 ? ((pred[i] - rows[i][2]) - (pred[i - 1] - rows[i - 1][2])) / dt : 0);
    if (initPred) {
      initQ.push(initPred[i] - rows[i][2]);
      initDq.push(i > 0 ? ((initPred[i] - rows[i][2]) - (initPred[i - 1] - rows[i - 1][2])) / dt : 0);
    }
  }

  if (Number.isFinite(sc.initial_rmse) && sc.initial_rmse > 1e-6) {
    const drop = Math.round((1 - sc.rmse / sc.initial_rmse) * 100);
    badge.className = `badge ${sc.rmse <= GATE_DEG ? 'badge-ok' : 'badge-warn'}`;
    badge.textContent = `初值 ${degFmt(sc.initial_rmse)}° → ${m.toUpperCase()} ${degFmt(sc.rmse)}° (${drop >= 0 ? '↓' + drop : '↑' + (-drop)}%)`;
  } else {
    badge.className = `badge ${sc.rmse <= GATE_DEG ? 'badge-ok' : 'badge-warn'}`;
    badge.textContent = `${m.toUpperCase()} RMSE ${degFmt(sc.rmse)}°`;
  }

  const pad = { l: 54, r: 14, t: 28, b: 30 };
  const xAbs = Math.max(GATE_DEG * 1.1, ...errQ.map(Math.abs), ...initQ.map(Math.abs)) * 1.12;
  const yAbs = Math.max(8, ...errDq.map(Math.abs), ...initDq.map(Math.abs)) * 1.12;
  const sx = v => pad.l + ((v + xAbs) / (2 * xAbs)) * (W - pad.l - pad.r);
  const sy = v => H - pad.b - ((v + yAbs) / (2 * yAbs)) * (H - pad.t - pad.b);

  ctx.strokeStyle = '#eef1f5';
  ctx.lineWidth = 1;
  ctx.font = '10.5px sans-serif';
  ctx.fillStyle = '#64748b';
  for (let i = -2; i <= 2; i++) {
    const xv = (i / 2) * xAbs, yv = (i / 2) * yAbs;
    const xp = Math.round(sx(xv)) + 0.5, yp = Math.round(sy(yv)) + 0.5;
    ctx.beginPath(); ctx.moveTo(xp, pad.t); ctx.lineTo(xp, H - pad.b); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(pad.l, yp); ctx.lineTo(W - pad.r, yp); ctx.stroke();
    ctx.textAlign = 'center';
    ctx.fillText(`${xv.toFixed(1)}°`, xp, H - 12);
    ctx.textAlign = 'right';
    ctx.fillText(`${Math.round(yv)}`, pad.l - 6, yp + 3.5);
  }
  ctx.textAlign = 'right';
  ctx.fillStyle = '#94a3b8';
  ctx.fillText('Δq (°)', W - pad.r, H - 2);
  ctx.textAlign = 'left';
  ctx.fillText('Δq̇ (°/s)', 4, pad.t - 10);

  ctx.strokeStyle = '#cbd5e1';
  ctx.lineWidth = 1.2;
  const x0 = Math.round(sx(0)) + 0.5, y0 = Math.round(sy(0)) + 0.5;
  ctx.beginPath(); ctx.moveTo(x0, pad.t); ctx.lineTo(x0, H - pad.b); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(pad.l, y0); ctx.lineTo(W - pad.r, y0); ctx.stroke();

  ctx.save();
  ctx.strokeStyle = 'rgba(22, 163, 74, 0.45)';
  ctx.setLineDash([4, 4]);
  for (const g of [-GATE_DEG, GATE_DEG]) {
    const gx = Math.round(sx(g)) + 0.5;
    ctx.beginPath(); ctx.moveTo(gx, pad.t); ctx.lineTo(gx, H - pad.b); ctx.stroke();
  }
  ctx.restore();

  if (initQ.length) {
    ctx.fillStyle = 'rgba(217, 119, 6, 0.34)';
    for (let i = 0; i < initQ.length; i++) {
      ctx.beginPath(); ctx.arc(sx(initQ[i]), sy(initDq[i]), 2.2, 0, Math.PI * 2); ctx.fill();
    }
  }
  ctx.fillStyle = 'rgba(37, 99, 235, 0.72)';
  for (let i = 0; i < errQ.length; i++) {
    ctx.beginPath(); ctx.arc(sx(errQ[i]), sy(errDq[i]), 2.4, 0, Math.PI * 2); ctx.fill();
  }
}

function redrawVisibleCharts() {
  if (page === 3) {
    const rows = result?.samples || [];
    drawTimeSeries('chart-trace', rows, result?.settings?.duration || +val('in-duration'),
      result?.settings?.center_deg || 0, result?.settings?.amplitude || +val('in-amplitude'), [],
      '开始采集后实时显示；或在右侧历史表点击「波形」');
    if (rows.length) {
      const rms = Math.sqrt(rows.reduce((s, r) => s + (r[1] - r[2]) ** 2, 0) / rows.length);
      el('trace-meta').className = 'badge badge-info';
      el('trace-meta').textContent = `跟踪 RMSE ${degFmt(rms)}° · ${rows.length} 帧 · 惯量 ${Number(result.inertia).toFixed(5)} kg·m²`;
    } else {
      el('trace-meta').className = 'badge badge-muted';
      el('trace-meta').textContent = '等待采样';
    }
  } else if (page === 4) {
    const rows = (result && fit && result.run === val('sel-train')) ? result.samples : [];
    const series = fit
      ? Object.entries(fit.candidates).filter(([m]) => modelChecked[m]).map(([m, c]) => ({ color: CURVE_COLORS[m], data: c.fit.predicted }))
      : [];
    drawTimeSeries('chart-fit', rows, result?.settings?.duration || 6,
      result?.settings?.center_deg || 0, result?.settings?.amplitude || 5, series,
      '点击「拟合 M1–M6」后显示训练回放曲线');
    el('fit-chart-meta').className = rows.length ? 'badge badge-ok' : 'badge badge-muted';
    el('fit-chart-meta').textContent = rows.length ? `${rows.length} 帧 · 叠加 ${series.length} 条` : '待拟合';
  } else if (page === 5) {
    const rows = (result && validation && result.run === val('sel-validation')) ? result.samples : [];
    const series = validation
      ? Object.entries(validation.scores).filter(([m]) => modelChecked[m]).map(([m, sc]) => ({ color: CURVE_COLORS[m], data: sc.predicted }))
      : [];
    drawTimeSeries('chart-val', rows, result?.settings?.duration || 6,
      result?.settings?.center_deg || 0, result?.settings?.amplitude || 5, series,
      '执行独立验证后显示六模型验证回放');
    el('val-chart-meta').className = rows.length ? 'badge badge-ok' : 'badge badge-muted';
    el('val-chart-meta').textContent = rows.length ? `${rows.length} 帧 · 叠加 ${series.length} 条` : '待验证';
    redrawPhaseChart();
  }
}

function toggleModelCurve(m, checkedState) {
  modelChecked[m] = checkedState;
  redrawVisibleCharts();
}

/* ---------------- Actions ---------------- */
function runBusy(fn) {
  return async (...args) => {
    if (busy) return;
    busy = true;
    cancelled = false;
    setJobBar('running', '处理中', '正在执行请求，请稍候…');
    try {
      await fn(...args);
      if (el('job-bar-wrap').classList.contains('running')) {
        setJobBar('ok', '就绪', el('job-msg').textContent);
      }
    } catch (e) {
      const msg = e?.message || String(e);
      setJobBar('err', '失败', msg);
      log(msg, 'err');
      toast(msg, 'err');
    } finally {
      busy = false;
      render();
    }
  };
}

function invalidate(keepFit = false) {
  if (!keepFit) fit = null;
  validation = null;
  exported = false;
  el('cb-approve').checked = false;
  el('export-box').classList.add('hidden');
  renderFitTables();
  renderValidationUI();
}

function syncDuration(v, fromNumber = false) {
  const min = real ? 8 : 2;
  const num = Math.max(min, Math.min(30, Math.round(Number(v) || min)));
  el('in-duration').value = num;
  if (fromNumber) el('in-duration-range').value = num;
  else el('in-duration-range').value = num;
  checked = false;
  setBox('preflight-box', '参数已变化，请重新运行预检。', 'warn');
  render();
}

async function fetchHistory(prefer, role) {
  const data = await rpc('history');
  historyItems = data.items || [];
  recentMap = data.recent || {};
  savedProfiles = data.profiles || {};
  renderAxesTable();
  const j = selected();
  const list = historyItems.filter(r => r.source === source() && r.settings.id === j?.id && r.settings.load === val('sel-load'));
  for (const [id, rname] of [['sel-train', 'train'], ['sel-validation', 'validation']]) {
    const old = role === rname ? prefer : val(id);
    const node = el(id);
    node.replaceChildren(new Option('选择录包…', ''));
    for (const r of list) {
      const s = r.settings;
      node.add(new Option(
        [new Date(r.time * 1000).toLocaleString(), real ? '实机' : (s.model || '').toUpperCase(), WAVES[s.wave] || s.wave, `±${s.amplitude}°`, `${r.count} 帧`, r.run.slice(0, 8)].join(' · '),
        r.run
      ));
    }
    if (list.some(r => r.run === old)) node.value = old;
  }
  renderHistoryTable();
  renderExportPanel();
  render();
}

async function refreshAllImpl() {
  try {
    info = await rpc('info');
  } catch (e) {
    info = null;
    setConnBadge('err', '孪生桥离线');
    setBox('conn-detail', `未连通数字孪生桥：${esc(e.message)}<br/>请先在终端启动：<code>python3 digital_twin/launch.py</code>，再点击「重新检测连接」。`, 'warn');
    throw e;
  }

  const oldJoint = val('sel-joint');
  el('sel-joint').replaceChildren(...info.joints.map(j => new Option(`${j.id} · ${j.name}`, j.id)));
  if (oldJoint && info.joints.some(j => String(j.id) === String(oldJoint))) el('sel-joint').value = oldJoint;
  if (selected()) el('sel-load').value = loadFor(selected());

  const url = new URL(location.origin);
  url.port = info.viser_port;
  el('link-viser').href = url.href;

  const modeOk = info.mode === (real ? 'sync_mirror' : 'in_air');
  setConnBadge(modeOk ? 'ok' : 'warn', modeOk ? `孪生已连接 :${info.viser_port}` : `模式待切 (${info.mode})`);
  setBox('conn-detail',
    `<b>在线</b> · Viser 3D 端口 <b>${info.viser_port}</b> · 模式 <b>${esc(info.mode)}</b> · 目标采样率 <b>${info.rate} Hz</b>`,
    modeOk ? 'ok' : 'warn');

  if (info.spec) {
    setBox('spec-box',
      `标称堵转力矩 <b>${info.spec.stall_torque_nm} N·m</b> · 空载参考速度 <b>${info.spec.nominal_speed_rad_s} rad/s</b> · 估计延迟 <b>${info.delay_ms} ms</b>`,
      'info');
  }

  if (!el('sel-model').length) {
    info.models.forEach(m => el('sel-model').add(new Option(`${m.toUpperCase()} · ${MODEL_META[m]}`, m)));
    el('sel-model').value = 'm2';
    el('in-delay').value = info.delay_ms;
  }

  await fetchHistory();
  log(`已读取孪生桥状态 (${info.mode})`);
}
const refreshAll = runBusy(refreshAllImpl);

function preflightCheck() {
  const j = selected();
  const a = +val('in-amplitude');
  if (!j || !info) throw new Error('请先检测并连接数字孪生桥');
  if (info.mode !== (real ? 'sync_mirror' : 'in_air')) {
    throw new Error(real ? '请将数字孪生切换至「实机镜像映射」模式' : '请将数字孪生切换至「悬空固定」模式');
  }
  if (real && !info.writable) {
    throw new Error('本机数字孪生桥未开放舵机写入权限，请确认本地启动参数及标定文件无异常');
  }
  if (real && !j.online) {
    throw new Error(`目标舵机 ID ${j.id}（${j.name}）当前离线${j.error ? '（' + j.error + '）' : '，请检查串口与供电'}`);
  }
  if (real && (j.alarm || j.status_text)) {
    throw new Error(`目标舵机 ID ${j.id} 存在未解除保护：${j.status_text || j.alarm}（请在步骤 1 点击「解除保护」）`);
  }
  if (real && !j.calibrated) {
    throw new Error(`目标舵机 ID ${j.id}（${j.name}）尚未标定，请先在 3D 视图「关节标定」中保存一次（将写入 dspower_calibration.yaml）`);
  }
  const otherHeld = info.joints.filter(x => x.held && x.id !== j.id);
  if (real && otherHeld.length) {
    throw new Error(`其他舵机（ID ${otherHeld.map(x => x.id).join(', ')}）正在保持扭矩，请先在 3D 视图关闭`);
  }
  if (real && !(+val('in-current') > 0)) throw new Error('请先填写经确认的电流中止阈值 (mA)');
  if (val('sel-wave') === val('sel-other')) throw new Error('请选择不同的训练轨迹与验证轨迹');
  if (!Number.isFinite(a) || a <= 0 || j.center - a < j.limits[0] || j.center + a > j.limits[1]) {
    throw new Error(`轨迹超出软限位 [${j.limits[0].toFixed(1)}°, ${j.limits[1].toFixed(1)}°]`);
  }
  for (const id of ['in-amplitude', 'in-duration', 'in-frequency', 'in-delay']) {
    if (el(id) && !el(id).checkValidity()) throw new Error('请核对实验参数取值范围');
  }
  setBox('preflight-box',
    `<b>检查通过</b> · <code>${esc(j.name)}</code> 活动区间 <b>${(j.center - a).toFixed(2)}° ～ ${(j.center + a).toFixed(2)}°</b> · 轨迹 <b>${WAVES[val('sel-wave')]} / ${WAVES[val('sel-other')]}</b>`,
    'ok');
  checked = true;
}

const runPreflight = runBusy(async () => {
  await refreshAllImpl();
  preflightCheck();
  toast('预检通过，可前往步骤 3 采集数据', 'ok');
  log('预检通过');
});

const clearAlarm = runBusy(async sid => {
  const res = await rpc('clear_alarm', { id: sid });
  toast(res.message, 'ok');
  log(res.message, 'ok');
  await refreshAllImpl();
});

const toggleHeadLock = runBusy(async enable => {
  const payload = { enable };
  if (real && enable) {
    payload.safe = el('cb-head-lock-safe').checked;
    if (!payload.safe) {
      throw new Error('请先勾选头部锁定安全确认');
    }
    if (!window.confirm('确认已托稳头部且归零路径净空，使能锁定 head_pitch / head_roll 于 0°？')) return;
  }
  if (real && !enable) {
    if (!window.confirm('释放前请务必先用手托稳 2 kg 头部！确认失能 head_pitch / head_roll？')) return;
  }
  const res = await rpc('head_lock', payload);
  if (info) info.head_lock = res.head_lock;
  el('cb-head-lock-safe').checked = false;
  toast(res.message, 'ok');
  log(res.message, 'ok');
  await refreshAllImpl();
});

async function collectImpl(role, pair = false) {
  await refreshAllImpl();
  preflightCheck();
  if (cancelled) return false;
  const settings = {
    id: +val('sel-joint'),
    load: val('sel-load'),
    model: val('sel-model'),
    wave: val(role === 'train' ? 'sel-wave' : 'sel-other'),
    amplitude: +val('in-amplitude'),
    frequency: +val('in-frequency'),
    duration: +val('in-duration'),
    delay_ms: +val('in-delay'),
  };
  if (real) {
    settings.confirmed_load = settings.load;
    if (pair) {
      if (settings.duration > 15) throw new Error('实机连续采集每包最长 15 秒');
      if (!window.confirm(`ID ${settings.id} · ${el('sel-load').selectedOptions[0].text} · 连续驱动两段共 ${settings.duration * 2} 秒，结束释放舵机扭矩（头部 0° 锁保持不变）。确认启动？`)) return false;
      settings.validation_wave = val('sel-other');
      settings.confirm_pair = true;
    }
    Object.assign(settings, {
      safe: el('cb-safe').checked,
      scale_verified: el('cb-scale').checked,
      current_ma: +val('in-current'),
      auto_hold: true,
    });
    if (!settings.safe || !settings.scale_verified) {
      throw new Error('请先勾选角度比例核实与现场安全确认');
    }
    el('cb-safe').checked = el('cb-scale').checked = false;
  } else if (val('sel-profile')) {
    settings.use_profile = val('sel-profile');
  }

  invalidate();
  const first = await rpc(real ? 'drive' : 'start', settings);
  if (pair) first.settings.duration *= 2;
  log(`开始采集 · ${WAVES[settings.wave]}`);
  setJobBar('running', '采集中', `${selected()?.name || ''} · ${WAVES[settings.wave]}`, 0);
  do {
    await wait(160);
    result = await rpc(cancelled ? 'stop' : 'status', { heartbeat: first.run });
    if (result.head_lock && info) info.head_lock = result.head_lock;
    if (result.run !== first.run) throw new Error('实验会话已变化');
    if (pair) result.settings.duration = settings.duration * 2;
    const tNow = result.samples.at(-1)?.[0] || 0;
    const pct = Math.min(100, Math.round(100 * tNow / result.settings.duration));
    setJobBar('running', '采集中', `${selected()?.name || ''} · ${tNow.toFixed(1)} / ${result.settings.duration} s`, pct);
    redrawVisibleCharts();
  } while (result.state === 'running');

  if (result.state !== 'done') throw new Error(result.error || `采集中止 · ${result.state}`);
  await fetchHistory(first.run, role);
  if (pair) await fetchHistory(first.settings.validation_run, 'validation');
  log(`采集完成：已保存 ${result.samples.length} 帧 (${first.run.slice(0, 8)})`, 'ok');
  toast(`已保存 ${result.samples.length} 帧`, 'ok');
  return true;
}

const startCollect = role => runBusy(() => collectImpl(role, false))();

const runCollectAndSelect = runBusy(async () => {
  if (!await collectImpl('train', real) || cancelled) return;
  if (!real) {
    await wait(500);
    if (cancelled || !await collectImpl('validation', false) || cancelled) return;
  }
  gotoStep(4);
  await fitAllImpl();
  gotoStep(5);
  await validateAllImpl();
});

async function triggerStop() {
  cancelled = true;
  try {
    const r = await rpc('stop');
    if (r.head_lock && info) info.head_lock = r.head_lock;
    const msg = r.error || '已中止当前采集并释放舵机扭矩';
    setJobBar('err', '已中止', msg);
    log(msg, r.error ? 'err' : 'warn');
    toast(msg, 'warn');
  } catch (e) {
    log(e.message, 'err');
    toast(e.message, 'err');
  }
}

const argsObj = () => ({
  model: val('sel-export-model') || validation?.recommended,
  train: val('sel-train'),
  validation: val('sel-validation'),
  token: fit?.token,
});

async function fitAllImpl() {
  invalidate();
  setJobBar('running', '拟合中', '正在执行两阶段延迟搜索与 M1–M6 嵌套拟合…');
  log('正在拟合 M1–M6…');
  result = await rpc('load', argsObj());
  fit = await rpc('fit', argsObj());
  renderFitTables();
  setJobBar('ok', '拟合完成', '六组模型拟合完成，请前往步骤 5 执行独立验证');
  log('六组拟合完成', 'ok');
  toast('M1–M6 拟合完成', 'ok');
}
const fitAll = runBusy(fitAllImpl);

async function validateAllImpl() {
  invalidate(true);
  setJobBar('running', '验证中', '正在回放独立验证包并计算误差相图…');
  log('正在对独立验证包回放 M1–M6…');
  result = await rpc('load', { train: val('sel-validation') });
  validation = await rpc('validate', argsObj());
  renderFitTables();
  renderValidationUI();
  renderExportPanel();
  const m = validation.recommended;
  const msg = m ? `验证通过：推荐 ${m.toUpperCase()}（RMSE ${degFmt(validation.scores[m].rmse)}°）` : '暂无合格模型，请检查数据与轨迹';
  setJobBar(m ? 'ok' : 'err', m ? '验收 PASS' : '验收 FAIL', msg);
  log(msg, m ? 'ok' : 'warn');
  toast(msg, m ? 'ok' : 'warn');
  await fetchHistory();
}
const validateAll = runBusy(validateAllImpl);

const doExport = runBusy(async () => {
  const res = await rpc('export', { ...argsObj(), confirmed: el('cb-approve').checked });
  exported = true;
  el('cb-approve').checked = false;
  savedProfiles = res.profiles || savedProfiles;
  setBox('export-box', `已写入 <code>${esc(res.path)}</code> · 关节 <b>${esc(selected()?.name || '')}</b> · 模型 <b>${esc(res.entry.model.toUpperCase())}</b>`, 'ok');
  log(`已写入 ${res.path}`, 'ok');
  toast(`已写入 ${res.path}`, 'ok');
  renderExportPanel();
});

const previewHistory = runBusy(async runId => {
  result = await rpc('load', { train: runId });
  log(`已载入录包波形 · ${runId.slice(0, 8)}`);
  redrawVisibleCharts();
});

const deleteHistory = runBusy(async runId => {
  if (!window.confirm(`确认删除录包 ${runId.slice(0, 8)}？`)) return;
  await rpc('delete', { run: runId });
  if (result?.run === runId) result = null;
  if (val('sel-train') === runId) invalidate();
  if (val('sel-validation') === runId) invalidate(true);
  await fetchHistory();
  log(`已删除录包 ${runId.slice(0, 8)}`, 'warn');
  toast('已删除录包', 'info');
});

const onJointChanged = runBusy(async () => {
  el('cb-safe').checked = el('cb-scale').checked = false;
  const j = selected();
  if (j) el('sel-load').value = loadFor(j);
  checked = false;
  setBox('preflight-box', '目标关节已切换，请重新运行预检。', 'warn');
  invalidate();
  await fetchHistory();
});

const onLoadChanged = runBusy(async () => {
  loads[source() + val('sel-joint')] = val('sel-load');
  try { localStorage.setItem('bam.loads', JSON.stringify(loads)); } catch { /* ignore */ }
  el('cb-safe').checked = el('cb-scale').checked = false;
  checked = false;
  setBox('preflight-box', '装配状态已切换，请重新运行预检。', 'warn');
  invalidate();
  await fetchHistory();
});

function onTrainSelectChanged() {
  invalidate();
  render();
}

function onValSelectChanged() {
  invalidate(true);
  render();
}

const switchMode = runBusy(async hw => {
  real = hw;
  checked = false;
  invalidate();
  result = null;
  document.body.dataset.mode = real ? 'hardware' : 'twin_remote';
  el('btn-mode-twin').className = 'mode-btn' + (real ? '' : ' active');
  el('btn-mode-hw').className = 'mode-btn' + (real ? ' active-hw' : '');
  el('hw-mode-ribbon').classList.toggle('hidden', !real);
  document.querySelectorAll('.sim-only').forEach(e => e.classList.toggle('hidden', real));
  document.querySelectorAll('.hw-only').forEach(e => e.classList.toggle('hidden', !real));

  const opts = real ? ['step', 'stair'] : ['chirp', 'sine', 'step'];
  for (const id of ['sel-wave', 'sel-other']) {
    el(id).replaceChildren(...opts.map(w => new Option(WAVES[w], w)));
  }
  el('sel-other').selectedIndex = 1;
  el('in-duration-range').min = el('in-duration').min = real ? 8 : 2;
  el('in-duration-range').value = el('in-duration').value = real ? 10 : 6;
  el('in-amplitude').value = real ? 2 : 5;
  el('duration-hint').textContent = real ? '(实机 8–30 s，连采每包 ≤ 15 s)' : '(仿真 2–30 s)';
  el('btn-both').textContent = real ? '◈ 启动实机 · 连采并自动选型' : '◆ 一次采集并自动选型';
  el('btn-train').textContent = real ? '启动实机 · 训练包' : '采集训练集';
  el('btn-val').textContent = real ? '启动实机 · 验证包' : '采集验证集';
  el('cb-safe').checked = el('cb-scale').checked = false;
  gotoStep(1);
  await refreshAllImpl();
});

document.querySelector('section[data-panel="2"]').addEventListener('input', () => {
  if (el('in-duration') === document.activeElement || el('in-duration-range') === document.activeElement) return;
  checked = false;
  setBox('preflight-box', '参数已变化，请重新运行预检。', 'warn');
  render();
});

window.addEventListener('resize', () => requestAnimationFrame(redrawVisibleCharts));

if (uiPrefs.guideHidden) document.body.classList.add('guide-hidden');
switchMode(false);
