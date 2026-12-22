'use strict';

/* =====================================================================
 * Pikachu V038 · Real2Sim PACE Workbench — frontend controller
 *  - Stepper (one step visible at a time) with auto-derived step status
 *  - Adaptive polling + change-detected rendering (no flicker / no lost
 *    selections while the backend state refreshes)
 *  - Smart defaults: train/val dataset pairing, fit → validation chaining
 *  - Toasts instead of blocking alerts; buttons locked while a job runs
 * ===================================================================== */

const STAGE_DESC = {
  L2_single: { short: '单关节', desc: '挑 1 颗关节试跑' },
  L3_limb: { short: '单肢体 / 头部', desc: '推荐 · 最快最稳' },
  L4_half: { short: '半身', desc: '双腿 / 双臂 / 上半身' },
};
const FIT_PRESETS = {
  quick: { pop: 16, iters: 25 },
  standard: { pop: 16, iters: 50 },
  fine: { pop: 24, iters: 100 },
};
const GATE_DEG = 2.0;
const TOTAL_DM_JOINTS = 20;

let gState = null;
let gStep = 1;
let gStage = 'L3_limb';
let gDsFilter = 'group';
let gInit = false;
let gLastJob = null;          // { id, running }
let gPipeline = null;         // { queue: [roundKind...] }
let gTraceData = null;        // { joint_names, time, des_deg, meas_deg, name }
let gValData = null;          // { joint_names, time, meas_deg, pred_deg, kind }
let gConvHist = [];
let gExportSel = new Set();
let gExportTouched = false;
let gExportViewTab = 'preview';
let gFitViewPath = '';
let gValidating = false;
const gSig = {};

const UI_KEY = 'pace.ui.v2';
const ui = loadUi();

/* ---------------- utils ---------------- */
function $(id) { return document.getElementById(id); }
function esc(s) {
  return String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}
function loadUi() {
  try { return JSON.parse(localStorage.getItem(UI_KEY) || '{}'); } catch { return {}; }
}
function saveUi(patch) {
  Object.assign(ui, patch);
  try { localStorage.setItem(UI_KEY, JSON.stringify(ui)); } catch { /* ignore */ }
}
function changed(key, value) {
  const s = JSON.stringify(value);
  if (gSig[key] === s) return false;
  gSig[key] = s;
  return true;
}
function tsFromName(name) {
  const m = /^(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})/.exec(name || '');
  return m ? `${m[2]}-${m[3]} ${m[4]}:${m[5]}:${m[6]}` : (name || '');
}
function srcLabel(src) {
  if (src === 'hardware') return '实机';
  if (src === 'mujoco_twin_remote') return '孪生';
  if (src === 'mock') return 'Mock';
  return src || '?';
}
function srcBadge(src) {
  return src === 'hardware' ? `<span class="badge badge-warn">实机</span>` : `<span class="badge badge-info">${esc(srcLabel(src))}</span>`;
}
function isHw() { return gState?.mode === 'hardware'; }
function srcMatchesMode(src) { return isHw() ? src === 'hardware' : src !== 'hardware'; }
function shortJoint(n) {
  // MJCF and hardware names can differ beyond the "_joint" suffix (ankles).
  return gState?.calibration?.rows?.find(row => row.mjcf_name === n)?.name ?? n;
}
function rad2deg(r) { return r * 180 / Math.PI; }

function setBox(id, html, tone = '') {
  const el = $(id);
  if (!el) return;
  el.innerHTML = html;
  el.className = 'status-box' + (tone ? ` status-${tone}` : '');
}

function toast(msg, tone = 'info', ms = 4200) {
  const box = $('toasts');
  const el = document.createElement('div');
  el.className = `toast ${tone}`;
  el.textContent = msg;
  box.appendChild(el);
  setTimeout(() => { el.classList.add('out'); setTimeout(() => el.remove(), 300); }, tone === 'err' ? Math.max(ms, 7000) : ms);
}

async function api(path, method = 'GET', body = null) {
  const opts = { method, headers: {} };
  if (body !== null) {
    opts.headers['Content-Type'] = 'application/json';
    opts.body = JSON.stringify(body);
  }
  const resp = await fetch(path, opts);
  const data = await resp.json().catch(() => ({}));
  if (!resp.ok || data.ok === false) throw new Error(data.error || `HTTP ${resp.status}`);
  return data;
}

async function withLoading(btn, fn) {
  if (btn) btn.classList.add('loading');
  try { return await fn(); } finally { if (btn) btn.classList.remove('loading'); }
}

/* ---------------- polling ---------------- */
async function refreshState() {
  try {
    const st = await api('/api/state');
    gState = st;
    renderAll(st);
  } catch (err) {
    const b = $('conn-badge');
    b.className = 'badge badge-err';
    $('conn-badge-text').textContent = 'PACE 服务离线';
  }
}

async function pollLoop() {
  if (!document.hidden) await refreshState();
  const running = !!gState?.job?.running;
  setTimeout(pollLoop, document.hidden ? 4000 : (running ? 700 : 2000));
}

/* =====================================================================
 * RENDER
 * ===================================================================== */
function renderAll(st) {
  const firstRender = !gInit;
  if (!gInit) initControls(st);

  renderMode(st);
  renderJobBar(st.job || {});
  handleJobTransitions(st.job || {}, firstRender);
  renderLiveCharts(st.job || {});

  if (changed('cal', st.calibration)) renderCalibrationTable(st.calibration, true);
  if (changed('sim', st.sim_params)) renderSimCurrent(st.sim_params);
  if (changed('safety', st.operator_safety)) updateSafetyStatus(st.operator_safety);
  if (changed('datasets', [st.datasets, st.mode])) { renderDatasetSelects(st.datasets || []); }
  if (changed('dsTable', [st.datasets, gDsFilter, planLabel(), st.mode])) renderDatasetsTable(st.datasets || []);
  if (changed('fits', [st.fit_runs, st.mode, st.identified_pace])) { renderFitSelects(st.fit_runs || []); renderFitRunsTable(st.fit_runs || [], true); }
  if (changed('logs', st.logs)) renderLogs(st.logs || []);
  if (changed('preflight', [st.preflight, st.mode, useTwinL3(), planSig()])) renderPreflight(st.preflight);

  renderHwReqs(st);
  renderCollectPanel(st);
  renderStepper(st);
  renderContext(st);
  refreshButtons();
}

function initControls(st) {
  gInit = true;
  $('input-twin-target').value = st.twin_target || '8082';
  populateSimParams(st.sim_params);
  populateSafetyChecklist(st.operator_safety);

  // Stage cards
  const stages = st.stages || [];
  gStage = stages.some(s => s.key === ui.stage) ? ui.stage : 'L3_limb';
  $('stage-cards').innerHTML = stages.map(s => {
    const d = STAGE_DESC[s.key] || { short: s.key, desc: '' };
    return `<button class="stage-card" data-stage="${esc(s.key)}" onclick="selectStage('${esc(s.key)}')">
      <span class="sc-key">${esc(s.key.split('_')[0])}</span><b>${esc(d.short)}</b><small>${esc(d.desc)} · ≤${s.max_active_joints} 关节</small></button>`;
  }).join('');
  selectStage(gStage, { keepParams: false, restoreTarget: ui.target, restoreDuration: ui.duration });

  gDsFilter = ui.dsFilter === 'all' ? 'all' : 'group';
  document.querySelectorAll('#ds-filter button').forEach(b => b.classList.toggle('active', b.dataset.f === gDsFilter));

  applyFitPreset(ui.fitPreset || 'quick', false);

  if (ui.guideHidden) document.body.classList.add('guide-hidden');
  gotoStep(Number(ui.step) || 1, false);

  // Restore persisted validation view
  if (st.last_validation) renderValidationResult(st.last_validation, false);
}

/* ---------------- mode / connection ---------------- */
function renderMode(st) {
  const hw = st.mode === 'hardware';
  if (hw) $('cb-twin-l3').checked = false;
  document.body.dataset.mode = st.mode;
  $('btn-mode-twin').className = 'mode-btn' + (hw ? '' : ' active');
  $('btn-mode-hw').className = 'mode-btn' + (hw ? ' active-hw' : '');
  $('hw-mode-ribbon').classList.toggle('hidden', !hw);

  const badge = $('conn-badge');
  const txt = $('conn-badge-text');
  const ts = st.twin_status || {};
  if (ts.connected) $('link-viser').href = `http://127.0.0.1:${ts.viser_port || 8082}`;

  if (!hw) {
    if (ts.connected) {
      badge.className = 'badge badge-ok';
      txt.textContent = `孪生已连接 :${ts.viser_port || 8082}`;
      setBox('conn-detail', `<b>在线</b> · Viser 3D 端口 <b>${esc(ts.viser_port)}</b> · PACE 电机桥 <b>${esc(ts.bridge_host)}:${esc(ts.bridge_port)}</b> · 仿真步数 ${esc(ts.step_count || 0)}`, 'ok');
    } else {
      badge.className = 'badge badge-warn';
      txt.textContent = '孪生未连通';
      setBox('conn-detail', `${esc(ts.error || '未检测到数字孪生')}<br/>请先在终端启动：<code>python3 digital_twin/launch.py</code>，再点「重新检测连接」。`, 'warn');
    }
  } else {
    const hs = st.hw_status || {};
    if (hs.connected) {
      badge.className = 'badge badge-ok';
      txt.textContent = ts.connected ? '实机就绪 · 孪生镜像' : '实机就绪 · 直连';
      setBox('conn-detail', esc(hs.message || '双路 USB2CANFD_D 已就绪。'), 'ok');
    } else if (hs.message || hs.error) {
      badge.className = 'badge badge-err';
      txt.textContent = '实机硬件待检查';
      setBox('conn-detail', esc(hs.message || hs.error), 'err');
    } else {
      badge.className = 'badge badge-warn';
      txt.textContent = '实机 · 未检测';
      setBox('conn-detail', '已切换至实机模式：请点「重新检测连接」只读枚举双路 USB2CANFD_D（不会使能电机）。', 'warn');
    }
  }
}

function renderHwReqs(st) {
  if (st.mode !== 'hardware') return;
  const hs = st.hw_status || {};
  const cal = st.calibration || {};
  const ts = st.twin_status || {};
  const items = [
    [hs.connected ? 'ok' : 'bad', `双路 USB2CANFD_D 已识别${hs.device_count != null ? `（${hs.device_count} 台）` : ''}`],
    [cal.mismatches === 0 ? 'ok' : 'bad', `孪生映射一致（不一致 ${cal.mismatches ?? '?'} 颗）`],
    [cal.unverified_zero_count === 0 ? 'ok' : 'bad', `方向 / 零点现场已验（待验 ${cal.unverified_zero_count ?? '?'} 颗）`],
    [ts.connected ? 'ok' : 'opt', ts.connected ? '孪生同步镜像在线（实机动作将 3D 实时显示）' : '孪生未在线（可选：启动后可 3D 同步镜像）'],
  ];
  const html = items.map(([c, t]) => `<li class="${c}"><span class="ri">${c === 'ok' ? '✓' : c === 'bad' ? '✕' : '!'}</span><span>${esc(t)}</span></li>`).join('');
  if (changed('hwreq', html)) $('hw-req-list').innerHTML = html;
}

/* ---------------- job bar & transitions ---------------- */
function renderJobBar(job) {
  const wrap = $('job-bar-wrap');
  const pct = Math.round((job.progress || 0) * 100);
  let cls = 'idle';
  if (job.running) cls = 'running';
  else if (job.id && job.ok === false) cls = 'err';
  else if (job.id && job.phase === 'done') cls = 'ok';
  wrap.className = `jobbar ${cls}`;
  $('job-title').textContent = job.running ? job.title : (job.id ? `${job.ok === false ? '失败' : '完成'} · ${job.title}` : '就绪');
  $('job-msg').textContent = job.message || '';
  $('job-pct').textContent = job.running ? `${pct}%` : '';
  $('job-progress').style.width = `${pct}%`;
  $('btn-job-stop').classList.toggle('hidden', !job.running);
  const jobStep = job.kind === 'collect' ? 3 : job.kind === 'fit' ? 4 : 0;
  $('btn-job-goto').classList.toggle('hidden', !jobStep || jobStep === gStep);

  // Mirror full untruncated collection status/error directly inside Step 3
  const cbox = $('collect-live-status');
  if (cbox) {
    if (job.kind === 'collect' && job.id) {
      const tone = job.running ? 'info' : (job.ok === false ? 'err' : 'ok');
      const prefix = job.running ? `进行中 (${pct}%)：` : (job.ok === false ? '采集未启动 / 失败：' : '采集完成：');
      cbox.className = `status-box status-${tone} mt-10`;
      cbox.textContent = prefix + (job.message || '');
    } else {
      cbox.className = 'status-box hidden mt-10';
    }
  }
}

function gotoJobStep() {
  const k = gState?.job?.kind;
  if (k === 'collect') gotoStep(3);
  else if (k === 'fit') gotoStep(4);
}

function handleJobTransitions(job, firstRender) {
  const prev = gLastJob;
  gLastJob = { id: job.id || 0, running: !!job.running };
  if (firstRender || !prev) return;
  const finished = (prev.running && !job.running && prev.id === job.id) || (prev.id !== job.id && !job.running && job.id);
  if (!finished) return;

  if (job.kind === 'collect') {
    $('cb-hw-enable-confirm').checked = false;
    if (job.ok) {
      const runDir = job.result?.run_dir;
      toast(`${job.round_kind === 'cross_gain_val' ? '验证集' : '训练集'}采集完成（QC PASS）`, 'ok');
      if (runDir) {
        if (job.round_kind === 'cross_gain_val') ui._pendingVal = runDir; else ui._pendingTrain = runDir;
        gSig.datasets = null; // force selects re-render with pending choice
      }
      if (gPipeline && gPipeline.queue.length && !isHw()) {
        const next = gPipeline.queue.shift();
        setTimeout(() => startCollection(next, { fromPipeline: true }), 700);
      } else if (gPipeline) {
        gPipeline = null;
        toast('训练集 + 验证集已采齐，可进入步骤 4 拟合', 'ok');
      }
    } else {
      gPipeline = null;
      toast(job.message || '采集失败', 'err');
    }
  } else if (job.kind === 'fit') {
    if (job.ok && job.result?.run_dir) {
      const runDir = job.result.run_dir;
      toast('PACE 拟合完成', 'ok');
      ui._pendingRun = runDir;
      gSig.fits = null;
      gFitViewPath = runDir;
      setTimeout(async () => {
        await refreshState();
        previewFitPath(runDir, false);
        if ($('cb-auto-validate').checked) {
          const run = (gState?.fit_runs || []).find(r => r.path === runDir);
          $('sel-val-run').value = runDir;
          if (run && autoPickValDataset()) {
            checkValPairing();
            toast(`自动执行独立验证，共 ${selectedValPaths().length} 组`, 'info');
            gotoStep(5);
            runValidation($('btn-validate'));
          } else {
            toast('未找到同组不同增益的录包，请回到步骤 3 采集验证集后再做步骤 5', 'warn', 6000);
          }
        }
      }, 300);
    } else {
      toast(job.message || '拟合失败', 'err');
    }
  }
}

function renderLiveCharts(job) {
  if (job.kind === 'collect' && Array.isArray(job.live_trace) && job.live_trace.length > 1 && (job.running || !gTraceData || gTraceData.live)) {
    const first = job.live_trace[0];
    gTraceData = {
      live: true,
      name: job.title,
      joint_names: first.joints || [],
      time: job.live_trace.map(p => p.t),
      des_deg: job.live_trace.map(p => p.q_des),
      meas_deg: job.live_trace.map(p => p.q_meas),
    };
    syncJointDropdown('sel-trace-joint', gTraceData.joint_names);
    redrawTraceChart();
  }
  if (job.kind === 'fit' && job.running && Array.isArray(job.fit_history_deg) && job.fit_history_deg.length) {
    gConvHist = job.fit_history_deg;
    redrawConvChart();
    if (job.fit_best_params && changed('liveParams', job.fit_best_params)) {
      const ds = (gState?.datasets || []).find(d => d.path === job.dataset_dir);
      renderParamsTable((ds?.joint_names || []).map(shortJoint), job.fit_best_params, 0.005, '拟合进行中 · 当前最优参数');
    }
  }
}

/* ---------------- stepper ---------------- */
function gotoStep(n, persist = true) {
  gStep = Math.min(6, Math.max(1, n));
  document.querySelectorAll('.panel').forEach(p => p.classList.toggle('active', Number(p.dataset.panel) === gStep));
  document.querySelectorAll('#stepper-list li').forEach(li => li.classList.toggle('current', Number(li.dataset.step) === gStep));
  renderGuide();
  if (persist) {
    saveUi({ step: gStep });
    window.scrollTo({ top: 0, behavior: 'smooth' });
  }
  requestAnimationFrame(() => { redrawTraceChart(); redrawConvChart(); redrawValChart(); });
  if (gState) renderJobBar(gState.job || {});
}

function computeStepStatus(st) {
  const s = {};
  const hw = st.mode === 'hardware';
  const ts = st.twin_status || {};
  const cal = st.calibration || {};
  const job = st.job || {};

  // 1
  if (!hw) s[1] = ts.connected ? ['done', `孪生 :${ts.viser_port || 8082} 已连接`] : ['warn', '孪生未连通'];
  else {
    const hs = st.hw_status || {};
    if (!hs.connected) s[1] = ['warn', hs.message || hs.error ? '设备检测未通过' : '尚未检测设备'];
    else if (cal.mismatches || cal.unverified_zero_count) s[1] = ['warn', `${cal.unverified_zero_count} 颗零点待验`];
    else s[1] = ['done', '设备 ✓ 标定 ✓'];
  }
  // 2
  const pfFresh = isPreflightFresh(st.preflight);
  const safetyOk = !!st.operator_safety?.valid;
  if (!planLabel()) s[2] = ['todo', '未选对象'];
  else if (hw && !safetyOk) s[2] = ['warn', '安全记录未签发'];
  else s[2] = ['done', pfFresh ? `手动预检 ${Number(st.preflight.min_clearance_mm).toFixed(1)} mm` : '方案已选 · STL 可选'];
  // 3
  const history = (st.datasets || []).filter(d => d.passed && !d.aborted && d.schema_version === 2 &&
    srcMatchesMode(d.source_backend) && d.base_group === planLabel());
  if (job.running && job.kind === 'collect') s[3] = ['running', `采集中 ${Math.round((job.progress || 0) * 100)}%`];
  else if (history.length) s[3] = ['todo', `历史录包 ${history.length} 份`];
  else s[3] = ['todo', `${planLabel()} 未采集`];
  // 4
  const fitDs = $('sel-fit-dataset')?.value;
  const runsForDs = (st.fit_runs || []).filter(r => r.dataset_path === fitDs || (fitDs && fitDs.endsWith('/' + r.dataset_name)));
  if (job.running && job.kind === 'fit') s[4] = ['running', `拟合中 ${Math.round((job.progress || 0) * 100)}%`];
  else if (runsForDs.length) s[4] = ['done', `RMSE ${runsForDs[0].best_rms_deg}°`];
  else s[4] = ['todo', fitDs ? '所选训练集尚未拟合' : '无可用训练集'];
  // 5
  const runSel = (st.fit_runs || []).find(r => r.path === $('sel-val-run')?.value);
  if (runSel?.eval_passed) s[5] = ['done', '验收 PASS'];
  else if (runSel?.validation) s[5] = ['warn', '验收未通过'];
  else s[5] = ['todo', runSel ? '待验证' : '无拟合结果'];
  // 6
  const exp = st.last_export;
  s[6] = exp ? ['done', `已导出 ${exp.exported_joint_count} 关节`] : ['todo', `已选 ${gExportSel.size} 个结果`];
  return s;
}

function renderStepper(st) {
  const s = computeStepStatus(st);
  for (let i = 1; i <= 6; i++) {
    const li = document.querySelector(`#stepper-list li[data-step="${i}"]`);
    const [state, note] = s[i];
    li.classList.remove('done', 'warn', 'todo', 'running');
    li.classList.add(state);
    $(`st-note-${i}`).textContent = note;
  }
}

function renderContext(st) {
  $('ctx-mode').textContent = st.mode === 'hardware' ? '◈ 实机硬件' : '◆ 数字孪生';
  const stg = (st.stages || []).find(x => x.key === gStage);
  $('ctx-target').textContent = `${planLabel() || '—'}${stg ? ` · ${gStage.split('_')[0]}` : ''}`;
  const dsName = p => {
    const d = (st.datasets || []).find(x => x.path === p);
    return d ? `${d.group || '?'} · ${tsFromName(d.name)}` : '—';
  };
  $('ctx-train').textContent = dsName($('sel-fit-dataset').value);
  $('ctx-val').textContent = selectedValPaths().map(dsName).join(' + ') || '—';
  const run = (st.fit_runs || []).find(r => r.path === $('sel-val-run').value);
  $('ctx-fit').textContent = run ? `${run.group || '?'} · ${run.best_rms_deg}°${run.eval_passed ? ' ✓' : ''}` : '—';
}

/* =====================================================================
 * STEP 1 · connection, sim truth, calibration
 * ===================================================================== */
async function switchMode(mode) {
  if (gState?.mode === mode) return;
  if (mode === 'hardware' && !confirm('切换到「实机硬件」模式？\n\n切换本身只做只读设备枚举，不会使能电机；后续采集将真实驱动电机。')) return;
  try {
    const target = $('input-twin-target').value || '8082';
    await api('/api/mode', 'POST', { mode, twin_target: target });
    gPipeline = null;
    toast(mode === 'hardware' ? '已切换到实机硬件模式' : '已切换到数字孪生模式', mode === 'hardware' ? 'warn' : 'ok');
    gSig.datasets = gSig.fits = null;
    applyFitPreset(mode === 'hardware' ? 'fine' : 'quick', false);
    await refreshState();
    gotoStep(1);
  } catch (err) { toast(err.message, 'err'); }
}

async function applyTwinTarget(btn) {
  await withLoading(btn, async () => {
    try {
      const target = $('input-twin-target').value || '8082';
      await api('/api/mode', 'POST', { mode: gState?.mode || 'twin_remote', twin_target: target });
      await refreshState();
    } catch (err) { toast(err.message, 'err'); }
  });
}

async function checkConnection(btn) {
  await withLoading(btn, async () => {
    try {
      const r = await api('/api/connect', 'POST', {});
      toast(r.connected ? '连接正常' : (r.error || r.message || '未连通'), r.connected ? 'ok' : 'warn');
      await refreshState();
    } catch (err) { toast(err.message, 'err'); }
  });
}

function populateSimParams(p) {
  if (!p) return;
  $('sim-arm').value = p.armature_scale ?? 1.35;
  $('sim-damp').value = p.damping ?? 0.28;
  $('sim-fric').value = p.friction ?? 0.16;
  $('sim-bias').value = p.bias ?? 0.012;
  $('sim-delay').value = p.delay_steps ?? 2;
}

function renderSimCurrent(p) {
  if (!p) return;
  const presets = gState?.sim_presets || {};
  let activeKey = '';
  for (const [k, v] of Object.entries(presets)) {
    if (['armature_scale', 'damping', 'friction', 'bias', 'delay_steps'].every(f => Math.abs(Number(v[f]) - Number(p[f])) < 1e-9)) activeKey = k;
  }
  document.querySelectorAll('#preset-cards .preset-card').forEach(c => c.classList.toggle('active', c.dataset.preset === activeKey));
  $('sim-current').innerHTML = `当前真值：<b>惯量×${Number(p.armature_scale).toFixed(2)}</b><b>阻尼 ${Number(p.damping).toFixed(3)}</b><b>摩擦 ${Number(p.friction).toFixed(3)} Nm</b><b>零偏 ${rad2deg(Number(p.bias)).toFixed(2)}°</b><b>延迟 ${p.delay_steps} 帧 (${p.delay_steps * 5} ms)</b>`;
}

async function applySimPreset(preset) {
  try {
    const res = await api('/api/sim_params', 'POST', { preset });
    populateSimParams(res.sim_params);
    toast(`已注入仿真真值：${res.sim_params.label || preset}${res.pushed_live ? '（已实时推送）' : ''}`, 'ok');
    await refreshState();
  } catch (err) { toast(err.message, 'err'); }
}

async function pushCustomSimParams() {
  try {
    const res = await api('/api/sim_params', 'POST', {
      armature_scale: Number($('sim-arm').value),
      damping: Number($('sim-damp').value),
      friction: Number($('sim-fric').value),
      bias: Number($('sim-bias').value),
      delay_steps: Number($('sim-delay').value),
    });
    populateSimParams(res.sim_params);
    toast('已应用自定义仿真真值', 'ok');
    await refreshState();
  } catch (err) { toast(err.message, 'err'); }
}

function renderCalibrationTable(cal, force = false) {
  if (!cal) return;
  const issues = (cal.rows || []).filter(r => !r.mapping_aligned || !r.verified_zero || !r.verified_direction).length;
  setBox(
    'cal-summary',
    `全机达妙电机 <b>${cal.total_dm_joints ?? cal.total_limb_joints}</b> 颗（四肢 18 + 头部 2）· 映射不一致 <b>${cal.mismatches}</b> 颗 · 零点/方向待现场确认 <b>${cal.unverified_zero_count}</b> 颗` +
      (isHw() ? '（实机模式要求全部已验）' : '（孪生模式可直接运行）'),
    cal.mismatches ? 'err' : (cal.unverified_zero_count && isHw() ? 'warn' : 'ok')
  );
  const onlyIssues = $('cb-cal-only-issues').checked;
  const rows = (cal.rows || []).filter(r => !onlyIssues || !r.mapping_aligned || !r.verified_zero || !r.verified_direction);
  const tb = document.querySelector('#cal-table tbody');
  tb.innerHTML = rows.map(r => {
    const issue = !r.mapping_aligned || !r.verified_zero || !r.verified_direction;
    const simHead = !isHw() && ["head_pitch", "head_roll"].includes(r.name);
    const verified = r.verified_zero && r.verified_direction;
    return `<tr class="${issue ? 'row-issue' : ''}">
      <td><strong>${esc(r.name)}</strong></td>
      <td class="mono">${esc(r.id)}</td>
      <td>${esc(r.actuator)}</td>
      <td>${r.direction > 0 ? '+1' : '−1'}</td>
      <td>${Number(r.motor_zero_deg).toFixed(1)}°</td>
      <td>${Number(simHead ? r.sim_kp : r.real_kp).toFixed(1)} / ${Number(simHead ? r.sim_kd : r.real_kd).toFixed(2)}${simHead ? " (仿真)" : ""}</td>
      <td>${Number(r.effective_amp_deg).toFixed(1)}° / ${Number(r.twin_l3_amp_deg).toFixed(1)}°</td>
      <td><span class="badge ${verified ? 'badge-ok' : 'badge-warn'}">${verified ? '已验' : '待验'}</span></td>
      <td><span class="badge ${r.mapping_aligned ? 'badge-ok' : 'badge-err'}">${r.mapping_aligned ? '一致' : '需同步'}</span></td>
    </tr>`;
  }).join('') || `<tr><td colspan="9" class="empty">${onlyIssues ? '没有待处理的关节' : '无数据'}</td></tr>`;
  void issues;
}

async function syncCalibration(markZero) {
  try {
    if (markZero && !confirm('仅在您已在实机上逐颗完成机械零点核对后，才能标记「零点已验」。\n\n确认继续？')) return;
    await api('/api/calibration/sync', 'POST', { mark_zero_verified: markZero });
    toast(markZero ? '已同步并标记零点已验' : '已从孪生映射同步方向 / 零点', 'ok');
    await refreshState();
  } catch (err) { toast(err.message, 'err'); }
}

/* =====================================================================
 * STEP 2 · plan, preflight, safety record
 * ===================================================================== */
function stageCfg() { return (gState?.stages || []).find(s => s.key === gStage); }

function selectStage(key, opts = {}) {
  gStage = key;
  $('wrap-twin-l3').classList.toggle('hidden', key !== 'L3_limb');
  if (key !== 'L3_limb') $('cb-twin-l3').checked = false;
  document.querySelectorAll('#stage-cards .stage-card').forEach(c => c.classList.toggle('active', c.dataset.stage === key));
  const stg = stageCfg();
  if (stg) {
    $('in-amp-scale').value = stg.amp_scale;
    $('in-kp-scale').value = stg.kp_scale;
    $('in-max-freq').value = stg.max_freq_hz;
    $('in-max-freq').max = stg.max_freq_hz;
    $('in-amp-scale').max = stg.amp_scale;
    $('in-kp-scale').max = stg.kp_scale;
    $('val-gain-field').classList.toggle('hidden', key === 'L2_single');
    const minD = stg.min_duration_s, maxD = stg.max_duration_s;
    $('in-duration').min = $('in-duration-range').min = minD;
    $('in-duration').max = maxD;
    $('in-duration-range').max = maxD;
    const dur = Number(opts.restoreDuration) >= minD && Number(opts.restoreDuration) <= maxD ? Number(opts.restoreDuration) : stg.default_duration_s;
    syncDuration(dur, false, false);
    $('duration-hint').textContent = key === 'L2_single' ? `(试跑 4~6 s · 上限 ${maxD} s)` : `(正式 20~${maxD} s)`;
  }
  // Targets
  const sel = $('sel-target');
  const opts2 = [];
  if (key === 'L2_single') {
    for (const row of (gState?.calibration?.rows || [])) opts2.push([`joint:${row.name}`, `${row.name}  (${row.id} · ${row.actuator})`]);
  } else {
    const maxJ = stg ? stg.max_active_joints : 10;
    for (const g of gState?.groups || []) if (g.joints.length <= maxJ) opts2.push([`group:${g.key}`, g.label]);
  }
  sel.innerHTML = opts2.map(([v, l]) => `<option value="${esc(v)}">${esc(l)}</option>`).join('');
  if (opts.restoreTarget && opts2.some(o => o[0] === opts.restoreTarget)) sel.value = opts.restoreTarget;
  setTargetFrequency();
  onPlanChanged();
}

function setTargetFrequency() {
  const stageMax = stageCfg().max_freq_hz;
  const names = planJoints();
  const limits = (gState.calibration?.rows || []).filter(r => names.includes(r.name)).map(r => r.max_freq_hz);
  const cap = limits.length ? Math.min(stageMax, Math.max(...limits)) : stageMax;
  $('in-max-freq').value = $('in-max-freq').max = cap;
}

function syncDuration(v, fromNumber = false, notify = true) {
  const n = Number(v);
  if (!Number.isFinite(n)) return;
  if (fromNumber) $('in-duration-range').value = n;
  else { $('in-duration-range').value = n; $('in-duration').value = n.toFixed(1); }
  if (notify) onPlanChanged();
}

function planTarget() { return $('sel-target').value || ''; }
function planLabel() {
  const t = planTarget();
  return t.startsWith('group:') ? t.slice(6) : t.startsWith('joint:') ? t.slice(6) : '';
}
function planJoints() {
  const t = planTarget();
  if (t.startsWith('joint:')) return [t.slice(6)];
  const g = (gState?.groups || []).find(x => x.key === t.slice(6));
  return g ? g.joints.slice() : [];
}
function useTwinL3() {
  return !isHw() && gStage === 'L3_limb' && $('cb-twin-l3').checked;
}
function planSig() {
  const stg = stageCfg();
  if (!stg) return '';
  const dur = Math.min(Number($('in-duration').value), stg.max_duration_s).toFixed(1);
  const amp = Math.min(Number($('in-amp-scale').value), stg.amp_scale).toFixed(2);
  const fr = Math.min(Number($('in-max-freq').value), stg.max_freq_hz).toFixed(2);
  return [gStage, planJoints().slice().sort().join(','), dur, amp, fr].join('|');
}
function isPreflightFresh(pf) {
  if (!pf) return false;
  const sig = [pf.stage, (pf.joints || []).slice().sort().join(','), Number(pf.chirp_duration_s).toFixed(1), Number(pf.amp_scale).toFixed(2), Number(pf.max_freq).toFixed(2)].join('|');
  return pf.mode === gState?.mode && pf.twin_l3 === useTwinL3() && sig === planSig();
}

function onPlanChanged() {
  const joints = planJoints();
  $('target-joints').innerHTML = joints.map(j => `<span class="chip">${esc(j)}</span>`).join('');
  saveUi({ stage: gStage, target: planTarget(), duration: Number($('in-duration').value) });
  if (gState) {
    renderPreflight(gState.preflight);
    renderCollectPanel(gState);
    renderStepper(gState);
    renderContext(gState);
    if (changed('dsTable', [gState.datasets, gDsFilter, planLabel(), gState.mode])) renderDatasetsTable(gState.datasets || []);
  }
}

function readCollectPayload(roundKind = 'train') {
  const payload = {
    stage: gStage,
    twin_l3: useTwinL3(),
    round_kind: roundKind,
    duration_s: Number($('in-duration').value),
    amp_scale: Number($('in-amp-scale').value),
    kp_scale: Number($('in-kp-scale').value),
    validation_kp_scale: Number($('val-gain').value),
    max_freq: Number($('in-max-freq').value),
    real_time: $('cb-realtime').checked,
    confirm_enable: $('cb-hw-enable-confirm').checked,
    allow_zero_timeout: $('cb-hw-allow-zero-timeout').checked,
  };
  const t = planTarget();
  if (t.startsWith('joint:')) payload.joints = [t.slice(6)];
  else if (t.startsWith('group:')) payload.group = t.slice(6);
  return payload;
}

function renderPreflight(pf) {
  if (!pf) {
    setBox('preflight-box', '尚未对当前方案运行预检。');
    return;
  }
  const txt = `${esc(pf.group_label)} · ${pf.joints.length} 关节 · 总时长 ${pf.total_duration_s} s · 抽样 ${pf.sampled_steps || 0} 姿态 · 最小 STL 净空 <b>${Number(pf.min_clearance_mm).toFixed(2)} mm</b>`;
  const ranges = Object.entries(pf.chirp_ranges_deg).map(([name, [lo, hi]]) =>
    `${esc(name)} ${lo.toFixed(2)}° 至 ${hi.toFixed(2)}°`).join('<br>');
  if (isPreflightFresh(pf)) setBox('preflight-box', `✓ 预检通过：${txt}<br>训练扫频指令范围（已缩放）<br>${ranges}`, 'ok');
  else setBox('preflight-box', `方案已改，上次预检（${txt}）仅适用于旧方案。`, 'warn');
}

async function runPreflight(btn) {
  await withLoading(btn, async () => {
    try {
      setBox('preflight-box', '正在扫描整段轨迹的真实凹面 STL 净空…', 'info');
      await api('/api/preflight', 'POST', readCollectPayload('train'));
      gSig.preflight = null;
      toast('几何预检通过', 'ok');
      await refreshState();
    } catch (err) {
      setBox('preflight-box', `✕ 预检未通过：${esc(err.message)}`, 'err');
      toast('几何预检未通过', 'err');
    }
  });
}

function populateSafetyChecklist(os) {
  if (!os) return;
  $('in-operator').value = os.record?.operator || '';
  const box = $('safety-checklist');
  box.innerHTML = '';
  for (const [k, lbl] of Object.entries(os.labels || {})) {
    const el = document.createElement('label');
    const checked = !!os.record?.[k];
    el.className = checked ? 'checked' : '';
    el.innerHTML = `<input type="checkbox" data-safety-key="${esc(k)}" ${checked ? 'checked' : ''} /><span>${esc(lbl)}</span>`;
    el.querySelector('input').addEventListener('change', e => { el.classList.toggle('checked', e.target.checked); updateSafetyCount(); });
    box.appendChild(el);
  }
  $('in-operator').addEventListener('input', updateSafetyCount);
  updateSafetyCount();
}

function updateSafetyCount() {
  const all = document.querySelectorAll('[data-safety-key]');
  const n = Array.from(all).filter(c => c.checked).length;
  $('safety-count').textContent = `已勾 ${n}/${all.length}`;
  $('btn-sign-safety').disabled = n !== all.length || !$('in-operator').value.trim();
}

function updateSafetyStatus(os) {
  if (!os) return;
  if (os.valid) setBox('safety-status', `✓ 有效（24 小时内）· 操作人 <b>${esc(os.record.operator)}</b> · 签发于 ${esc(os.record.checked_at)}`, 'ok');
  else setBox('safety-status', esc(os.error || '尚未签发有效的现场安全检查记录'), isHw() ? 'warn' : '');
}

async function saveSafetyRecord() {
  try {
    const checks = {};
    document.querySelectorAll('[data-safety-key]').forEach(cb => { checks[cb.dataset.safetyKey] = cb.checked; });
    await api('/api/safety_record', 'POST', { operator: $('in-operator').value, checks });
    toast('现场安全检查记录已签发（24 h 有效）', 'ok');
    await refreshState();
  } catch (err) { toast(err.message, 'err'); }
}

/* =====================================================================
 * STEP 3 · collection
 * ===================================================================== */
function plannedKp(payload) {
  if (payload.round_kind === 'train') return payload.kp_scale;
  return payload.stage === 'L2_single'
    ? Number(Math.max(0.45, payload.kp_scale * 0.72).toFixed(2))
    : payload.validation_kp_scale;
}

function collectionPlanCards() {
  return [['训练集', 'train'], ['新采验证集（可选）', 'cross_gain_val']].map(([label, kind]) => {
    const payload = readCollectPayload(kind);
    return `<div class="pair-item"><div class="pi-title">${label}</div>
      <div class="pi-val">Kp ×${plannedKp(payload).toFixed(2)} · ${payload.duration_s} 秒</div></div>`;
  }).join('');
}

function collectBlockers(st) {
  const out = [];
  const hw = st.mode === 'hardware';
  if (!$('in-duration').value || !$('in-duration').checkValidity()) out.push(['bad', '请在分级允许的时长范围内选择扫频秒数', 2]);
  if (!$('in-max-freq').value || !$('in-max-freq').checkValidity()) out.push(['bad', '扫频上限超出当前关节范围', 2]);
  if (!planLabel()) out.push(['bad', '未选择测试对象', 2]);
  if (!hw) {
    out.push([st.twin_status?.connected ? 'ok' : 'bad', st.twin_status?.connected ? '数字孪生已连通' : '数字孪生未连通', 1]);
  } else {
    const hs = st.hw_status || {};
    out.push([hs.connected ? 'ok' : 'opt', hs.connected ? 'USB2CANFD_D 已识别' : 'USB2CANFD_D 尚未检测通过', 1]);
    out.push([st.operator_safety?.valid ? 'ok' : 'bad', st.operator_safety?.valid ? '现场安全记录有效' : '现场安全记录未签发 / 已过期', 2]);
    const rows = st.calibration?.rows || [];
    const unv = planJoints().filter(j => { const r = rows.find(x => x.name === j); return r && !(r.verified_zero && r.verified_direction); });
    out.push([unv.length ? 'bad' : 'ok', unv.length ? `本组 ${unv.length} 颗关节零点/方向未验` : '本组关节标定已验', 1]);
    out.push([$('cb-hw-enable-confirm').checked ? 'ok' : 'bad', $('cb-hw-enable-confirm').checked ? '最终使能确认已勾选' : '需勾选右侧「最终使能确认」', 0]);
  }
  return out;
}

function renderCollectPanel(st) {
  const items = collectBlockers(st);
  const html = items.map(([c, t, step]) => `<li class="${c}"><span class="ri">${c === 'ok' ? '✓' : c === 'bad' ? '✕' : '!'}</span><span>${esc(t)}${c !== 'ok' && step ? ` <a onclick="gotoStep(${step})">去步骤 ${step}</a>` : ''}</span></li>`).join('');
  if (changed('readiness', html)) $('collect-readiness').innerHTML = html;

  const stg = stageCfg();
  const limits = (st.calibration?.rows || []).filter(r => planJoints().includes(r.name))
    .map(r => Math.min(Number($('in-max-freq').value), r.max_freq_hz));
  const caps = [...new Set(limits)].sort((a,b) => a-b).join(' / ');
  const planHtml = `<span>对象 <b>${esc(planLabel() || '—')}</b></span><span>分级 <b>${esc(gStage.split('_')[0])}</b></span><span>时长 <b>${Number($('in-duration').value).toFixed(1)} s</b></span><span>${useTwinL3() ? '孪生扩大幅度' : '基础幅度'} <b>×${$('in-amp-scale').value}</b></span><span>Kp <b>×${$('in-kp-scale').value}</b></span><span>各轴上限 <b>${caps} Hz</b></span>${stg ? '' : ''}`;
  if (changed('plan', planHtml)) $('collect-plan').innerHTML = planHtml;

  const pairHtml = collectionPlanCards();
  if (changed('pair', pairHtml)) $('pair-status').innerHTML = pairHtml;
}

function refreshButtons() {
  if (!gState) return;
  const busy = !!gState.job?.running || gValidating;
  document.querySelectorAll('[data-busy-lock]').forEach(b => { b.disabled = busy; });
  const blockers = collectBlockers(gState).some(([c]) => c === 'bad');
  for (const id of ['btn-collect-train', 'btn-collect-val', 'btn-collect-both']) $(id).disabled = busy || blockers;
  $('btn-start-fit').disabled = busy || !$('sel-fit-dataset').value;
  $('btn-validate').disabled = busy || !$('sel-val-run').value || !$('sel-val-dataset').value || !!$('val-pair-hint').dataset.invalid;

  // Export buttons
  const runs = (gState.fit_runs || []).filter(r => gExportSel.has(r.path));
  $('btn-export-demo').disabled = busy || !runs.length;
  const officialOk = isHw() && runs.length > 0 && runs.every(r => r.source_backend === 'hardware' && r.eval_passed);
  $('btn-export-official').disabled = busy || !officialOk;
  $('export-official-hint').textContent = officialOk ? '' : (isHw() ? '正式回灌要求所选结果全部为实机且验收通过' : '正式回灌仅在实机模式下可用');
}

async function startCollection(roundKind, opts = {}) {
  if (!opts.fromPipeline && gPipeline && roundKind !== 'train') gPipeline = null;
  const payload = readCollectPayload(roundKind);
  if (isHw()) {
    const n = planJoints().length;
    const gain = plannedKp(payload).toFixed(2);
    if (!confirm(`即将使能 ${planLabel()} 的 ${n} 个关节，慢速移至中性位后执行${roundKind === 'cross_gain_val' ? '跨增益验证集' : '训练集'}扫频，Kp ×${gain}，时长 ${payload.duration_s} 秒。\n\n本次采集不扫描 STL。请确认进位和扫频路径无干涉，急停在手边。\n确认开始？`)) return;
  }
  try {
    await api('/api/collect/start', 'POST', payload);
    $('cb-hw-enable-confirm').checked = false; // one confirmation = one power-on
    gTraceData = null;
    redrawTraceChart();
    gotoStep(3);
    await refreshState();
  } catch (err) {
    gPipeline = null;
    toast(err.message, 'err');
  }
}

function runTwinCollectPair() {
  if (isHw()) return;
  gPipeline = { queue: ['cross_gain_val'] };
  startCollection('train', { fromPipeline: true });
}

function setDatasetFilter(f) {
  gDsFilter = f;
  saveUi({ dsFilter: f });
  document.querySelectorAll('#ds-filter button').forEach(b => b.classList.toggle('active', b.dataset.f === f));
  if (gState) { gSig.dsTable = null; renderDatasetsTable(gState.datasets || []); }
}

function renderDatasetsTable(list) {
  const g = planLabel();
  const rows = gDsFilter === 'group' ? list.filter(d => (d.base_group || '') === g) : list;
  const fitSel = $('sel-fit-dataset').value;
  const valSel = $('sel-val-dataset').value;
  const tb = document.querySelector('#datasets-table tbody');
  tb.innerHTML = rows.map(d => {
    const isVal = d.round_kind === 'cross_gain_val';
    const usable = d.passed && d.schema_version === 2;
    const selected = d.path === fitSel || d.path === valSel;
    const p = encodeURIComponent(d.path);
    return `<tr class="${selected ? 'row-selected' : ''}" title="${esc(d.name)}">
      <td>${esc(tsFromName(d.name))}</td>
      <td><strong>${esc(d.base_group || d.group || '—')}</strong> <span class="muted small">${(d.joint_names || []).length}J</span></td>
      <td>${isVal ? '<span class="badge badge-teal">验证</span>' : '<span class="badge badge-muted">训练</span>'} <span class="muted small">×${esc(d.kp_scale ?? '—')}</span></td>
      <td>${srcBadge(d.source_backend)}</td>
      <td>${d.passed ? '<span class="badge badge-ok">PASS</span>' : `<span class="badge badge-err" title="${esc(d.aborted ? '已中止' : '')}">FAIL</span>`}</td>
      <td class="ta-r"><span class="row-actions">
        <button class="btn btn-xs btn-ghost" onclick="previewDataset('${p}')">波形</button>
        ${usable && !isVal ? `<button class="btn btn-xs btn-ghost" onclick="useDataset('${p}','train')">${d.path === fitSel ? '✓ 训练' : '用作训练'}</button>` : ''}
        ${usable ? `<button class="btn btn-xs btn-ghost" onclick="useDataset('${p}','val')">${d.path === valSel ? '✓ 验证' : '用作验证'}</button>` : ''}
        <button class="btn btn-xs btn-danger-soft" data-busy-lock onclick="deleteDataset('${p}', '${esc(d.name)}', ${d.passed ? 'true' : 'false'})">删除</button>
      </span></td>
    </tr>`;
  }).join('') || `<tr><td colspan="6" class="empty">${gDsFilter === 'group' ? `分组「${esc(g)}」暂无录包，点上方按钮开始采集；或切换到「全部」` : '暂无采集录包'}</td></tr>`;
}

function useDataset(encPath, which) {
  const path = decodeURIComponent(encPath);
  if (which === 'train') {
    $('sel-fit-dataset').value = path;
    onFitDatasetChanged();
    toast('已设为步骤 4 训练集', 'ok', 2500);
  } else {
    $('sel-val-dataset').value = path;
    checkValPairing();
    toast('已设为步骤 5 验证集', 'ok', 2500);
  }
  gSig.dsTable = null;
  renderDatasetsTable(gState?.datasets || []);
  renderContext(gState);
  refreshButtons();
}

async function previewDataset(encodedPath) {
  try {
    const res = await api(`/api/dataset_preview?path=${encodedPath}`);
    gTraceData = { ...res, live: false };
    syncJointDropdown('sel-trace-joint', res.joint_names);
    redrawTraceChart();
  } catch (err) { toast(err.message, 'err'); }
}

async function deleteDataset(encodedPath, name, passed) {
  const path = decodeURIComponent(encodedPath);
  const warn = passed ? '该录包已通过 QC，删除后无法恢复！\n\n' : '';
  if (!confirm(`${warn}确认永久删除录包「${name}」？`)) return;
  try {
    await api('/api/dataset/delete', 'POST', { path });
    if (gTraceData && gTraceData.name === name) { gTraceData = null; redrawTraceChart(); }
    toast(`已删除录包：${name}`, 'ok');
    gSig.datasets = gSig.dsTable = null;
    await refreshState();
  } catch (err) { toast(err.message, 'err'); }
}

async function deleteFailedDatasets() {
  const fails = (gState?.datasets || []).filter(d => !d.passed);
  if (!fails.length) { toast('当前没有 QC FAIL 的录包', 'info'); return; }
  if (!confirm(`确认一键删除全部 ${fails.length} 个 QC FAIL 录包？此操作不可恢复。`)) return;
  let okCnt = 0;
  for (const d of fails) {
    try { await api('/api/dataset/delete', 'POST', { path: d.path }); okCnt++; } catch (err) { toast(`删除 ${d.name} 失败：${err.message}`, 'err'); }
  }
  toast(`已清理 ${okCnt} 个 FAIL 录包`, 'ok');
  gSig.datasets = gSig.dsTable = null;
  await refreshState();
}

/* =====================================================================
 * STEP 4 · fitting
 * ===================================================================== */
function dsOptionLabel(d) {
  return `${tsFromName(d.name)} · ${d.group || '?'} · Kp ×${d.kp_scale ?? '?'} · ${srcLabel(d.source_backend)}`;
}

function renderDatasetSelects(list) {
  const fitSel = $('sel-fit-dataset');
  const valSel = $('sel-val-dataset');
  const usable = list.filter(d => d.passed && !d.aborted && d.schema_version === 2);
  const trainList = usable.filter(d => d.round_kind !== 'cross_gain_val');
  // Prefer datasets from the current mode first
  const order = arr => [...arr.filter(d => srcMatchesMode(d.source_backend)), ...arr.filter(d => !srcMatchesMode(d.source_backend))];
  const prevFit = ui._pendingTrain || fitSel.value;
  const prevVal = ui._pendingVal || valSel.value;
  const second = $('sel-val-second'), prevSecond = second.value;
  ui._pendingTrain = ui._pendingVal = undefined;

  fitSel.innerHTML = order(trainList).map(d => `<option value="${esc(d.path)}">${esc(dsOptionLabel(d))}</option>`).join('') || '<option value="">(暂无通过 QC 的训练集录包)</option>';
  const valOrdered = order([...usable.filter(d => d.round_kind === 'cross_gain_val'), ...usable.filter(d => d.round_kind !== 'cross_gain_val')]);
  valSel.innerHTML = valOrdered.map(d => `<option value="${esc(d.path)}">${esc(dsOptionLabel(d))}</option>`).join('') || '<option value="">(暂无通过 QC 的录包)</option>';

  second.innerHTML = '<option value="">只验证 A</option>' + valSel.innerHTML;
  if (prevSecond && usable.some(d => d.path === prevSecond)) second.value = prevSecond;
  if (prevFit && trainList.some(d => d.path === prevFit)) fitSel.value = prevFit;
  else {
    const best = trainList.find(d => srcMatchesMode(d.source_backend) && d.base_group === planLabel()) || trainList.find(d => srcMatchesMode(d.source_backend));
    if (best) fitSel.value = best.path;
  }
  if (prevVal && usable.some(d => d.path === prevVal)) valSel.value = prevVal;
  else autoPickValDataset();
  onFitDatasetChanged(false);
  checkValPairing();
}

function onFitDatasetChanged(rerender = true) {
  if (rerender && gState) { gSig.dsTable = null; renderDatasetsTable(gState.datasets || []); renderStepper(gState); renderContext(gState); }
  refreshButtons();
}

function applyFitPreset(key, persist = true) {
  const p = FIT_PRESETS[key];
  if (!p) return;
  $('in-fit-pop').value = p.pop;
  $('in-fit-iters').value = p.iters;
  if (persist) saveUi({ fitPreset: key });
  markFitPreset();
}

function markFitPreset() {
  const pop = Number($('in-fit-pop').value), it = Number($('in-fit-iters').value);
  const match = Object.entries(FIT_PRESETS).find(([, v]) => v.pop === pop && v.iters === it);
  document.querySelectorAll('#fit-presets button').forEach(b => b.classList.toggle('active', match && b.dataset.p === match[0]));
  $('fit-cost').textContent = `${pop * it} 次仿真回放`;
}

async function startFit() {
  const dataset_dir = $('sel-fit-dataset').value;
  if (!dataset_dir) { toast('请先选择一个通过 QC 的训练集录包', 'warn'); return; }
  try {
    gConvHist = [];
    redrawConvChart();
    await api('/api/fit/start', 'POST', {
      dataset_dir,
      population: Number($('in-fit-pop').value),
      iterations: Number($('in-fit-iters').value),
      max_delay: Number($('in-fit-delay').value),
    });
    await refreshState();
  } catch (err) { toast(err.message, 'err'); }
}

function runOptionLabel(r) {
  return `${tsFromName(r.name)} · ${r.group || '?'} · ${r.best_rms_deg}° · ${srcLabel(r.source_backend)}${r.eval_passed ? ' · ✓验收' : (r.validation ? ' · ✕未过' : '')}`;
}

function renderFitSelects(runs) {
  const valRunSel = $('sel-val-run');
  const viewSel = $('sel-fit-view');
  const priorRun = valRunSel.value;
  const prevRun = ui._pendingRun || priorRun;
  const prevView = gFitViewPath || viewSel.value;
  ui._pendingRun = undefined;
  const opts = runs.map(r => `<option value="${esc(r.path)}">${esc(runOptionLabel(r))}</option>`).join('');
  valRunSel.innerHTML = opts || '<option value="">(暂无拟合结果)</option>';
  viewSel.innerHTML = opts || '<option value="">(暂无拟合结果)</option>';
  const pickDefault = () => (runs.find(r => srcMatchesMode(r.source_backend)) || runs[0])?.path || '';
  valRunSel.value = runs.some(r => r.path === prevRun) ? prevRun : pickDefault();
  viewSel.value = runs.some(r => r.path === prevView) ? prevView : pickDefault();
  if (viewSel.value && viewSel.value !== gFitViewPath && !gState?.job?.running) previewFitPath(viewSel.value, false);
  if (valRunSel.value !== priorRun) onValRunChanged();
  else checkValPairing();
}

async function previewFitPath(path, goto = false) {
  if (!path) return;
  gFitViewPath = path;
  $('sel-fit-view').value = path;
  try {
    const res = await api(`/api/fit_preview?path=${encodeURIComponent(path)}&held_out=1`);
    gConvHist = res.history_rms_deg || [];
    redrawConvChart();
    const run = (gState?.fit_runs || []).find(r => r.path === path);
    renderParamsTable(res.joint_names.map(shortJoint), res.best_params, res.dt,
      `${run ? `${run.group || '?'} · 训练 RMSE ${run.best_rms_deg}° · ` : ''}${res.joint_names.length} 关节 · 延迟 ${res.best_params?.delay_steps ?? 0} 帧 (${((res.best_params?.delay_steps ?? 0) * res.dt * 1000).toFixed(0)} ms)`);

    if (goto) gotoStep(4);
  } catch (err) { toast(err.message, 'err'); }
}

function renderParamsTable(joints, params, dt = 0.005, summary = '') {
  if (!params || !joints) return;
  setBox('fit-summary', esc(summary), 'ok');
  const tb = document.querySelector('#params-table tbody');
  tb.innerHTML = joints.map((name, i) => `
    <tr>
      <td><strong>${esc(name)}</strong></td>
      <td class="mono">${Number(params.armature?.[i] ?? 0).toFixed(5)}</td>
      <td class="mono">${Number(params.damping?.[i] ?? 0).toFixed(4)}</td>
      <td class="mono">${Number(params.friction?.[i] ?? 0).toFixed(4)}</td>
      <td class="mono">${rad2deg(Number(params.bias?.[i] ?? 0)).toFixed(2)}°</td>
    </tr>`).join('');
  void dt;
}

/* =====================================================================
 * STEP 5 · validation
 * ===================================================================== */
function jointPairingError(run, ds) {
  const expected = (run.joint_order || []).map(shortJoint);
  const actual = ds.joint_names || [];
  if (!expected.length || !actual.length) return '缺少关节列表';
  for (let i = 0; i < Math.max(expected.length, actual.length); i++) {
    if (expected[i] !== actual[i]) {
      return `第 ${i + 1} 个关节不一致，拟合为 ${expected[i] || '缺失'}，验证为 ${actual[i] || '缺失'}`;
    }
  }
  return '';
}

function selectedValPaths() {
  return [$('sel-val-dataset').value, $('sel-val-second').value].filter(Boolean);
}

function sameGains(controller, ds) {
  return ['kp', 'kd'].every(k => controller?.[k]?.length === ds[k]?.length &&
    ds[k]?.every((v, i) => Math.abs(v - controller[k][i]) <= 1e-5 + 1e-4 * Math.abs(v)));
}

function autoPickValDataset() {
  const run = (gState?.fit_runs || []).find(r => r.path === $('sel-val-run').value);
  if (!run) return false;
  const candidates = (gState.datasets || []).filter(d =>
    d.passed && !d.aborted && d.schema_version === 2 && d.base_group === run.group &&
    d.source_backend === run.source_backend && d.path !== run.dataset_path &&
    !jointPairingError(run, d) && !sameGains(run.controller, d));
  // Only a full-gain fit automatically reuses former training captures.
  const preferred = run.kp_scale === 1 ? [0.85, 0.70, 0.61] : [];
  const picks = preferred.map(scale => candidates.find(d => d.kp_scale === scale)).filter(Boolean);
  if (!picks.length) picks.push(...candidates.filter(d => d.round_kind === 'cross_gain_val').slice(0, 1));
  $('sel-val-dataset').value = picks[0]?.path || '';
  $('sel-val-second').value = picks[1]?.path || '';
  return !!picks.length;
}

function onValRunChanged() {
  autoPickValDataset();
  checkValPairing();
  const run = (gState?.fit_runs || []).find(r => r.path === $('sel-val-run').value);
  if (run) {
    renderVerdictFromRun(run);
    loadValPreview(run.path);
  }
  if (gState) { renderStepper(gState); renderContext(gState); }
  refreshButtons();
}

async function loadValPreview(path) {
  const index = $('val-preview').value;
  gValData = null;
  redrawValChart();
  try {
    const res = await api('/api/fit_preview?' + new URLSearchParams({path, held_out: 1, validation_index: index || 0}));
    if ($('sel-val-run').value !== path || index !== $('val-preview').value) return;
    gValData = res;
    syncJointDropdown('sel-val-joint', res.joint_names.map(shortJoint));
    redrawValChart();
  } catch (err) { toast(err.message, 'warn'); }
}

function checkValPairing() {
  const run = (gState?.fit_runs || []).find(r => r.path === $('sel-val-run').value);
  const paths = selectedValPaths();
  const el = $('val-pair-hint');
  const msgs = [];
  if (paths.length !== new Set(paths).size) msgs.push('两组验证不能重复选择同一录包');
  if (run) for (const path of paths) {
    const ds = gState.datasets.find(d => d.path === path);
    if (!ds) continue;
    if (run.dataset_path === path) msgs.push('验证集与拟合训练集重复');
    else if (jointPairingError(run, ds)) msgs.push(jointPairingError(run, ds));
    else if (run.source_backend !== ds.source_backend) msgs.push('拟合和验证来源不同');
    else if (sameGains(run.controller, ds)) msgs.push('录包实际增益与训练集相同');
  }
  el.dataset.invalid = msgs.length ? '1' : '';
  el.textContent = msgs.length ? msgs.join('。') : run && paths.length ?
    '将分别使用 ' + paths.length + ' 组录包的实际 Kp/Kd 回放，按每个关节的最大 RMSE 验收。' : '';
  if (gState) renderContext(gState);
  refreshButtons();
}

async function runValidation(btn) {
  const run_dir = $('sel-val-run').value;
  const validation_dataset_dirs = selectedValPaths();
  if (!run_dir || !validation_dataset_dirs.length || $('val-pair-hint').dataset.invalid) { toast('请先选择拟合结果与独立验证集', 'warn'); return; }
  gValidating = true;
  refreshButtons();
  await withLoading(btn, async () => {
    try {
      const res = await api('/api/validate', 'POST', { run_dir, validation_dataset_dirs });
      renderValidationResult(res, true);
      gSig.fits = null;
      await refreshState();
    } catch (err) {
      showVerdict(false, '验证执行失败', [esc(err.message)]);
      toast(`独立验证失败：${err.message}`, 'err');
    }
  });
  gValidating = false;
  refreshButtons();
}

function showVerdict(pass, big, lines) {
  const el = $('val-verdict');
  el.className = `verdict ${pass ? 'pass' : 'fail'} mt-14`;
  el.innerHTML = `<div class="v-big">${pass ? '✓' : '✕'} ${esc(big)}</div><div class="v-meta">${lines.map(l => `<div>${l}</div>`).join('')}</div>`;
}

function renderValTable(joints, rmseRad, thresholdRad) {
  const tb = document.querySelector('#val-table tbody');
  const limDeg = rad2deg(thresholdRad || 0.035);
  tb.innerHTML = joints.map((name, i) => {
    const r = Number(rmseRad[i] ?? NaN);
    const d = rad2deg(r);
    const ok = Number.isFinite(r) && r <= (thresholdRad || 0.035);
    const pct = Math.min(100, (d / (limDeg * 1.5)) * 100);
    return `<tr>
      <td><strong>${esc(name)}</strong></td>
      <td class="mono">${Number.isFinite(d) ? d.toFixed(2) + '°' : '—'}</td>
      <td><div class="bar-cell"><div class="bar-fill ${ok ? '' : 'bad'}" style="width:${pct}%"></div><div class="bar-limit"></div></div></td>
      <td><span class="badge ${ok ? 'badge-ok' : 'badge-err'}">${ok ? 'PASS' : '超限'}</span></td>
    </tr>`;
  }).join('') || '<tr><td colspan="4" class="empty">无数据</td></tr>';
}

function validationDetails(v, joints) {
  const reports = v?.datasets || (v ? [v] : []);
  const label = r => (r.dataset || '').split('/').pop() + ' · Kp ×' + (r.kp_scale ?? '?');
  $('val-preview-field').classList.toggle('hidden', reports.length < 2);
  $('val-preview').innerHTML = reports.map((r,i) => '<option value="' + i + '">' + esc(label(r)) + '</option>').join('');
  $('val-preview').value = String(v?.preview_index ?? 0);
  return reports.map(r => esc(label(r)) + ' · ' + (r.passed && r.cross_gain ? 'PASS' : 'FAIL') +
    ' · ' + r.per_joint_rmse_rad.map((e,i) => esc(joints[i]) + ' ' + rad2deg(e).toFixed(3) + '°').join(' / '));
}

function renderVerdictFromRun(run) {
  const v = run.validation;
  if (!v) {
    validationDetails(null, []);
    $('val-verdict').className = 'verdict hidden';
    document.querySelector('#val-table tbody').innerHTML = '<tr><td colspan="4" class="empty">该拟合结果尚未执行独立验证，点「执行验证」</td></tr>';
    return;
  }
  const joints = (run.joint_order || []).map(shortJoint);
  renderValTable(joints, v.per_joint_rmse_rad || [], v.threshold_rad);
  const lines = [
    ...validationDetails(v, joints),
    `训练 RMSE ${run.best_rms_deg}° · 延迟 ${run.delay_ms} ms · 最大瞬时误差 ${rad2deg(v.max_error_rad || 0).toFixed(2)}°`,
  ];
  if (!run.eval_passed && run.eval_failures?.length) lines.push(`未通过原因：${esc(run.eval_failures.join('；'))}`);
  showVerdict(run.eval_passed, run.eval_passed ? '验收 PASS' : '验收未通过', lines);
}

function renderValidationResult(res, announce) {
  const ev = res.evaluation || {};
  const vr = res.validation || {};
  const joints = (ev.per_joint || []).map(r => r.short_name || shortJoint(r.mjcf_name));
  renderValTable(joints, vr.per_joint_rmse_rad || [], vr.threshold_rad);
  const lines = [
    ...validationDetails(vr, joints),
    `跨增益：<b>${vr.cross_gain ? '是' : '否'}</b> · 训练 RMSE ${esc(ev.best_joint_rms_deg)}° · 延迟 ${esc(ev.delay_ms)} ms`,
    `最大瞬时误差 ${rad2deg(vr.max_error_rad || 0).toFixed(2)}° · 门限 ${rad2deg(vr.threshold_rad || 0.035).toFixed(1)}°`,
  ];
  if (!ev.passed && ev.failures?.length) lines.push(`未通过原因：${esc(ev.failures.join('；'))}`);
  showVerdict(!!ev.passed, ev.passed ? '验收 PASS' : '验收未通过', lines);
  if (res.preview) {
    gValData = res.preview;
    syncJointDropdown('sel-val-joint', gValData.joint_names.map(shortJoint));
    redrawValChart();
  }
  if (announce) {
    toast(ev.passed ? '独立验证通过，可进入步骤 6 导出' : '独立验证未通过', ev.passed ? 'ok' : 'warn');
    if (ev.passed && res.run_dir) { gExportSel.add(res.run_dir); }
  }
}

/* =====================================================================
 * STEP 6 · export
 * ===================================================================== */
function selectLatestPerGroup(silent = false) {
  const runs = (gState?.fit_runs || []).filter(r => r.eval_passed && srcMatchesMode(r.source_backend));
  const seenJoints = new Set();
  gExportSel = new Set();
  for (const r of runs) { // newest first
    const js = r.joint_order || [];
    if (js.some(j => seenJoints.has(j))) continue;
    js.forEach(j => seenJoints.add(j));
    gExportSel.add(r.path);
  }
  gExportTouched = true;
  renderFitRunsTable(gState?.fit_runs || [], true);
  if (!silent) toast(`已为每个分组选中最新的验收通过结果（${gExportSel.size} 个）`, 'ok', 2500);
}

function renderFitRunsTable(runs, force = false) {
  if (!gExportTouched && gState) {
    gExportTouched = true;
    selectLatestPerGroup(true);
    return;
  }
  const onlyPassed = $('cb-fits-only-passed').checked;
  const shown = runs.filter(r => !onlyPassed || r.eval_passed || gExportSel.has(r.path));
  const tb = document.querySelector('#fits-table tbody');
  tb.innerHTML = shown.map(r => {
    const p = encodeURIComponent(r.path);
    const acc = r.eval_passed ? '<span class="badge badge-ok">通过</span>' : (r.validation ? '<span class="badge badge-err">未通过</span>' : '<span class="badge badge-warn">待验证</span>');
    return `<tr class="${gExportSel.has(r.path) ? 'row-selected' : ''}">
      <td><input type="checkbox" ${gExportSel.has(r.path) ? 'checked' : ''} onchange="toggleExport('${p}', this.checked)" /></td>
      <td>${esc(tsFromName(r.name))}</td>
      <td><strong>${esc(r.group || '?')}</strong> <span class="muted small">${(r.joint_order || []).length}J</span></td>
      <td>${srcBadge(r.source_backend)}</td>
      <td class="mono">${r.best_rms_deg}°</td>
      <td class="mono">${r.delay_ms} ms</td>
      <td>${acc}</td>
      <td class="ta-r"><span class="row-actions">
        <button class="btn btn-xs btn-ghost" onclick="openRunInStep('${p}', 4)">参数</button>
        <button class="btn btn-xs btn-ghost" onclick="openRunInStep('${p}', 5)">验证</button>
      </span></td>
    </tr>`;
  }).join('') || `<tr><td colspan="8" class="empty">${onlyPassed ? '暂无验收通过的拟合结果（取消「只看验收通过」查看全部）' : '暂无拟合结果，请先在步骤 4 运行拟合'}</td></tr>`;
  renderCoverage(runs);
  renderMergedExportTable(runs);
  refreshButtons();
  void force;
}

function setExportViewTab(tab) {
  gExportViewTab = tab;
  document.querySelectorAll('#export-view-tabs button').forEach(b => b.classList.toggle('active', b.dataset.v === tab));
  renderMergedExportTable(gState?.fit_runs || []);
}

function renderMergedExportTable(runs) {
  const tb = document.querySelector('#merged-params-table tbody');
  if (!tb) return;
  const calRows = gState?.calibration?.rows || [];
  const jointNames = calRows.map(r => r.name);

  if (gExportViewTab === 'official') {
    const ip = gState?.identified_pace || {};
    if (!ip.exists) {
      setBox('merged-meta', '尚未生成实机真源 <code>configs/actuators/identified_pace.yaml</code>。', 'warn');
      tb.innerHTML = '<tr><td colspan="7" class="empty">尚无已写入的实机真源参数</td></tr>';
      return;
    }
    const md = ip.metadata || {};
    const tm = ip.timing || {};
    const statusTone = md.status === 'IDENTIFIED' ? 'ok' : 'warn';
    setBox(
      'merged-meta',
      `状态：<b>${esc(md.status || 'UNKNOWN')}</b> · 更新时间：${esc(md.identified_date || '—')} · ` +
        `can_lower 延迟：<b>${tm.can_lower_delay_s != null ? (tm.can_lower_delay_s * 1000).toFixed(0) + ' ms' : '—'}</b> · ` +
        `can_upper 延迟：<b>${tm.can_upper_delay_s != null ? (tm.can_upper_delay_s * 1000).toFixed(0) + ' ms' : '—'}</b>`,
      statusTone
    );
    const jmap = ip.joints || {};
    const list = jointNames.length ? jointNames : Object.keys(jmap);
    tb.innerHTML = list.map(name => {
      const e = jmap[name];
      if (!e) return `<tr><td><strong>${esc(name)}</strong></td><td><span class="badge badge-muted">未写入</span></td><td colspan="5" class="muted">—</td></tr>`;
      const isLower = name.includes('hip') || name.includes('knee') || name.includes('ankle');
      const dS = isLower ? tm.can_lower_delay_s : tm.can_upper_delay_s;
      return `<tr>
        <td><strong>${esc(name)}</strong></td>
        <td><span class="badge ${md.status === 'IDENTIFIED' ? 'badge-ok' : 'badge-warn'}">${esc(md.status || '已写入')}</span></td>
        <td class="mono">${Number(e.armature_kgm2 ?? 0).toFixed(5)}</td>
        <td class="mono">${Number(e.damping_nms ?? 0).toFixed(4)}</td>
        <td class="mono">${Number(e.friction_nm ?? 0).toFixed(4)}</td>
        <td class="mono">${rad2deg(Number(e.bias_rad ?? 0)).toFixed(2)}°</td>
        <td class="mono">${dS != null ? (dS * 1000).toFixed(0) + ' ms' : '—'}</td>
      </tr>`;
    }).join('');
    return;
  }

  // Preview tab: merge all checked fit runs
  const sel = runs.filter(r => gExportSel.has(r.path));
  const merged = new Map(); // shortName -> { run, arm, damp, fric, bias, delayMs, count }
  for (const r of sel) {
    const bp = r.best_params || {};
    (r.joint_order || []).forEach((mj, i) => {
      const sn = shortJoint(mj);
      const prev = merged.get(sn);
      merged.set(sn, {
        run: r,
        arm: Number(bp.armature?.[i] ?? 0),
        damp: Number(bp.damping?.[i] ?? 0),
        fric: Number(bp.friction?.[i] ?? 0),
        bias: Number(bp.bias?.[i] ?? 0),
        delayMs: r.delay_ms,
        count: (prev ? prev.count : 0) + 1,
      });
    });
  }
  const covered = merged.size;
  const dups = [...merged.values()].filter(v => v.count > 1).length;
  if (!sel.length) {
    setBox('merged-meta', '尚未勾选拟合结果，请在上方勾选至少一个验收通过的拟合结果。');
  } else {
    setBox(
      'merged-meta',
      `本次勾选合并预览：已选 <b>${sel.length}</b> 个拟合结果 · 覆盖 <b>${covered} / ${jointNames.length || TOTAL_DM_JOINTS}</b> 颗达妙关节` +
        (dups ? ` · <span style="color:var(--red)">有 ${dups} 颗关节重复覆盖（导出将按后项覆盖）</span>` : ' · 无重复冲突'),
      dups ? 'warn' : (covered >= (jointNames.length || TOTAL_DM_JOINTS) ? 'ok' : 'info')
    );
  }
  const list = jointNames.length ? jointNames : [...merged.keys()];
  tb.innerHTML = list.map(name => {
    const m = merged.get(name);
    if (!m) {
      return `<tr><td><strong>${esc(name)}</strong></td><td><span class="badge badge-muted">未覆盖</span></td><td colspan="5" class="muted">将保留默认值或旧真源</td></tr>`;
    }
    const tag = m.count > 1
      ? `<span class="badge badge-err">重复 ×${m.count}</span>`
      : `<span class="badge ${m.run.eval_passed ? 'badge-ok' : 'badge-warn'}">${esc(m.run.group || '已选')}</span>`;
    return `<tr class="${m.count > 1 ? 'row-issue' : ''}">
      <td><strong>${esc(name)}</strong></td>
      <td>${tag}</td>
      <td class="mono">${m.arm.toFixed(5)}</td>
      <td class="mono">${m.damp.toFixed(4)}</td>
      <td class="mono">${m.fric.toFixed(4)}</td>
      <td class="mono">${rad2deg(m.bias).toFixed(2)}°</td>
      <td class="mono">${m.delayMs} ms</td>
    </tr>`;
  }).join('');
}

function toggleExport(encPath, on) {
  const p = decodeURIComponent(encPath);
  if (on) gExportSel.add(p); else gExportSel.delete(p);
  gExportTouched = true;
  renderFitRunsTable(gState?.fit_runs || [], true);
  if (gState) renderStepper(gState);
}

function renderCoverage(runs) {
  const sel = runs.filter(r => gExportSel.has(r.path));
  const count = new Map();
  sel.forEach(r => (r.joint_order || []).forEach(j => count.set(j, (count.get(j) || 0) + 1)));
  const dup = [...count.entries()].filter(([, n]) => n > 1).map(([j]) => shortJoint(j));
  const n = count.size;
  const pct = Math.min(100, (n / TOTAL_DM_JOINTS) * 100);
  const mixed = sel.some(r => r.source_backend === 'hardware') && sel.some(r => r.source_backend !== 'hardware');
  $('export-coverage').innerHTML = `
    <span>已选 <b>${sel.length}</b> 个结果 · 覆盖 <b>${n}</b> / ${TOTAL_DM_JOINTS} 关节</span>
    <div class="cov-bar"><div class="cov-fill" style="width:${pct}%"></div></div>
    ${dup.length ? `<span style="color:var(--red)">✕ 关节重复：${esc(dup.join(', '))}</span>` : ''}
    ${mixed ? '<span style="color:var(--amber)">! 混选了实机与孪生结果</span>' : ''}`;
}

function openRunInStep(encPath, step) {
  const p = decodeURIComponent(encPath);
  if (step === 4) previewFitPath(p, true);
  else { $('sel-val-run').value = p; onValRunChanged(); gotoStep(5); }
}

async function exportSelected(target) {
  const run_dirs = [...gExportSel];
  if (!run_dirs.length) { toast('请至少勾选一个验收通过的拟合结果', 'warn'); return; }
  if (target === 'official' && !confirm('确认将实机辨识参数正式写入 configs/actuators/identified_pace.yaml 与 mjlab JSON？\n\n该操作会覆盖当前实机真源。')) return;
  try {
    const res = await api('/api/export', 'POST', { run_dirs, target });
    setBox('export-box', `✓ 导出成功（${res.exported_joint_count} 关节）<br/>YAML → <code>${esc(res.identified_yaml)}</code><br/>JSON → <code>${esc(res.mjlab_export_json)}</code>`, 'ok');
    toast('导出成功', 'ok');
    await refreshState();
  } catch (err) {
    setBox('export-box', `✕ 导出被拦截：${esc(err.message)}`, 'err');
    toast('导出被拦截', 'err');
  }
}

/* =====================================================================
 * Global actions
 * ===================================================================== */
async function triggerEstop() {
  gPipeline = null;
  try {
    const res = await api('/api/estop', 'POST', {});
    toast(res.message, 'err', 6000);
    await refreshState();
  } catch (err) { toast(`急停请求异常：${err.message}`, 'err'); }
}

function renderLogs(logs) {
  const box = $('log-box');
  box.innerHTML = logs.slice().reverse().map(l => `<div class="log-line log-${esc(l.level)}">[${esc(l.ts)}] ${esc(l.msg)}</div>`).join('');
  const last = logs[logs.length - 1];
  $('log-last').textContent = last ? `[${last.ts}] ${last.msg}` : '';
  $('log-last').className = `log-last ${last ? 'log-' + last.level : ''}`;
}

function toggleLogDock() {
  const d = $('log-dock');
  const open = d.classList.toggle('open');
  $('log-toggle-ico').textContent = open ? '▼' : '▲';
  document.body.style.paddingBottom = open ? '260px' : '44px';
}

function toggleGuide() {
  if (window.matchMedia('(max-width: 1440px)').matches) {
    document.body.classList.toggle('guide-shown');
  } else {
    const hidden = document.body.classList.toggle('guide-hidden');
    saveUi({ guideHidden: hidden });
    requestAnimationFrame(() => { redrawTraceChart(); redrawConvChart(); redrawValChart(); });
  }
}

/* =====================================================================
 * Context guide
 * ===================================================================== */
const GUIDE = {
  1: {
    title: '步骤 1 · 连接与标定',
    html: `
      <p><b>干嘛的：</b>确认控制通道通了，且 20 颗达妙电机（四肢 18 + 头部 2）的方向 / 零点与孪生一致。</p>
      <h4>孪生模式</h4>
      <ul>
        <li>先在终端启动 <code>python3 digital_twin/launch.py</code>。</li>
        <li>顶部徽标变绿「孪生已连接」即可。</li>
        <li>选一个<b>仿真真值预设</b>（推荐「贴近实机」），步骤 5 可对照检查 PACE 能否找回这些参数。</li>
      </ul>
      <h4>实机模式</h4>
      <ul>
        <li>点「重新检测连接」只读枚举 USB2CANFD_D，不会使能电机。</li>
        <li>标定表中所有关节须为「已验 / 一致」。若有「需同步」先点「同步孪生方向/零点」。</li>
        <li>「同步并标记零点已验」仅在现场逐颗核对机械零点后使用。</li>
      </ul>
      <div class="g-ok">正常表现：徽标绿色、标定表无橙色左边框行。</div>`,
  },
  2: {
    title: '步骤 2 · 方案与预检',
    html: `
      <p>选择关节和扫频时长。可在这里手动检查扫频轨迹的 STL 净空。</p>
      <ul>
        <li><b>分级：</b>第一次先 <code>L2</code> 挑 1 颗试跑；正式辨识用 <code>L3</code>（4 个单肢体 + 头部 <code>head_dm</code>，最快最稳）或 <code>L4</code>（双腿 / 双臂 / 双臂+头部）。</li>
        <li><b>时长：</b>孪生试跑 4~6 s；正式 20~60 s（覆盖低频静摩擦、中频阻尼、高频惯量与延迟）。</li>
        <li>高级参数随分级自动设定，一般无需修改。</li>
        <li>「运行预检」从中性位模拟训练扫频，净空门限为 <code>5.0 mm</code>。请另行确认从实际起姿到中性位的路径。</li>
      </ul>
      <div class="g-warn"><b>实机必做：</b>逐项现场核实 7 项安全检查、填写操作人并签发（24 h 有效）。</div>`,
  },
  3: {
    title: '步骤 3 · 采集数据',
    html: `
      <p>训练集和验证集都只控制所选关节，从实测角慢速移至中性位后扫频。采集时不扫描 STL。</p>
      <ul>
        <li><b>为什么采两轮：</b>训练集用于拟合；正式验证集可选 Kp 0.70× 或 0.85× / 幅值 0.88× / 频率 0.80×，各项有下限，用于步骤 5「闭卷考试」防过拟合。</li>
        <li><b>孪生模式</b>可直接点「连续采集」，训练集完成后自动接着采验证集。</li>
        <li><b>实机模式</b>每次采集都需重新勾选「最终使能确认」并二次确认弹窗。</li>
        <li>左侧「采集前检查」有红色 ✕ 时按钮不可用，点「去步骤 N」修复。</li>
      </ul>
      <div class="g-ok">结束后查看采集质检结果。已有独立旧包时，可直接拟合新训练包，再到步骤 5 选取旧包。</div>`,
  },
  4: {
    title: '步骤 4 · PACE 拟合',
    html: `
      <p><b>干嘛的：</b>CMA-ES 反复在 MuJoCo 回放指令，搜索最贴合实测的 5 类参数。</p>
      <ul>
        <li>训练集会自动选中刚采集的那份（下拉中已隐藏 <code>_val</code>）。</li>
        <li><b>强度：</b>孪生用「快速试跑」；实机正式拟合用「实机精细」（80~120 轮）。</li>
        <li>保持勾选「完成后自动验证」，拟合结束会匹配同组历史录包并跳到步骤 5。</li>
        <li><b>参数含义：</b><code>armature</code> 转子惯量 · <code>damping</code> 粘性阻尼 · <code>friction</code> 库仑摩擦（实机常见 0.05~0.35 Nm）· <code>bias</code> 残余零偏（应 &lt; 3°）· <code>delay</code> 系统延迟（每帧 5 ms）。</li>
      </ul>
      <div class="g-ok">正常表现：收敛曲线单调下降并趋平。</div>`,
  },
  5: {
    title: '步骤 5 · 独立验证',
    html: `
      <p><b>干嘛的：</b>拿另一轮不同增益的数据检验参数是否真学到了物理规律。</p>
      <ul>
        <li>满增益训练后优先配对 0.85× 和 0.70×，缺档时可选 0.61×。历史训练包可用于验证新模型。</li>
        <li>已验证过的结果切换后会直接显示历史门禁报告。</li>
      </ul>
      <div class="g-ok"><b>过关标准：</b>绿色「验收 PASS」、跨增益 = 是、每关节 RMSE ≤ 0.035 rad（≈ 2.0°），红虚线与黑实线基本重合。</div>`,
  },
  6: {
    title: '步骤 6 · 导出回灌',
    html: `
      <p><b>干嘛的：</b>把各分组验收通过的结果合并导出给训练与部署使用。</p>
      <ul>
        <li>默认已为每个分组选中最新的验收通过结果；下方覆盖条显示覆盖了多少关节、有无重复。</li>
        <li><b>孪生：</b>「导出至演练目录」，带 SIMULATED 标记，硬保护不会覆盖实机真源。</li>
        <li><b>实机：</b>全部组验收通过后点「正式回灌」，写入 <code>configs/actuators/identified_pace.yaml</code> 与 mjlab JSON。</li>
      </ul>
      <div class="g-warn">为何分组测？双腿与双臂在两条 CAN 线上、延迟不同；分组维度低，CMA-ES 更快更准，最后在这里一键合并。</div>`,
  },
};

function renderGuide() {
  const g = GUIDE[gStep];
  $('guide-title').textContent = g.title;
  $('guide-body').innerHTML = g.html;
}

/* =====================================================================
 * Charts (HiDPI canvas, responsive)
 * ===================================================================== */
function syncJointDropdown(selId, names) {
  const sel = $(selId);
  if (!sel || !Array.isArray(names) || !names.length) return;
  const cur = sel.value;
  const sig = names.join(',');
  if (sel.dataset.sig !== sig) {
    sel.dataset.sig = sig;
    sel.innerHTML = names.map((n, idx) => `<option value="${idx}">${esc(n)}</option>`).join('');
    if (cur && Number(cur) < names.length) sel.value = cur;
  }
}

function rmse(a, b) {
  let s = 0, n = 0;
  for (let i = 0; i < a.length; i++) if (Number.isFinite(a[i]) && Number.isFinite(b[i])) { s += (a[i] - b[i]) ** 2; n++; }
  return n ? Math.sqrt(s / n) : NaN;
}

function drawChart(canvasId, { x, series, xUnit = 's', yUnit = '°', empty = '暂无数据', note = '', integerX = false }) {
  const cv = $(canvasId);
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

  if (!x || x.length < 2) {
    ctx.fillStyle = '#94a3b8';
    ctx.font = '13px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(empty, W / 2, H / 2);
    ctx.textAlign = 'left';
    return;
  }

  const pad = { l: 50, r: 14, t: 30, b: 26 };
  const allY = series.flatMap(s => s.data).filter(Number.isFinite);
  let yMin = Math.min(...allY), yMax = Math.max(...allY);
  if (!Number.isFinite(yMin)) { yMin = 0; yMax = 1; }
  if (Math.abs(yMax - yMin) < 1e-6) { yMin -= 1; yMax += 1; }
  const m = (yMax - yMin) * 0.1;
  yMin -= m; yMax += m;
  const xMin = x[0], xMax = Math.max(x[x.length - 1], xMin + 1e-6);
  const sx = v => pad.l + ((v - xMin) / (xMax - xMin)) * (W - pad.l - pad.r);
  const sy = v => H - pad.b - ((v - yMin) / (yMax - yMin)) * (H - pad.t - pad.b);

  // grid + y labels
  ctx.strokeStyle = '#eef1f5';
  ctx.lineWidth = 1;
  ctx.font = '11px sans-serif';
  ctx.fillStyle = '#64748b';
  for (let i = 0; i <= 4; i++) {
    const yv = yMin + (i / 4) * (yMax - yMin);
    const yp = Math.round(sy(yv)) + 0.5;
    ctx.beginPath(); ctx.moveTo(pad.l, yp); ctx.lineTo(W - pad.r, yp); ctx.stroke();
    const txt = Math.abs(yMax - yMin) < 2 ? yv.toFixed(2) : yv.toFixed(1);
    ctx.textAlign = 'right';
    ctx.fillText(`${txt}${yUnit}`, pad.l - 6, yp + 4);
  }
  // x labels
  ctx.textAlign = 'center';
  const nx = Math.max(2, Math.min(8, Math.floor((W - pad.l - pad.r) / 80)));
  for (let i = 0; i <= nx; i++) {
    const xv = xMin + (i / nx) * (xMax - xMin);
    const xp = sx(xv);
    ctx.fillText(integerX ? String(Math.round(xv)) : `${xv.toFixed(1)}${xUnit}`, xp, H - 8);
  }
  ctx.textAlign = 'left';

  // series
  for (const s of series) {
    if (!s.data || s.data.length !== x.length) continue;
    ctx.save();
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width || 1.8;
    ctx.setLineDash(s.dash ? [6, 4] : []);
    ctx.beginPath();
    let started = false;
    for (let i = 0; i < x.length; i++) {
      if (!Number.isFinite(s.data[i])) { started = false; continue; }
      const px = sx(x[i]), py = sy(s.data[i]);
      if (!started) { ctx.moveTo(px, py); started = true; } else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  }

  // legend
  let lx = pad.l;
  ctx.font = '12px sans-serif';
  for (const s of series) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = 2;
    ctx.setLineDash(s.dash ? [5, 3] : []);
    ctx.beginPath(); ctx.moveTo(lx, 15); ctx.lineTo(lx + 20, 15); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#334155';
    ctx.fillText(s.label, lx + 26, 19);
    lx += 34 + ctx.measureText(s.label).width + 14;
  }
  if (note) {
    ctx.textAlign = 'right';
    ctx.fillStyle = '#0f172a';
    ctx.font = 'bold 12px sans-serif';
    ctx.fillText(note, W - pad.r, 19);
    ctx.textAlign = 'left';
  }
}

function redrawTraceChart() {
  const idx = Number($('sel-trace-joint').value || 0);
  if (!gTraceData) {
    drawChart('chart-trace', { x: null, series: [], empty: '开始采集后实时显示；或点数据集列表中的「波形」' });
    return;
  }
  const des = gTraceData.des_deg.map(r => r[idx]);
  const meas = gTraceData.meas_deg.map(r => r[idx]);
  const e = rmse(des, meas);
  drawChart('chart-trace', {
    x: gTraceData.time,
    series: [
      { data: des, color: '#2563eb', dash: true, label: '指令' },
      { data: meas, color: '#0d9488', label: '反馈' },
    ],
    note: `${gTraceData.live ? '● 实时 · ' : ''}跟踪 RMSE ${Number.isFinite(e) ? e.toFixed(2) : '—'}°`,
  });
}

function redrawValChart() {
  if (!gValData) {
    drawChart('chart-val', { x: null, series: [], empty: '选择拟合结果或执行验证后显示' });
    redrawPhaseChart();
    return;
  }
  const idx = Number($('sel-val-joint').value || 0);
  const meas = gValData.meas_deg.map(r => r[idx]);
  const pred = gValData.pred_deg.map(r => r[idx]);
  const e = rmse(meas, pred);
  const ok = e <= GATE_DEG;
  drawChart('chart-val', {
    x: gValData.time,
    series: [
      { data: meas, color: '#0f172a', label: '实测' },
      { data: pred, color: '#dc2626', dash: true, label: 'PACE 预测' },
    ],
    note: `${gValData.kind === 'held_out' ? '验证回放' : '训练回放(未验证)'} · RMSE ${Number.isFinite(e) ? e.toFixed(2) : '—'}° ${ok ? '✓' : '✕'}`,
  });
  redrawPhaseChart();
}

function redrawPhaseChart() {
  const cv = $('chart-phase');
  const badge = $('phase-improvement');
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

  const ph = gValData?.phase;
  if (!ph || !ph.err_q_deg?.length) {
    if (badge) { badge.className = 'badge badge-muted'; badge.textContent = '待载入'; }
    ctx.fillStyle = '#94a3b8';
    ctx.font = '13px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('选择拟合结果或执行验证后显示 Δq-Δq̇ 误差相图', W / 2, H / 2);
    ctx.textAlign = 'left';
    return;
  }

  const idx = Number($('sel-val-joint').value || 0);
  const fq = ph.err_q_deg.map(r => r[idx]);
  const fdq = ph.err_dq_deg_s.map(r => r[idx]);
  const hasNom = Array.isArray(ph.nom_err_q_deg) && ph.nom_err_q_deg.length === fq.length;
  const nq = hasNom ? ph.nom_err_q_deg.map(r => r[idx]) : [];
  const ndq = hasNom ? ph.nom_err_dq_deg_s.map(r => r[idx]) : [];

  if (badge) {
    const fRms = ph.fit_rmse_deg?.[idx];
    const nRms = ph.nom_rmse_deg?.[idx];
    if (Number.isFinite(fRms) && Number.isFinite(nRms) && nRms > 1e-6) {
      const drop = Math.round((1 - fRms / nRms) * 100);
      badge.className = `badge ${fRms <= GATE_DEG ? 'badge-ok' : 'badge-warn'}`;
      badge.textContent = `名义 ${nRms.toFixed(2)}° → PACE ${fRms.toFixed(2)}° (${drop >= 0 ? '↓' + drop : '↑' + (-drop)}%)`;
    } else if (Number.isFinite(fRms)) {
      badge.className = `badge ${fRms <= GATE_DEG ? 'badge-ok' : 'badge-warn'}`;
      badge.textContent = `PACE RMSE ${fRms.toFixed(2)}°`;
    }
  }

  const pad = { l: 54, r: 14, t: 28, b: 30 };
  const allX = [...fq, ...nq].filter(Number.isFinite);
  const allY = [...fdq, ...ndq].filter(Number.isFinite);
  const xAbs = Math.max(GATE_DEG * 1.15, ...allX.map(Math.abs)) * 1.12;
  const yAbs = Math.max(10, ...allY.map(Math.abs)) * 1.12;

  const sx = v => pad.l + ((v + xAbs) / (2 * xAbs)) * (W - pad.l - pad.r);
  const sy = v => H - pad.b - ((v + yAbs) / (2 * yAbs)) * (H - pad.t - pad.b);

  // Grid & axes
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
  // Axis titles
  ctx.textAlign = 'right';
  ctx.fillStyle = '#94a3b8';
  ctx.fillText('Δq (°)', W - pad.r, H - 2);
  ctx.textAlign = 'left';
  ctx.fillText('Δq̇ (°/s)', 4, pad.t - 10);

  // Origin crosshair
  ctx.strokeStyle = '#cbd5e1';
  ctx.lineWidth = 1.2;
  const x0 = Math.round(sx(0)) + 0.5, y0 = Math.round(sy(0)) + 0.5;
  ctx.beginPath(); ctx.moveTo(x0, pad.t); ctx.lineTo(x0, H - pad.b); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(pad.l, y0); ctx.lineTo(W - pad.r, y0); ctx.stroke();

  // ±2.0° gate vertical dashed lines
  ctx.save();
  ctx.strokeStyle = 'rgba(22, 163, 74, 0.45)';
  ctx.setLineDash([4, 4]);
  for (const g of [-GATE_DEG, GATE_DEG]) {
    const gx = Math.round(sx(g)) + 0.5;
    ctx.beginPath(); ctx.moveTo(gx, pad.t); ctx.lineTo(gx, H - pad.b); ctx.stroke();
  }
  ctx.restore();

  // Draw nominal (before PACE) cloud first
  if (hasNom) {
    ctx.fillStyle = 'rgba(217, 119, 6, 0.34)';
    for (let i = 0; i < nq.length; i++) {
      if (!Number.isFinite(nq[i]) || !Number.isFinite(ndq[i])) continue;
      ctx.beginPath();
      ctx.arc(sx(nq[i]), sy(ndq[i]), 2.2, 0, Math.PI * 2);
      ctx.fill();
    }
  }
  // Draw PACE (after fit) cloud on top
  ctx.fillStyle = 'rgba(37, 99, 235, 0.68)';
  for (let i = 0; i < fq.length; i++) {
    if (!Number.isFinite(fq[i]) || !Number.isFinite(fdq[i])) continue;
    ctx.beginPath();
    ctx.arc(sx(fq[i]), sy(fdq[i]), 2.4, 0, Math.PI * 2);
    ctx.fill();
  }

  // Legend
  ctx.font = '11.5px sans-serif';
  let lx = pad.l;
  if (hasNom) {
    ctx.fillStyle = 'rgba(217, 119, 6, 0.75)';
    ctx.beginPath(); ctx.arc(lx + 4, 14, 3.5, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#334155';
    ctx.fillText('辨识前 (名义)', lx + 12, 18);
    lx += 96;
  }
  ctx.fillStyle = 'rgba(37, 99, 235, 0.85)';
  ctx.beginPath(); ctx.arc(lx + 4, 14, 3.5, 0, Math.PI * 2); ctx.fill();
  ctx.fillStyle = '#334155';
  ctx.fillText('PACE 辨识后', lx + 12, 18);
}

function redrawConvChart() {
  drawChart('chart-conv', {
    x: gConvHist.length > 1 ? gConvHist.map((_, i) => i + 1) : null,
    series: [{ data: gConvHist, color: '#7c3aed', label: '迭代最优 RMSE' }],
    integerX: true,
    empty: '开始拟合后实时显示收敛过程',
    note: gConvHist.length ? `当前 ${gConvHist[gConvHist.length - 1].toFixed(3)}°` : '',
  });
}

/* ---------------- boot ---------------- */
window.addEventListener('resize', () => { redrawTraceChart(); redrawConvChart(); redrawValChart(); });
if ('ResizeObserver' in window) {
  const ro = new ResizeObserver(() => { redrawTraceChart(); redrawConvChart(); redrawValChart(); });
  document.querySelectorAll('.chart-box').forEach(el => ro.observe(el));
}
renderGuide();
pollLoop();
