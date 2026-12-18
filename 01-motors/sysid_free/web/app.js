"use strict"
const $ = sel => document.querySelector(sel)
const owner = crypto.randomUUID()
const esc = x => String(x ?? '').replace(/[&<>"']/g, c => '&#'+c.charCodeAt(0)+';')
const fmt = (v,n=2) => Number.isFinite(v) ? (Math.abs(v)<.5*10**-n ? 0 : v).toFixed(n) : '—'

const desc = {probe:'小幅探测',step:'双向阶跃',validation:'独立验证',check:'幅值验证'}
const shortDesc = {probe:'探测',step:'阶跃',validation:'验证',check:'幅值'}
const gainLabel = {S:'初始',B:'基准',P1:'降刚度',D1:'增阻尼',P2:'增刚度',D2:'降阻尼',V:'验证'}
const cnNames = {
  left_hip_pitch:'左髋俯仰', left_hip_roll:'左髋侧摆', left_hip_yaw:'左髋偏航',
  left_knee:'左膝', left_ankle_pitch:'左踝',
  right_hip_pitch:'右髋俯仰', right_hip_roll:'右髋侧摆', right_hip_yaw:'右髋偏航',
  right_knee:'右膝', right_ankle_pitch:'右踝',
  left_arm_pitch:'左臂俯仰', left_arm_roll:'左臂侧摆', left_arm_yaw:'左臂偏航', left_elbow:'左肘',
  right_arm_pitch:'右臂俯仰', right_arm_roll:'右臂侧摆', right_arm_yaw:'右臂偏航', right_elbow:'右肘',
  head_pitch:'头俯仰', head_roll:'头侧摆'
}
const taskTitle = (g,k) => `${g} · ${desc[k] || k+' 扫频'}`
const shortTask = (g,k) => `${g} ${shortDesc[k] || k+'扫频'}`
const bandLabel = x => x?.band ? `${x.band[0]}–${x.band[1]} Hz` : ''

const html = (sel, markup) => { $(sel).innerHTML = markup }
const dialog = $('dialog')

let s, motors=[], ports=[], matrices={}, rates=[500,1000], defaultRate=500
let device='', scanMap={}, metric=0, hover=null, pending=false, timer=null, lastContact=0, cancelled=false
let exampleCache = {}

const motor = () => motors.find(m=>m.name===s?.motor) || motors[0]
const real = () => s?.mode === 'hardware'
const busy = () => Boolean(s?.busy)
const capturing = () => s?.busy === 'capture'
const tasks = () => matrices[motor()?.actuator] || []
const records = path => `/records/${s.session}/${path}/`
const countDone = (g,k) => (s?.accepted||[]).filter(([a,b])=>a===g&&b===k).length
const portLabel = p => {
  const tag = p.backend === 'dmcan_fd' ? (p.adapter || 'USB2CANFD') : 'USB2CAN'
  const status = p.usable ? tag : (p.access ? '不支持' : '无权限(需99-dmcan.rules)')
  return `${p.device}${p.alias?' ('+p.alias+')':''} · ${status}`
}

const setAlert = msg => { $('#alert').hidden = !msg; $('#alert').textContent = msg || '' }
const setToast = msg => { $('#toast').hidden = !msg; $('#toast').textContent = msg || '' }

function autoPickPort(){
  if(device && ports.some(p=>p.device===device && p.usable)) return
  const first = ports.find(p=>p.usable)
  if(first) device = first.device
}

async function api(op, data={}){
  const ms = ['example','predictions'].includes(op) ? 20000 : op==='scan' ? 8000 : 5000
  const r = await fetch('/api',{
    method:'POST',
    headers:{'Content-Type':'application/json','X-SysID':'bench'},
    body:JSON.stringify({op, version:s?.version, ...data}),
    signal:AbortSignal.timeout(ms)
  })
  const json = await r.json()
  if(!r.ok) throw Error(json.message || '请求失败')
  lastContact = Date.now()
  $('#link').className = 'dot'
  $('#link').textContent = '在线'
  return json
}

function offline(){
  $('#link').className = 'dot off'
  $('#link').textContent = '断线'
  setAlert(capturing() && real()
    ? '与本机服务断线！若电机仍在运动请立即断电/急停。'
    : '无法连接本机服务，请确认终端中 web.py 正在运行。')
}

async function command(op, data={}){
  if(pending && op!=='stop') return
  if(op==='stop') cancelled = true
  if(op==='run') cancelled = false
  pending = true
  try{
    const next = await api(op, data)
    if(!s || next.version >= s.version) update(next, true)
    if(op==='stop' && !s.error) setToast(s.busy ? '已发送停止/失能请求…' : '当前无运行中的动作。')
  }catch(e){
    if(e instanceof TypeError || e.name==='TimeoutError') offline()
    else setAlert(e.message)
  }finally{ pending = false }
}

function update(next, force=false){
  if(next.api_rev !== 2){
    setAlert('检测到端口仍在运行旧版 web.py 后端！请先在旧终端按 Ctrl+C 结束，再重新运行 .venv/bin/python web.py 并刷新页面。')
    return
  }
  const changed = force || !s || next.version !== s.version
  s = next
  if(s.port?.device) device = s.port.device
  if(changed) render()
  else if(s.busy){ renderFitProgress(); renderTelemetry(); draw() }
  clearTimeout(timer)
  if(s.busy) timer = setTimeout(poll, (capturing()||s.busy==='monitor') ? 80 : 400)
}

async function poll(){
  const v = s.version
  try{
    const next = await api('status',{owner:cancelled ? null : owner})
    if(v === s.version) update(next)
  }catch(e){ offline(); timer = setTimeout(poll, 500) }
}

async function ensureExample(){
  if(real() || busy() || s.review || s.points.length) return
  const key = `${s.motor}|${s.plan.group}|${s.plan.kind}`
  if(exampleCache[key]) return
  try{
    const data = await api('example',{motor:s.motor, group:s.plan.group, kind:s.plan.kind})
    exampleCache[key] = data
    if(`${s.motor}|${s.plan.group}|${s.plan.kind}` === key) draw()
  }catch{}
}

function renderModeSwitch(){
  const n = ports.filter(p=>p.usable).length
  html('#modeSwitch', `
    <button data-op="mode-hardware" class="${real()?'active':''}" ${busy()?'disabled':''}>实机${n?` (${n})`:''}</button>
    <button data-op="mode-synthetic" class="${!real()?'active':''}" ${busy()?'disabled':''}>离线模拟</button>
  `)
}

function renderDeviceCard(){
  autoPickPort()
  const m = motor()
  const list = motors.filter(x=>x.bench || x.name===m.name)
  const usable = ports.filter(p=>p.usable)
  const opts = ports.filter(p=>p.usb).map(p=>
    `<option value="${esc(p.device)}" ${p.usable?'':'disabled'} ${p.device===device?'selected':''}>${esc(portLabel(p))}</option>`
  ).join('')
  const mCards = list.map(x=>{
    const sc = scanMap[x.name]
    const bdg = !sc ? '' : !sc.online ? '<span class="badge off">离线</span>'
      : sc.status?.fault ? `<span class="badge err">${esc(sc.status.label)}</span>`
      : `<span class="badge ok">在线 ${fmt(sc.mos_C,0)}°C</span>`
    return `<button data-op="motor-${x.name}" class="m-btn ${x.name===m.name?'active':''}" ${busy()?'disabled':''}>
      <div class="m-main">
        <strong>${x.actuator} ${bdg}</strong>
        <small>${cnNames[x.name]||esc(x.name)} · ${x.limits.p_max}/${x.limits.v_max}/${x.limits.t_max} (${x.ratio}:1)</small>
      </div>
      <div class="m-right"><code>0x${x.tx}/0x${x.rx}</code></div>
    </button>`
  }).join('')

  html('#deviceCard', `
    <div class="card-title">
      <strong>1. 电机与 CAN 通道</strong>
      <button data-op="catalog" class="ghost" ${busy()?'disabled':''}>全部 20 颗</button>
    </div>
    ${real() ? `
      <div class="port-row">
        <select id="portSel" ${busy()?'disabled':''}>
          ${usable.length ? '' : '<option value="">未检测到可用 CAN 通道</option>'}${opts}
        </select>
        <button data-op="ports" title="刷新 CAN 通道" ${busy()?'disabled':''}>刷新</button>
        <button data-op="scan" title="只读 0xCC 扫描在线电机" ${busy()||!device?'disabled':''}>扫描</button>
      </div>
    ` : ''}
    <div class="motor-grid">${mCards}</div>
    ${real() ? `
      <div class="dev-actions">
        <button data-op="inspect" ${busy()||!device?'disabled':''}>读状态</button>
        <button data-op="${s.busy==='monitor'?'stop':'monitor'}" class="${s.busy==='monitor'?'danger':''}" ${(busy()&&s.busy!=='monitor')||!device?'disabled':''}>${s.busy==='monitor'?'停监测':'监测30s'}</button>
        <button data-op="disable_motor" ${busy()||!device?'disabled':''}>发失能</button>
        <button data-op="clear_fault" ${busy()||!device?'disabled':''}>清故障</button>
      </div>
    ` : '<div class="muted" style="margin-top:6px">离线 MuJoCo 模拟（4 倍速回放，无串口访问）</div>'}
  `)
  if($('#portSel')){
    $('#portSel').onchange = e => {
      device = e.target.value
      scanMap = {}
      if(device) command('select',{mode:'hardware', motor:m.name, port:device})
      else renderDeviceCard()
    }
  }
}

function renderTaskCard(){
  const p = s.plan
  const track = s.track || []
  const list = tasks()
  const rows = track.map(([g,k])=>{
    const item = list.find(x=>x.group===g && x.kind===k)
    const n = countDone(g,k)
    const active = p.group===g && p.kind===k
    const amp = item ? (item.band ? bandLabel(item) : `±${fmt(item.amplitude*180/Math.PI,1)}°`) : ''
    return `<div class="task-row ${active?'active':''} ${n>0?'done':''}" data-op="pick-${g}-${k}">
      <div>
        <div class="t-name">${n>0?'✓ ':''}${taskTitle(g,k)}</div>
        <div class="t-meta">${amp} · Kp ${item?.kp ?? '—'} / Kd ${item?.kd ?? '—'}</div>
      </div>
      <span class="t-cnt">${n} 次</span>
    </div>`
  }).join('')

  html('#taskCard', `
    <div class="card-title">
      <strong>2. 波形与采集</strong>
      <div class="row tight">
        <div class="seg small">
          <button data-op="track-fast" class="${s.fast_mode?'active':''}" ${busy()?'disabled':''}>快速4条</button>
          <button data-op="track-standard" class="${!s.fast_mode?'active':''}" ${busy()?'disabled':''}>标准9条</button>
        </div>
        <button data-op="matrix" class="ghost" ${busy()?'disabled':''}>全部</button>
      </div>
    </div>
    <div class="row" style="margin-bottom:6px">
      <span class="muted">采样率</span>
      <select id="rateSel" style="width:155px" ${busy()?'disabled':''}>
        ${rates.map(v=>`<option value="${v}" ${p.rate===v?'selected':''}>${v} Hz${v===500?'（推荐）':''}</option>`).join('')}
      </select>
    </div>
    <div class="task-list">${rows}</div>
    <div class="tune-grid">
      <label>摆幅 (rad)<input id="ampIn" type="number" step="0.02" min="0.02" max="${p.caps.command_rad}" value="${fmt(p.peak,3)}" ${busy()?'disabled':''}></label>
      <label>Kp<input id="kpIn" type="number" step="0.5" min="0.5" max="100" value="${p.kp}" ${busy()?'disabled':''}></label>
      <label>Kd<input id="kdIn" type="number" step="0.02" min="0.01" max="5" value="${p.kd}" ${busy()?'disabled':''}></label>
    </div>
    <div class="run-bar">
      ${capturing()
        ? `<button data-op="stop" class="danger">■ 停止采集 (${esc(s.phase||'运行中')})</button>`
        : `<button data-op="run" class="primary" ${busy()||(real()&&!device)?'disabled':''}>▶ 采集 ${shortTask(p.group,p.kind)} (±${fmt(p.peak*180/Math.PI,1)}°)</button>`}
    </div>
    <label class="opt-check">
      <input id="autoApprove" type="checkbox" ${s.auto_approve?'checked':''} ${busy()?'disabled':''}>
      质检通过后自动采纳并切到下一条
    </label>
  `)
  const applyTune = () => {
    const amp = $('#ampIn')?.valueAsNumber
    const kp = $('#kpIn')?.valueAsNumber
    const kd = $('#kdIn')?.valueAsNumber
    if(Number.isFinite(amp) && Number.isFinite(kp) && Number.isFinite(kd)){
      command('plan',{group:p.group, kind:p.kind, rate:p.rate, amp, kp, kd})
    }
  }
  $('#ampIn').onchange = applyTune
  $('#kpIn').onchange = applyTune
  $('#kdIn').onchange = applyTune
  $('#rateSel').onchange = e => command('plan',{group:p.group, kind:p.kind, rate:+e.target.value})
  $('#autoApprove').onchange = e => command('set_auto_approve',{enabled:e.target.checked})
}

function fitYaml(r){
  const m = motor()
  return `${m.actuator}:  # ${m.name} 0x${m.tx}/0x${m.rx}
  effective_J_total_kgm2: ${r.J.toPrecision(6)}
  effective_b_Nms_per_rad: ${r.b.toPrecision(6)}
  effective_delay_ms: ${r.delay}`
}

function renderFitProgress(){
  const box = $('#fitProg')
  if(!box || s.busy!=='fit' || !s.fit_status) return
  const t = s.fit_status
  const pct = Math.floor(s.progress*100)
  box.innerHTML = `
    <div class="row"><strong>${esc(s.phase)}</strong><span>${pct}% · ${t.candidates}/${t.grid_size}</span></div>
    <progress value="${s.progress}" max="1"></progress>
    <div class="row muted"><span>已用 ${fmt(t.elapsed,0)}s${t.eta!=null?` · 剩约 ${t.eta}s`:''}</span><span>${t.best?`最佳 ${t.best.delay} ms`:esc(t.device)}</span></div>`
}

function renderFitCard(){
  const hasB = countDone('B','step')>0
  const hasP1 = countDone('P1','step')>0
  const hasV = countDone('V','validation')>0
  const r = s.result
  const running = s.busy === 'fit'
  const vRmse = r?.validation?.map(v=>v.q_rmse_rad.toPrecision(3)).join(' / ')

  html('#fitCard', `
    <div class="card-title">
      <strong>3. GPU 联合拟合</strong>
      <span class="muted">已采纳 ${s.accepted.filter(x=>x[1]!=='probe').length} 条</span>
    </div>
    <div class="fit-status">
      <span class="badge ${hasB?'ok':'off'}">${hasB?'✓':'○'} B 阶跃</span>
      <span class="badge ${hasP1?'ok':'off'}">${hasP1?'✓':'○'} P1 阶跃</span>
      <span class="badge ${hasV?'ok':'off'}">${hasV?'✓':'○'} V 验证</span>
    </div>
    <div class="fit-bar">
      <select id="backendSel" ${busy()?'disabled':''}>
        <option value="cuda">RTX GPU</option>
        <option value="cpu">CPU</option>
      </select>
      <button data-op="fit" class="primary" ${busy()||!s.can_fit?'disabled':''}>${running?'拟合中…':'开始拟合'}</button>
      ${!real() ? `<button data-op="demo_fit" ${busy()?'disabled':''}>模拟拟合</button>` : ''}
    </div>
    ${running ? '<div id="fitProg" class="fit-progress"></div>' : ''}
    ${r ? `
      <div class="kpi-mini">
        <div><small>有效惯量 J</small><strong>${r.J.toPrecision(5)}</strong></div>
        <div><small>有效阻尼 b</small><strong>${r.b.toPrecision(5)}</strong></div>
        <div><small>等效延迟</small><strong>${r.delay} ms</strong></div>
        <div><small>V 位置 RMSE</small><strong>${vRmse || '—'} rad</strong></div>
      </div>
      <div class="yaml-pre" id="yamlOut">${esc(fitYaml(r))}</div>
      <div class="row" style="margin-top:8px">
        <button data-op="copy-yaml">复制 YAML</button>
        <a class="btn primary" target="_blank" rel="noopener" href="${records(r.path)}report.html">打开交互报告</a>
      </div>
    ` : ''}
  `)
  if(running) renderFitProgress()
}

function renderTelemetry(){
  const m = motor(), i = s.inspection, st = i?.status
  const lastPt = s.points.at(-1)
  const qRad = s.busy==='monitor' && lastPt ? lastPt[2] : i?.q
  const dqVal = (s.busy==='monitor'||capturing()) && lastPt ? lastPt[3] : i?.dq
  const tauVal = (s.busy==='monitor'||capturing()) && lastPt ? lastPt[4] : i?.tau
  const mosVal = (s.busy==='monitor'||capturing()) && lastPt ? lastPt[5] : i?.mos_C
  const rotVal = (s.busy==='monitor'||capturing()) && lastPt ? lastPt[6] : i?.rotor_C

  const statusTag = !real()
    ? '<span class="pill-tag">离线模拟</span>'
    : s.busy==='inspect' ? '<span class="pill-tag warn">正在读取…</span>'
    : !i ? '<span class="pill-tag warn">未读取（点左侧读状态）</span>'
    : st?.fault ? `<span class="pill-tag err">${esc(st.label)}</span>`
    : `<span class="pill-tag">${esc(st?.label || '正常')}</span>`

  const fwInfo = i?.registers
    ? `固件 ${esc(i.fw_text||i.registers.sw_ver)} · TIMEOUT=${i.registers.TIMEOUT} · CTRL_MODE=${i.registers.CTRL_MODE}`
    : `${m.model} · MIT ${m.limits.p_max}/${m.limits.v_max}/${m.limits.t_max} · ${m.ratio}:1`

  html('#telemetry', `
    <div class="tele-grid">
      <div class="tele-item"><small>角度</small><strong>${qRad!=null?fmt(qRad*180/Math.PI,1):'—'}</strong><span class="unit">° ${qRad!=null?`(${fmt(qRad,3)} rad)`:''}</span></div>
      <div class="tele-item"><small>转速</small><strong>${fmt(dqVal,3)}</strong><span class="unit">rad/s</span></div>
      <div class="tele-item"><small>力矩</small><strong>${fmt(tauVal,3)}</strong><span class="unit">N·m</span></div>
      <div class="tele-item"><small>温度 (MOS/线圈)</small><strong>${mosVal!=null?`${fmt(mosVal,0)}/${fmt(rotVal,0)}`:'—'}</strong><span class="unit">°C</span></div>
    </div>
    <div class="tele-foot">
      <div class="row tight">${statusTag}<span>${fwInfo}</span></div>
      <span>${real() && s.port ? esc(s.port.device) : 'MuJoCo 单轴仿真'} · 0x${m.tx}/0x${m.rx}</span>
    </div>
  `)
}

function renderReviewBar(){
  const r = s.review, p = s.plan, bar = $('#reviewBar')
  bar.hidden = false
  if(r){
    const maxGap = Math.max(r.tx.max_ms||0, r.rx.max_ms||0)
    const p99Gap = Math.max(r.tx.p99_ms||0, r.rx.p99_ms||0)
    bar.innerHTML = `
      <div class="review-row">
        <div class="review-stats">
          <span class="badge ${r.reviewable?'ok':'err'}">${r.reviewable?'✓ 质检通过':'✕ 质检未通过'}</span>
          <span>频率 <b>${fmt(r.tx.hz,0)}/${fmt(r.rx.hz,0)} Hz</b></span>
          <span>帧比 <b>${fmt(r.rx_tx_count_ratio*100,1)}%</b></span>
          <span>P99/Max <b>${fmt(p99Gap,2)}/${fmt(maxGap,2)} ms</b></span>
          <span>峰角 <b>±${fmt((r.q_peak_rad||0)*180/Math.PI,2)}°</b></span>
          ${real()?`<span>失能 <b>${r.disabled?'已确认':'未确认'}</b></span>`:''}
        </div>
        <div class="review-actions">
          <a class="btn" target="_blank" rel="noopener" href="${records(r.path)}report.html">详细图</a>
          <button data-op="reject">丢弃重测</button>
          ${r.reviewable ? '<button data-op="approve" class="primary">✓ 采纳并下一条</button>' : ''}
        </div>
      </div>
      ${(r.warnings?.length||r.reasons?.length) ? `<div class="muted" style="margin-top:6px">${[...(r.warnings||[]),...(r.reasons||[])].map(esc).join(' · ')}</div>` : ''}`
  }else{
    bar.innerHTML = `
      <div class="review-row">
        <div class="review-stats">
          <span>当前波形 <b>${taskTitle(p.group,p.kind)}</b></span>
          <span>时长 <b>${fmt(p.duration,1)} s</b></span>
          <span>摆幅 <b>±${fmt(p.peak*180/Math.PI,2)}°</b> (${fmt(p.peak,3)} rad)</span>
          <span>Kp/Kd <b>${p.kp}/${p.kd}</b></span>
          <span>限幅 <b>±${fmt(p.caps.excursion_rad*180/Math.PI,1)}° / ${p.caps.torque_Nm} Nm</b></span>
        </div>
        <div class="review-actions">
          <button data-op="predict">MuJoCo 惯量预测</button>
        </div>
      </div>`
  }
}

const kinds = [['角度','°',2,2],['速度','rad/s',3,3],['力矩','N·m',4,3],['温度','°C',5,1]]
const valOf = (row,i) => row?.[i]==null ? null : row[i]*(i<=2?180/Math.PI:1)

function chartContext(){
  const monitoring = s.busy==='monitor' || (real() && !s.review && !capturing() && s.points.length>0 && s.points[0][1]==null)
  const hasLive = monitoring || capturing() || Boolean(s.review) || (s.points.length>0)
  const exKey = `${s.motor}|${s.plan.group}|${s.plan.kind}`
  const ex = !real() && !hasLive ? exampleCache[exKey] : null
  const pts = hasLive ? s.points : ex ? ex.points : (s.plan?.wave || [])
  const hasFeedback = hasLive || Boolean(ex)
  return {monitoring, hasLive, hasFeedback, pts, ex}
}

function renderChartHeader(){
  const {monitoring, hasLive, hasFeedback} = chartContext()
  if(!hasFeedback) metric = 0
  $('#chartTitle').textContent = monitoring ? '实时手掰监测 (绝对编码器角度)'
    : capturing() ? `实时采集 · ${taskTitle(s.plan.group,s.plan.kind)}`
    : s.review ? `采集回放 · ${taskTitle(s.plan.group,s.plan.kind)}`
    : `波形预览 · ${taskTitle(s.plan.group,s.plan.kind)}`
  $('#source').className = 'pill-tag' + (capturing()||monitoring ? ' warn' : '')
  $('#source').textContent = monitoring ? (s.busy==='monitor'?'监测中':'监测回放')
    : capturing() ? (s.phase||'采集中')
    : s.review ? (real()?'实机回放':'模拟回放')
    : (real()?'仅预览':'模拟预览')
  html('#metricTabs', kinds.map(([label],i)=>
    `<button data-op="metric-${i}" class="${i===metric?'active':''}" ${!hasFeedback&&i>0?'disabled':''}>${label}</button>`
  ).join(''))
  $('#axis').textContent = `${monitoring && metric===0 ? '编码器绝对角度' : kinds[metric][0]} (${kinds[metric][1]})`
  html('#legend', metric===0 && !monitoring ? `<span class="target">目标</span>${hasFeedback?'<span>反馈</span>':''}`
    : metric===3 ? '<span>MOS</span><span class="target">线圈</span>' : '<span>反馈</span>')
  const dur = monitoring ? 30 : s.plan.duration
  html('#readout', `<span>悬停曲线查看精确数值</span><span>${monitoring?'20 Hz 只读刷新':`${s.plan.rate} Hz · ${fmt(dur,1)} s`}</span>`)
}

const canvas = $('canvas'), ctx = canvas.getContext('2d')
function draw(){
  if(!s) return
  const w = canvas.clientWidth, h = canvas.clientHeight, dpr = window.devicePixelRatio||1
  if(!w || !h) return
  canvas.width = w*dpr; canvas.height = h*dpr; ctx.scale(dpr,dpr)
  const {monitoring, pts} = chartContext()
  const [label,unit,col,digits] = kinds[metric]
  const series = metric===0 ? [1,2] : metric===3 ? [5,6] : [col]
  const end = Math.max(monitoring ? 30 : (s.plan?.duration||6), pts.at(-1)?.[0]||0)
  const l = metric===0 ? 54 : 60, r = w - 20, t = 16, b = h - 30
  const X = v => l + v/end*(r-l)
  const base = metric===3 ? 25 : 0
  let limit = metric===0 ? Math.max(.2, (s.plan?.peak||.02)*180/Math.PI) : metric===3 ? 5 : .01
  for(const p of pts) for(const i of series) if(p[i]!=null) limit = Math.max(limit, Math.abs(valOf(p,i)-base))
  const mag = 10**Math.floor(Math.log10(limit))
  limit = Math.ceil(limit*1.08/mag*2)/2*mag
  const Y = v => t + (1-(v-base)/limit)*(b-t)/2

  const line = (x,y,x1,y1,c,dash=[]) => {
    ctx.strokeStyle=c; ctx.lineWidth=1; ctx.setLineDash(dash); ctx.beginPath(); ctx.moveTo(x,y); ctx.lineTo(x1,y1); ctx.stroke()
  }
  ctx.font = '12.5px ui-monospace, monospace'; ctx.fillStyle = '#6c7e92'; ctx.textAlign = 'right'
  for(let j=-2;j<=2;j++){
    const v = base + j*limit/2, y = Y(v)
    line(l,y,r,y,j?'#e7edf2':'#cdd8e2',j?[3,3]:[])
    ctx.fillText(String(+v.toFixed(3)), l-8, y+4)
  }
  ctx.textAlign = 'center'
  const ticks = w>720 ? 8 : 5
  for(let j=0;j<=ticks;j++){
    const x = l + (r-l)*j/ticks
    line(x,t,x,b,'#e7edf2',[3,3])
    ctx.fillText((j===ticks?fmt(end,1):fmt(end*j/ticks,1))+'s', x, b+20)
  }
  ctx.save(); ctx.beginPath(); ctx.rect(l,t,r-l,b-t); ctx.clip()
  const trace = (i,isTarget) => {
    if(!pts.length || pts[0][i]==null) return
    ctx.beginPath()
    pts.forEach((p,n)=>{ const x=X(p[0]), y=Y(valOf(p,i)); n?ctx.lineTo(x,y):ctx.moveTo(x,y) })
    ctx.strokeStyle = isTarget ? '#df912a' : '#0a8e80'
    ctx.setLineDash(isTarget ? [5,3] : [])
    ctx.lineWidth = isTarget ? 1.6 : 2
    ctx.lineJoin = 'round'; ctx.stroke()
  }
  if(metric===0){ trace(2,false); trace(1,true) }
  else { trace(col,false); if(metric===3) trace(6,true) }
  ctx.restore()

  const tip = $('#tip')
  tip.hidden = true
  if(pts.length && hover!=null){
    const time = Math.max(0, (hover-l)/(r-l)*end)
    const p = pts.reduce((a,q)=>Math.abs(q[0]-time)<Math.abs(a[0]-time)?q:a)
    const x = X(p[0]), j = p[col]==null ? 1 : col
    line(x,t,x,b,'#9ab0bf',[3,3]); ctx.setLineDash([])
    ctx.beginPath(); ctx.arc(x,Y(valOf(p,j)),4,0,Math.PI*2); ctx.fillStyle = j===1?'#df912a':'#0a8e80'; ctx.fill()
    tip.textContent = fmt(p[0],3)+' s\n' + series.filter(i=>p[i]!=null).map(i=>(i===1?'目标':i===6?'线圈':label)+' '+fmt(valOf(p,i),digits)+' '+unit).join('\n')
    tip.hidden = false; tip.style.top = '4px'; tip.style.left = Math.max(l, Math.min(w-tip.offsetWidth-4, x+10))+'px'
  }
}

canvas.onpointermove = e => { hover = e.offsetX; draw() }
canvas.onpointerleave = () => { hover = null; draw() }
new ResizeObserver(draw).observe(canvas)

function render(){
  setAlert(s.error)
  setToast(s.error ? '' : s.notice)
  renderModeSwitch()
  renderDeviceCard()
  renderTaskCard()
  renderFitCard()
  renderTelemetry()
  renderChartHeader()
  renderReviewBar()
  draw()
  ensureExample()
}

function show(title, content){
  $('#dialogTitle').textContent = title
  html('#content', content)
  dialog.showModal()
}

function showMatrix(){
  const list = tasks(), p = s.plan
  const kindsSet = [...new Set(list.map(x=>x.kind))]
  const groupsSet = [...new Set(list.map(x=>x.group))]
  const headers = kindsSet.map(k=>{
    const x = list.find(i=>i.kind===k)
    return `<th>${desc[k]||k+'扫频'}<br><small class="muted">${bandLabel(x)||x.amplitude+' rad'}</small></th>`
  }).join('')
  const rows = groupsSet.map(g=>{
    const x = list.find(i=>i.group===g)
    const cells = kindsSet.map(k=>{
      const item = list.find(i=>i.group===g && i.kind===k)
      if(!item) return '<td>—</td>'
      const n = countDone(g,k)
      const active = p.group===g && p.kind===k
      return `<td><button data-op="pick-${g}-${k}" class="${active?'active':n>=item.repetitions?'complete':''}">${n}/${item.repetitions}</button></td>`
    }).join('')
    return `<tr><td><strong>${g}</strong> · ${gainLabel[g]} <span class="muted">(${x.kp}/${x.kd})</span></td>${cells}</tr>`
  }).join('')
  show(`${motor().actuator} 完整实验矩阵（点击切换波形）`, `<div class="matrix"><table><thead><tr><th>档位 (Kp/Kd)</th>${headers}</tr></thead><tbody>${rows}</tbody></table></div>`)
}

async function click(op){
  if(op==='stop'){ return command('stop') }
  if(op==='mode-hardware'){
    ports = await api('ports')
    autoPickPort()
    if(!device){ setAlert('未检测到可用 USB2CANFD（34b7:6632）或 USB2CAN，请插入并确认 udev 权限后点刷新。'); return }
    return command('select',{mode:'hardware', motor:s.motor, port:device})
  }
  if(op==='mode-synthetic'){
    return command('select',{mode:'synthetic', motor:s.motor})
  }
  if(op.startsWith('motor-')){
    const target = op.slice(6)
    return command('select',{mode:s.mode, motor:target, port:device})
  }
  if(op.startsWith('pick-')){
    const [,g,k] = op.split('-')
    dialog.close()
    return command('plan',{group:g, kind:k, rate:s.plan.rate})
  }
  if(op==='track-fast') return command('set_track',{mode:'fast'})
  if(op==='track-standard') return command('set_track',{mode:'standard'})
  if(op.startsWith('metric-')){ metric = +op.slice(7); renderChartHeader(); draw(); return }
  switch(op){
    case 'ports':
      ports = await api('ports')
      autoPickPort()
      renderModeSwitch(); renderDeviceCard()
      setToast(`已刷新通道：发现 ${ports.filter(p=>p.usable).length} 个可用 CAN 通道`)
      break
    case 'scan':{
      if(!device) return
      setToast('正在只读扫描台架在线电机…')
      const res = await api('scan',{port:device})
      scanMap = {}
      const on = []
      for(const item of res.motors){
        scanMap[item.name] = item
        if(item.online) on.push('0x'+item.tx)
      }
      renderDeviceCard()
      setToast(on.length ? `在线电机：${on.join('、')}` : '未检测到在线电机，请检查供电与 CAN 接线')
      break
    }
    case 'catalog':
      show('选择机器人任意关节电机', `
        <div class="motor-grid" style="max-height:55vh;overflow:auto">
          ${motors.map(x=>`<button data-op="motor-${x.name}" class="m-btn ${x.name===s.motor?'active':''}">
            <div class="m-main"><strong>${x.actuator} · ${cnNames[x.name]||esc(x.name)}</strong><small>${esc(x.name)} · ${x.limits.p_max}/${x.limits.v_max}/${x.limits.t_max}</small></div>
            <code>0x${x.tx}/0x${x.rx}</code>
          </button>`).join('')}
        </div>`)
      break
    case 'matrix': showMatrix(); break
    case 'predict':{
      const {group,kind,rate,caps} = s.plan
      show('MuJoCo 两套惯量假设预测', '<p class="muted">计算中…</p>')
      const rows = await api('predictions',{motor:s.motor, group, kind, rate})
      html('#content', `<div class="pred-grid">${rows.map((x,i)=>`
        <div class="pred-card">
          <h4>${i?'B · 惯量/阻尼 × N²':'A · 惯量/阻尼原值'}</h4>
          <dl class="kv">
            <dt>J / b</dt><dd>${x.J.toPrecision(4)} / ${x.b.toPrecision(4)}</dd>
            <dt>峰值偏移</dt><dd>±${fmt(x.offset*180/Math.PI,2)}° (${fmt(x.offset,4)} rad)</dd>
            <dt>峰值速度</dt><dd>${fmt(x.speed,3)} rad/s</dd>
            <dt>峰值力矩</dt><dd>${fmt(x.torque,4)} Nm (限 ${caps.torque_Nm})</dd>
          </dl>
        </div>`).join('')}</div>`)
      break
    }
    case 'run':
      return command('run',{
        owner,
        group:s.plan.group,
        kind:s.plan.kind,
        rate:s.plan.rate,
        amp:$('#ampIn')?.valueAsNumber,
        kp:$('#kpIn')?.valueAsNumber,
        kd:$('#kdIn')?.valueAsNumber,
      })
    case 'copy-yaml':
      if(navigator.clipboard) await navigator.clipboard.writeText($('#yamlOut')?.textContent || '')
      setToast('已复制 YAML 参数到剪贴板')
      break
    case 'fit':
      return command('fit',{backend:$('#backendSel')?.value || 'cuda'})
    case 'demo_fit':
      return command('demo_fit',{motor:s.motor, backend:$('#backendSel')?.value || 'cuda'})
    case 'reset':
      return command('reset',{keep_device:real(), motor:s.motor, mode:s.mode})
    case 'inspect': case 'monitor': case 'disable_motor': case 'clear_fault': case 'approve': case 'reject':
      return command(op)
  }
}

document.onclick = e => {
  const el = e.target.closest('[data-op]')
  if(!el || el.disabled) return
  if(el.dataset.op.startsWith('motor-') && dialog.open) dialog.close()
  click(el.dataset.op).catch(err=>setAlert(err.message))
}
$('#close').onclick = () => dialog.close()
$('#history').onclick = async () => {
  try{
    const rows = await api('history')
    show('历史实验记录', rows.length
      ? rows.map(r=>`<a class="hist-link" href="${r.url}" target="_blank" rel="noopener">
          <div><strong>${r.source==='hardware'?'实机':'模拟'} · ${esc(r.motor)} · ${esc(r.title)}</strong>${r.summary?`<div class="hist-sum">${esc(r.summary)}</div>`:''}</div>
          <small>${esc(r.session)}</small>
        </a>`).join('')
      : '<p class="muted">暂无历史记录。</p>')
  }catch(e){ setAlert(e.message) }
}

window.addEventListener('keydown', e => {
  if(e.key==='Escape' && (capturing() || s?.busy==='monitor')){
    e.preventDefault(); click('stop')
  }
})
window.addEventListener('pagehide', () => {
  if(real() && (capturing() || s?.busy==='monitor')){
    cancelled = true
    fetch('/api',{method:'POST',keepalive:true,headers:{'Content-Type':'application/json','X-SysID':'bench'},body:'{"op":"stop"}'}).catch(()=>{})
  }
})

async function init(){
  try{
    const data = await api('init')
    if(data.api_rev !== 2){
      setAlert('检测到端口仍在运行旧版 web.py 后端！请先在旧终端按 Ctrl+C 结束，再重新运行 .venv/bin/python web.py 并刷新页面。')
      return
    }
    motors = data.catalog; ports = data.ports; matrices = data.matrices; rates = data.rates; defaultRate = data.default_rate || 500
    autoPickPort()
    update(data.state, true)
  }catch(e){ offline() }
}
setInterval(async()=>{
  if(!s || s.busy || pending || Date.now()-lastContact < 4000) return
  try{
    const st = await api('status')
    if(!pending && st.version !== s.version) update(st)
  }catch{ offline() }
}, 2500)
init()
