/* Pikachu V038 Real-Deploy — Bright Apple Liquid Glass Frontend + MuJoCo XML 3D Renders */
const operator = crypto.randomUUID();
const byId = id => document.getElementById(id);
let LAST_STATE = null;
let refreshPending = false;
let lastGood = 0;
let messageUntil = 0;
let ACTIVE_STAGE = "L0";
let LAST_IMU_STEP = "";
let LAST_L2_JOINT = "";
let LIVE_IMG_TICK = 0;
let MIRROR_PREF = localStorage.getItem("rd.mirrorPref") !== "0";

function onMirrorToggle(v) {
  MIRROR_PREF = !!v;
  localStorage.setItem("rd.mirrorPref", MIRROR_PREF ? "1" : "0");
  if (LAST_STATE?.connected) rtAction({ action: "set_options", mirror_twin: MIRROR_PREF });
}

function renderTwinHints(st) {
  const tw = st?.twin || {};
  const tel = st?.telemetry;
  const port = tw.viser_port || st?.twin_port || 8082;
  const link = byId("link-twin");
  if (link) {
    link.href = `http://127.0.0.1:${port}`;
    if (tw.reachable == null) {
      link.textContent = "3D 孪生 ↗";
      link.title = `打开 3D 数字孪生 (http://127.0.0.1:${port})`;
    } else if (!tw.reachable) {
      link.textContent = "3D 孪生 · 离线 ↗";
      link.title = `孪生未运行，启动命令：python3 digital_twin/launch.py --mode deploy --port ${port}`;
    } else if (tw.mode !== "deploy") {
      link.textContent = "3D 孪生 · 非deploy ↗";
      link.title = `孪生当前为「${tw.mode_label || tw.mode || "未知"}」，需使用 --mode deploy 启动`;
    } else {
      link.textContent = "3D 孪生 · 在线 ↗";
      link.title = tw.estop_active
        ? `孪生在线 · 急停：${tw.estop_reason || "已激活"}`
        : "孪生在线 (deploy 模式)";
    }
  }
  const chk = byId("chk-mirror-twin");
  if (chk) {
    if (!tel) {
      chk.checked = MIRROR_PREF;
      chk.disabled = false;
      chk.title = "连接非孪生目标后自动同步实时姿态到 3D 孪生";
    } else {
      chk.checked = !!tel.mirror_twin;
      chk.disabled = tel.target === "twin";
      chk.title = tel.target === "twin" ? "当前目标即孪生仿真，无需镜像" : "";
    }
  }
}

async function api(path, body = null) {
  const opts = body === null
    ? { method: "GET" }
    : { method: "POST", headers: { "Content-Type": "application/json", "X-Operator": operator }, body: JSON.stringify(body) };
  opts.signal = AbortSignal.timeout(body === null ? 1800 : 35000);
  const resp = await fetch(path, opts);
  const data = await resp.json();
  if (!resp.ok || data.ok === false) {
    throw new Error(data.error || `HTTP ${resp.status}`);
  }
  return data;
}

function toast(msg, isErr = false) {
  messageUntil = Date.now() + 3000;
  const el = document.getElementById("msg-text");
  el.textContent = msg;
  el.style.color = isErr ? "#be123c" : "#152238";
}

async function connectTarget() {
  const target = document.getElementById("sel-target").value;
  const twin_port = +document.getElementById("inp-twin-port").value || 8082;
  if (target === "real" && !confirm("即将连接实体机器人并发送失能指令。请确认吊架承重、物理急停就绪、无其他控制程序。")) return;
  const deploy_mode = byId("l4-mode")?.value || "full";
  const servo_mode = byId("l4-servo")?.value || byId("l0-servo")?.value || "full";
  const mirror_twin = !["twin", "twin-limits"].includes(target) && MIRROR_PREF && !!LAST_STATE?.twin?.reachable && !LAST_STATE.twin.deploy_sim_open;
  toast("连接中，请等待设备反馈…");
  byId("btn-connect").disabled = true;
  try {
    await api("/api/connect", { target, twin_port, deploy_mode, servo_mode, mirror_twin });
    toast(`已连接 target=${target}（默认 IDLE 只读安全态）`);
    refresh();
  } catch (e) {
    toast("连接失败: " + e.message, true);
  } finally { byId("btn-connect").disabled = false; }
}

async function quickConnectL0(target) {
  document.getElementById("sel-target").value = target;
  await connectTarget();
}

async function disconnectTarget() {
  try {
    await api("/api/disconnect", {});
    toast("已安全断开并发送失能指令");
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function changeBundle(bundleId) {
  if (!bundleId) return;
  try {
    const res = await api("/api/bundle", { bundle: bundleId });
    toast(`已切换模型包：${res.bundle_id}`);
    refresh();
  } catch (e) {
    toast("切换模型失败: " + e.message, true);
    refresh();
  }
}

function showStage(stage) {
  ACTIVE_STAGE = stage;
  const shadow = byId("shadow-step");
  if (stage === "L1") byId("l1-shadow").append(shadow);
  else byId("handoff-step").before(shadow);
  document.querySelectorAll("#stepper li").forEach(li => li.classList.toggle("active", li.dataset.stage === stage));
  document.querySelectorAll(".panel").forEach(p => p.classList.toggle("active", p.dataset.panel === stage));
}

async function setStage(stage) {
  try {
    await api("/api/stage", { stage });
    showStage(stage);
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function triggerEstop(reason = "Web 界面点击紧急急停") {
  try {
    const res = await api("/api/estop", { reason });
    toast(`■ 紧急急停已生效 · 耗时 ${res.latency_ms} ms`, true);
    refresh();
  } catch (e) {
    toast("急停请求异常: " + e.message, true);
  }
}

async function clearEstop() {
  try {
    await api("/api/clear_estop", {});
    toast("已解除急停锁存，回到 IDLE");
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function runL0Audit(onlyRehearsal = false) {
  try {
    toast(onlyRehearsal ? "正在本机演练吊装、行走、停车和急停…" : "正在运行完整 L0 审计与演练…");
    await api(onlyRehearsal ? "/api/l0/rehearsal" : "/api/l0/run", {});
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function runL1Scan() {
  try {
    await api("/api/l1/scan", {});
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function servoHoldZero() {
  try {
    await api("/api/l1/servo_zero", {});
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function imuAct(action) {
  const step_id = LAST_STATE?.imu_align?.current_step?.id || "level";
  try {
    await api("/api/l1/imu_align", { action, step_id });
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function l2Act(action, arg = null) {
  const joint = action === "select" ? arg : (LAST_STATE?.l2?.active_joint || "left_hip_pitch");
  const payload = { action, joint };
  if (action === "confirm") payload.passed = !!arg;
  try {
    await api("/api/l2/action", payload);
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function l2ServoScale() {
  const joint = LAST_STATE?.l2?.active_joint || "head_yaw";
  const known_angle_deg = +document.getElementById("inp-servo-angle").value || 0;
  try {
    await api("/api/l2/action", { action: "servo_scale_point", joint, known_angle_deg });
    toast(`已采样 ${joint} @ ${known_angle_deg}°`);
    refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

let sampling = false;
let lastReport;
const degrees = value => value == null ? "—" : value + "°";

function changeMode(mode) {
  byId("l0-mode").value = byId("l4-mode").value = mode;
  if (LAST_STATE?.connected) return rtAction({action:"set_options", deploy_mode:mode});
}

function changeServo(mode) {
  byId("l0-servo").value = byId("l4-servo").value = mode;
  if (LAST_STATE?.connected) return rtAction({action:"set_options", servo_mode:mode});
}

async function saveAcceptance() {
  byId("btn-stamp").disabled = true;
  try {
    await api("/api/stamp/generate", {});
    toast("本次验收已保存，可进入 L4");
  } catch (e) { toast(e.message, true); }
  finally { refresh(); }
}

function renderShadowEval(sh) {
  if (sampling || lastReport === sh?.file) return;
  lastReport = sh?.file;
  const summary = byId("l4-shadow-summary");
  const table = byId("tbl-l4-shadow");
  byId("shadow-detail").hidden = !sh;
  table.replaceChildren();
  if (!sh) {
    summary.textContent = "当前连接和姿态尚未评估";
    return;
  }
  const shLabel = sh.posture === "crawl" ? "四足" : (sh.posture === "getup" ? "开机 (Getup)" : "双足");
  summary.innerHTML = `<span class="check-tag ${sh.verdict.toLowerCase()}">${sh.verdict}</span>
    <b>${shLabel} · ${sh.headline}</b>
    <div class="report-metrics">
      <span>有效策略帧 <b>${sh.valid_frames} / ${sh.num_frames}</b></span>
      <span>启动目标变化 <b>${degrees(sh.startup_deg)}</b></span>
      <span>稳态目标变化 <b>${degrees(sh.max_jitter_deg)}</b></span>
      <span>实测帧间变化 <b>${degrees(sh.measured_step_deg)}</b></span>
    </div>
    <div class="hint">${sh.duration_s} 秒 · 有效帧平均偏差 ${degrees(sh.mean_abs_delta_deg)} · 重力 [${sh.grav_b.join(", ")}]</div>`;
  for (const check of sh.checks) {
    const line = document.createElement("div");
    line.className = check.status === "fail" ? "txt-red" : check.status === "warn" ? "txt-warn" : "hint";
    line.textContent = check.name + " · " + check.detail;
    summary.append(line);
  }
  const file = document.createElement("code");
  file.textContent = sh.file;
  summary.append(file);
  table.innerHTML = `<thead><tr><th>关节</th><th>实测均值</th><th>静态参考</th><th>策略均值</th><th>最大偏差</th>
    <th>启动变化</th><th>稳态变化</th><th>实测变化</th><th>实测越界</th></tr></thead><tbody>` +
    sh.per_joint.map(j => `<tr class="${j.status === "fail" ? "txt-red" : j.status === "warn" ? "txt-warn" : ""}">
      <td>${j.zh_name}</td>${[j.q_real_deg, j.q_ref_deg, j.q_target_deg, j.delta_deg, j.startup_deg,
        j.jitter_deg, j.measured_step_deg, j.over_limit_deg].map(v => "<td>" + degrees(v) + "</td>").join("")}</tr>`).join("") + "</tbody>";
}

async function runShadowEval(posture) {
  if (sampling) return;
  sampling = true;
  lastReport = null;
  for (const id of ["btn-shadow-getup", "btn-shadow-biped", "btn-shadow-crawl"]) {
    const b = byId(id);
    if (b) b.disabled = true;
  }
  byId("shadow-detail").hidden = true;
  byId("l4-shadow-summary").textContent = "采样中 · 请保持姿态，约需 2 秒…";
  try {
    const res = await api("/api/runtime/action", {action:"shadow_eval", posture, duration_s:2});
    sampling = false;
    renderShadowEval(res.shadow_eval);
  } catch (e) {
    lastReport = undefined;
    byId("l4-shadow-summary").textContent = "评估中止 · " + e.message;
    toast(e.message, true);
  } finally { sampling = false; refresh(); }
}

async function rtAction(payload) {
  try {
    return await api("/api/runtime/action", payload);
  } catch (e) {
    toast(e.message, true);
  } finally { refresh(); }
}

function renderWorkflow(st) {
  const t = st.telemetry;
  const f = t?.fsm;
  const real = !!t?.is_real_hardware;
  const idle = f?.state === "IDLE";
  const hold = f?.state === "STAND_UP";
  const running = f?.state === "RL_POLICY";
  const crawl = f?.pose_name?.startsWith("crawl");
  const prone = f?.pose_name === "prone";
  const atPose = hold && f.stand_progress >= 1;
  const allowed = st.l3.safety_confirmed;
  const limit = idle ? [] : t?.joints.filter(j => !j.unmounted && j.margin_deg < 0) || [];
  const worst = t?.joints.filter(j => !j.is_servo).sort((a,b) => Math.abs(b.err_deg) - Math.abs(a.err_deg))[0];
  const devices = real && st.l1 ? [...st.l1.dm_issues, ...st.l1.servo_issues] : [];
  if (real && !st.l1?.imu.ok) devices.push("IMU 未就绪");
  if (real && t.disable_error) devices.unshift(t.disable_error);
  byId("l4-rescan").hidden = !(st.root && real && idle && devices.length);
  byId("l4-rescan").disabled = sampling;
  const caps = t?.deploy_capabilities || {};
  const ext = t?.extended || {};
  const allowCrawl = t ? (caps.allow_crawl !== false) : true;
  const allowBiped = t ? (caps.allow_biped !== false) : true;
  const allowPower = t ? (caps.allow_power === true) : false;
  const hasGetupModel = !!(ext.available_models?.getup_getdown || ext.available_models?.getup);
  const mismatch = prone ? !(allowPower && hasGetupModel) : (crawl ? !allowCrawl : !allowBiped);
  byId("stop-budget").hidden = true;
  byId("l3-quad").hidden = real;
  byId("l3-finish").hidden = !real;
  byId("btn-stop-test").disabled = f?.state !== "DAMPING" || !!f?.micro_step;
  byId("btn-stamp").disabled = !(real && allowed && atPose && !crawl && st.l3.summary?.ok &&
    f.pose_max_err_deg <= f.pose_tol_deg && !st.stamp.ok);
  byId("btn-to-l4").disabled = !st.stamp.ok;
  byId("stamp-note").textContent = st.stamp.ok ? "已验收，进入 L4 后仍需手动接管。" :
    "完成所有微动后重新进入纯阻尼，再做双足低刚度保持。到位后保存验收。";
  byId("sim-handoff").hidden = !t || real;
  byId("l4-context").textContent = real ? "实机 · 手动接管 · 保持吊装与独立急停就绪" :
    t ? "仿真 · 可先做影子评估，再手动接管或试用自动接管" : "请先在顶栏选择目标并连接";
  byId("l4-servo-note").textContent = !t ? "连接前可选择模式，使能后锁定。" :
    t.servo_mode === "full" ? "3 颗舵机（头偏航 / 尾俯仰 / 尾偏航）：静态保持平滑到位（80ms），RL 实时跟随（25ms）；阻尼 / RT / 急停立即断扭矩。" :
    t.servo_mode === "hold_zero" ? "舵机无力矩，策略观测使用默认角。" :
    "舵机无力矩，仅采集实时反馈。";
  const holdLabel = prone ? "平趴" : (crawl ? "四足" : "双足");
  byId("pose-readiness").textContent = !t ? "等待连接" : hold && f.settle_remaining_s > 0 ?
    `从当前姿态平滑接入 · 剩余 ${f.settle_remaining_s.toFixed(1)} 秒，随后开始${holdLabel}过渡` : hold ?
    `${holdLabel}过渡 ${Math.round(f.stand_progress * 100)}% · 到位误差 ${f.pose_max_err_deg}° / ${f.pose_tol_deg}° · 当前最大跟踪偏差 ${worst.zh_name} ${Math.abs(worst.err_deg)}°` :
    running ? "当前策略 · " + t.active_policy : real && idle ? "仅评估可直接前往第 3 步。静态保持前先确认现场并使能电机（阻尼状态）。" : f.state;
  byId("pose-limits").textContent = devices.length ? "有源操作已拦截 · " + devices[0] :
    limit.map(j => j.zh_name + " 超 XML 限位 " + Math.abs(j.margin_deg) + "°").join(" · ");
  const poseLabel = prone ? "开机(Getup→四足)" : (crawl ? "四足" : "双足");
  const rlBtnLabel = prone ? "B" : (crawl ? "A" : "Y");
  let reason = "";
  if (!t) reason = "等待连接";
  else if (running) reason = real ? "已接管 · 全程按住 RB，松手触发急停 · X 切换双足/四足 · 四足态按 B 关机" : "仿真策略运行中 · X 切换双足/四足 · 四足态按 B 关机";
  else if (sampling) reason = "请等待采样结束";
  else if (real && devices.length) reason = devices[0];
  else if (real && !allowed) reason = "请先确认现场防护";
  else if (!atPose) reason = "等待静态保持就位";
  else if (mismatch) reason = prone ? "当前模式未开启开关机或模型包缺少 Getup 模型（请切换至 4.+开关机 及以上）" : "当前模式与保持姿态不同，请选择对应姿态";
  else if (real && f.pose_max_err_deg > f.pose_tol_deg) reason = "静态误差超限，请排查支撑和零位";
  else if (real && !t.gamepad.link_healthy) reason = t.gamepad.error || "等待验证手柄链路";
  else if (real && !t.deadman_held) reason = `请先持续按住 RB（${poseLabel}到位后按住 RB 再按 ${rlBtnLabel} 可直接进入）`;
  else if (real && (t.blackbox.saving || t.blackbox.error)) reason = "请等待日志保存或处理错误";
  byId("rl-reason").textContent = reason || (real ? `已就绪：按住 RB 后按 ${rlBtnLabel}（或点击按钮）进入${poseLabel}，全程按住 RB` : `静态保持已就绪：可按 ${rlBtnLabel} 或点击按钮进入${poseLabel}`);
  for (const pose of ["biped","crawl","prone"]) {
    const match = pose === "prone" ? !!prone : ((pose === "crawl") === !!crawl && !prone);
    const compatible = pose === "prone" ? (allowPower && hasGetupModel) : (pose === "crawl" ? allowCrawl : allowBiped);
    const shKey = pose === "prone" ? "getup" : pose;
    const rlKey = pose === "prone" ? "getup" : pose;
    const shBtn = byId("btn-shadow-" + shKey);
    if (shBtn) {
      const shReady = pose === "prone" ? hasGetupModel : true;
      shBtn.disabled = sampling || !shReady || !(idle || (f?.state === "DAMPING" && !f.micro_step) || (atPose && match));
    }
    const l4RlBtn = byId("btn-l4-rl-" + rlKey);
    if (l4RlBtn) l4RlBtn.disabled = !!reason || !match;
    const l0RlBtn = byId("btn-l0-rl-" + rlKey);
    if (l0RlBtn) l0RlBtn.disabled = !atPose || !match || !compatible;
    const stBtn = byId("l4-static-" + pose);
    if (stBtn) stBtn.disabled ||= !compatible || sampling || running || (hold && match && !atPose) || !!devices.length;
  }
  byId("l4-damping").disabled ||= sampling || !!devices.length;
  document.querySelectorAll('[onclick*="auto_enter_rl"]').forEach(b => {
    b.hidden = real;
    const oc = b.getAttribute("onclick");
    const okMode = oc.includes("prone") ? (allowPower && hasGetupModel) : (oc.includes("crawl") ? allowCrawl : allowBiped);
    b.disabled ||= running || sampling || !okMode;
  });
  renderExtendedPanel(st);
  if (!t) {
    byId("l4-rec-status").textContent = "日志待机";
    byId("btn-rec-toggle").textContent = "开始记录日志";
    byId("rule-list").replaceChildren();
    byId("arbiter-stats").textContent = "等待连接";
    renderGamepadSvg(null);
  }
  renderShadowEval(st.shadow_eval);
}

const DPAD_ARROW = { up: "↑", down: "↓", left: "←", right: "→" };

function triggerMotionSkill(code) {
  return rtAction({ action: "trigger_motion", skill: code });
}

function renderExtendedPanel(st) {
  const t = st.telemetry;
  const f = t?.fsm;
  const running = f?.state === "RL_POLICY" && !t?.safety_policy?.latched;
  const caps = t?.deploy_capabilities || {};
  const ext = t?.extended || {};
  const activeMode = ext.active_mode || t?.active_policy || "";
  const isShutdown = !!ext.is_shutdown_damped || activeMode === "shutdown";
  const busyPower = ["getdown", "getup", "recovery", "prone"].includes(activeMode) || !!ext.pending_shutdown;
  const inTrans = activeMode === "transition_down" || activeMode === "transition_up";
  const hasExt = !!ext.has_extended;

  const chip = byId("ext-mode-chip");
  if (chip) {
    chip.textContent = !t ? "未连接" : `${caps.label || t.deploy_mode} · ${hasExt ? "V5 9模型就绪" : "当前包无扩展模型"}`;
    chip.className = "chip " + (!t ? "" : hasExt ? "chip-ok" : "chip-warn");
  }
  const statusLine = byId("ext-status-line");
  if (statusLine && t) {
    const pct = ext.progress ? ` (${Math.round(ext.progress * 100)}%)` : "";
    statusLine.textContent = ext.active_skill_label
      ? `正在执行：${ext.active_skill_label}${pct} · ${t.policy_note || ""}`
      : (t.policy_note || "接入 RL 策略后可按增量模式触发姿态转换、B 键开关机、表演动作或倒地恢复");
  }

  const canPosture = running && !busyPower && !isShutdown && !inTrans && (
    (["crawl", "motion_crawl"].includes(activeMode) && !!caps.allow_up) ||
    (["biped", "motion_biped"].includes(activeMode) && !!caps.allow_down)
  );
  const proneReady = f?.state === "STAND_UP" && f?.pose_name === "prone" && f?.stand_progress >= 1 && !t?.safety_policy?.latched;
  const canStartupFromProne = proneReady && !!caps.allow_power && !!(ext.available_models?.getup_getdown || ext.available_models?.getup);
  const canStartupFromShutdown = running && isShutdown && !!caps.allow_power && !!(ext.available_models?.getup_getdown || ext.available_models?.getup) && !busyPower;
  const canShutdownFromCrawl = running && ["crawl", "motion_crawl"].includes(activeMode) && !!caps.allow_power && !!ext.available_models?.getup_getdown && !busyPower && !inTrans;
  const canPower = canStartupFromProne || canStartupFromShutdown || canShutdownFromCrawl;
  const powerLabel = (canStartupFromProne || isShutdown || !running) ? "B · 开机起身 (Getup→四足)" : "B · 关机趴下";
  const powerTitle = (running && ["biped", "motion_biped"].includes(activeMode))
    ? "仅四足态允许按 B 关机，请先按 X 切回四足"
    : "未开机按 B 执行开机起身并自动进四足；四足态按 B 执行关机趴下";
  const canRecovery = f?.state === "RL_POLICY" && !!caps.allow_recovery && !!ext.available_models?.recovery && !!ext.available_models?.getup && !busyPower;
  const canStopMotion = running && !!ext.is_motion_active;

  for (const id of ["btn-ext-posture", "btn-l0-toggle-posture"]) {
    const b = byId(id);
    if (b) b.disabled = !canPosture;
  }
  for (const id of ["btn-ext-power", "btn-l0-power"]) {
    const b = byId(id);
    if (b) {
      b.disabled = !canPower;
      b.textContent = powerLabel;
      b.title = powerTitle;
    }
  }
  for (const id of ["btn-ext-recovery", "btn-l0-recovery"]) {
    const b = byId(id);
    if (b) b.disabled = !canRecovery;
  }
  const stopBtn = byId("btn-ext-stop-motion");
  if (stopBtn) stopBtn.disabled = !canStopMotion;

  const catalog = st.skills_catalog || {};
  const bindings = t?.gamepad?.motion_bindings || st.gamepad_motion_bindings || {};
  for (const group of ["biped", "crawl"]) {
    const grid = byId("motion-grid-" + group);
    if (!grid) continue;
    const skills = catalog[group] || [];
    const groupAllowed = group === "biped" ? !!caps.allow_motion_biped : !!caps.allow_motion_crawl;
    const modelReady = group === "biped" ? !!ext.available_models?.motion_biped : !!ext.available_models?.motion_crawl;
    const postureMatch = group === "biped"
      ? ["biped", "motion_biped"].includes(activeMode)
      : ["crawl", "motion_crawl"].includes(activeMode);
    const hintEl = byId(`ext-${group}-hint`);
    if (hintEl) {
      hintEl.textContent = !t ? "连接后可用"
        : !modelReady ? "当前模型包无此扩展模型"
        : !groupAllowed ? "请切换至「5. +四足双足表演动作」或更高模式"
        : !running ? "等待接入 RL 策略"
        : !postureMatch ? `当前为 ${activeMode}，姿态隔离中`
        : "就绪 · 可点击或按手柄方向键 ↑↓←→";
    }
    const dirByCode = {};
    const bTbl = bindings[group] || {};
    for (const dir of ["up", "down", "left", "right"]) {
      if (bTbl[dir]) dirByCode[bTbl[dir]] = DPAD_ARROW[dir];
    }
    grid.innerHTML = skills.map(sk => {
      const isActive = running && ext.active_skill_code === sk.code;
      const disabled = !(running && groupAllowed && modelReady && postureMatch && !busyPower && !isShutdown && !inTrans);
      const arrow = dirByCode[sk.code] ? `<span class="dpad-tag">${dirByCode[sk.code]}</span>` : "";
      const pctTxt = isActive ? ` · ${Math.round((ext.progress || 0) * 100)}%` : "";
      return `<button class="btn btn-sm motion-btn ${isActive ? "active" : ""}" ${disabled ? "disabled" : ""} onclick="triggerMotionSkill('${sk.code}')" title="${sk.code} (${sk.name}, ${sk.duration_s}s)"><span>${sk.label_zh}${pctTxt}</span>${arrow}</button>`;
    }).join("");
  }
}

function walkBriefly(reverse = false) {
  return rtAction({ action: "walk_briefly", reverse });
}

async function runMicroStep() {
  const joint = document.getElementById("sel-micro-joint").value;
  await rtAction({ action: "micro_step", joint });
}

async function toggleRecording() {
  const bb = LAST_STATE?.telemetry?.blackbox;
  const rec = bb?.recording || bb?.error || bb?.saving;
  await rtAction({ action: rec ? "record_stop" : "record_start", tag: ACTIVE_STAGE.toLowerCase() });
}

async function replayToTwin(file) {
  try {
    const res = await api("/api/recording/replay_twin", { file });
    toast(res.twin_pushed ? "日志末帧已推送孪生" : "推送失败，请检查孪生端口及占用", !res.twin_pushed);
  } catch (e) {
    toast(e.message, true);
  }
}

// ---------------------------------------------------------------------------
// Bright Apple-Style Gamepad Visualizer
// ---------------------------------------------------------------------------
function renderGamepadSvg(gp, elId = "gp-svg") {
  const svg = document.getElementById(elId);
  if (!svg) return;
  const conn = !!gp?.connected;
  const axes = gp?.axes || [0, 0, 0, 0];
  const btns = gp?.buttons || [];
  const dpad = gp?.dpad || {
    up: (axes[7] || 0) < -0.5,
    down: (axes[7] || 0) > 0.5,
    left: (axes[6] || 0) < -0.5,
    right: (axes[6] || 0) > 0.5,
  };
  const lx = 90 + (axes[0] || 0) * 16, ly = 96 + (axes[1] || 0) * 16;
  const rx = 290 + (axes[2] || 0) * 16, ry = 96 + (axes[3] || 0) * 16;
  const col = (idx, activeCol = "#007aff") => btns[idx] ? activeCol : "#dbe5f3";
  const txtCol = (idx) => btns[idx] ? "#ffffff" : "#2c3e58";
  const dCol = (dir) => (conn && dpad[dir]) ? "#007aff" : "#dbe5f3";
  const dTxt = (dir) => (conn && dpad[dir]) ? "#ffffff" : "#2c3e58";

  svg.innerHTML = `
    <rect x="24" y="38" width="332" height="122" rx="46" fill="#f8fbff" stroke="${conn ? "#16a34a" : "#94a3b8"}" stroke-width="2.5"/>
    <rect x="44" y="14" width="60" height="20" rx="7" fill="${col(8, "#e11d48")}"/>
    <text x="74" y="28" fill="${txtCol(8)}" font-size="11" font-weight="700" text-anchor="middle">LT 急停</text>
    <rect x="112" y="14" width="50" height="20" rx="7" fill="${col(6)}"/>
    <text x="137" y="28" fill="${txtCol(6)}" font-size="11" font-weight="700" text-anchor="middle">LB</text>
    <rect x="218" y="14" width="52" height="20" rx="7" fill="${col(7, "#16a34a")}"/>
    <text x="244" y="28" fill="${txtCol(7)}" font-size="11" font-weight="700" text-anchor="middle">RB 握持</text>
    <rect x="276" y="14" width="60" height="20" rx="7" fill="${col(9, "#e11d48")}"/>
    <text x="306" y="28" fill="${txtCol(9)}" font-size="11" font-weight="700" text-anchor="middle">RT 阻尼</text>
    <circle cx="90" cy="96" r="24" fill="#eaf1fb" stroke="#b9c8df" stroke-width="1.5"/>
    <circle cx="${lx.toFixed(1)}" cy="${ly.toFixed(1)}" r="10" fill="${conn ? "#007aff" : "#94a3b8"}"/>
    <rect x="148" y="64" width="16" height="18" rx="4" fill="${dCol("up")}"/><text x="156" y="77" fill="${dTxt("up")}" font-size="10" font-weight="700" text-anchor="middle">↑</text>
    <rect x="148" y="102" width="16" height="18" rx="4" fill="${dCol("down")}"/><text x="156" y="115" fill="${dTxt("down")}" font-size="10" font-weight="700" text-anchor="middle">↓</text>
    <rect x="129" y="83" width="18" height="18" rx="4" fill="${dCol("left")}"/><text x="138" y="96" fill="${dTxt("left")}" font-size="10" font-weight="700" text-anchor="middle">←</text>
    <rect x="165" y="83" width="18" height="18" rx="4" fill="${dCol("right")}"/><text x="174" y="96" fill="${dTxt("right")}" font-size="10" font-weight="700" text-anchor="middle">→</text>
    <rect x="148" y="83" width="16" height="18" rx="2" fill="#e2e8f0"/>
    <circle cx="290" cy="96" r="24" fill="#eaf1fb" stroke="#b9c8df" stroke-width="1.5"/>
    <circle cx="${rx.toFixed(1)}" cy="${ry.toFixed(1)}" r="10" fill="${conn ? "#007aff" : "#94a3b8"}"/>
    <circle cx="222" cy="70" r="10" fill="${col(4, "#2563eb")}"/><text x="222" y="74" fill="${txtCol(4)}" font-size="10" font-weight="700" text-anchor="middle">Y</text>
    <circle cx="201" cy="91" r="10" fill="${col(3, "#7c3aed")}"/><text x="201" y="95" fill="${txtCol(3)}" font-size="10" font-weight="700" text-anchor="middle">X</text>
    <circle cx="243" cy="91" r="10" fill="${col(1, "#d97706")}"/><text x="243" y="95" fill="${txtCol(1)}" font-size="10" font-weight="700" text-anchor="middle">B</text>
    <circle cx="222" cy="112" r="10" fill="${col(0, "#16a34a")}"/><text x="222" y="116" fill="${txtCol(0)}" font-size="10" font-weight="700" text-anchor="middle">A</text>
    <text x="190" y="178" fill="${conn ? "#15803d" : "#be123c"}" font-size="12.5" font-weight="700" text-anchor="middle">${conn ? (gp.name || "手柄在线") : "未检测到手柄 · 断连时将立即关闭电机使能"}</text>
  `;
}

// ---------------------------------------------------------------------------
// Stroke Gauge Bar (L2)
// ---------------------------------------------------------------------------
function updateL2StrokeBar(d) {
  const [xLo, xHi] = d.jnt_range_deg;
  const [sLo, sHi] = d.soft_limit_deg;
  const span = Math.max(1e-3, xHi - xLo);
  const pct = deg => Math.max(0, Math.min(100, ((deg - xLo) / span) * 100));

  document.getElementById("l2-range-text").textContent =
    `XML 限位 [${xLo}°, ${xHi}°]`;
  document.getElementById("l2-cur-deg").textContent = d.calibrated === false ? "当前待标定，请查看原始计数" : `当前 ${d.q_deg.toFixed(2)}°`;

  const softEl = document.getElementById("l2-stroke-soft");
  softEl.style.left = pct(sLo) + "%";
  softEl.style.width = Math.max(1, pct(sHi) - pct(sLo)) + "%";

  const rec = d.record || {};
  const measEl = document.getElementById("l2-stroke-meas");
  if (rec.meas_low_deg !== undefined && rec.meas_high_deg !== undefined) {
    const a = Math.min(rec.meas_low_deg, rec.meas_high_deg);
    const b = Math.max(rec.meas_low_deg, rec.meas_high_deg);
    measEl.style.display = "block";
    measEl.style.left = pct(a) + "%";
    measEl.style.width = Math.max(1, pct(b) - pct(a)) + "%";
  } else {
    measEl.style.display = "none";
  }
  document.getElementById("l2-stroke-needle").style.left = pct(d.q_deg) + "%";
}

function renderJointTable(elId, joints, includeLimits = false) {
  const el = document.getElementById(elId);
  if (!el) return;
  if (!joints || !joints.length) {
    el.innerHTML = `<tr><td class="hint">尚未连接目标，请先点击顶栏「连接」</td></tr>`;
    return;
  }
  const head = includeLimits
    ? `<tr><th>ID</th><th>关节</th><th>目标°</th><th>实测°</th><th>误差°</th><th>力矩%</th><th>MOS°C</th><th>余量°</th><th>状态</th></tr>`
    : `<tr><th>ID</th><th>关节</th><th>型号</th><th>实测°</th><th>目标°</th><th>速度</th><th>力矩 Nm</th><th>MOS°C</th><th>在线</th></tr>`;
  const rows = joints.map(j => {
    const target = (j.unmounted || j.passive) ? "—" : j.q_des_deg.toFixed(1);
    const actual = j.unmounted ? "未安装" : j.calibrated === false ? "待标定" : j.q_deg.toFixed(1);
    const errCls = Math.abs(j.err_deg) > 10 ? "txt-red" : (Math.abs(j.err_deg) > 5 ? "txt-warn" : "");
    const mCls = j.margin_deg < 3 ? "txt-red" : (j.margin_deg < 8 ? "txt-warn" : "txt-ok");
    if (includeLimits) {
      return `<tr><td>${j.id_label}</td><td>${j.zh_name}</td><td>${target}</td><td>${actual}</td><td class="${errCls}">${j.passive ? "—" : j.err_deg.toFixed(1)}</td><td>${j.effort_pct.toFixed(0)}%</td><td>${j.t_mos.toFixed(1)}</td><td class="${mCls}">${j.margin_deg.toFixed(1)}</td><td class="${j.online ? "txt-ok" : "txt-red"}">${j.online ? "OK" : "OFF"}</td></tr>`;
    }
    return `<tr><td>${j.id_label}</td><td>${j.zh_name}</td><td>${j.actuator}</td><td>${actual}</td><td>${target}</td><td>${j.dq.toFixed(2)}</td><td>${j.tau.toFixed(2)}</td><td>${j.t_mos.toFixed(1)}</td><td class="${j.online ? "txt-ok" : "txt-red"}">${j.online ? "ON" : "OFF"}</td></tr>`;
  }).join("");
  el.innerHTML = head + rows;
}

function render(st) {
  if (!LAST_STATE) {
    byId("inp-twin-port").value = st.twin_port;
    if (st.preselect_real) byId("sel-target").value = "real";
  }
  if (ACTIVE_STAGE !== st.stage) showStage(st.stage);
  LAST_STATE = st;
  LIVE_IMG_TICK += 1;

  document.getElementById("bundle-sub").textContent = `${st.bundle_id} · ${st.low_level_freq_hz} Hz 底层 / ${st.policy_freq_hz} Hz 策略 · 同源部署引擎`;
  const selBundle = byId("sel-bundle");
  if (selBundle && Array.isArray(st.available_bundles) && st.available_bundles.length) {
    const sig = st.available_bundles.map(b => b.bundle_id).join(",");
    if (selBundle.dataset.sig !== sig) {
      selBundle.innerHTML = st.available_bundles
        .map(b => `<option value="${b.bundle_id}">${b.label}</option>`)
        .join("");
      selBundle.dataset.sig = sig;
    }
    selBundle.value = st.bundle_id;
    selBundle.disabled = !!st.connected;
    selBundle.title = st.connected ? "请先断开当前连接再切换模型" : "切换策略模型（V4-Opt / V4 R08 / V4 R07 / V3）";
  }
  document.getElementById("btn-disconnect").hidden = !st.connected;
  document.getElementById("btn-connect").hidden = st.connected;
  renderTwinHints(st);

  const tel = st.telemetry;
  const fsmState = tel?.fsm?.state || "未连接";
  const real = !!tel?.is_real_hardware;
  const locked = ["E_STOP", "DAMPING_LATCHED"].includes(fsmState);
  const armed = !!tel?.fsm?.is_armed;
  const strictTwin = tel?.target === "twin" && tel.real_limits;
  const label = strictTwin ? "孪生 · 实机配置" : {sim:"本机仿真", twin:"孪生 · 策略预览", real:"实机"}[tel?.target];
  byId("target-badge").textContent = label || (st.allow_real ? "现场工作台" : "离线工作台");
  byId("target-badge").className = "chip " + (real ? "chip-warn" : "chip-ok");
  byId("sel-target").querySelector('[value="real"]').disabled = !st.allow_real;
  byId("sel-target").querySelector('[value="real"]').textContent = st.allow_real
    ? "实机硬件 (20 DM + 3 舵机 + IMU)" : "实机硬件（仅本机现场模式可选）";
  byId("sel-target").title = st.connected ? "请先断开当前目标再切换" : "选择连接目标";
  byId("sel-target").disabled = byId("inp-twin-port").disabled = st.connected;
  if (tel) byId("sel-target").value = strictTwin ? "twin-limits" : tel.target;
  byId("l4-velocity").textContent = tel
    ? `当前指令 vx ${tel.cmd_vel[0] >= 0 ? "+" : ""}${tel.cmd_vel[0].toFixed(2)} · vy ${tel.cmd_vel[1] >= 0 ? "+" : ""}${tel.cmd_vel[1].toFixed(2)} m/s · wz ${tel.cmd_vel[2] >= 0 ? "+" : ""}${tel.cmd_vel[2].toFixed(2)} r/s`
    : "";
  renderGamepadVelocityPanel(st.gamepad_velocity, real && fsmState === "RL_POLICY");
  const guide = byId("guide");
  guide.className = "guide" + (locked || tel?.disable_error ? " alarm" : real ? " real" : "");
  const micros = tel?.micro_passed?.length || 0;
  let advice = "先选「本机快速演练」，或启动 3D 孪生后连接。现场连接前先完成 L0 契约审计。";
  if (tel) {
    const hints = {
      L0: fsmState === "RL_POLICY" ? "可点仿真前进或后退 1 秒。空格急停，解除后可重新演练。" : "先选模式，再选匹配的静态姿态。带星号的按钮到位后自动接管。",
      L1: "水平静止后按图偏转。L1、L2 可任选顺序，也可直接进入 L3。",
      L2: "确认无力矩后记录基准、机械零位、方向和软限位。遇阻就停，禁止强掰。舵机还要采两点比例。",
      L3: real ? `现场确认 → 纯阻尼 → 测急停 → 解除并再次确认 → 微动 ${micros}/${st.l1?.dm_total} → 纯阻尼 → 双足静态` : "此处用于吊装静态姿态演练。",
      L4: real ? "先检查实测余量与影子评估。静态到位后按住 RB，手动接管。" : "可先开启日志，再开始仿真。急停会自动保存日志。"
    };
    advice = hints[st.stage];
    if (st.stage === "L3" && real) {
      const ms = st.l3.estop_test_ms;
      if (!st.l3.safety_confirmed) advice = "保持吊架承重，确认物理急停可用，再勾选现场确认。";
      else if (ms == null || ms >= 20) advice = (ms >= 20 ? "上次失能确认超时，请先排查。 " : "") +
        (fsmState === "DAMPING" ? "点击「测急停」，要求失能回读小于 20 ms。" : "从只读状态进入纯阻尼，再测急停。");
      else if (micros < st.l1?.dm_total) advice = `微动已通过 ${micros}/${st.l1?.dm_total} · 每次只测一轴，等回到 IDLE 再选下一轴。不要碰带力矩关节。`;
      else advice = fsmState === "STAND_UP" ? "双足静态已启动，检查误差与温度，保存验收后再进入 L4。" : "全部微动已通过。进入纯阻尼，再点双足静态。";
    }
    if (!real && ["L1","L2"].includes(st.stage)) advice += " 仿真数据仅供预览，手动测量需实机。";
    if (tel.mirror_twin) advice += st.twin?.deploy_sim_open ? " · 孪生正被仿真会话占用，镜像受阻" : (tel.mirror_ok ? " · 镜像推送成功" : " · 镜像未送达，请检查孪生端口及占用");
  }
  if (st.root && st.stage === "L4") {
    if (!tel) advice = "管理员模式 · 选择目标并连接。不会自动使能。";
    if (real && fsmState === "IDLE") advice = st.l1?.dm_ok && st.l1.servo_ok && st.l1.imu.ok && !tel.disable_error
      ? "可直接评估当前姿态，静态保持前先确认现场防护。" : "已连接 · 当前只读，排查后可刷新设备读数。";
    if (real && fsmState === "DAMPING") advice = "保持吊装，选择与部署模式一致的慢速保持姿态。";
  }
  if (st.stage === "L1" && st.l1) {
    const issues = [...st.l1.dm_issues, ...st.l1.servo_issues];
    if (!st.l1.imu.ok) issues.push("IMU 异常");
    if (issues.length) {
      guide.className = "guide alarm";
      advice = "设备异常 · " + issues.slice(0, 3).join(" · ");
    }
  }
  if (st.stage === "L1" && byId("l1-shadow").open) advice = "只读评估期间暂停 IMU 对齐，收起评估面板后继续。";
  if (!tel && !st.allow_real) advice = "仅开放仿真。现场请在本机运行 python3 05-real-deploy/launch_web.py";
  if (!tel && !st.root && st.allow_real && byId("sel-target").value === "real") {
    advice = "已选择实机。先点击「完整 L0 审计与演练」，通过后手动连接，连接时会发送失能指令。";
  }
  if (tel && !real) advice += " 切换目标前请点「断开」。";
  if (tel?.real_limits) advice += ` 后退指令上限 ${tel.reverse_mps.toFixed(2)} m/s。`;
  if (tel?.static_kp_scale != null) advice += ` · 静态站姿 Kp ×${tel.static_kp_scale}`;
  if (fsmState === "RL_POLICY") advice += " · RL 原始增益 ×1.0";
  if (real && st.stage === "L3" && st.servo_stop_wait_ms >= 20) {
    guide.className = "guide alarm";
    advice = "急停时序存在冲突，保持失能并检查下方说明。";
  }
  if (tel?.fsm.rt_damping_scale != null) advice = `RT 阻尼 ×${tel.fsm.rt_damping_scale} · 电机仍使能，机身可能继续下沉。保持吊装，LT 立即失能。`;
  if (fsmState === "DAMPING_LATCHED") advice = `${tel.fsm.reason} · 限时保护阻尼，随后自动失能。保持吊装。`;
  if (fsmState === "E_STOP") advice = `${tel.fsm.reason} · 排查原因，确认安全后解除锁存。`;
  guide.textContent = tel?.disable_error || advice;
  if (Date.now() > messageUntil) byId("msg-text").textContent = st.error || st.message;
  byId("optional-progress").textContent = real
    ? [st.imu_align.all_confirmed ? "L1 已完成" : "L1 已跳过", st.l2.all_passed ? "L2 已完成" : "L2 已跳过"].join(" · ")
    : "";
  byId("chk-l3-safe").checked = byId("chk-l4-safe").checked = !!st.l3.safety_confirmed;
  byId("l4-safe").hidden = !real;
  const chkBypass = byId("chk-bypass-policy-guard");
  if (chkBypass) {
    chkBypass.checked = !!tel?.bypass_policy_guard;
    chkBypass.disabled = !tel;
  }
  byId("btn-rec-toggle").disabled = !tel || (real && fsmState === "RL_POLICY");
  byId("btn-joint-confirm").disabled = !st.l2.active_detail.measured_ok;
  document.querySelectorAll('[onclick*="quickConnectL0"]').forEach(b => b.disabled = st.connected);
  document.querySelectorAll('[onclick*="rtAction"],[onclick*="runMicroStep"]').forEach(b => {
    const action = b.getAttribute("onclick");
    const motion = /stand_up|micro|Micro|rl_policy|damping|reset_sim/.test(action);
    b.disabled = !tel || (motion && (locked || (real && (!st.l3.safety_confirmed || /auto_enter_rl|reset_sim/.test(action)))));
    if (real) {
      const stopPassed = st.root || (st.l3.estop_test_ms != null && st.l3.estop_test_ms < 20);
      const allPassed = st.root || micros === st.l1?.dm_total;
      if (action.includes("damping")) b.disabled ||= fsmState !== "IDLE" || (stopPassed && !allPassed);
      if (action.includes("runMicroStep")) b.disabled ||= fsmState !== "IDLE" || !stopPassed;
      if (action.includes("stand_up")) b.disabled ||= !(fsmState === "DAMPING" || fsmState === "STAND_UP") || !allPassed || !stopPassed;
      if (action.includes("gamepad_refresh")) b.disabled ||= fsmState === "RL_POLICY";
    }
  });
  byId("sim-reverse").disabled = byId("sim-walk").disabled = real || fsmState !== "RL_POLICY";
  for (const [id, value] of [["l0-servo",tel?.servo_mode],["l4-servo",tel?.servo_mode],["l4-mode",tel?.deploy_mode],["l0-mode",tel?.deploy_mode]]) {
    const el = byId(id);
    el.disabled = armed || sampling || locked;
    if (tel && el !== document.activeElement) el.value = value;
  }
  if (!st.l1) {
    byId("tbl-l1-servos").textContent = byId("tbl-l1-dm").textContent = "等待设备反馈";
  }
  if (!tel) {
    byId("rate-info").textContent = "已断开";
    for (const id of ["tbl-l0-joints", "tbl-l3-joints", "tbl-l4-joints"]) renderJointTable(id, []);
    byId("l3-stand-note").textContent = byId("l3-micro-note").textContent = "等待连接";
    byId("l0-base-z").textContent = byId("l0-tilt").textContent = byId("l0-policy").textContent = byId("l0-cmd").textContent = "--";
    byId("l0-gp-text").textContent = byId("gp-state-text").textContent = "已断开";
    document.querySelectorAll(".wd-pill").forEach(pill => pill.className = "wd-pill");
  }
  const fsmBadge = document.getElementById("fsm-badge");
  fsmBadge.textContent = fsmState;
  fsmBadge.className = "fsm-badge " + (fsmState === "E_STOP" ? "estop" : (fsmState === "RL_POLICY" ? "rl" : (tel?.fsm?.is_armed ? "armed" : "")));
  const dot = document.getElementById("fsm-dot");
  dot.className = "brand-dot " + (fsmState === "E_STOP" ? "danger" : (fsmState === "RL_POLICY" ? "ok" : (st.connected ? "warn" : "")));
  document.getElementById("btn-clear-estop").hidden = fsmState !== "E_STOP";

  if (tel) {
    if (tel.safety_policy?.latched && tel.safety_policy?.reason) {
      toast(`⚠ 策略风控锁存: ${tel.safety_policy.reason}`, true);
    } else if (tel.fsm?.state === "E_STOP" && tel.fsm?.reason) {
      toast(`■ 急停锁存: ${tel.fsm.reason}`, true);
    }
    const rtInfo = tel.rt_timing ? ` · INF ${tel.rt_timing.ema_infer_us}µs · C++ RT` : (st.backend === "cpp" ? " · C++ RT" : "");
    document.getElementById("rate-info").textContent = `CTRL ${tel.control_hz} Hz · POL ${tel.policy_hz} Hz · DM ${tel.dm_online}/20 · 舵机 ${tel.servo_online}/3${rtInfo}`;
    const wd = tel.watchdog?.channels || {};
    document.querySelectorAll(".wd-pill").forEach(pill => {
      const ch = wd[pill.dataset.wd];
      pill.className = "wd-pill " + (ch?.status === "ok" ? "ok" : (ch?.status === "warn" ? "warn" : (ch?.status === "trip" ? "trip" : "")));
    });
    const arb = tel.arbiter || {};
    const guardTag = tel.bypass_policy_guard ? "策略风控已忽略 · 硬件红线生效 · " : "";
    document.getElementById("arbiter-stats").textContent = `${guardTag}变率 ${arb.slew_clamp_count || 0} · MIT 拦截 ${arb.mit_reject_count || 0} · MOS ${arb.worst_mos_temp_c || 0}°C`;
    const rules = tel.safety_policy?.rows || [];
    document.getElementById("rule-list").innerHTML = rules.map(r => {
      const cls = (r.trip !== null && r.value !== null && r.value >= r.trip) ? "trip" : ((r.value !== null && r.value >= r.warning) ? "warn" : "");
      return `<div class="rule-row ${cls}"><span>${r.label}</span><b>${r.value ?? "--"} ${r.unit}</b></div>`;
    }).join("");

    document.getElementById("l0-base-z").textContent = tel.base_z_m ?? "--";
    document.getElementById("l0-policy").textContent = tel.active_policy;
    document.getElementById("l0-cmd").textContent = `[${tel.cmd_vel.map(v => v.toFixed(2)).join(", ")}]`;
    document.getElementById("l0-tilt").textContent = tel.imu?.tilt_deg ?? "--";
    renderGamepadSvg(tel.gamepad, "l0-gp-svg");
    const l0GpText = document.getElementById("l0-gp-text");
    if (l0GpText) {
      l0GpText.textContent = tel.gamepad?.connected && (!real || tel.gamepad.link_healthy)
        ? `在线：${tel.gamepad.name} (${tel.gamepad.battery_percent ?? "--"}%)`
        : `未连接 (${tel.gamepad?.error || "请接入接收机后点刷新手柄"})`;
    }
    renderJointTable("tbl-l0-joints", tel.joints, false);
    renderJointTable("tbl-l3-joints", tel.joints, true);

    const mSel = document.getElementById("sel-micro-joint");
    if (mSel && mSel.options.length === 0) {
      tel.joints.filter(j => !j.is_servo).forEach(j => {
        const opt = document.createElement("option");
        opt.value = j.name; opt.textContent = `${j.id_label} ${j.zh_name}`;
        mSel.appendChild(opt);
      });
    }

    if (mSel) for (const option of mSel.options) {
      option.textContent = (tel.micro_passed.includes(option.value) ? "✓ " : "") + option.textContent.replace(/^✓ /, "");
    }
    const s3 = st.l3?.summary;
    const estopMs = st.l3?.estop_test_ms?.toFixed(2) ?? (real ? "--" : tel.last_estop_latency_ms ?? "--");
    if (s3) {
      document.getElementById("l3-stand-note").textContent = `倾角 ${s3.tilt_deg}° · 电机最大误差 ${s3.dm_err_deg}° · 舵机最大偏差 ${s3.servo_err_deg}° · 失能回读 ${estopMs} ms`;
    }
    const ms = tel.fsm?.micro_step;
    byId("l3-micro-note").textContent = ms ? `${ms.joint_name}: ${ms.note || "执行中..."}` : "单轴低增益闭环方向校验";

    const bb = tel.blackbox || {};
    document.getElementById("btn-rec-toggle").textContent = bb.error ? "重试保存日志" : bb.saving ? "正在保存日志" : bb.recording ? `■ 停止记录日志 (${bb.num_frames} 帧)` : "● 开始记录日志";
    byId("btn-rec-toggle").disabled ||= Boolean(bb.saving);
    document.getElementById("l4-rec-status").textContent = bb.error ? `日志异常：${bb.error}` : bb.saving ? "日志正在后台保存" : bb.recording
      ? `正在记录日志 · ${bb.num_frames} 帧 · ${bb.duration_s} s`
      : (bb.last_saved ? `最近保存：${bb.last_saved.file} (${bb.last_saved.num_frames} 帧, ${bb.last_saved.size_kb} KB)` : "日志：待机（急停或断开时自动落盘）");
    renderGamepadSvg(tel.gamepad);
    document.getElementById("gp-state-text").textContent = tel.gamepad?.connected && (!real || tel.gamepad.link_healthy)
      ? `在线：${tel.gamepad.name} · 电量 ${tel.gamepad.battery_percent ?? "--"}%`
      : `离线 (${tel.gamepad?.error || "等待接收机"})`;
    renderJointTable("tbl-l4-joints", tel.joints, true);
  }
  renderWorkflow(st);

  for (const id of ["btn-audit", "btn-rehearse"]) byId(id).disabled = st.connected;
  const trial = st.rehearsal;
  byId("rehearsal").textContent = !trial ? "自动演练待运行 · 请先断开目标" :
    trial.passed ? `实机配置通过 · 吊装 Kp ×${trial.static_kp_scale}，误差 ${trial.static_err_deg}° · 地面 RL ×${trial.scale} · ${trial.walks.map(w => w.phase + " " + w.command_mps + " m/s，位移 " + w.travel_m + " m").join(" · ")} · 峰值倾角 ${trial.peak_tilt_deg}°，停车末秒最大漂移 ${trial.stop_drift_mm} mm` :
    `未通过 · ${trial.phase} · ${trial.reason}`;
  byId("rehearsal").className = trial && !trial.passed ? "txt-red" : "hint";
  // L0 checks
  if (st.l0?.checks) {
    document.getElementById("l0-checks").innerHTML = st.l0.checks.map(c =>
      `<div class="check-item"><span class="check-tag ${c.status}">${c.status.toUpperCase()}</span><div><b>${c.name}</b><div class="hint">${c.detail}</div></div></div>`
    ).join("");
  }

  // L1 IMU real V038 XML 3D renders + tables
  const imuA = st.imu_align;
  if (imuA) {
    const cur = imuA.current_step;
    const ready = tel?.imu?.online && fsmState === "IDLE";
    byId("imu-step-title").textContent = imuA.all_confirmed ? "对齐完成" :
      `${imuA.current_step_idx + 1} / ${imuA.steps.length} · ${cur.title}`;
    byId("imu-step-desc").textContent = imuA.all_confirmed ? imuA.note :
      `${cur.instruction} 与目标误差在 ±${imuA.tolerance_deg}° 内，稳定 ${imuA.hold_s} 秒后自动切换。`;
    byId("imu-hold").value = imuA.progress;
    byId("imu-status").textContent = ready ? imuA.note :
      !tel ? "连接目标后自动读取" : !tel.imu?.online ? "IMU 离线，请检查连接" : "等待电机失能并回到 IDLE";
    const view = {pitch:"右侧视图",roll:"正面视图",yaw:"俯视 · 紫色箭头指向机头",none:"初始朝向"};
    byId("imu-target-label").textContent = `目标 · ${cur.title} · ${view[cur.axis]}`;
    const rpy = tel?.imu?.relative_deg || tel?.imu?.rpy_deg || [0, 0, 0];
    document.getElementById("imu-roll").textContent = `${rpy[0].toFixed(1)}°`;
    document.getElementById("imu-pitch").textContent = `${rpy[1].toFixed(1)}°`;
    document.getElementById("imu-yaw").textContent = `${rpy[2].toFixed(1)}°`;
    document.getElementById("imu-g").textContent = `[${(tel?.imu?.projected_gravity_b || [0,0,-1]).map(v=>v.toFixed(2)).join(", ")}]`;
    document.getElementById("imu-steps-status").innerHTML = imuA.steps.map(s => {
      const r = imuA.results?.[s.id];
      return `<span class="chip ${r?.confirmed ? "chip-ok" : s.id === cur.id ? "chip-blue" : ""}">${r?.confirmed ? "✓ " : ""}${s.title}</span>`;
    }).join("");
    if (cur.id !== LAST_IMU_STEP || ACTIVE_STAGE === "L1") {
      if (cur.id !== LAST_IMU_STEP)
        byId("img-imu-target").src = `/api/render/imu?mode=target&step=${cur.id}`;
      byId("img-imu-live").src = `/api/render/imu?mode=live&step=${cur.id}&t=${Date.now()}`;
      LAST_IMU_STEP = cur.id;
    }
  }

  if (st.l1) {
    document.getElementById("tbl-l1-servos").innerHTML =
      `<tr><th>ID</th><th>关节</th><th>ticks</th><th>角度°</th><th>电压V</th><th>温度°C</th><th>扭矩</th><th>在线</th></tr>` +
      st.l1.servos.map(s =>
        `<tr><td>S${s.servo_id}</td><td>${s.zh_name}</td><td>${s.raw_ticks ?? "--"}</td><td>${s.q_deg ?? "待标定"}</td><td>${s.voltage}</td><td>${s.temp}</td><td>${s.torque_enabled ? "ON" : "OFF"}</td><td class="${s.online ? "txt-ok" : "txt-red"}">${s.error || (s.online ? "OK" : "OFF")}</td></tr>`
      ).join("");
    document.getElementById("tbl-l1-dm").innerHTML =
      `<tr><th>ID</th><th>关节</th><th>角度°</th><th>MOS/转子</th><th>固件 MIT</th><th>SSOT MIT</th><th>TIMEOUT</th><th>状态</th></tr>` +
      st.l1.dm_motors.map(m =>
        `<tr><td>${m.tx_id}</td><td>${m.zh_name}</td><td>${m.q_deg}</td><td>${m.t_mos}/${m.t_rotor}</td><td>${m.p_max ?? "-"}/${m.v_max ?? "-"}/${m.t_max ?? "-"}</td><td>${m.ssot_mit}</td><td>${m.timeout_reg ?? "--"}</td><td class="${!m.issue ? "txt-ok" : "txt-red"}">${m.issue || "OK"}</td></tr>`
      ).join("");
  }

  // L2 real V038 XML 3D renders
  if (st.l2) {
    document.getElementById("l2-progress").textContent = `已完成 ${st.l2.passed_count} / ${st.l2.total_count}`;
    document.getElementById("l2-joint-grid").innerHTML = st.l2.joints.map(j =>
      `<div class="jchip ${j.name === st.l2.active_joint ? "active" : ""} ${j.passed ? "pass" : ""}" onclick="l2Act('select','${j.name}')"><span>${j.id_label} ${j.zh_name}</span><span>${j.passed ? "✓ 通过" : j.calibrated === false ? "待标定" : j.q_deg.toFixed(0) + "°"}</span></div>`
    ).join("");
    const d = st.l2.active_detail;
    if (d) {
      document.getElementById("l2-jname").textContent = `${d.zh_name} (${d.name})`;
      document.getElementById("l2-jhint").textContent = d.hint;
      document.getElementById("l2-jid").textContent = `${d.id_label} · dir=${d.direction > 0 ? "+1" : "-1"}`;
      document.getElementById("l2-lbl-low").textContent = `XML 限位低点 (${d.jnt_range_deg[0]}°)`;
      document.getElementById("l2-lbl-pos").textContent = `XML 限位高点 (${d.jnt_range_deg[1]}°)`;
      document.getElementById("l2-lbl-live").textContent = d.calibrated === false ? "当前姿态待标定" : `当前反馈姿态 (${d.q_deg.toFixed(1)}°)`;
      updateL2StrokeBar(d);

      if (d.name !== LAST_L2_JOINT) {
        LAST_L2_JOINT = d.name;
        document.getElementById("img-l2-low").src = `/api/render/joint?name=${encodeURIComponent(d.name)}&pose=low`;
        document.getElementById("img-l2-pos").src = `/api/render/joint?name=${encodeURIComponent(d.name)}&pose=high`;
        document.getElementById("img-l2-live").src = `/api/render/joint?name=${encodeURIComponent(d.name)}&pose=live&t=${Date.now()}`;
      } else if (ACTIVE_STAGE === "L2" && LIVE_IMG_TICK % 2 === 0) {
        document.getElementById("img-l2-live").src = `/api/render/joint?name=${encodeURIComponent(d.name)}&pose=live&t=${Date.now()}`;
      }

      const rec = d.record || {};
      const lines = [];
      if (rec.baseline_deg !== undefined) lines.push(`基准: ${rec.baseline_deg}°`);
      if (rec.zero_deg !== undefined) lines.push(`机械零位: ${rec.zero_deg}° · ${rec.zero_passed ? "通过" : "偏差超限"}`);
      if (rec.direction_note) lines.push(rec.direction_note);
      if (rec.limits_note) lines.push(rec.limits_note);
      document.getElementById("l2-record-box").textContent = lines.join(" | ") || "请按步骤 1 → 2 → 3 完成方向与行程校验";
      const sb = document.getElementById("l2-servo-scale-box");
      sb.hidden = !d.is_servo;
      byId("l2-scale-result").textContent = "待采集两点";
      if (d.is_servo && rec.servo_scale) {
        document.getElementById("l2-scale-result").textContent =
          `实测 ${rec.servo_scale.counts_per_deg} counts/deg → 最佳匹配 ${rec.servo_scale.best_match} (dir=${rec.servo_scale.measured_direction})`;
      }
    }
  }

  // L3 live 3D render refresh
  if (ACTIVE_STAGE === "L3" && st.connected && LIVE_IMG_TICK % 3 === 0) {
    document.getElementById("img-l3-live").src = `/api/render/pose?name=live&t=${Date.now()}`;
  }

  // Recordings
  const recs = st.recordings || [];
  const replayBlocked = !!(tel && (tel.target === "twin" || tel.mirror_twin));
  const replayTitle = replayBlocked ? "请先断开孪生目标或关闭实时同步" : "推送日志末帧到数字孪生";
  document.getElementById("tbl-recordings").innerHTML = recs.length
    ? `<tr><th>文件</th><th>目标</th><th>帧数</th><th>时长 s</th><th>平均 Hz</th><th>周期 P99 ms</th><th>最大倾角°</th><th>最大力矩 Nm</th><th>急停帧</th><th>操作</th></tr>` +
      recs.map(r =>
        `<tr><td>${r.file}</td><td>${r.target}</td><td>${r.num_frames}</td><td>${r.duration_s}</td><td>${r.avg_hz ?? "—"}</td><td>${r.period_p99_ms ?? "—"}</td><td>${r.max_tilt_deg}</td><td>${r.max_abs_tau_nm}</td><td>${r.estop_frames}</td><td><button class="btn btn-sm btn-secondary" ${replayBlocked ? "disabled" : ""} title="${replayTitle}" onclick="replayToTwin('${r.file}')">推送末帧</button></td></tr>`
      ).join("")
    : `<tr><td class="hint">暂无日志文件</td></tr>`;
}

let VEL_CFG_DIRTY = false;
let VEL_CFG_SIG = "";

function markVelDirty() {
  VEL_CFG_DIRTY = true;
  updateVelSlopeHints();
  const status = byId("gp-vel-status");
  if (status) status.textContent = "有未应用修改 · 请点击「应用」或「保存为默认配置」";
}

function updateVelSlopeHints() {
  for (const p of ["biped", "crawl"]) {
    const vxF = Number(byId(`gp-${p}-vx-fwd`)?.value || 0);
    const vxR = Number(byId(`gp-${p}-vx-rev`)?.value || 0);
    const vy = Number(byId(`gp-${p}-vy-max`)?.value || 0);
    const wz = Number(byId(`gp-${p}-wz-max`)?.value || 0);
    const ramp = Math.max(0.1, Number(byId(`gp-${p}-ramp`)?.value || 0.8));
    const el = byId(`gp-${p}-slope`);
    if (el) {
      const ax = (Math.max(vxF, vxR) / ramp).toFixed(2);
      const ay = (vy / ramp).toFixed(2);
      const aw = (wz / ramp).toFixed(2);
      el.textContent = `梯形斜率：ax ${ax} m/s² · ay ${ay} m/s² · αz ${aw} rad/s²`;
    }
  }
}

function renderGamepadVelocityPanel(gv, lockInRealRl) {
  if (!gv || !byId("gp-vel-panel")) return;
  const sig = JSON.stringify({ b: gv.biped, c: gv.crawl });
  const anyFocused = !!document.activeElement?.id?.startsWith("gp-");
  if (!VEL_CFG_DIRTY && !anyFocused && sig !== VEL_CFG_SIG) {
    VEL_CFG_SIG = sig;
    for (const p of ["biped", "crawl"]) {
      const d = gv[p] || {};
      const m = gv.model_max?.[p] || {};
      const map = [
        [`gp-${p}-vx-fwd`, d.vx_fwd, m.vx_fwd],
        [`gp-${p}-vx-rev`, d.vx_rev, m.vx_rev],
        [`gp-${p}-vy-max`, d.vy_max, m.vy_max],
        [`gp-${p}-wz-max`, d.wz_max, m.wz_max],
        [`gp-${p}-ramp`, d.ramp_seconds, 3.0],
      ];
      for (const [id, val, hi] of map) {
        const el = byId(id);
        if (!el) continue;
        if (val != null) el.value = Number(val).toFixed(2);
        if (hi != null) el.max = String(hi);
      }
      const hint = byId(`gp-${p}-max-hint`);
      if (hint && m.vx_fwd != null) {
        hint.textContent = `模型上限 vx[-${m.vx_rev}, +${m.vx_fwd}] · vy±${m.vy_max} · wz±${m.wz_max}`;
      }
    }
    updateVelSlopeHints();
    const status = byId("gp-vel-status");
    if (status) {
      status.textContent = lockInRealRl
        ? "实机 RL 运行中已锁定（退出 RL 后可调整）"
        : "已同步 · 点击「保存为默认配置」持久化到 configs/deploy/gamepad_velocity.yaml";
    }
  }
  for (const el of document.querySelectorAll("#gp-vel-panel input, #btn-gp-vel-apply, #btn-gp-vel-save, #btn-gp-vel-reset")) {
    el.disabled = !!lockInRealRl;
  }
}

function readGamepadVelocityForm() {
  const out = {};
  for (const p of ["biped", "crawl"]) {
    out[p] = {
      vx_fwd: Number(byId(`gp-${p}-vx-fwd`).value),
      vx_rev: Number(byId(`gp-${p}-vx-rev`).value),
      vy_max: Number(byId(`gp-${p}-vy-max`).value),
      wz_max: Number(byId(`gp-${p}-wz-max`).value),
      ramp_seconds: Number(byId(`gp-${p}-ramp`).value),
    };
  }
  return out;
}

async function saveGamepadVelocity(saveToDisk) {
  try {
    const payload = { ...readGamepadVelocityForm(), save: !!saveToDisk };
    const res = await api("/api/gamepad/velocity", payload);
    VEL_CFG_DIRTY = false;
    VEL_CFG_SIG = "";
    renderGamepadVelocityPanel(res.gamepad_velocity, false);
    toast(saveToDisk ? "已保存双足/四足遥控器默认速度配置" : "已应用双足/四足遥控器速度范围");
    await refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function resetGamepadVelocity() {
  try {
    const res = await api("/api/gamepad/velocity", { reset_defaults: true, save: true });
    VEL_CFG_DIRTY = false;
    VEL_CFG_SIG = "";
    renderGamepadVelocityPanel(res.gamepad_velocity, false);
    toast("已恢复并保存默认遥控速度 (0.3 / 0.2 / 0.3)");
    await refresh();
  } catch (e) {
    toast(e.message, true);
  }
}

async function refresh() {
  if (refreshPending) return;
  refreshPending = true;
  try {
    const st = await api("/api/state");
    render(st);
    lastGood = Date.now();
    if (st.stage === "L1" && !sampling && !byId("l1-shadow").open && !document.hidden && st.connected && st.telemetry?.imu?.online &&
        st.telemetry.fsm.state === "IDLE" && !st.imu_align.all_confirmed) {
      try {
        await api("/api/l1/imu_align", {action:"observe",step_id:st.imu_align.current_step.id});
      } catch (e) {
        byId("imu-status").textContent = e.message;
      }
    }
  } catch (err) {
    lastGood = 0;
    byId("guide").className = "guide alarm";
    byId("guide").textContent = "状态更新失败，显示已过期。实机请立即使用物理急停。" + err.message;
    byId("fsm-badge").textContent = "状态未知";
    document.querySelectorAll('[onclick*="rtAction"],[onclick*="runMicroStep"],[onclick*="runShadowEval"],#btn-stamp,#btn-to-l4,#sim-walk,#sim-reverse').forEach(b => b.disabled = true);
  } finally {
    refreshPending = false;
  }
}

document.addEventListener("keydown", e => {
  if (e.code === "Space" || e.code === "Escape") {
    e.preventDefault();
    if (!e.repeat && LAST_STATE?.connected) triggerEstop("键盘急停");
  }
}, true);

window.addEventListener("load", () => {
  byId("l0-mode").innerHTML = byId("l4-mode").innerHTML;
  changeServo(byId("l4-servo").value);
  refresh();
  setInterval(refresh, 300);
  setInterval(() => {
    if (!document.hidden && LAST_STATE?.telemetry?.is_real_hardware && Date.now() - lastGood < 650) {
      api("/api/runtime/action", {action:"heartbeat"}).catch(e => toast(e.message, true));
    }
  }, 200);
});
