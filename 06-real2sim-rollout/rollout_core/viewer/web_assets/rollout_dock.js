(() => {
  // Cleanly tear down any previous installation (e.g. Viser auto-reconnect after server restart)
  try { window.__PIKACHU_R2S_CLEANUP__?.(); } catch (_err) {}
  document.querySelectorAll("[data-r2s-root], [data-r2s-dock], [data-r2s-reopen], style[data-r2s-style]").forEach((el) => el.remove());
  document.querySelectorAll("style").forEach((el) => {
    if (el.textContent && el.textContent.includes(".r2s-dock")) el.remove();
  });
  window.__PIKACHU_R2S_INSTALLED__ = true;

  const ASSETS = __R2S_ASSETS__;
  const BRIDGE_LABEL = "rollout_ui_bridge";
  const BRIDGE_FOLDER = "Rollout Bridge";
  const PALETTE = [
    "#38bdf8", "#f59e0b", "#34d399", "#f472b6", "#a78bfa",
    "#fb7185", "#22d3ee", "#facc15", "#4ade80", "#c084fc"
  ];

  // Inject CSS
  const styleEl = document.createElement("style");
  styleEl.setAttribute("data-r2s-style", "1");
  styleEl.textContent = ASSETS.css;
  document.head.appendChild(styleEl);

  // Inject HTML
  const mount = document.createElement("div");
  mount.setAttribute("data-r2s-root", "1");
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
  const resetZoomBtn = mount.querySelector("[data-r2s-reset-zoom]");
  const tallBtn = mount.querySelector("[data-r2s-tall]");
  const minBtn = mount.querySelector("[data-r2s-min]");
  const drawer = mount.querySelector("[data-r2s-drawer]");
  const quickWrap = mount.querySelector("[data-r2s-quick]");
  const jointGrid = mount.querySelector("[data-r2s-joint-grid]");
  const legendEl = mount.querySelector("[data-r2s-legend]");
  const canvasWrap = mount.querySelector("[data-r2s-canvas-wrap]");
  const canvas = mount.querySelector("[data-r2s-canvas]");
  const tooltip = mount.querySelector("[data-r2s-tooltip]");
  const scrubTrack = mount.querySelector("[data-r2s-scrub-track]");
  const scrubView = mount.querySelector("[data-r2s-scrub-view]");
  const scrubFill = mount.querySelector("[data-r2s-scrub-fill]");
  const scrubThumb = mount.querySelector("[data-r2s-scrub-thumb]");
  const scrubHover = mount.querySelector("[data-r2s-scrub-hover]");
  const scrubCurEl = mount.querySelector("[data-r2s-scrub-cur]");
  const scrubTotalEl = mount.querySelector("[data-r2s-scrub-total]");
  const scrubAbsEl = mount.querySelector("[data-r2s-scrub-abs]");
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
    scrubbing: false,
    panning: false,
    panStartX: 0,
    panStartT0: 0,
    panStartT1: 0,
    panMoved: false,
    boxZooming: false,
    boxStartX: 0,
    boxCurX: 0,
    viewT0: 0,
    viewT1: null,
    lastSeekSentAt: 0,
    lastSeekTarget: null,
    localSeekUntil: 0,
    barHitboxes: [],
    bridgeSeq: 0,
    bridgeInput: null,
    customHeight: null,
    customWidth: null,
  };

  function hideBridgeFolder() {
    const marker = document.getElementById("pikachu-r2s-bridge-marker");
    if (!marker) return;
    let cur = marker.parentElement;
    for (let i = 0; i < 12 && cur && cur !== document.body; i++) {
      const title = cur.firstElementChild?.textContent?.trim();
      if (title === BRIDGE_FOLDER || (cur.className && String(cur.className).includes("Folder"))) {
        cur.style.display = "none";
        return;
      }
      cur = cur.parentElement;
    }
  }

  function findBridgeInput() {
    if (state.bridgeInput && document.contains(state.bridgeInput)) {
      return state.bridgeInput;
    }
    // 1. Viser/Mantine LabeledInput: <Flex><Box><Text><label>rollout_ui_bridge</label></Text></Box><Box><TextInput><input /></TextInput></Box></Flex>
    // Note: Mantine v7 <TextInput> renders <input> WITHOUT an explicit type="text" attribute!
    const labels = document.querySelectorAll("label");
    for (const lbl of labels) {
      if (lbl.textContent && lbl.textContent.trim() === BRIDGE_LABEL) {
        const htmlFor = lbl.getAttribute("for");
        if (htmlFor) {
          const byId = document.getElementById(htmlFor);
          if (byId && (byId.tagName === "INPUT" || byId.tagName === "TEXTAREA")) {
            state.bridgeInput = byId;
            return byId;
          }
        }
        const flexInp = lbl.closest(".mantine-Flex-root")?.querySelector("input, textarea");
        if (flexInp) {
          state.bridgeInput = flexInp;
          return flexInp;
        }
        let p = lbl.parentElement;
        for (let i = 0; i < 5 && p; i++) {
          const cand = p.querySelector("input:not([type='checkbox']):not([type='radio']):not([type='range']), textarea");
          if (cand) {
            state.bridgeInput = cand;
            return cand;
          }
          p = p.parentElement;
        }
      }
    }
    // 2. Fallback via bridge marker inside Rollout Bridge folder
    const marker = document.getElementById("pikachu-r2s-bridge-marker");
    if (marker) {
      let cur = marker.parentElement;
      for (let i = 0; i < 10 && cur && cur !== document.body; i++) {
        const inp = cur.querySelector("input:not([type='checkbox']):not([type='radio']):not([type='range']), textarea");
        if (inp) {
          state.bridgeInput = inp;
          return inp;
        }
        cur = cur.parentElement;
      }
    }
    // 3. Fallback via aria-label
    for (const el of document.querySelectorAll("input, textarea")) {
      if (el.getAttribute("aria-label") === BRIDGE_LABEL) {
        state.bridgeInput = el;
        return el;
      }
    }
    return null;
  }

  function sendBridge(obj) {
    const inp = findBridgeInput();
    if (!inp) return false;
    state.bridgeSeq += 1;
    const payload = JSON.stringify({ ...obj, _seq: state.bridgeSeq });
    const prevValue = inp.value;
    const protoCtor = inp.tagName === "TEXTAREA" ? window.HTMLTextAreaElement : window.HTMLInputElement;
    const proto = protoCtor && Object.getOwnPropertyDescriptor(protoCtor.prototype, "value");
    if (proto && proto.set) {
      proto.set.call(inp, payload);
    } else {
      inp.value = payload;
    }
    if (inp._valueTracker && typeof inp._valueTracker.setValue === "function") {
      inp._valueTracker.setValue(prevValue === payload ? "" : prevValue);
    }
    inp.dispatchEvent(new Event("input", { bubbles: true }));
    return true;
  }

  function getDuration() {
    if (!state.data || !state.data.t || state.data.t.length < 2) return 0;
    const dDur = Number(state.data.duration_s);
    if (Number.isFinite(dDur) && dDur > 0) return dDur;
    return Number(state.data.t[state.data.t.length - 1]) || 0;
  }

  function getViewRange() {
    const tMax = Math.max(1e-4, getDuration());
    if (state.viewT1 === null || !Number.isFinite(state.viewT1)) {
      return { t0: 0, t1: tMax, zoomed: false };
    }
    let t0 = Math.max(0, Math.min(tMax, state.viewT0));
    let t1 = Math.max(t0 + 1e-3, Math.min(tMax, state.viewT1));
    const zoomed = (t1 - t0) < tMax * 0.995;
    if (!zoomed) {
      return { t0: 0, t1: tMax, zoomed: false };
    }
    return { t0, t1, zoomed: true };
  }

  function setViewRange(t0, t1) {
    const tMax = getDuration();
    if (tMax <= 0) {
      state.viewT0 = 0;
      state.viewT1 = null;
      updateZoomUI();
      return;
    }
    const minSpan = Math.min(tMax, Math.max(0.05, tMax * 0.005));
    let span = Math.max(minSpan, t1 - t0);
    if (span >= tMax * 0.995) {
      state.viewT0 = 0;
      state.viewT1 = null;
    } else {
      let lo = Math.max(0, t0);
      let hi = lo + span;
      if (hi > tMax) {
        hi = tMax;
        lo = Math.max(0, hi - span);
      }
      state.viewT0 = lo;
      state.viewT1 = hi;
    }
    updateZoomUI();
    updateScrubberUI();
    render();
  }

  function resetZoom() {
    state.viewT0 = 0;
    state.viewT1 = null;
    updateZoomUI();
    updateScrubberUI();
    render();
  }

  function updateZoomUI() {
    if (!resetZoomBtn) return;
    const tMax = getDuration();
    const vr = getViewRange();
    if (vr.zoomed && tMax > 0) {
      const factor = tMax / Math.max(1e-4, vr.t1 - vr.t0);
      resetZoomBtn.hidden = false;
      resetZoomBtn.textContent = `${factor.toFixed(1)}× 重置`;
    } else {
      resetZoomBtn.hidden = true;
    }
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
    clampDockToViewport();
    resizeCanvas();
    render();
  });

  showDesChk.addEventListener("change", () => {
    state.showDes = Boolean(showDesChk.checked);
    render();
  });

  playBtn.addEventListener("click", () => {
    sendBridge({ action: "toggle_play" });
  });

  if (resetZoomBtn) {
    resetZoomBtn.addEventListener("click", () => {
      resetZoom();
    });
  }

  tallBtn.addEventListener("click", () => {
    state.customHeight = null;
    canvasWrap.style.height = "";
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
    clampDockToViewport();
    resizeCanvas();
    render();
  });

  // ------------------------------------------------------------------
  // Panel Mouse-Drag Resize (Top Edge, Right Edge, Top-Right Corner)
  // ------------------------------------------------------------------
  function clampDockToViewport() {
    if (!dock || state.minimized) return;
    const maxW = Math.max(420, window.innerWidth - 24);
    if (state.customWidth !== null) {
      const w = Math.max(400, Math.min(maxW, state.customWidth));
      state.customWidth = w;
      dock.style.width = `${Math.round(w)}px`;
      dock.style.right = "auto";
    }
    if (state.customHeight !== null) {
      const dockRect = dock.getBoundingClientRect();
      const wrapRect = canvasWrap.getBoundingClientRect();
      const chromeH = Math.max(80, dockRect.height - wrapRect.height);
      const maxH = Math.max(140, window.innerHeight - chromeH - 28);
      const h = Math.max(100, Math.min(maxH, state.customHeight));
      state.customHeight = h;
      canvasWrap.style.height = `${Math.round(h)}px`;
      tallBtn.textContent = h >= 260 ? "紧凑" : "加高";
    }
  }

  function resetDockSize() {
    state.customHeight = null;
    state.customWidth = null;
    dock.classList.remove("tall");
    dock.style.width = "";
    dock.style.right = "";
    canvasWrap.style.height = "";
    tallBtn.textContent = "加高";
    resizeCanvas();
    render();
  }

  dock.querySelectorAll("[data-r2s-resize]").forEach((handle) => {
    const dir = handle.getAttribute("data-r2s-resize") || "";
    let activeId = null;
    let startX = 0;
    let startY = 0;
    let startW = 0;
    let startH = 0;

    handle.addEventListener("dblclick", (e) => {
      e.preventDefault();
      e.stopPropagation();
      resetDockSize();
    });

    handle.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      e.preventDefault();
      e.stopPropagation();
      activeId = e.pointerId;
      startX = e.clientX;
      startY = e.clientY;
      startW = dock.getBoundingClientRect().width;
      startH = canvasWrap.getBoundingClientRect().height;
      dock.classList.add("resizing");
      if (handle.setPointerCapture) {
        try { handle.setPointerCapture(e.pointerId); } catch (_err) {}
      }
    });

    handle.addEventListener("pointermove", (e) => {
      if (activeId === null || e.pointerId !== activeId) return;
      e.preventDefault();
      if (dir.includes("e")) {
        const maxW = Math.max(420, window.innerWidth - 24);
        const nextW = Math.max(400, Math.min(maxW, startW + (e.clientX - startX)));
        state.customWidth = nextW;
        dock.style.width = `${Math.round(nextW)}px`;
        dock.style.right = "auto";
      }
      if (dir.includes("n")) {
        const dockRect = dock.getBoundingClientRect();
        const wrapRect = canvasWrap.getBoundingClientRect();
        const chromeH = Math.max(80, dockRect.height - wrapRect.height);
        const maxH = Math.max(140, window.innerHeight - chromeH - 28);
        const nextH = Math.max(100, Math.min(maxH, startH + (startY - e.clientY)));
        state.customHeight = nextH;
        dock.classList.remove("tall");
        canvasWrap.style.height = `${Math.round(nextH)}px`;
        tallBtn.textContent = nextH >= 260 ? "紧凑" : "加高";
      }
      resizeCanvas();
      render();
    });

    const finishResize = (e) => {
      if (activeId === null || (e && e.pointerId !== activeId)) return;
      if (handle.releasePointerCapture) {
        try { handle.releasePointerCapture(activeId); } catch (_err) {}
      }
      activeId = null;
      dock.classList.remove("resizing");
      resizeCanvas();
      render();
    };
    handle.addEventListener("pointerup", finishResize);
    handle.addEventListener("pointercancel", finishResize);
  });

  const onKeyDown = (e) => {
    if (e.target && ["INPUT", "TEXTAREA", "SELECT"].includes(e.target.tagName)) return;
    if (e.code === "Space") {
      e.preventDefault();
      sendBridge({ action: "toggle_play" });
    } else if (e.code === "ArrowLeft" || e.code === "ArrowRight") {
      const tMax = getDuration();
      if (tMax <= 0) return;
      e.preventDefault();
      const step = e.shiftKey ? 0.5 : 0.05;
      const dir = e.code === "ArrowRight" ? 1 : -1;
      applyLocalSeek(state.cursorTime + dir * step, "seek", true);
    }
  };
  window.addEventListener("keydown", onKeyDown);

  function updateScrubberUI() {
    if (!scrubTrack) return;
    const tMax = getDuration();
    const cur = Math.max(0, Math.min(tMax, state.cursorTime));
    const pct = tMax > 1e-6 ? (cur / tMax) * 100 : 0;
    scrubFill.style.width = `${pct.toFixed(3)}%`;
    scrubThumb.style.left = `${pct.toFixed(3)}%`;
    scrubCurEl.textContent = `+${cur.toFixed(2)}s`;
    scrubTotalEl.textContent = `/ ${tMax.toFixed(2)}s`;
    const t0Abs = Number((state.data && state.data.t_rec_start_s) || 0);
    scrubAbsEl.textContent = `录包 ${(t0Abs + cur).toFixed(2)}s`;

    if (scrubView) {
      const vr = getViewRange();
      if (vr.zoomed && tMax > 1e-6) {
        const leftPct = (vr.t0 / tMax) * 100;
        const widthPct = Math.max(1.2, ((vr.t1 - vr.t0) / tMax) * 100);
        scrubView.hidden = false;
        scrubView.style.left = `${leftPct.toFixed(3)}%`;
        scrubView.style.width = `${Math.min(100 - leftPct, widthPct).toFixed(3)}%`;
      } else {
        scrubView.hidden = true;
      }
    }
  }

  function applyLocalSeek(tVal, actionName, forceSend) {
    const tMax = getDuration();
    if (tMax <= 0) return;
    const clamped = Math.max(0, Math.min(tMax, Number(tVal) || 0));
    state.cursorTime = clamped;
    const now = performance.now();
    state.lastSeekTarget = clamped;
    state.localSeekUntil = now + 1200;
    updateScrubberUI();
    render();
    if (forceSend || now - state.lastSeekSentAt >= 28) {
      state.lastSeekSentAt = now;
      sendBridge({ action: actionName || "seek", t: Number(clamped.toFixed(4)) });
    }
  }

  function seekAtScrubX(clientX, actionName, forceSend) {
    const tMax = getDuration();
    if (tMax <= 0 || !scrubTrack) return;
    const rect = scrubTrack.getBoundingClientRect();
    const frac = Math.max(0, Math.min(1, (clientX - rect.left) / Math.max(1, rect.width)));
    applyLocalSeek(frac * tMax, actionName, forceSend);
  }

  if (scrubTrack) {
    scrubTrack.addEventListener("pointerdown", (e) => {
      if (e.button !== 0) return;
      e.preventDefault();
      e.stopPropagation();
      state.scrubbing = true;
      scrubTrack.classList.add("dragging");
      if (scrubTrack.setPointerCapture) {
        try { scrubTrack.setPointerCapture(e.pointerId); } catch (_err) {}
      }
      seekAtScrubX(e.clientX, "scrub_start", true);
    });

    scrubTrack.addEventListener("pointermove", (e) => {
      const tMax = getDuration();
      if (tMax > 0) {
        const rect = scrubTrack.getBoundingClientRect();
        const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / Math.max(1, rect.width)));
        const ht = frac * tMax;
        const t0Abs = Number((state.data && state.data.t_rec_start_s) || 0);
        scrubHover.hidden = false;
        scrubHover.style.left = `${(frac * 100).toFixed(2)}%`;
        scrubHover.textContent = `+${ht.toFixed(2)}s (录包 ${(t0Abs + ht).toFixed(2)}s)`;
      }
      if (state.scrubbing) {
        seekAtScrubX(e.clientX, "seek", false);
      }
    });

    scrubTrack.addEventListener("pointerup", (e) => {
      if (!state.scrubbing) return;
      state.scrubbing = false;
      scrubTrack.classList.remove("dragging");
      if (scrubTrack.releasePointerCapture) {
        try { scrubTrack.releasePointerCapture(e.pointerId); } catch (_err) {}
      }
      seekAtScrubX(e.clientX, "scrub_end", true);
    });

    scrubTrack.addEventListener("pointercancel", () => {
      if (!state.scrubbing) return;
      state.scrubbing = false;
      scrubTrack.classList.remove("dragging");
      applyLocalSeek(state.cursorTime, "scrub_end", true);
    });

    scrubTrack.addEventListener("pointerleave", () => {
      if (!state.scrubbing) scrubHover.hidden = true;
    });

    scrubTrack.addEventListener("wheel", (e) => {
      const tMax = getDuration();
      if (tMax <= 0) return;
      e.preventDefault();
      e.stopPropagation();
      const step = e.shiftKey ? 0.5 : 0.05;
      const dir = e.deltaY > 0 ? 1 : -1;
      applyLocalSeek(state.cursorTime + dir * step, "seek", true);
    }, { passive: false });
  }

  function resizeCanvas() {
    const rect = canvasWrap.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const dpr = window.devicePixelRatio || 1;
    const targetW = Math.round(rect.width * dpr);
    const targetH = Math.round(rect.height * dpr);
    if (canvas.width !== targetW || canvas.height !== targetH) {
      canvas.width = targetW;
      canvas.height = targetH;
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  }

  let ro = null;
  if (typeof ResizeObserver !== "undefined") {
    ro = new ResizeObserver(() => {
      resizeCanvas();
      render();
    });
    ro.observe(canvasWrap);
  }

  const onWindowResize = () => {
    clampDockToViewport();
    resizeCanvas();
    render();
  };
  window.addEventListener("resize", onWindowResize);

  function canvasXToTime(clientX) {
    const vr = getViewRange();
    const rect = canvas.getBoundingClientRect();
    const padL = 48, padR = 14;
    const frac = Math.max(0, Math.min(1, (clientX - rect.left - padL) / Math.max(1, rect.width - padL - padR)));
    return vr.t0 + frac * (vr.t1 - vr.t0);
  }

  function seekAtCanvasX(clientX, actionName, forceSend) {
    const tMax = getDuration();
    if (tMax <= 0 || state.tab === "bars") return;
    applyLocalSeek(canvasXToTime(clientX), actionName, forceSend);
  }

  canvas.addEventListener("contextmenu", (e) => {
    if (state.tab !== "bars") e.preventDefault();
  });

  canvas.addEventListener("dblclick", (e) => {
    if (state.tab === "bars") return;
    e.preventDefault();
    resetZoom();
  });

  canvas.addEventListener("wheel", (e) => {
    if (state.tab === "bars") return;
    const tMax = getDuration();
    if (tMax <= 0) return;
    e.preventDefault();
    e.stopPropagation();
    const vr = getViewRange();
    const span = vr.t1 - vr.t0;
    const rect = canvas.getBoundingClientRect();
    const padL = 48, padR = 14;
    const frac = Math.max(0, Math.min(1, (e.clientX - rect.left - padL) / Math.max(1, rect.width - padL - padR)));
    const anchor = vr.t0 + frac * span;
    const zoomFactor = e.deltaY < 0 ? 0.8 : 1.25;
    const nextSpan = span * zoomFactor;
    setViewRange(anchor - frac * nextSpan, anchor + (1 - frac) * nextSpan);
  }, { passive: false });

  canvas.addEventListener("pointerdown", (e) => {
    e.stopPropagation();
    if (state.tab === "bars") {
      if (e.button !== 0) return;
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

    const tMax = getDuration();
    if (tMax <= 0) return;

    // Right-drag, middle-drag, or Alt+Left-drag pans the zoomed time window
    if (e.button === 1 || e.button === 2 || (e.button === 0 && e.altKey)) {
      e.preventDefault();
      const vr = getViewRange();
      state.panning = true;
      state.panMoved = false;
      state.panStartX = e.clientX;
      state.panStartT0 = vr.t0;
      state.panStartT1 = vr.t1;
      if (canvas.setPointerCapture) {
        try { canvas.setPointerCapture(e.pointerId); } catch (_err) {}
      }
      return;
    }

    if (e.button !== 0) return;

    // Shift+Left-drag box-zooms a time range
    if (e.shiftKey) {
      e.preventDefault();
      const rect = canvas.getBoundingClientRect();
      state.boxZooming = true;
      state.boxStartX = e.clientX - rect.left;
      state.boxCurX = state.boxStartX;
      if (canvas.setPointerCapture) {
        try { canvas.setPointerCapture(e.pointerId); } catch (_err) {}
      }
      render();
      return;
    }

    // Normal Left-click / drag seeks the 3D frame & timeline
    e.preventDefault();
    state.dragging = true;
    if (canvas.setPointerCapture) {
      try { canvas.setPointerCapture(e.pointerId); } catch (_err) {}
    }
    seekAtCanvasX(e.clientX, "scrub_start", true);
  });

  canvas.addEventListener("pointermove", (e) => {
    const rect = canvas.getBoundingClientRect();
    state.hoverX = e.clientX - rect.left;
    state.hoverY = e.clientY - rect.top;

    if (state.panning) {
      const padL = 48, padR = 14;
      const plotW = Math.max(1, rect.width - padL - padR);
      const span = state.panStartT1 - state.panStartT0;
      const dx = e.clientX - state.panStartX;
      if (Math.abs(dx) > 2) state.panMoved = true;
      const dt = -(dx / plotW) * span;
      const tMax = getDuration();
      let lo = state.panStartT0 + dt;
      let hi = state.panStartT1 + dt;
      if (lo < 0) {
        hi -= lo;
        lo = 0;
      }
      if (hi > tMax) {
        lo -= (hi - tMax);
        hi = tMax;
      }
      setViewRange(Math.max(0, lo), Math.min(tMax, hi));
      return;
    }

    if (state.boxZooming) {
      state.boxCurX = e.clientX - rect.left;
      render();
      return;
    }

    if (state.dragging) {
      seekAtCanvasX(e.clientX, "seek", false);
      return;
    }
    render();
  });

  const endCanvasPointer = (e, cancelled) => {
    if (state.panning) {
      state.panning = false;
      if (canvas.releasePointerCapture && e) {
        try { canvas.releasePointerCapture(e.pointerId); } catch (_err) {}
      }
      return;
    }
    if (state.boxZooming) {
      state.boxZooming = false;
      if (canvas.releasePointerCapture && e) {
        try { canvas.releasePointerCapture(e.pointerId); } catch (_err) {}
      }
      if (!cancelled && Math.abs(state.boxCurX - state.boxStartX) >= 10) {
        const rect = canvas.getBoundingClientRect();
        const tA = canvasXToTime(rect.left + state.boxStartX);
        const tB = canvasXToTime(rect.left + state.boxCurX);
        setViewRange(Math.min(tA, tB), Math.max(tA, tB));
      } else {
        render();
      }
      return;
    }
    if (state.dragging) {
      state.dragging = false;
      if (canvas.releasePointerCapture && e) {
        try { canvas.releasePointerCapture(e.pointerId); } catch (_err) {}
      }
      if (!cancelled && e) {
        seekAtCanvasX(e.clientX, "scrub_end", true);
      } else {
        applyLocalSeek(state.cursorTime, "scrub_end", true);
      }
    }
  };

  canvas.addEventListener("pointerup", (e) => endCanvasPointer(e, false));
  canvas.addEventListener("pointercancel", (e) => endCanvasPointer(e, true));

  canvas.addEventListener("pointerleave", () => {
    if (!state.dragging && !state.panning && !state.boxZooming) {
      state.hoverX = null;
      state.hoverY = null;
      tooltip.hidden = true;
      render();
    }
  });

  function buildSeries() {
    const d = state.data;
    if (!d) return { t: [], series: [], unit: "" };
    const isRealOnly = d.mode === "REAL";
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
        if (!isRealOnly) {
          series.push({ label: `${m.short} Sim`, color: col, style: "dashed", vals: d[sKey].map((row) => row[j]) });
        }
        if (state.tab === "q" && state.showDes && d.q_des_sim) {
          series.push({
            label: `${m.short} q_des`,
            color: col,
            style: isRealOnly ? "dashed" : "dotted",
            vals: d.q_des_sim.map((row) => row[j]),
          });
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
        if (!isRealOnly) {
          series.push({ label: `${ax} Sim`, color: cols[i], style: "dashed", vals: d[sKey].map((row) => row[i]) });
        }
      });
      return { t: d.t, series, unit };
    }

    if (state.tab === "cmd") {
      if (!d.cmd_vel || !d.cmd_vel.length) return { t: d.t, series: [], unit: "" };
      const axes = ["vx (m/s)", "vy (m/s)", "wz (r/s)"];
      const cols = ["#38bdf8", "#34d399", "#f59e0b"];
      axes.forEach((ax, i) => {
        series.push({ label: ax, color: cols[i], style: "solid", vals: d.cmd_vel.map((row) => row[i]) });
      });
      return { t: d.t, series, unit: "" };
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
      '<span class="r2s-leg-item" style="margin-left:auto;color:#94a3b8">左拖跳转 · 滚轮/Shift+框选缩放 · 右键平移 · 拖边缩放面板</span>';

    const padL = 48, padR = 14, padT = 12, padB = 22;
    const plotW = Math.max(10, w - padL - padR);
    const plotH = Math.max(10, h - padT - padB);
    const vr = getViewRange();
    const t0 = vr.t0;
    const t1 = Math.max(t0 + 1e-4, vr.t1);
    const tSpan = t1 - t0;

    // Auto-scale Y strictly over the visible X window
    let yMin = Infinity, yMax = -Infinity;
    for (const s of series) {
      for (let i = 0; i < t.length; i++) {
        if (t[i] < t0 - 1e-6 || t[i] > t1 + 1e-6) continue;
        const v = s.vals[i];
        if (Number.isFinite(v)) {
          if (v < yMin) yMin = v;
          if (v > yMax) yMax = v;
        }
      }
    }
    if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
      for (const s of series) {
        for (const v of s.vals) {
          if (Number.isFinite(v)) {
            if (v < yMin) yMin = v;
            if (v > yMax) yMax = v;
          }
        }
      }
    }
    if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
      yMin = -1; yMax = 1;
    }
    const span = Math.max(1e-2, yMax - yMin);
    yMin -= span * 0.1;
    yMax += span * 0.1;

    const xOf = (tv) => padL + ((tv - t0) / tSpan) * plotW;
    const yOf = (yv) => padT + (1 - (yv - yMin) / (yMax - yMin)) * plotH;

    // Warmup shaded region (first 0.05s)
    if (t0 < 0.05) {
      const wX0 = Math.max(padL, xOf(0));
      const wX1 = Math.min(w - padR, xOf(0.05));
      if (wX1 > wX0) {
        ctx.fillStyle = "rgba(148,163,184,0.08)";
        ctx.fillRect(wX0, padT, wX1 - wX0, plotH);
      }
    }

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
      const tv = t0 + (tSpan * g) / 5;
      const x = xOf(tv);
      ctx.beginPath();
      ctx.moveTo(x, padT);
      ctx.lineTo(x, padT + plotH);
      ctx.stroke();
      ctx.fillText(`${tv.toFixed(tSpan < 0.5 ? 3 : 2)}s`, x - 14, h - 6);
    }

    // Curves clipped to plot area
    ctx.save();
    ctx.beginPath();
    ctx.rect(padL, padT, plotW, plotH);
    ctx.clip();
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
        if (i + 1 < t.length && t[i + 1] < t0) continue;
        if (i > 0 && t[i - 1] > t1) break;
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

    // Shift+drag box zoom overlay
    if (state.boxZooming) {
      const bx0 = Math.max(padL, Math.min(w - padR, Math.min(state.boxStartX, state.boxCurX)));
      const bx1 = Math.max(padL, Math.min(w - padR, Math.max(state.boxStartX, state.boxCurX)));
      ctx.fillStyle = "rgba(56,189,248,0.18)";
      ctx.fillRect(bx0, padT, bx1 - bx0, plotH);
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 1;
      ctx.strokeRect(bx0, padT, bx1 - bx0, plotH);
    }

    // Live 3D playback cursor
    if (state.cursorTime >= t0 && state.cursorTime <= t1) {
      const cx = xOf(state.cursorTime);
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
    }
    ctx.restore();

    // Hover readout
    if (!state.boxZooming && state.hoverX !== null && state.hoverX >= padL && state.hoverX <= w - padR) {
      const ht = t0 + ((state.hoverX - padL) / plotW) * tSpan;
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
            state.viewT0 = 0;
            state.viewT1 = null;
            state.lastSeekTarget = null;
            badgeEl.textContent = parsed.mode || "L1";
            badgeEl.dataset.mode = parsed.mode || "L1";
            const m = parsed.metrics || {};
            if (parsed.mode === "REAL") {
              metaEl.textContent = `${parsed.policy || ""} · 纯实机回放 ${Number(m.duration_s || 0).toFixed(1)}s · Roll p2p ${Number(m.real_roll_p2p_deg || 0).toFixed(1)}° (${Number(m.real_roll_peak_hz || 0).toFixed(2)}Hz) · Pitch ${Number(m.real_pitch_mean_deg || 0).toFixed(1)}° · 跟踪RMSE ${Number(m.real_track_rmse_dm20_deg || 0).toFixed(1)}°`;
            } else {
              metaEl.textContent = `${parsed.policy || ""} · t0=${Number(m.t0_s || 0).toFixed(2)}s · qRMSE ${Number(m.q_rmse_dm20_deg || 0).toFixed(2)}° · 倾角差 ${Number(m.grav_angle_rmse_deg || 0).toFixed(2)}° · τRMSE ${Number(m.tau_rmse_dm20_nm || 0).toFixed(2)}Nm`;
            }
            if (firstLoad) selectTop3();
            else buildJointGrid();
            updateZoomUI();
            updateScrubberUI();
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
        const now = performance.now();
        const tol = Math.max(0.05, getDuration() * 0.015);
        if (state.lastSeekTarget !== null && Math.abs(ct - state.lastSeekTarget) <= tol) {
          state.lastSeekTarget = null;
          state.localSeekUntil = 0;
        }
        const isLocallyDragging = state.scrubbing || state.dragging || now < state.localSeekUntil;
        if (!isLocallyDragging) {
          state.cursorTime = ct;
          updateScrubberUI();
        }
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
  const pollTimer = setInterval(pollDomBridges, 40);
  window.__PIKACHU_R2S_CLEANUP__ = () => {
    clearInterval(pollTimer);
    if (ro) ro.disconnect();
    window.removeEventListener("keydown", onKeyDown);
    window.removeEventListener("resize", onWindowResize);
    styleEl.remove();
    mount.remove();
  };
})();
