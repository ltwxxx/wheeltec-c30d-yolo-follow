/* BTF WASD turbo drive page: live camera + keyboard/pointer direct drive. */
(() => {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const MODE_LABEL = { idle: '待机', armed: '已接管', tracking: '自动任务中', holding: '已停车 · 保持', estop: '急停锁存' };
  let state = null;
  let keys = new Set();
  let sendTimer = null;
  let sendBusy = false;
  let cmdRtt = null;     // last /api/direct/manual round-trip (ms)
  let armPromise = null;
  let armBusySince = 0;   // >0 while /api/direct/arm precheck is running (~7 s)
  let speed = 1.0;
  let spin = 4.0;   // user-set rotation rate (rad/s) used by A/D
  let maxLinear = 1.0, maxReverse = 1.0, maxTurnMoving = 2.5, maxSpin = 4.0;
  let limitsBusy = false;
  let camMode = 'smooth';
  function syncCamModeUI() {
    document.querySelectorAll('.drv-mode-btn').forEach((b) => b.classList.toggle('is-active', b.dataset.mode === camMode));
    document.body.dataset.cam = camMode;
    const m = state && state.sensor && state.sensor.camera_stream;
    const modes = (m && m.modes) || {};
    const lab = (modes[camMode] && modes[camMode].label) || camMode;
    if (camMode === 'off') {
      stopCameraStream();
      setText('drvCamModeNote', '无画面 · 视频流已停');
      setText('drvCamAge', 'NO VIDEO');
    } else {
      if (camOff) resumeCamera();
      if (m && m.width) setText('drvCamModeNote', `${lab} · ${m.width}×${m.height}`);
    }
  }
  let unlimited = false;
  let lastCameraAt = 0;
  let camBusy = false, camUrl = null;
  const logs = [];

  function setText(id, v) { const e = $(id); if (e) e.textContent = v; }
  function num(v, d = 2) { return (typeof v === 'number' && Number.isFinite(v)) ? v.toFixed(d) : '—'; }
  function log(msg, level = 'info') {
    logs.unshift({ t: new Date().toLocaleTimeString('zh-CN', { hour12: false }), msg, level });
    if (logs.length > 40) logs.length = 40;
    const host = $('drvLog'); if (!host) return;
    host.replaceChildren(...logs.map((l) => {
      const li = document.createElement('li'); li.className = l.level === 'warn' ? 'is-warn' : l.level === 'danger' ? 'is-danger' : '';
      const b = document.createElement('b'); b.textContent = l.t; const s = document.createElement('span'); s.textContent = l.msg;
      li.append(b, s); return li;
    }));
  }
  async function api(path, body, timeout = 15000) {
    const ac = new AbortController(); const to = setTimeout(() => ac.abort(), timeout);
    try {
      const init = { method: body === undefined ? 'GET' : 'POST', cache: 'no-store', headers: {}, signal: ac.signal };
      if (body !== undefined) { init.headers['Content-Type'] = 'application/json'; init.body = JSON.stringify(body || {}); }
      const r = await fetch(path, init);
      let j = null; try { j = await r.json(); } catch (_) { /* ignore */ }
      if (!j) throw new Error('HTTP ' + r.status);
      if (j.ok === false || !r.ok) throw new Error(j.error || ('HTTP ' + r.status));
      return j;
    } finally { clearTimeout(to); }
  }
  const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

  // ------------------------------------------------------------- state / render
  async function refresh() {
    try {
      state = await api('/api/state', undefined, 6000);
      const m = state.motion || {}; const lim = m.limits || {};
      unlimited = !!m.unlimited;
      if (typeof lim.direct_max_linear_mps === 'number') maxLinear = lim.direct_max_linear_mps;
      if (typeof lim.direct_max_reverse_mps === 'number') maxReverse = lim.direct_max_reverse_mps;
      if (typeof lim.direct_max_turn_moving_rad_s === 'number') maxTurnMoving = lim.direct_max_turn_moving_rad_s;
      if (typeof lim.direct_max_spin_rad_s === 'number') maxSpin = lim.direct_max_spin_rad_s;
      camMode = (state.sensor && state.sensor.camera_stream && state.sensor.camera_stream.mode) || camMode;
      syncCamModeUI();
      if (typeof lim.direct_max_spin_rad_s === 'number' && spin > maxSpin) spin = maxSpin;
      if (!unlimited && speed > maxLinear) speed = maxLinear;
      if (spin > maxSpin) spin = maxSpin;
      const sp = $('drvSpeed');
      if (sp) { sp.max = String(maxLinear); if (Number(sp.value) > maxLinear) sp.value = String(maxLinear); }
      render(); syncSpeedUI();
      return state;
    } catch (e) { log('刷新失败：' + e.message, 'warn'); return state; }
  }

  function syncSpeedUI() {
    setText('drvSpeedOut', `${speed.toFixed(2)} m/s`);
    setText('drvSpinOut', `${spin.toFixed(2)} rad/s`);
    const sp = $('drvSpin');
    if (sp) { sp.max = String(maxSpin); if (Number(sp.value) > maxSpin) sp.value = String(maxSpin); }
    setText('drvLimitsOut', `生效 ${maxLinear.toFixed(2)} m/s · ${maxSpin.toFixed(2)} rad/s`);
    document.querySelectorAll('.drv-preset').forEach((b) => b.classList.toggle('is-active', Math.abs(Number(b.dataset.speed) - speed) < 0.005));
  }

  function renderSpeed(vx, vy) {
    if (typeof vx === 'number' && typeof vy === 'number') {
      const mps = Math.hypot(vx, vy);
      const kmh = mps * 3.6;
      setText('drvSpeedNow', kmh.toFixed(1));
      const dirTag = vx < -0.03 ? ' · 后退' : '';
      setText('drvSpeedMs', `${mps.toFixed(2)} m/s${dirTag} · 轮速里程计`);
      setText('drvSpeedRow', `${kmh.toFixed(1)} km/h`);
      lastSpeed = { vx, vy };
    } else if (lastSpeed) {
      setText('drvSpeedNow', '—'); setText('drvSpeedMs', 'odom 不可用'); setText('drvSpeedRow', '—');
    }
  }
  let lastSpeed = null;
  let speedBusy = false;
  async function refreshSpeed() {
    if (speedBusy || document.hidden) return;
    speedBusy = true;
    try {
      const r = await fetch('/api/speed', { cache: 'no-store' });
      if (r.ok) {
        const j = await r.json();
        if (j && j.ok && typeof j.vx_mps === 'number') { renderSpeed(j.vx_mps, typeof j.vy_mps === 'number' ? j.vy_mps : 0); lastSpeed = { vx: j.vx_mps, vy: j.vy_mps || 0 }; }
      }
    } catch (_) { /* keep last value */ }
    finally { speedBusy = false; }
  }

  function render() {
    if (!state) return;
    const m = state.motion || {};
    const s = state.sensor || {};
    const mode = m.mode || 'idle';
    const backend = m.backend || 'lease';
    document.body.dataset.state = mode;
    const pill = $('drvStatePill'); if (pill) pill.className = 'state-pill state-pill--' + mode;
    let modeText = MODE_LABEL[mode] || mode;
    if (mode === 'armed') modeText = backend === 'direct' ? '极速直驱 · 已接管' : '已接管 · 零速待命';
    setText('drvStateText', modeText);
    setText('drvHeroMode', modeText);
    setText('drvBatteryBadge', m.safety && typeof m.safety.voltage === 'number' ? `${m.safety.voltage.toFixed(2)} V` : '— V');
    const badge = $('drvBatteryBadge'); if (badge) badge.classList.toggle('is-low', !!(m.safety && m.safety.voltage && m.safety.voltage < 11.0));
    const be = $('drvBackendChip');
    if (be) {
      if (mode === 'armed' && backend === 'direct' && unlimited) { be.textContent = '无上限直驱 · 激活'; be.className = 'chip chip--red'; }
      else if (mode === 'armed' && backend === 'direct') { be.textContent = '极速直驱激活'; be.className = 'chip chip--teal'; }
      else if (m.lease_held) { be.textContent = '普通 lease'; be.className = 'chip chip--amber'; }
      else if (mode === 'estop') { be.textContent = '急停'; be.className = 'chip chip--red'; }
      else { be.textContent = '未接管'; be.className = 'chip chip--quiet'; }
    }
    // banner
    const bn = $('drvBanner');
    if (bn) {
      let text = '', cls = '';
      const reason = m.reason || '';
      if (mode === 'estop') { text = '急停锁存：已释放控制权。请先点“复位保持”，再按 WASD 或“进入极速直驱”。'; cls = 'is-error'; }
      else if (mode === 'holding') { text = '安全停车保持：' + reason + '。按一次 W/A/S/D 会自动复位并接管（约 7 秒预检），或先点「复位保持」再点「进入极速直驱」。'; cls = 'is-warn'; }
      else if (mode === 'tracking') { text = '自动任务进行中：' + reason; }
      else if (mode === 'armed' && backend === 'direct' && unlimited) { text = '无上限模式已开启 · 软件不限速（协议上限 ±32.7 m/s / rad/s）；按住 WASD 行驶，松开即停。'; cls = 'is-error'; }
      else if (mode === 'armed' && backend === 'direct') { text = '极速直驱已就绪 · 按住 W/A/S/D 行驶，松开即停。'; }
      else if (mode === 'armed') { text = '当前是普通 lease（0.25 m/s 上限）；按 WASD 或点“进入极速直驱”切换到直驱 1.0 m/s。'; cls = 'is-warn'; }
      else { text = '待机：点「进入极速直驱」或按住 W/A/S/D 开始接管（约 7 秒预检：停旧台 → 停旧执行器 → 启动直驱节点）。'; }
      if (armBusySince) {
        const waited = Math.max(0, Math.round((Date.now() - armBusySince) / 1000));
        text = `正在进入极速直驱… 已等待 ${waited} 秒（预检约 7 秒：停旧台 → 停旧执行器 → 启动直驱节点，请保持按住按键）`;
        cls = '';
      }
      bn.textContent = text; bn.className = 'ctl-banner' + (cls ? ' ' + cls : '');
    }
    // stats
    const modeStr = `${MODE_LABEL[mode] || mode}${backend === 'direct' ? ' / direct' : (backend === 'lease' ? ' / lease' : '')}`;
    setText('drvMode', modeStr + (m.track_state && m.track_state !== 'idle' ? ' · ' + m.track_state : ''));
    const lc = m.last_command || {};
    setText('drvCmd', `${num(lc.forward_mps, 2)} m/s · ${num(lc.turn_rad_s, 2)} rad/s${lc.source ? ' · ' + lc.source : ''}`);
    setText('drvLimit', `直驱 ${maxLinear.toFixed(2)} m/s / ${maxTurnMoving.toFixed(1)} rad/s / 原地 ${maxSpin.toFixed(1)} rad/s`);
    setText('drvLimitChip', `${maxLinear.toFixed(2)} m/s${unlimited ? ' · 无上限' : ''}`);
    const sf = m.safety || {};
    setText('drvClear', `${num(sf.front_min_m, 2)} / ${num(sf.rear_min_m, 2)} m`);
    // ---- live speed (from /odom twist: body-frame vx/vy, m/s -> km/h) ----
    const od = (state.sensor || {}).odom || {};
    renderSpeed(od.available !== false ? od.vx_mps : null, od.vy_mps);
    setText('drvVoltage', typeof sf.voltage === 'number' ? `${sf.voltage.toFixed(2)} V` : '— V');
    setText('drvHeartbeat', (typeof m.heartbeat_age_s === 'number' ? `${m.heartbeat_age_s.toFixed(1)} s 前` : '—')
      + (cmdRtt != null ? ` · 指令 RTT ${cmdRtt.toFixed(0)} ms` : ''));
    // if we lost direct control while a key is held, stop the loop
    if (keys.size && !(mode === 'armed' && backend === 'direct')) clearKeys(false);
    // camera status from state
    const cs = s.camera_stream || {};
    if (camMode === 'off') {
      setText('drvCamSize', '无画面'); setText('drvCamFps', '—'); setText('drvCamLatency', '—');
      const c = $('drvCamChip'); if (c) { c.textContent = '无画面模式'; c.className = 'chip chip--quiet'; }
    } else if (cs.available) {
      setText('drvCamSize', `${cs.width}×${cs.height}`);
      setText('drvCamFps', `${num(cs.rate_hz, 1)} fps`);
      setText('drvCamLatency', `${Math.round(cs.age_ms || 0)} ms`);
      if (Date.now() - lastCameraAt < 2000) {
        const c = $('drvCamChip'); if (c) { c.textContent = '实时画面'; c.className = 'chip chip--teal'; }
        $('drvCamEmpty').style.display = 'none';
      }
    } else {
      setText('drvCamSize', '—'); setText('drvCamFps', '—'); setText('drvCamLatency', '—');
      const c = $('drvCamChip'); if (c) { c.textContent = '等待画面'; c.className = 'chip chip--quiet'; }
    }
    const rst = $('drvResetBtn'); if (rst) rst.disabled = !(mode === 'holding' || mode === 'estop');
    const ab = $('drvArmBtn');
    if (ab) { ab.disabled = !!armBusySince; ab.textContent = armBusySince ? '接管中…' : '进入极速直驱'; }
    const ub = $('drvUnlimitedBtn');
    if (ub) {
      ub.textContent = unlimited ? '无上限模式：开（软件不限速）' : '无上限模式：关';
      ub.classList.toggle('is-on', unlimited);
      ub.disabled = !(mode === 'armed' && backend === 'direct');
    }
    const mp = $('drvMaxPreset'); if (mp) mp.hidden = !(unlimited && mode === 'armed' && backend === 'direct');
  }

  // ------------------------------------------------------------- camera
  // Low-latency path: a single MJPEG multipart stream (server pushes each new
  // JPEG frame immediately -> no 140 ms polling gap, no per-frame HTTP).
  // Falls back to the old polling loop when streaming is unavailable.
  let camStreamOn = false;
  let camOff = false;
  function stopCameraStream() {
    if (camOff) return;
    camOff = true;
    camStreamOn = false;
    const img = $('drvCam');
    if (img) { img.onerror = null; img.onload = null; img.removeAttribute('src'); }
    const empty = $('drvCamEmpty');
    if (empty) { empty.textContent = '无画面操作模式 · 视频流已停止，CPU / Wi-Fi 让给驾驶'; empty.style.display = 'flex'; }
  }
  function resumeCamera() {
    camOff = false;
    const empty = $('drvCamEmpty');
    if (empty) { empty.textContent = '等待摄像头画面…'; empty.style.display = 'flex'; }
    startCameraStream();
  }
  function startCameraStream() {
    if (camMode === 'off') return;
    const img = $('drvCam');
    if (!img || camStreamOn) return;
    camStreamOn = true;
    img.onload = () => { lastCameraAt = Date.now(); $('drvCamEmpty').style.display = 'none'; };
    img.onerror = () => {
      camStreamOn = false;
      img.onerror = null;
      if (!document.hidden && camMode !== 'off') setTimeout(startCameraStream, 1500);
    };
    img.src = '/api/camera.mjpg?t=' + Date.now();
    setText('drvCamAge', 'CAM STREAM');
  }
  async function refreshCamera() {
    if (camMode === 'off') return;     // no-video mode: no polling either
    if (camStreamOn) return;           // streaming already running
    if (camBusy || document.hidden) return;
    camBusy = true;
    try {
      const r = await fetch('/api/camera.jpg?t=' + Date.now(), { cache: 'no-store' });
      if (!r.ok) throw new Error('HTTP ' + r.status);
      const b = await r.blob();
      const u = URL.createObjectURL(b);
      const img = $('drvCam');
      const old = camUrl; camUrl = u;
      img.onload = () => { lastCameraAt = Date.now(); if (old) URL.revokeObjectURL(old); $('drvCamEmpty').style.display = 'none'; };
      img.src = u;
      if (old && !img.onload) URL.revokeObjectURL(old);
      setText('drvCamAge', 'CAM LIVE');
    } catch (_) { /* keep last picture; status poll will show unavailable */ }
    finally { camBusy = false; }
  }

  // ------------------------------------------------------------- direct drive
  function vector() {
    const up = keys.has('KeyW') || keys.has('ArrowUp');
    const down = keys.has('KeyS') || keys.has('ArrowDown');
    const left = keys.has('KeyA') || keys.has('ArrowLeft');
    const right = keys.has('KeyD') || keys.has('ArrowRight');
    const f = (up ? 1 : 0) - (down ? 1 : 0);
    // ROS yaw: +angular.z = CCW = turn LEFT; D (right) must be negative.
    const t = (left ? 1 : 0) - (right ? 1 : 0);
    let fwd = 0;
    if (f > 0) fwd = Math.min(speed, maxLinear);
    else if (f < 0) fwd = -Math.min(speed, maxReverse);
    let turn = 0;
    if (t !== 0) turn = t * Math.min(spin, Math.abs(fwd) > 1e-9 ? maxTurnMoving : maxSpin);
    return { forward_mps: fwd, turn_rad_s: turn };
  }

  function isDirectLive() { return state && state.motion && state.motion.mode === 'armed' && state.motion.backend === 'direct'; }

  async function enterDirect() {
    if (armPromise) return armPromise;
    armBusySince = Date.now();
    armPromise = (async () => {
      let s = state && state.motion ? state.motion : null;
      if (s && s.mode === 'estop') throw new Error('急停锁存：请先点“复位保持”');
      if (s && s.mode === 'holding') { await api('/api/reset', {}); await sleep(1200); s = (await refresh()).motion; }
      if (s && s.mode === 'armed' && s.backend === 'lease') {
        await api('/api/stop', {}); await sleep(2500); s = (await refresh()).motion;
      }
      if (!(s && s.mode === 'armed' && s.backend === 'direct')) {
        log('正在进入极速直驱（停止旧台/旧执行器 → 启动直驱节点）…');
        await api('/api/direct/arm', {}, 30000);
        await sleep(750);   // let the /api/state aggregator cache refresh
        await refresh();
        if (!isDirectLive()) throw new Error('直驱未就绪，请稍后再试');
        log('极速直驱已接管：/cmd_vel → btf_direct_drive');
      }
      return true;
    })();
    try { return await armPromise; } finally { armPromise = null; armBusySince = 0; }
  }

  async function sendOnce() {
    if (sendBusy) return;
    if (!isDirectLive()) return;
    if (!keys.size) return;
    sendBusy = true;
    try {
      const v = vector();
      const t0 = performance.now();
      await api('/api/direct/manual', v, 5000);
      cmdRtt = performance.now() - t0;
    } catch (e) {
      log('行驶指令失败：' + e.message, 'warn');
      clearKeys(true);
    } finally { sendBusy = false; }
  }
  function startSender() {
    if (sendTimer) return;
    sendTimer = setInterval(sendOnce, 25);   // 40 Hz command stream (was 90 ms = 11 Hz)
    sendOnce();
  }
  function stopSender(sendZero) {
    if (sendTimer) { clearInterval(sendTimer); sendTimer = null; }
    if (sendZero && isDirectLive()) {
      fetch('/api/direct/manual', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{"forward_mps":0,"turn_rad_s":0}', cache: 'no-store' }).catch(() => {});
    }
  }
  function clearKeys(sendZero) {
    keys.clear(); document.querySelectorAll('.drv-key.is-active').forEach((b) => b.classList.remove('is-active'));
    stopSender(sendZero !== false);
  }
  async function onKeyDown(code) {
    if (keys.has(code)) return;
    keys.add(code); startSender();   // sends immediately if direct; otherwise arms first below
    if (isDirectLive()) return;
    try { await enterDirect(); if (keys.size) startSender(); }
    catch (e) { log(e.message, 'danger'); clearKeys(false); }
  }
  function onKeyUp(code) {
    keys.delete(code);
    document.querySelectorAll(`.drv-key[data-key="${code}"]`).forEach((b) => b.classList.remove('is-active'));
    if (!keys.size) stopSender(true);
  }

  // ------------------------------------------------------------- actions
  async function stopAll() { clearKeys(false); try { await api('/api/stop', {}); } catch (e) { log('停车失败：' + e.message, 'warn'); } await refresh(); log('已停车并释放控制权'); }
  async function resetHold() { clearKeys(false); try { await api('/api/reset', {}); await sleep(1000); await refresh(); log('已复位，等待重新接管'); } catch (e) { log('复位失败：' + e.message, 'warn'); } }
  async function estop() { clearKeys(false); try { await api('/api/estop', {}); log('急停：/stop 已发送并释放控制权', 'danger'); } catch (e) { log('急停失败：' + e.message, 'danger'); } await refresh(); }

  // ------------------------------------------------------------- init
  function init() {
    // keyboard
    window.addEventListener('keydown', (ev) => {
      const code = ev.code;
      if (!['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(code)) return;
      ev.preventDefault();
      if (ev.repeat) return;
      const b = document.querySelector(`.drv-key[data-key="${code}"]`); if (b) b.classList.add('is-active');
      onKeyDown(code);
    });
    window.addEventListener('keyup', (ev) => {
      if (!['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(ev.code)) return;
      ev.preventDefault(); onKeyUp(ev.code);
    });
    window.addEventListener('blur', () => { if (keys.size) { clearKeys(true); log('窗口失焦：已停止'); } });
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) { if (keys.size) clearKeys(true); }
      else { refresh(); refreshCamera(); }
    });
    window.addEventListener('beforeunload', () => {
      try { navigator.sendBeacon && navigator.sendBeacon('/api/stop', new Blob(['{}'], { type: 'application/json' })); } catch (_) { /* ignore */ }
    });
    // on-screen WASD buttons
    document.querySelectorAll('.drv-key').forEach((btn) => {
      const code = btn.dataset.key;
      const down = (ev) => { ev.preventDefault(); try { btn.setPointerCapture(ev.pointerId); } catch (_) {} btn.classList.add('is-active'); onKeyDown(code); };
      const up = (ev) => { ev.preventDefault(); const was = keys.has(code); btn.classList.remove('is-active'); if (was) onKeyUp(code); };
      btn.addEventListener('pointerdown', down);
      btn.addEventListener('pointerup', up);
      btn.addEventListener('pointercancel', up);
      btn.addEventListener('lostpointercapture', () => { if (keys.has(code)) { btn.classList.remove('is-active'); onKeyUp(code); } });
      btn.addEventListener('contextmenu', (e) => e.preventDefault());
    });
    // speed controls
    document.querySelectorAll('.drv-preset').forEach((b) => b.addEventListener('click', () => {
      speed = Math.max(0.25, Math.min(maxLinear, Number(b.dataset.speed)));
      const sp = $('drvSpeed'); if (sp) sp.value = String(speed);
      syncSpeedUI(); log(`速度档位：${speed.toFixed(2)} m/s`);
    }));
    $('drvSpeed').addEventListener('input', (ev) => { speed = Math.max(0.25, Math.min(maxLinear, Number(ev.target.value))); syncSpeedUI(); });
    const spinEl = $('drvSpin');
    if (spinEl) spinEl.addEventListener('input', (ev) => { spin = Math.max(0.2, Math.min(maxSpin, Number(ev.target.value))); syncSpeedUI(); });
    document.querySelectorAll('.drv-mode-btn').forEach((b) => b.addEventListener('click', async () => {
      const want = b.dataset.mode;
      if (!want || want === camMode) return;
      try {
        const r = await api('/api/camera/mode', { mode: want }, 8000);
        camMode = (r && r.mode) || want;
        syncCamModeUI();
        log(`画面模式：${b.textContent}（${camMode}）`, 'good');
      } catch (e) { log('切换画面模式失败：' + e.message, 'danger'); }
    }));
    const applyEl = $('drvApplyLimits');
    if (applyEl) applyEl.addEventListener('click', async () => {
      if (limitsBusy) return;
      limitsBusy = true;
      try {
        const r = await api('/api/direct/limits', { max_linear_mps: speed, max_spin_rad_s: spin }, 8000);
        if (r && r.motion) { state = state || {}; state.motion = r.motion; }
        log(`限速已应用：最高 ${speed.toFixed(2)} m/s · 旋转 ${spin.toFixed(2)} rad/s`, 'good');
      } catch (e) { log('应用限速失败：' + e.message, 'danger'); }
      finally { limitsBusy = false; syncSpeedUI(); }
    });
    // unlimited toggle
    $('drvUnlimitedBtn').addEventListener('click', async () => {
      try {
        if (!isDirectLive()) { await enterDirect(); }
        const want = !(state && state.motion && state.motion.unlimited);
        if (want) {
          const ok = window.confirm('无上限模式：解除全部软件限速，速度只受串口协议（±32.7 m/s / rad/s）与电机/电池物理极限约束。\n高速极易撞车/翻车，且已无距离自动停车。确定开启？');
          if (!ok) return;
        }
        await api('/api/direct/unlimited', { on: want }, 8000);
        await sleep(250); await refresh();
        log(want ? '无上限模式：已开启（软件不限速）' : '无上限模式：已关闭（恢复 1.0 m/s 直驱上限）', want ? 'danger' : 'info');
      } catch (e) { log('切换无上限模式失败：' + e.message, 'danger'); }
    });
    // buttons
    $('drvArmBtn').addEventListener('click', async () => {
      try { await enterDirect(); log('已进入极速直驱，可以按住 WASD 驾驶'); }
      catch (e) { log(e.message, 'danger'); }
    });
    $('drvStopBtn').addEventListener('click', stopAll);
    $('drvResetBtn').addEventListener('click', resetHold);
    $('drvEstopTop').addEventListener('click', estop);
    // clock + heartbeat
    const tick = () => { const d = new Date(); setText('drvClock', d.toLocaleTimeString('zh-CN', { hour12: false })); };
    tick(); setInterval(tick, 1000);
    setInterval(() => fetch('/api/heartbeat', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: '{}', cache: 'no-store' }).catch(() => {}), 1000);
    refresh(); setInterval(refresh, 700);
    refreshSpeed(); setInterval(refreshSpeed, 200);   // live speed HUD (5 Hz, fresh odom)
    startCameraStream();
    refreshCamera(); setInterval(refreshCamera, 140);
    syncSpeedUI();
  }
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init); else init();
})();
