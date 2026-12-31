(() => {
  'use strict';
  const el = id => document.getElementById(id);
  const keys = [...document.querySelectorAll('[data-key]')];
  const profiles = [...document.querySelectorAll('[data-speed]')];
  const inputs = new Map();
  const arrows = new Map([['ArrowUp','W'],['ArrowLeft','A'],['ArrowDown','S'],['ArrowRight','D']]);
  let owner = '', pending = '', message = '', state = null, epoch = 0;
  let lastFrame = -Infinity, lastStatus = -Infinity, frameId = '', speed = .25;
  let sending = false, changed = false, beating = false, guide = true;
  const camera = el('camera'), context = camera.getContext('2d', {alpha:false});
  const qualities = ['low','medium','high'], draws = [];
  const frameRequests = new Set();
  let quality = 0, fastFrames = 0, frameTimer, lastRequest, lastDrawRequest = -Infinity, statusRequest;
  let suspended = document.hidden;
  const switchHint = '直驱正在使用底盘。请先点「停车并释放」，再切换页面。';
  const fresh = () => !suspended && !document.hidden && performance.now()-lastFrame < 850;
  const online = () => performance.now()-lastStatus < 1600;
  const cameraOK = () => {
    const info = state?.sensor?.camera_stream;
    return info?.available === true && Number.isFinite(info.age_ms) && info.age_ms >= 0 && info.age_ms <= 750;
  };
  const ready = () => !!owner && online() && fresh() && cameraOK() && !pending && document.hasFocus();
  const format = n => Number.isFinite(n) ? n.toFixed(2) : '—';
  const show = (id, value) => { if (el(id).textContent !== value) el(id).textContent = value; };

  async function api(action, data, timeout=2000, signal=AbortSignal.timeout(timeout)) {
    const init = {cache:'no-store', signal};
    if (data) Object.assign(init, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(data)});
    const response = await fetch('/direct/api/'+action, init);
    if (action === 'state' && response.status === 401) window.dispatchEvent(new Event('console-unauthorized'));
    const result = await response.json();
    if (!response.ok || result.ok === false) throw Error(result.error || '车端未响应');
    return result;
  }

  function paint() {
    const m = state?.motion, connected = online(), live = fresh(), driving = ready();
    const active = connected && m?.lease_held;
    const reset = connected && ['holding','estop'].includes(m?.mode);
    const locked = connected && m?.mode === 'estop';
    const safety = connected ? m?.safety : null;
    const cmd = connected ? m?.last_command : null;
    show('connection', connected ? '已连接' : '等待连接');
    el('connection').dataset.tone = connected ? 'good' : 'warn';
    show('volts', format(safety?.voltage)+' V');
    show('front', format(safety?.front_min_m));
    show('rear', format(safety?.rear_min_m));
    show('forward', format(cmd?.forward_mps));
    show('turn', format(cmd?.turn_rad_s));
    show('feed', live ? '实时画面' : '画面暂停');
    el('feed').dataset.tone = live ? 'good' : '';
    const now = performance.now();
    while (draws.length && now-draws[0] >= 1000) draws.shift();
    show('stream', live ? draws.length+' FPS · '+Math.round(now-lastFrame)+' ms' : '— FPS');
    camera.hidden = !live;
    el('waiting').hidden = live;
    el('aim').hidden = !guide || !live;
    show('cameraNote', connected ? '等待最新相机画面…' : '等待小车连接…');
    for (const button of keys) {
      button.disabled = !driving;
      button.classList.toggle('down', [...inputs.values()].includes(button.dataset.key));
    }
    el('arm').hidden = !!owner || !!active || !!reset;
    el('arm').disabled = !!pending || !connected || !live || !cameraOK() || state?.can_arm !== true || m?.mode !== 'idle';
    el('release').disabled = !!(pending && pending !== 'arm') || (!owner && !active && pending !== 'arm');
    el('reset').hidden = !reset;
    el('reset').disabled = !!pending;
    let mode = '未接管', title = '直驱待机', note = '接管后暂停跟随与建图，停车并释放后恢复。';
    if (!connected) {
      mode = '离线'; title = '正在连接车端直驱服务'; note = '确认小车在线后，画面和状态会自动恢复。';
    } else if (locked || reset) {
      mode = locked ? '急停锁定' : '停车保持'; title = mode;
      note = (m.reason || '请检查周边环境')+' · 确认安全后手动复位';
    } else if (active && !owner) {
      mode = '仅查看'; title = '其他页面已接管直驱';
      note = (m.unlimited ? '外部无上限模式已开启。' : '')+'如需切换，请先停车并释放控制权。';
    } else if (owner) {
      mode = '已接管'; title = inputs.size ? '正在驾驶' : '直驱就绪';
      note = '松开按键停止移动。按 Esc 急停，停车并释放后可返回控制台。';
    } else if (state?.can_arm !== true) {
      title = '暂时无法接管';
      note = state?.gate_summary?.blocked?.join(' · ') || state?.control_error || '等待车端预检通过。';
    } else if (!live || !cameraOK()) {
      title = '等待实时画面'; note = '相机恢复后才可接管。';
    }
    if (pending) {
      title = ({arm:'正在切换到直驱…',stop:'正在停车并释放…',estop:'正在急停…',reset:'正在复位…',release:'正在释放控制权…'})[pending];
      note = pending === 'arm' ? '预检需要几秒钟。完成后请重新按下方向键。' : '等待车端确认。';
    }
    show('mode', mode);
    el('mode').dataset.tone = locked ? 'bad' : owner ? 'good' : active || reset ? 'warn' : '';
    show('headline', title);
    show('note', message || note);
    el('note').dataset.tone = message ? 'bad' : '';
  }

  async function refresh() {
    if (statusRequest || suspended || document.hidden) return;
    const request = statusRequest = new AbortController();
    const timeout = setTimeout(() => request.abort(), 1300);
    const start = performance.now();
    try {
      const value = await api('state', undefined, 1300, request.signal);
      if (request.signal.aborted || performance.now()-start >= 1300) return;
      if (!value.motion) throw Error('没有直驱状态');
      state = value;
      if (!state.motion.lease_held && message === switchHint) message = '';
      lastStatus = start;
      el('log').replaceChildren(...(value.motion.logs || []).slice(-20).reverse().map(event => {
        const item = document.createElement('li'), stamp = document.createElement('time');
        stamp.textContent = event.at; stamp.className = 'mono';
        item.append(stamp, event.msg); return item;
      }));
    } catch { /* Stale status disarms locally even while the request retries. */ }
    finally {
      clearTimeout(timeout);
      if (statusRequest === request) statusRequest = null;
      paint();
    }
  }

  async function cameraLoop() {
    if (suspended || document.hidden || frameRequests.size >= 2) return;
    // A stalled TCP connection should not consume the whole video deadline.
    // Permit one small recovery read after 300 ms, never a queue of retries.
    const request = new AbortController(), backup = frameRequests.size > 0;
    frameRequests.add(request);
    if (!backup) frameTimer = setTimeout(cameraLoop, 300);
    const timeout = setTimeout(() => request.abort(), 1100);
    const start = lastRequest = performance.now();
    let image, received = false;
    try {
      const tier = backup ? 'low&retry=1' : qualities[quality];
      const response = await fetch('/direct/api/camera.jpg?quality='+tier,
        {cache:'no-store', signal:request.signal, priority:'low'});
      if (!response.ok) return;
      const id = response.headers.get('X-Wheeltec-Frame');
      const ageHeader = response.headers.get('X-BTF-Camera-Age-Ms');
      const blob = await response.blob();
      if (!id || id === frameId || request.signal.aborted) return;
      // Old hubs don't report JPEG age. In that case require fresh sensor telemetry too.
      if (ageHeader === null && (!online() || !cameraOK())) return;
      const age = ageHeader === null ? state.sensor.camera_stream.age_ms : Number(ageHeader);
      if (!Number.isFinite(age) || age < 0 || age > 750) return;
      image = await createImageBitmap(blob);
      const now = performance.now();
      if (request.signal.aborted || suspended || document.hidden || now-start >= 800 || now-start+age >= 850 ||
          id === frameId || start <= lastDrawRequest || start-age <= lastFrame) return;
      if (camera.width !== image.width || camera.height !== image.height) {
        camera.width = image.width; camera.height = image.height;
      }
      context.drawImage(image, 0, 0);
      frameId = id;
      lastDrawRequest = start;
      lastFrame = start-age;
      draws.push(now);
      received = true;
    } catch { /* Retry an interrupted connection without extending the frame deadline. */ }
    finally {
      clearTimeout(timeout);
      image?.close();
      if (frameRequests.delete(request)) {
        clearTimeout(frameTimer);
        const elapsed = performance.now()-start;
        // Drop quality quickly, probe upgrades only when idle.
        if (!received || elapsed > 210) quality = Math.max(0, quality-1);
        fastFrames = received && elapsed < 95 && !owner && !pending && !state?.motion?.lease_held ? fastFrames+1 : 0;
        if (fastFrames >= 25) { quality = Math.min(qualities.length-1, quality+1); fastFrames = 0; }
        const period = frameRequests.size ? 300 : received ? [120,95,80][quality] : 160;
        frameTimer = setTimeout(cameraLoop, Math.max(10, period-(performance.now()-lastRequest)));
      }
    }
  }

  function suspend() {
    suspended = true;
    clearTimeout(frameTimer);
    for (const request of frameRequests) request.abort();
    frameRequests.clear();
    statusRequest?.abort(); statusRequest = null;
    lastFrame = lastStatus = lastDrawRequest = -Infinity;
    draws.length = 0;
    quality = fastFrames = 0;
    paint();
  }
  function resume() {
    if (document.hidden || !suspended) return;
    suspended = false;
    refresh(); cameraLoop();
  }

  function leave() {
    inputs.clear();
    if (!owner && pending !== 'arm') return;
    const action = owner ? 'release' : 'stop';
    const payload = JSON.stringify({owner});
    owner = ''; pending = ''; changed = false; ++epoch;
    const body = new Blob([payload], {type:'application/json'});
    if (!navigator.sendBeacon?.('/direct/api/'+action, body)) {
      fetch('/direct/api/'+action, {method:'POST', body, keepalive:true}).catch(() => {});
    }
    paint();
  }

  async function operate(action) {
    const current = ++epoch, session = owner;
    owner = ''; inputs.clear(); changed = false; pending = action; message = ''; paint();
    try {
      const response = await api(action, {owner:session}, action === 'arm' ? 35000 : 14000);
      if (current !== epoch) return;
      if (action === 'arm') {
        owner = response.owner;
        if (!online() || !fresh() || !cameraOK() || !document.hasFocus()) leave();
      }
    } catch (err) {
      if (current === epoch) message = '操作未确认 · '+err.message;
    } finally {
      if (current === epoch) { pending = ''; paint(); refresh(); }
    }
  }

  async function heartbeat() {
    if (!owner || beating) return;
    const session = owner;
    beating = true;
    try { await api('heartbeat', {owner:session}, 1300); }
    catch (err) { if (session === owner) { message = err.message; leave(); } }
    finally { beating = false; }
  }

  // Serialize commands. A release arriving in flight sends the new vector next,
  // instead of allowing an earlier nonzero command to overtake the zero.
  async function transmit() {
    if (sending || !ready() || (!changed && !inputs.size)) return;
    const session = owner;
    const held = new Set(inputs.values());
    const forward = (held.has('W')-held.has('S'))*speed;
    const turn = (held.has('A')-held.has('D'))*(forward ? 2.5 : 4);
    changed = false; sending = true;
    try { await api('manual', {owner:session,forward_mps:forward,turn_rad_s:turn}, 650); }
    catch (err) { if (session === owner) { message = '驾驶已中止 · '+err.message; leave(); } }
    finally { sending = false; if (changed) transmit(); }
  }

  function keyDown(id, code) {
    if (!ready() || inputs.has(id)) return;
    inputs.set(id, code); changed = true; paint(); transmit();
  }
  function keyUp(id) {
    if (!inputs.delete(id)) return;
    changed = true; paint(); transmit();
  }
  window.addEventListener('keydown', event => {
    if (event.repeat || event.isComposing) return;
    if (event.code === 'Escape') { event.preventDefault(); operate('estop'); return; }
    if (event.altKey || event.ctrlKey || event.metaKey || event.target.matches?.('textarea,select')) return;
    if (event.target === el('speed') && arrows.has(event.code)) return;
    const code = arrows.get(event.code) || (/^Key[WASD]$/.test(event.code) && event.code.slice(3));
    if (code && ready()) { event.preventDefault(); keyDown(event.code, code); }
  });
  window.addEventListener('keyup', event => keyUp(event.code));
  for (const button of keys) {
    button.onpointerdown = event => {
      if (event.button !== 0 || !ready()) return;
      event.preventDefault();
      button.setPointerCapture(event.pointerId);
      keyDown(event.pointerId, button.dataset.key);
    };
    for (const type of ['pointerup','pointercancel','lostpointercapture']) {
      button.addEventListener(type, event => keyUp(event.pointerId));
    }
    button.oncontextmenu = e => e.preventDefault();
  }
  window.addEventListener('blur', leave);
  window.addEventListener('pagehide', () => { leave(); suspend(); });
  window.addEventListener('pageshow', resume);
  window.addEventListener('console-depart', () => { if (!owner && !pending) suspend(); });
  window.addEventListener('console-resume', resume);
  document.addEventListener('visibilitychange', () => { if (document.hidden) { leave(); suspend(); } else resume(); });
  el('arm').onclick = () => operate('arm');
  el('release').onclick = () => operate('stop');
  el('stop').onclick = () => operate('estop');
  el('reset').onclick = () => operate('reset');
  document.querySelectorAll('.nav a').forEach(link => link.addEventListener('click', event => {
    if (!owner && pending !== 'arm' && !state?.motion?.lease_held) return;
    if (link.getAttribute('href').startsWith('/') || owner || pending === 'arm') {
      event.preventDefault();
      if (link.getAttribute('href') === '/direct') return;
      message = switchHint;
      paint();
    }
  }));
  function choose(value) {
    speed = Math.min(1, Math.max(.25, Number(value)));
    el('speed').value = String(speed);
    show('speedText', format(speed));
    profiles.forEach(b => b.setAttribute('aria-pressed', String(Number(b.dataset.speed) === speed)));
  }
  profiles.forEach(b => b.onclick = () => choose(b.dataset.speed));
  el('speed').oninput = e => choose(e.target.value);
  el('guide').onclick = () => { guide = !guide; el('guide').setAttribute('aria-pressed', String(guide)); paint(); };
  function zoom(on) {
    document.body.classList.toggle('zoom', on);
    if (on) document.documentElement.requestFullscreen?.().catch(() => {});
    else if (document.fullscreenElement) document.exitFullscreen();
  }
  el('expand').onclick = () => zoom(true);
  el('exitView').onclick = () => zoom(false);
  document.addEventListener('fullscreenchange', () => { if (!document.fullscreenElement) zoom(false); });
  setInterval(() => {
    if (owner && !ready()) { message = '画面或状态中断，已请求停车。'; leave(); }
    paint(); transmit();
  }, 110);
  setInterval(heartbeat, 600);
  setInterval(refresh, 480);
  refresh(); cameraLoop();
})();
