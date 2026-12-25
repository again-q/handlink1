"""Opt-in browser events for the HandLink experiment recorder (no third-party JS)."""

SCRIPT = r'''<script>
(() => {
  'use strict';
  const page = location.pathname;
  if (!/^\/(?:arm3d|trace|demo|camera|vision|sim\/debug)\/?$/.test(page)) return;
  const sim = page.startsWith('/sim/');
  const base = sim ? '/experiment/sim/' : '/experiment/';
  const request = window.fetch.bind(window);
  const words = s => new Set(s.trim().split(/\s+/));
  const buttons = words(`src btnReconnect btnEnable btnDisable btnZoomIn btnZoomOut btnCollapse
    btnTeachDrag btnTeachSimTL btnTeachSimBR btnTeachCorner btnTeachClear btnTeachSolve
    btnTeachHeight btnTeachApply btnTeachForget btnHanziPlan btnHanziExample btnPadUndo btnPadClear
    btnPadPoint btnPadStroke btnPadPreview btnPadHome btnPadReset btnTraceParamSave btnTraceParamReload
    btnWizSend btnPenState btnPenGrasp btnPenUpright btnPenTune btnPenSave btnPenTouch btnPenClearTouches
    btnPenSolve btnHandFist btnHandOpen btnDrag btnSavePose btnReloadPoses btnRecStart btnRecCap
    btnRecUndo btnRecClear btnRecSave btnCableMark btnParamSave btnParamReload btnDockCheck btnDockPlay
    btnDockHome btnDockReset btnDockSend btnDockForce btnArmStop btnLink btnOpen btnClose btnRecog
    btnTrack btnMicTest btnMic btnTable btnPlace btnQuad track-confirm vision-confirm vision-undo vision-cancel`);
  const fields = words(`enSpeed numAspectW numAspectH gripView numEm numGap padPointX padPointY cbPadClosed
    cbPadPhysics numP102 numP107 numP103 numP104 numP105 numP106 numTipX numTipY numTipZ selHandPose
    cbHome cbPadPaper recHold cbProxies cbKeepout cbTrail cbCam selTarget stream rotate mirror size
    track-mode track-x track-y track-w track-h mic vision-x vision-y rot mir objKind face`);
  const params = words(`max_step_mm corner_deg blend_r_mm smooth_cp accel_pct batch_size max_joint_step_deg
    tip_speed_mm_s paper_z pen_calibrated workarea_quad z_is_flange region_x region_y canvas_top_is_far
    mirror_x mirror_y approach_lift_mm pen_lift_mm travel_step_mm home_enabled home_joints wrist_unwind
    wrist_limit_deg tip_offset tool_roll tool_pitch tool_yaw hand_home_enabled hand_home_pose brush_enabled
    brush_lead_mm brush_press_mm brush_press_len_mm brush_retract_mm brush_refine_step_mm ik_iters seed_joints`);
  const notices = words(`dockRes padMsg padPointStatus teachMsg heightMsg penMsg enMsg saveMsg recMsg actMsg
    dragText paramStat traceParamStat stopStatus sourceNotice handApplyStat linkMsg handStopStatus hint
    track-status recogHint sceneHint calHint aiPlan trackSummary`);
  let control, channel, current = null, busy = false, revision = 0, polling = false;
  let offline = false, serverDrops = 0, lastAction = '', until = 0, immediate = false;
  let stroke = null, savedUntil = 0, localLoss = 0;
  const fresh = () => Date.now().toString(36) + '_' + Math.random().toString(36).slice(2);
  function begin() {
    lastAction = fresh(); until = Date.now() + 2500; immediate = true;
    const token = lastAction;
    setTimeout(() => { if (lastAction === token) immediate = false; }, 0);
    return token;
  }
  function recent() { return Date.now() < until ? lastAction : ''; }
  function render() {
    if (!control) return;
    control.disabled = busy;
    const lost = serverDrops + (current?.lost || localLoss);
    control.textContent = (current ? '● 结束记录' : '开始记录') +
      (offline ? ' · 记录异常' : lost ? ' · 丢失 ' + lost : Date.now() < savedUntil ? ' · 上次已保存' : '');
    control.style.background = current ? '#9f2636' : '#203857';
    control.title = (sim ? '拟真' : '主工作台') + '实验记录 · 仅控制记录，不停止设备运动';
  }
  async function api(path, body) {
    // Keep the same-origin POST Origin check valid without sending the page's query string.
    const opts = {cache:'no-store', redirect:'error', referrerPolicy:'origin'};
    if (body) Object.assign(opts, {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify(body), keepalive:path === 'events'});
    if (window.AbortSignal?.timeout) opts.signal = AbortSignal.timeout(5000);
    const r = await request(base + path, opts);
    const data = await r.json();
    // A disk failure can close a session even though the operation failed.
    if (path !== 'events' && data.active === false && data.ok === false) return data;
    if (!r.ok || !data.ok) throw Error('experiment');
    return data;
  }
  function event(kind, fields, action) {
    return {kind, action:action || fresh(), at_ms:Date.now(), page, ...fields};
  }
  function record(kind, fields = {}, action = recent()) {
    const s = current;
    if (!s || busy) return;
    if (s.queue.length >= 192) {
      ++s.lost; ++s.unreported;
      if (kind !== 'click') return;
      const i = s.queue.findIndex(e => e.kind !== 'click');
      s.queue.splice(Math.max(i, 0), 1);
    }
    s.queue.push(event(kind, fields, action));
  }
  // All event fields are bounded ASCII tokens or numbers; even 48 events fit well below 64 KiB.
  async function flush(all = false) {
    const s = current;
    if (!s || (!all && s.pending.size)) return;
    if (s.unreported && (s.queue.length || all)) {
      s.queue.push(event('dropped', {count:s.unreported})); s.unreported = 0;
    }
    while (s.queue.length) {
      const events = s.queue.splice(0, 48);
      const pending = api('events', {id:s.id, events}).catch(() => {
        for (const e of events) {
          if (e.kind === 'dropped') s.unreported += e.count;
          else { ++s.lost; ++s.unreported; }
        }
        render();
      }).finally(() => s.pending.delete(pending));
      s.pending.add(pending);
      if (!all) break;
    }
    await Promise.all(s.pending);
  }
  function sync(data) {
    offline = !data.ok || !!data.error;
    if (current && !data.active && data.id !== undefined && current.id !== data.id) offline = true;
    serverDrops = Number(data.dropped) || 0;
    const id = data.active && data.id;
    if (id || offline) { savedUntil = 0; localLoss = 0; }
    else if (current) { savedUntil = Date.now() + 6000; localLoss = current.lost; }
    if (id !== current?.id) {
      stroke = null; until = 0;
      current = id ? {id, queue:[], pending:new Set(), lost:0, unreported:0} : null;
      if (current) record('page');
    }
    render();
  }
  async function status() {
    if (busy || polling) return;
    polling = true;
    const version = revision;
    try {
      const data = await api('status');
      if (version === revision) sync(data);
    } catch { if (version === revision) { offline = true; render(); } }
    finally { polling = false; }
  }
  async function toggle() {
    if (busy) return;
    busy = true; ++revision; render();
    try {
      if (current) {
        await flush(true);
        if (current.unreported) await flush(true);
      }
      const data = current ? await api('stop', {id:current.id}) : await api('start', {});
      busy = false; sync(data); channel?.postMessage('refresh');
    } catch { busy = false; offline = true; render(); }
  }
  // Never replay a business request. Copy headers only; leave the body, signal and result untouched.
  const business = /^\/(?:arm|hand|pen|teach|scene|camera|vision|audio|glove|record|pose|point|points|track|tracks|action|actions|ai|stop|state|analyze|limits)(?:\/|$)/;
  window.fetch = function(input, init) {
    let options = init;
    try {
      const token = current && !busy && recent();
      if (token) {
        const req = input instanceof Request ? input : null;
        const url = new URL(req ? req.url : input, document.baseURI);
        const method = (init?.method || req?.method || 'GET').toUpperCase();
        const path = sim && url.pathname.startsWith('/sim/api/') ? url.pathname.slice(8) : url.pathname;
        if (url.origin === location.origin && business.test(path) && (!sim || path !== url.pathname)
            && (immediate || method !== 'GET') && (init?.mode || req?.mode) !== 'no-cors') {
          const headers = new Headers(init?.headers ?? req?.headers);
          if (!headers.has('X-Experiment-Action')) {
            headers.set('X-Experiment-Action', token);
            options = {...init, headers};
          }
        }
      }
    } catch { /* instrumentation must fail open */ }
    return request(input, options);
  };
  const ask = window.confirm;
  window.confirm = function(...args) {
    const token = recent();
    const answer = ask.apply(window, args);
    if (current && token) {
      if (answer) until = Date.now() + 2500;
      record('notice', {target:'confirm', code:answer ? 'accepted' : 'cancelled'}, token);
    }
    return answer;
  };
  function buttonName(el) {
    if (buttons.has(el.id)) return el.id;
    for (const [k,re] of Object.entries({pg:/^pg[1-7]$/, cam:/^(iso|top|front|side|paper)$/,
      spd:/^(0|1|4|8|16)$/, dir:/^(none|x|y|xy)$/, pose:/^(home|ready|reach|side|fold)$/})) {
      if (re.test(el.dataset[k])) return k + '_' + el.dataset[k];
    }
    const fn = /^(stop|resumeHand|track|aiSend|recStart|recStop|shot|scan|reconnect|learnFace|setRef|clearQuad|resetAll)\(/.exec(el.getAttribute('onclick') || '');
    if (fn) return fn[1];
    if (el.tagName === 'A') {
      const href = el.getAttribute('href');
      return /^\/(sim|arm3d|trace|camera|vision|demo|plan)$/.test(href) ? 'nav_' + href.slice(1) : 'link';
    }
    return 'button';
  }
  function fieldName(el) {
    if (fields.has(el.id) || /^s10[2-7]$/.test(el.id)) return el.id;
    if (el.type === 'range' && el.closest('#joints') && /^[0-5]$/.test(el.dataset.i)) return 'joint_' + el.dataset.i;
    if (!el.closest('#tblAll,#tblTrace')) return;
    const row = el.closest('tr');
    const name = row?.querySelector('td.k em')?.textContent;
    if (!params.has(name)) return;
    const inputs = [...row.querySelectorAll('input,select')];
    return inputs.length > 1 ? name + '_' + inputs.indexOf(el) : name;
  }
  function listen(name, callback) {
    window.addEventListener(name, e => {
      if (current && !busy && e.target !== control) callback(e, e.target);
    }, true);
  }
  listen('click', (e, el) => {
    const b = el.closest?.('button,a,[role="button"],summary');
    if (b && b !== control) record('click', {target:buttonName(b)}, begin());
  });
  listen('change', (e, el) => {
    if (!['number','range','checkbox','select-one'].includes(el.type)) return;
    const target = fieldName(el);
    if (!target) return;
    const value = el.type === 'checkbox' ? el.checked : el.type === 'select-one' ? el.selectedIndex : el.valueAsNumber;
    if (Number.isFinite(value) || typeof value === 'boolean') record('change', {target, value}, begin());
  });
  listen('keydown', (e, el) => {
    if (e.repeat || e.isComposing || e.altKey || e.ctrlKey || e.metaKey || e.shiftKey || el.isContentEditable || el.type === 'password') return;
    if (e.key === 'Enter' && /^(txtHanzi|poseName|track-[xywh]|vision-[xy])$/.test(el.id))
      record('key', {target:el.id, key:'Enter'}, begin());
    if (e.key === 'Escape' && /^\/(camera|vision)\/?$/.test(page) && !el.matches?.('input,textarea,select'))
      record('key', {target:'page', key:'Escape'}, begin());
  });
  for (const type of ['down','move','up','leave','cancel']) listen('pointer' + type, (e, el) => {
    if (el.id !== 'pad' || el.tagName !== 'CANVAS') return;
    if (type === 'down') stroke = {id:e.pointerId, action:begin(), time:0};
    if (!stroke || e.pointerId !== stroke.id || (type === 'move' && Date.now() - stroke.time < 50)) return;
    const rect = el.getBoundingClientRect();
    const unit = n => Math.max(0, Math.min(1, Math.round(n * 10000) / 10000));
    if (rect.width && rect.height) record('pad', {target:'pad', code:type === 'leave' ? 'up' : type,
      x:unit((e.clientX - rect.left) / rect.width), y:unit((e.clientY - rect.top) / rect.height)}, stroke.action);
    stroke.time = Date.now();
    if (type !== 'down' && type !== 'move') stroke = null;
  });
  listen('error', () => record('error', {code:'error'}));
  listen('unhandledrejection', () => record('error', {code:'unhandledrejection'}));
  function watch() {
    const observer = new MutationObserver(changes => {
      if (!current || busy) return;
      for (const el of new Set(changes.map(c => c.target))) {
        if (!notices.has(el.id)) continue;
        const text = el.textContent;
        if (!text || text === '—') continue;
        const code = /没有最新反馈|无新反馈/.test(text) ? 'feedback_missing'
          : /机械臂来源未知|灵巧手来源未知/.test(text) ? 'source_unknown'
          : /通路是拟真|通路不在拟真|仍是实体 CAN 手/.test(text) ? 'source_mismatch'
          : /已请求停止/.test(text) ? 'stop_requested'
          : /未执行|拒绝|禁入|碰撞|越界|拦截|危险/.test(text) ? 'blocked'
          : /失败|错误|异常|未知|无效|无法|断开/.test(text) ? 'error'
          : /作废|重新预览|重做预览/.test(text) ? 'stale'
          : /请先|未就绪|未连接|请输入|先选|没有|不能|请填写/.test(text) ? 'required'
          : /成功|完成|已保存/.test(text) ? 'success' : 'info';
        record('notice', {target:el.id, code});
      }
    });
    for (const id of notices) {
      const node = document.getElementById(id);
      if (node) observer.observe(node, {childList:true});
    }
  }
  document.addEventListener('DOMContentLoaded', () => {
    control = document.createElement('button'); control.type = 'button';
    control.style.cssText = 'margin-left:auto;min-height:34px;padding:5px 12px;border:1px solid #8ba5c7;border-radius:18px;color:white;font:600 14px system-ui;cursor:pointer';
    control.onclick = toggle;
    (document.querySelector('.global-nav,.task-nav') || document.body).appendChild(control);
    try { channel = new BroadcastChannel(base); channel.onmessage = status; } catch {}
    render(); watch(); status();
    setInterval(status, 3000);
    setInterval(() => flush(), 300);
    window.addEventListener('pagehide', () => flush(true));
    window.addEventListener('pageshow', status);
    document.addEventListener('visibilitychange', () => document.hidden ? flush(true) : status());
  }, {once:true});
})();
</script>'''
