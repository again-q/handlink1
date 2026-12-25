'use strict';
// No browser, network, timers or device access. Execute the exact injected script.
const {test} = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const source = require('node:fs').readFileSync(require('node:path').join(__dirname, '../handlink/experiment_ui.py'), 'utf8');
const script = source.match(/<script>([\s\S]*?)<\/script>/)[1];
const tick = () => new Promise(resolve => setImmediate(resolve));
const button = id => ({id, tagName:'BUTTON', dataset:{}, closest(){return this;}, getAttribute(){return null;}});
async function load(pathname = '/arm3d', active = false) {
  const listeners = {}, timers = {}, calls = [], dock = {id:'dockRes'};
  let observe, control, pending, failure;
  const location = {origin:'http://offline.invalid', pathname};
  const addEventListener = (name, fn) => {listeners[name] = fn;};
  const document = {addEventListener, baseURI:location.origin + pathname + '?secret=private',
    querySelector:() => ({appendChild(el){control = el;}}), createElement:() => ({style:{}}),
    getElementById:id => id === dock.id ? dock : null};
  const window = {addEventListener, confirm:() => false, async fetch(url, opts) {
    calls.push({url,opts});
    if (typeof url !== 'string' || !url.startsWith('/experiment/')) return 'original';
    if (url.endsWith('/start')) active = true;
    if (url.endsWith('/stop')) active = false;
    if (url.endsWith('/events') && pending) await pending;
    if (failure && url.endsWith(failure)) {
      active = false; failure = null;
      return {ok:false,json:async () => ({ok:false,active:false,error:'private'})};
    }
    return {ok:true,json:async () => ({ok:true,active,id:'exp_1'})};
  }};
  vm.runInNewContext(script, {window,location,document,URL,Request,Headers,
    MutationObserver:class {constructor(fn){observe = fn;} observe(){}},
    setInterval(fn, ms){timers[ms] = fn;},setTimeout(fn){timers.endTurn = fn;}});
  listeners.DOMContentLoaded?.(); await tick();
  const batches = () => calls.filter(c => c.url.endsWith?.('/events')).map(c => JSON.parse(c.opts.body));
  return {window, calls, timers, control, batches, events:() => batches().flatMap(b => b.events),
    emit:(type,target,extra={}) => listeners[type]({target,...extra}),
    notice(textContent){dock.textContent = textContent; observe([{target:dock}]);},
    fail(path){failure = path;}, hold(p){pending = p;}, remote(value){active = value;}};
}

test('closed sessions with disk errors do not trap the control in stop mode', async () => {
  for (const path of ['/status','/stop']) {
    const x = await load('/arm3d',true);
    x.fail(path);
    await (path === '/stop' ? x.control.onclick() : x.timers[3000]());
    assert.match(x.control.textContent,/开始记录.*异常/);
    await x.control.onclick();
    assert.equal(x.calls.at(-1).url,'/experiment/start');
    await x.control.onclick();
    assert.match(x.control.textContent,/已保存/);
  }
});

test('manual only; capture blocked actions without private values or message contents', async () => {
  const x = await load();
  x.emit('click',button('btnArmStop')); await x.timers[300]();
  assert.equal(x.calls.length,1);
  await x.control.onclick();
  assert.equal(x.calls[1].opts.body,'{}');
  x.emit('click',button('btnDockSend'));
  x.notice('请先上使能 private');
  assert.equal(x.window.confirm('private'),false);
  x.emit('change',{type:'number',id:'enSpeed',valueAsNumber:22});
  x.emit('change',{type:'select-one',id:'stream',selectedIndex:2,value:'private'});
  x.emit('change',{type:'password',id:'enSpeed',value:'private'});
  x.emit('keydown',{type:'password',id:'poseName'},{key:'Enter'});
  x.emit('keydown',{type:'text',id:'poseName',value:'private'},{key:'Enter'});
  x.emit('keydown',{id:'poseName'},{key:'x'});
  x.emit('click',button('private'));
  x.emit('unhandledrejection',x.window,{reason:'private'});
  await x.control.onclick();
  assert.deepEqual(x.events().map(e => e.kind),['page','click','notice','notice','change','change','key','click','error']);
  assert.deepEqual(x.events().slice(4,6).map(e => e.value),[22,2]);
  assert.equal(x.events()[1].action,x.events()[2].action);
  assert.equal(x.events()[2].code,'required');
  assert.ok(x.events().every(e => e.page === '/arm3d' && /^[a-zA-Z0-9_-]{1,64}$/.test(e.action) && e.at_ms > 0));
  assert.ok(!JSON.stringify(x.calls).includes('private'));
  assert.equal(x.calls.at(-1).url,'/experiment/stop');
  assert.deepEqual(JSON.parse(x.calls.at(-1).opts.body),{id:'exp_1'});
});

test('preserves original fetch semantics, isolates origins and simulated sessions', async () => {
  for (const page of ['/sim/debug','/sim/debug/']) {
    const x = await load(page,true);
    assert.equal(x.calls[0].url,'/experiment/sim/status');
    x.emit('click',button('btnEnable'));
    const init = Object.freeze({headers:new Headers({'X-Handlink-Sim-Epoch':'1'}),body:'{}',method:'POST'});
    assert.equal(await x.window.fetch('/sim/api/arm/enable',init),'original');
    const {opts} = x.calls.at(-1);
    assert.equal(opts.body,init.body);
    assert.equal(opts.headers.get('X-Handlink-Sim-Epoch'),'1');
    assert.ok(!init.headers.has('X-Experiment-Action'));
    for (const url of ['/arm/enable','https://outside.invalid/sim/api/arm/enable','/experiment/sim/status','/static/model']) {
      await x.window.fetch(url,init); assert.equal(x.calls.at(-1).opts,init);
    }
    x.timers.endTurn();
    await x.window.fetch('/sim/api/arm/state'); assert.equal(x.calls.at(-1).opts,undefined);
    await x.emit('pagehide');
    assert.equal(x.calls.at(-1).url,'/experiment/sim/events');
    assert.equal(opts.headers.get('X-Experiment-Action'),x.events()[1].action);
    assert.equal(x.calls.at(-1).opts.keepalive,true);
  }
  assert.deepEqual((await load('/sim')).calls,[]);
});

test('restores active session, samples only pad strokes, polls for external stop', async () => {
  const x = await load('/trace',true);
  const pad = {id:'pad',tagName:'CANVAS',getBoundingClientRect:() => ({top:50,left:50,width:100,height:100})};
  for (const type of ['move','down','move','up']) x.emit('pointer'+type,pad,{pointerId:1,clientX:75,clientY:100});
  await x.timers[300]();
  const points = x.events().slice(1);
  assert.deepEqual(points.map(e => e.code),['down','up']);
  assert.equal(points[0].x,0.25); assert.equal(points[0].y,0.5);
  assert.equal(points[0].action,points[1].action);
  x.remote(false); await x.timers[3000]();
  x.emit('click',button('btnEnable')); await x.timers[300]();
  assert.equal(x.events().length,3);
});

test('bounded batches, click priority, loss accounting and in-flight stop barrier', async () => {
  const x = await load('/demo',true);
  let release;
  x.hold(new Promise(resolve => {release = resolve;}));
  const inflight = x.timers[300]();
  for (let i=0;i<210;i++) x.emit('error',x.window);
  x.emit('click',button('btnLink'));
  const stop = x.control.onclick(); await tick();
  assert.ok(!x.calls.some(c => c.url.endsWith('/stop')));
  release(); await Promise.all([stop,inflight]);
  assert.ok(x.batches().every(b => b.id === 'exp_1' && b.events.length <= 64 && Buffer.byteLength(JSON.stringify(b)) <= 65536));
  assert.equal(x.events().find(e => e.kind === 'dropped').count,19);
  assert.equal(x.events().find(e => e.kind === 'click').target,'btnLink');
  assert.equal(x.calls.at(-1).url,'/experiment/stop');
});
