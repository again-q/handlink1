// Offline regression for the JavaScript embedded in camui.py. No network or device access.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const source = fs.readFileSync(path.join(__dirname, '../handlink/camui.py'), 'utf8');
const script = source.split('<script>')[1].split('</script>')[0].replace(/boot\(\);\s*$/, '');
function fixture() {
  const elements = new Map();
  const docEvents = {};
  const document = {
    activeElement:null,
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, {
        id, style:{}, value:'', hidden:false, disabled:false, tagName:'INPUT', events:{},
        get valueAsNumber() { return this.value === '' ? NaN : Number(this.value); },
        setAttribute(name, value) { this[name] = value; },
        removeAttribute(name) { delete this[name]; },
        addEventListener(name, fn) { this.events[name] = fn; },
        contains(el) { return el && ['track-x','track-y','track-w','track-h','track-mode','track-confirm'].includes(el.id); },
        focus() { if (!this.disabled) document.activeElement = this; },
        getBoundingClientRect() { return {left:10, top:20, width:800, height:800}; }
      });
      return elements.get(id);
    },
    addEventListener(name, fn) { docEvents[name] = fn; }
  };
  const context = vm.createContext({document, window:{addEventListener() {}},
    localStorage:{getItem() { return null; }}, console, fetch() { throw Error('Unexpected network'); }});
  vm.runInContext(script, context);
  vm.runInContext('log = () => {}; streaming = true;', context);
  const el = id => document.getElementById(id);
  Object.assign(el('view'), {naturalWidth:1280, naturalHeight:720});
  el('track-mode').value = 'palm';
  docEvents.DOMContentLoaded();
  const run = code => vm.runInContext(code, context);
  const values = (x,y,w,h) => ['track-x','track-y','track-w','track-h'].forEach((id,i) => {el(id).value = [x,y,w,h][i];});
  const calls = [];
  context.api = async (url, body) => {
    calls.push({url, body:JSON.parse(JSON.stringify(body))});
    return url === '/camera/track' ? {ok:true, rect:Object.values(body)} : {ok:true};
  };
  return {run, el, values, calls, context, document, docEvents};
}
async function main() {
  let f = fixture();
  await f.run('pickTrack()');
  assert.equal(f.document.activeElement.id, 'track-mode');
  f.values(640,360,0,0);
  await f.run('submitTrack()');
  assert.deepEqual(f.calls[0], {url:'/camera/track', body:{x:500,y:250,w:280,h:220}});
  assert.equal(f.calls[1].url, '/camera/detect');
  assert.match(f.el('track-status').textContent, /正在跟踪/);
  assert.equal(f.document.activeElement.id, 'btnTrack');
  await f.run('pickTrack()');
  f.el('view').events.click({clientX:410,clientY:420}); // center of the contain rectangle
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls[2], f.calls[0]);

  // Rectangles from two reverse-order pointer corners and numeric fields match under contain letterboxing.
  f = fixture();
  await f.run('pickTrack()');
  f.el('track-mode').value = 'rect'; f.run('changeTrackMode()');
  // Scale .625 and top offset 195. Frame points (400,300) and (100,100).
  f.el('view').events.click({clientX:260,clientY:382.5});
  assert.match(f.el('track-status').textContent, /第 2\/2/);
  f.el('view').events.click({clientX:72.5,clientY:257.5});
  assert.equal(f.calls.length, 0);
  assert.equal(f.el('track-outline').hidden, false);
  await f.run('submitTrack()');
  assert.deepEqual(f.calls[0].body, {x:100,y:100,w:300,h:200});
  const pointerBox = f.calls[0].body;
  await f.run('pickTrack()'); f.values(100,100,300,200);
  const prevented = {count:0};
  f.el('track-point').events.keydown({key:'Enter',target:f.el('track-x'),preventDefault(){ prevented.count++; }});
  await new Promise(resolve => setImmediate(resolve));
  assert.deepEqual(f.calls[2].body, pointerBox);
  assert.equal(prevented.count, 1);

  // Out of bounds, empty fields, small rectangles, and letterbox clicks never submit.
  f = fixture(); await f.run('pickTrack()');
  f.el('track-mode').value = 'rect'; f.run('changeTrackMode()');
  for (const values of [[0,0,15,40], [1270,20,40,40], ['',20,40,40], [0,0,1280,720]]) {
    f.values(...values); await f.run('submitTrack()'); assert.equal(f.calls.length, 0);
  }
  f.el('view').events.click({clientX:100,clientY:30});
  assert.match(f.el('track-status').textContent, /画面内/);
  f.docEvents.keydown({key:'Escape',preventDefault(){}});
  assert.equal(f.run('picking'), false);
  assert.equal(f.document.activeElement.id, 'btnTrack');

  // API and transport failures retain inputs and restore controls for retry.
  for (const stage of ['track','detect','network']) {
    f = fixture(); await f.run('pickTrack()'); f.values(640,360,140,110);
    f.context.api = async url => {
      if (stage === 'network') throw Error('offline');
      if (url.endsWith(stage)) return {ok:false,error:'test failure'};
      return {ok:true,rect:[500,250,280,220]};
    };
    await f.run('submitTrack()');
    assert.equal(f.run('picking'), true);
    assert.equal(f.el('track-x').value, 640);
    assert.match(f.el('track-status').textContent, /可重试/);
    assert.equal(f.el('btnTrack').disabled, false);
    assert.equal(f.el('track-confirm').disabled, false);
  }
  // Duplicate submissions are blocked, and close/reload cancels continuation after a pending template request.
  for (const cancel of ['stopView()', 'startView()']) {
    f = fixture(); await f.run('pickTrack()');
    let release;
    f.context.api = (url, body) => {
      f.calls.push({url,body});
      return new Promise(resolve => {release = resolve;});
    };
    const pending = f.run('submitTrack()');
    assert.match(f.el('track-status').textContent, /1\/2/);
    await f.run('submitTrack()'); assert.equal(f.calls.length,1);
    f.run(cancel);
    release({ok:true,rect:[500,250,280,220]}); await pending;
    assert.equal(f.calls.length,1);
    assert.equal(f.run('picking'),false);
    assert.equal(f.el('btnTrack').disabled,false);
    assert.match(f.el('track-status').textContent, /已取消/);
  }
  console.log('camera selection offline JS checks passed (pointer/numeric parity, validation, cancel, retries, pending requests)');
}
main().catch(error => {console.error(error); process.exitCode = 1;});
