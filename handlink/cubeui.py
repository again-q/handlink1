"""魔方程视觉页面：http://127.0.0.1:8766/vision

左边是俯视相机的 MJPEG 画面（识别开着时叠了框和 9 格字母），右边是读数和标定按钮。
页面上做的每一步都对应一个接口，脚本/notebook 可以照抄：

    POST /camera/open      {"index":0,"backend":"msmf","width":640,"height":480}
    POST /camera/detect    {"enable":true,"mode":"cube","every":3}
    POST /vision/calibrate {"op":"palette","face":"U"}
    POST /vision/calibrate {"op":"reference"}
    POST /vision/quad      {"points":[[x,y],[x,y],[x,y],[x,y]]}
    GET  /vision/state
"""

from .webui import TASK_CSS, task_nav


HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>魔方识别与桌面映射 · handlink</title>
<style>
""" + TASK_CSS + r"""
  :root{--bg:#0b1020;--panel:#141c33;--line:#24304f;--txt:#e6ecff;--dim:#aebcda;
        --ok:#4ade80;--warn:#fbbf24;--err:#f87171;--accent:#60a5fa}
  .badge.on{color:var(--ok);border-color:#14532d;background:#052e16}
  .badge.err{color:var(--err);border-color:#7f1d1d;background:#2a0f0f}
  .wrap{display:grid;grid-template-columns:minmax(0,1.35fr) minmax(0,1fr);align-items:start}
  .full{grid-column:1/-1}
  .task-jump{margin-top:10px}
  .subtask{margin-top:16px;padding-top:14px;border-top:1px solid var(--line)}
  .subtask h3{font-size:16px;margin:0 0 6px}
  .pick-controls input{width:9ch}
  @media(max-width:840px){.wrap{grid-template-columns:minmax(0,1fr)}}
  #stage{position:relative;background:#05080f;border-radius:12px;overflow:hidden;min-height:clamp(160px,40vw,300px);
         display:flex;align-items:center;justify-content:center}
  #view{display:block;width:100%;height:auto;max-height:66vh;object-fit:contain}
  #ph{position:absolute;inset:0;display:flex;flex-direction:column;gap:6px;align-items:center;
      justify-content:center;color:var(--dim);font-size:14px;text-align:center;padding:20px}
  /* hidden 的 UA 样式会被上面的 display:flex 盖掉，画面出来以后占位层还挂在上面 */
  #ph[hidden]{display:none}
  .grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;max-width:260px;margin:0 auto}
  .cell{aspect-ratio:1;border-radius:8px;display:flex;align-items:center;justify-content:center;
        font-weight:700;font-size:18px;border:1px solid #0004;color:#111}
  .cell.q{background:#1b2440;color:var(--dim);border:1px dashed var(--line)}
  .angle{text-align:center;margin:12px 0 6px}
  .angle b{font-size:34px;font-variant-numeric:tabular-nums}
  table{width:100%;border-collapse:collapse;font-size:14px}
  th,td{text-align:left;padding:4px 4px;border-bottom:1px solid #1d2743}
  th{color:var(--dim);font-weight:500;width:40%}
  td{font-variant-numeric:tabular-nums}
  #log{height:104px;overflow:auto;font:12px/1.5 ui-monospace,Consolas,monospace;color:#9fb0d0;white-space:pre-wrap}
  #log b{color:var(--ok)} #log i{color:var(--err);font-style:normal}
  .bar{height:6px;background:#1d2743;border-radius:99px;overflow:hidden;margin:4px 0 10px}
  .bar>i{display:block;height:100%;background:linear-gradient(90deg,#60a5fa,#a78bfa);width:0}
</style>
</head>
<body>
""" + task_nav("/vision") + r"""
<header>
  <h1>魔方识别与桌面映射</h1>
  <p class="muted">两项任务共用相机画面，但四角各自标定。选相机、调整画面或识别手部，请去<a href="/camera">摄像头与录音</a>。</p>
  <nav class="row task-jump" aria-label="视觉任务">
    <a class="button-link" href="#cube-task">读魔方</a>
    <a class="button-link" href="#table-task">把桌面映射到三维</a>
  </nav>
</header>
<main class="wrap" id="main" tabindex="-1">
  <div class="col">
    <section class="card" aria-labelledby="vision-camera">
      <h2 id="vision-camera">共用相机画面</h2>
      <p class="muted">在此打开相机时会自动选一路可用画面，并尝试开始魔方识别。桌面映射只需要画面。</p>
      <div class="row">
        <button class="primary" id="btnOpen" onclick="openCam()">打开相机</button>
        <button id="btnClose" onclick="closeCam()" disabled>关闭相机</button>
        <span class="badge off" id="bCam">相机未开</span>
      </div>
      <div id="stage">
        <img id="view" alt="俯视相机画面" hidden>
        <div id="ph">相机未打开<br><span class="muted">先点上方的「打开相机」。</span></div>
      </div>
      <div class="row pick-controls" id="vision-point" hidden>
        <label for="vision-x">横向像素</label><input type="number" id="vision-x" min="0" step="1" inputmode="numeric">
        <label for="vision-y">纵向像素</label><input type="number" id="vision-y" min="0" step="1" inputmode="numeric">
        <button id="vision-confirm" type="button">确认此点</button>
        <button id="vision-undo" type="button">撤销上一点</button>
        <button id="vision-cancel" type="button">取消点选</button>
      </div>
      <p class="muted" id="hint" role="status" style="margin-top:10px"></p>
      <div class="row"><button onclick="shot()">下载标注图</button></div>
    </section>
    <section class="card" id="table-task" tabindex="-1" aria-labelledby="vision-table">
      <h2 id="vision-table">把桌面映射到三维</h2>
      <p class="muted">先在画面里选桌面的四个角，再标记桌面上的物体，最后到机械臂工作台核对位置。不要点击魔方的四个角。</p>
      <div class="row">
        <label for="rot">桌面方向</label>
        <select id="rot">
          <option value="0">0°</option><option value="90">90°</option>
          <option value="180">180°</option><option value="270">270°</option>
        </select>
        <label><input type="checkbox" id="mir"> 左右镜像</label>
        <button class="primary" id="btnTable" aria-expanded="false" aria-controls="vision-point" onclick="pickTable()">标定桌面四角</button>
      </div>
      <div class="subtask">
        <h3>标记桌面上的物体</h3>
        <div class="row">
          <label for="objName">名称</label>
          <input id="objName" value="料盒" style="width:8ch">
          <label for="objKind">形状</label>
          <select id="objKind"><option value="box">方块</option><option value="cylinder">圆柱</option></select>
          <button id="btnPlace" aria-expanded="false" aria-controls="vision-point" onclick="pickPlace()">选取物体落点</button>
        </div>
        <p class="muted">选物体与桌面接触的位置。默认方块 8×8×6 cm，圆柱直径 4 cm、高 10 cm。更多尺寸可用 <code>POST /scene/place</code>。</p>
      </div>
      <p class="muted" id="sceneHint" role="status">按左上 → 右上 → 右下 → 左下选择四个桌角。映射后可在工作台查看相机叠图和加入碰撞模型的物体。</p>
      <a class="button-link" href="/arm3d">到机械臂工作台核对</a>
    </section>
  </div>
  <section class="card" id="cube-task" tabindex="-1" aria-labelledby="vision-cube">
    <h2 id="vision-cube">读魔方</h2>
    <p class="muted">显示朝上一面的 9 格，从左到右、从上到下。角度以托盘基准为准。</p>
    <div class="row">
      <button class="primary" id="btnRecog" onclick="toggleRecog()">开始识别魔方</button>
      <span class="badge off" id="bRecog">识别未开</span>
    </div>
    <div class="grid" id="grid" aria-label="魔方朝上一面的九格"></div>
    <div class="angle"><b id="angle">--</b><span class="muted">° 相对托盘基准（正为顺时针）</span></div>
    <p class="muted" id="quality">还没读数。</p>
    <div class="subtask">
      <h3>校准魔方颜色、基准和框角</h3>
      <div class="row"><span class="badge" id="bPal">调色板：标准</span><span class="badge" id="bRef">基准：未设</span></div>
      <div class="row">
        <label for="face">朝上的面</label>
        <select id="face">
          <option value="U">U 白</option><option value="R">R 红</option>
          <option value="F">F 绿</option><option value="D">D 黄</option>
          <option value="L">L 橙</option><option value="B">B 蓝</option>
        </select>
        <button onclick="learnFace()">学习这个面的颜色</button>
        <button onclick="setRef()">设托盘基准</button>
      </div>
      <div class="row">
        <button id="btnQuad" aria-expanded="false" aria-controls="vision-point" onclick="pickQuad()">手动框魔方四角</button>
        <button onclick="clearQuad()">恢复自动框选</button>
      </div>
      <p class="muted" id="calHint" role="status">可依次学习六个面；更换灯光或相机后可重新学习。</p>
    </div>
    <details class="subtask">
      <summary>识别帮助、详细读数与重置</summary>
      <ol class="muted">
        <li>相机装在托盘正上方；让魔方占画面约四分之一，避免强光直射。</li>
        <li>把复原的魔方六个面依次朝上，各选对应颜色后学习一次。</li>
        <li>让白色面朝上，魔方边与托盘边平行，再设托盘基准。</li>
        <li>内部格线分数低于 0.5 时，检查框选或光照。</li>
      </ol>
      <table>
        <tr><th scope="row">面中心 / 格子边长</th><td id="sCenter">-</td></tr>
        <tr><th scope="row">内部格线 / 颜色命中</th><td id="sGap">-</td></tr>
        <tr><th scope="row">综合分 / 来源</th><td id="sScore">-</td></tr>
        <tr><th scope="row">识别用时</th><td id="sMs">-</td></tr>
      </table>
      <button class="danger" onclick="resetAll()">清空魔方调色板与托盘基准</button>
    </details>
  </section>
  <details class="card full" id="diagnostics">
    <summary>问题排查 · 接口日志</summary>
    <div id="log" tabindex="0" aria-label="接口日志">等待操作…</div>
  </details>
</main>

<script>
var COLORS = {U:'#f2f2f2', R:'#d02a2a', F:'#2aa84a', D:'#ffd60a', L:'#f07a1a', B:'#1a5ad0'};
var NAMES = {U:'白', R:'红', F:'绿', D:'黄', L:'橙', B:'蓝'};
var streaming = false, picking = false, pickMode = null, corners = [], timer = null;

function log(msg, cls){
  var box = document.getElementById('log');
  var line = document.createElement('div');
  line.innerHTML = cls ? '<' + cls + '>' + msg + '</' + cls + '>' : msg;
  box.prepend(line);
  while (box.children.length > 40) box.lastChild.remove();
}
async function api(path, body, withServerTime){
  var opt = body === undefined ? {} : {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)};
  var r = await fetch(path, opt);
  var j;
  try { j = await r.json(); } catch(e){ j = {ok:false, error:'HTTP ' + r.status}; }
  if (j.ok === false) log('<i>✗ ' + path + ' ' + (j.error || ('HTTP ' + r.status)) + '</i>');
  if (withServerTime) return {state:j, time:Date.parse(r.headers.get('Date') || '') / 1000};
  return j;
}

function buildGrid(){
  var g = document.getElementById('grid');
  g.innerHTML = '';
  for (var i = 0; i < 9; i++){
    var d = document.createElement('div');
    d.className = 'cell q';
    d.id = 'c' + i;
    d.textContent = '?';
    d.setAttribute('aria-label', '第 ' + (i + 1) + ' 格：未知');
    g.appendChild(d);
  }
}

function setHint(text){ document.getElementById('hint').textContent = text; }

async function openCam(){
  var j = await api('/camera/devices?force=1');
  var list = (j.streams || []).filter(function(s){ return s.frame; });
  if (!list.length){ setHint('没找到能出图的相机。请到摄像头页检查设备并重新扫描。'); log('<i>没扫到能出图的相机</i>'); return; }
  var s = list[0];
  var r = await api('/camera/open', {index:s.index, backend:s.backend,
                                     width:s.width, height:s.height});
  if (!r.ok){ setHint('未能打开相机：' + (r.error || '原因未知')); log('<i>打不开：' + (r.error || '') + '</i>'); return; }
  setHint('');
  log('<b>✓ 相机已开</b> ' + s.backend + ' #' + s.index + ' ' + r.width + 'x' + r.height);
  startView();
  await toggleRecog(true);
}
async function closeCam(){
  await api('/camera/detect', {enable:false, mode:'cube'});
  await api('/camera/close', {});
  stopView();
  log('相机已关');
}
function startView(){
  streaming = true;
  var img = document.getElementById('view');
  img.hidden = false;
  document.getElementById('ph').hidden = true;
  img.src = '/camera.mjpg?t=' + Date.now();
  document.getElementById('btnOpen').disabled = true;
  document.getElementById('btnClose').disabled = false;
}
function stopView(){
  streaming = false;
  if (picking) cancelPick("相机已关闭，点选已取消。");
  var img = document.getElementById('view');
  img.hidden = true;
  img.removeAttribute('src');
  document.getElementById('ph').hidden = false;
  document.getElementById('btnOpen').disabled = false;
  document.getElementById('btnClose').disabled = true;
}

async function toggleRecog(force){
  var on = force === true ? false : document.getElementById('btnRecog').dataset.on === '1';
  // 一次识别 100~200 ms，别每帧都跑；每 10 帧取一次画面看着就够流畅了
  var j = await api('/camera/detect', {enable:!on, mode:'cube', every:10});
  if (!j.ok){ setHint('未能开始或停止魔方识别：' + (j.error || '原因未知')); log('<i>识别开不起来：' + (j.error || '') + '</i>'); return; }
  document.getElementById('btnRecog').dataset.on = on ? '0' : '1';
  document.getElementById('btnRecog').textContent = on ? '开始识别魔方' : '停止识别魔方';
  log(on ? '识别已停' : '<b>识别已开</b> 每 10 帧跑一次');
}

function shot(){
  var a = document.createElement('a');
  a.href = '/vision/snapshot.png?t=' + Date.now();
  a.download = 'cube-vision-' + Date.now() + '.png';
  a.click();
}

function renderReading(cube){
  var cells = cube.found && cube.reliable !== false ? (cube.cells || []) : [];
  for (var i = 0; i < 9; i++){
    var d = document.getElementById('c' + i);
    var letter = cells[i];
    d.setAttribute('aria-label', '第 ' + (i + 1) + ' 格：' + (NAMES[letter] || '未知'));
    if (!letter || letter === '?'){
      d.className = 'cell q'; d.style.background = ''; d.textContent = '?'; d.removeAttribute('title');
    } else {
      d.className = 'cell'; d.style.background = COLORS[letter] || '#555';
      d.textContent = letter;
      d.title = NAMES[letter] || letter;
    }
  }
  document.getElementById('angle').textContent = (cube.angle === undefined || cube.angle === null)
    ? '--' : (cube.angle > 0 ? '+' : '') + cube.angle.toFixed(1);
  var reliable = cube.reliable !== false;
  document.getElementById('quality').textContent = !cube.found
    ? '画面里没找到魔方'
    : (reliable
        ? ('综合 ' + cube.score.toFixed(2) + ' · 内线 ' + cube.gap.toFixed(2) + ' · 颜色 ' + cube.good.toFixed(2))
        : '格子颜色不稳定；请将魔方摆正后再读。');
  document.getElementById('sCenter').textContent = cube.found
    ? ('(' + cube.center[0] + ', ' + cube.center[1] + ') / ' + cube.cell_px + ' px') : '-';
  document.getElementById('sGap').textContent = cube.found
    ? (cube.gap.toFixed(2) + ' / ' + cube.good.toFixed(2)) : '-';
  document.getElementById('sScore').textContent = cube.found
    ? (cube.score.toFixed(2) + ' / ' + (cube.source || '-')) : '-';
  document.getElementById('sMs').textContent = cube.found ? (cube.ms + ' ms') : '-';
}

async function poll(){
  try {
    var c = await api('/camera/state');
    var vision = await api('/vision/state', undefined, true);
    var v = vision.state;
    var running = !!c.running;
    var bCam = document.getElementById('bCam');
    bCam.className = 'badge ' + (running ? 'on' : 'off');
    bCam.textContent = running ? ('相机已打开 · ' + c.width + 'x' + c.height + ' ' + c.fps + 'fps') : '相机未开';
    if (running && !streaming) startView();
    if (!running && streaming) stopView();

    var rec = c.recognizer || {};
    var bRecog = document.getElementById('bRecog');
    var cubeEnabled = rec.enabled && rec.name === 'cube-face';
    bRecog.className = 'badge ' + (cubeEnabled ? 'on' : 'off');
    bRecog.textContent = cubeEnabled ? ('魔方识别中 · ' + (rec.detect_ms || 0) + ' ms') : '魔方识别未开';
    document.getElementById('btnRecog').dataset.on = rec.enabled ? '1' : '0';
    document.getElementById('btnRecog').textContent = rec.enabled ? (cubeEnabled ? '停止识别魔方' : '停止当前相机识别') : '开始识别魔方';

    var pal = (v.palette && v.palette.learned) || [];
    document.getElementById('bPal').textContent = pal.length
      ? ('调色板：已学 ' + pal.length + '/6（' + pal.join('') + '）') : '调色板：标准';
    document.getElementById('bRef').textContent = (v.ref_angle === null || v.ref_angle === undefined)
      ? '基准：未设' : ('基准：' + v.ref_angle.toFixed(1) + '°');

    var cube = v.last;
    var age = cube && Number.isFinite(vision.time) ? vision.time - cube.stamp : Infinity;
    // Use the service clock, not the clock of a browser on another device.
    if (running && cubeEnabled && cube && age >= -1 && age < 3) {
      renderReading(Object.assign({cell_px: cube.cell}, cube));
    } else {
      renderReading({});
      document.getElementById('quality').textContent = '暂无当前魔方读数。';
    }
  } catch(e){
    document.getElementById('bCam').className = 'badge err';
    document.getElementById('bCam').textContent = '服务断开';
    renderReading({});
    document.getElementById('quality').textContent = '服务断开，无法更新魔方读数。';
  }
}

async function learnFace(){
  var face = document.getElementById('face').value;
  var j = await api('/vision/calibrate', {op:'palette', face:face});
  if (!j.ok) return;
  log('<b>✓ 已学 ' + face + '（' + (NAMES[face] || '') + '）</b> Lab=' + j.lab.join(', '));
  document.getElementById('calHint').textContent = '已学：' + (j.palette.learned || []).join(' ');
}
async function setRef(){
  var j = await api('/vision/calibrate', {op:'reference'});
  if (!j.ok) return;
  log('<b>✓ 基准已设</b> ' + j.ref_angle + '°');
}
async function resetAll(){
  await api('/vision/calibrate', {op:'reset'});
  log('标定已清空');
}

var pointLabels = ['左上', '右上', '右下', '左下'];
var pointButtons = {table:'btnTable', place:'btnPlace', quad:'btnQuad'};
var pointNames = {table:'桌面', place:'物体落点', quad:'魔方'};
function pointEl(id){ return document.getElementById(id); }
function updatePickHint(){
  var img = pointEl('view');
  pointEl('vision-undo').hidden = pickMode === 'place';
  pointEl('vision-undo').disabled = !corners.length;
  setHint((pickMode === 'place' ? '请选择物体与桌面接触的位置。' :
    '已选 ' + corners.length + '/4；下一点：' + pointNames[pickMode] + '的' + pointLabels[corners.length] + '角。') +
    '可以点画面或输入像素（从左上角起算，' + img.naturalWidth + '×' + img.naturalHeight + '）。按 Esc 可取消。');
}
function startPick(mode){
  var img = pointEl('view');
  if (!streaming || !img.naturalWidth){
    pointEl(mode === 'quad' ? 'calHint' : 'sceneHint').textContent = '请先打开相机并等待画面。';
    return;
  }
  if (picking && pickMode === mode){ cancelPick('已取消点选。'); return; }
  if (picking) cancelPick();
  picking = true;
  pickMode = mode;
  corners = [];
  pointEl(pointButtons[mode]).textContent = '取消选取' + pointNames[mode];
  pointEl(pointButtons[mode]).setAttribute('aria-expanded', 'true');
  img.style.cursor = 'crosshair';
  pointEl('vision-x').value = Math.floor(img.naturalWidth / 2);
  pointEl('vision-y').value = Math.floor(img.naturalHeight / 2);
  pointEl('vision-point').hidden = false;
  updatePickHint();
  pointEl('vision-x').focus();
}
function cancelPick(message){
  var trigger = pointButtons[pickMode];
  var returnFocus = pointEl('vision-point').contains(document.activeElement);
  picking = false;
  pickMode = null;
  corners = [];
  pointEl('btnQuad').textContent = '手动框魔方四角';
  pointEl('btnTable').textContent = '标定桌面四角';
  pointEl('btnPlace').textContent = '选取物体落点';
  if (trigger) pointEl(trigger).setAttribute('aria-expanded', 'false');
  pointEl('vision-point').hidden = true;
  pointEl('view').style.cursor = '';
  setHint(message || '');
  if (trigger && returnFocus) pointEl(trigger).focus();
}
function pickQuad(){ startPick('quad'); }
function pickTable(){ startPick('table'); }
function pickPlace(){ startPick('place'); }
async function clearQuad(){
  await api('/vision/quad', {points:null});
  log('已恢复自动检测');
}
async function submitPoint(x, y){
  var img = pointEl('view');
  if (!picking || !streaming) return;
  if (!Number.isFinite(x) || !Number.isFinite(y) || x < 0 || y < 0 || x >= img.naturalWidth || y >= img.naturalHeight){
    setHint('坐标不在画面内；请重新选择。'); return;
  }
  x = Math.min(img.naturalWidth - 1, Math.round(x));
  y = Math.min(img.naturalHeight - 1, Math.round(y));
  if (pickMode === 'place'){
    var name = document.getElementById('objName').value || '物体';
    var kind = document.getElementById('objKind').value;
    var size = kind === 'cylinder' ? [0.04, 0.10] : [0.08, 0.08, 0.06];
    cancelPick();
    var j = await api('/scene/place', {name:name, u:x, v:y, size:size, kind:kind});
    if (j.ok){
      log('<b>✓ 已加入场景</b> ' + j.object.name + ' @ (' +
          j.object.center[0].toFixed(3) + ', ' + j.object.center[1].toFixed(3) + ') m');
      document.getElementById('sceneHint').textContent =
        '物体已加入碰撞模型，可到机械臂工作台核对。';
    } else {
      pointEl('sceneHint').textContent = '未能加入物体：' + (j.error || '请检查桌面标定后重试。');
    }
    return;
  }
  corners.push([x, y]);
  log('角点 ' + corners.length + '：(' + x + ', ' + y + ')');
  if (corners.length === 4){
    var mode = pickMode;
    var pts = corners.slice();
    cancelPick();
    if (mode === 'quad'){
      var j = await api('/vision/quad', {points:pts});
      pointEl('calHint').textContent = j.ok ? '已使用手动魔方框。' : ('未能设置魔方框：' + (j.error || '请重试。'));
      if (j.ok) log('<b>✓ 已切到手动框</b>');
    } else {
      var rot = parseInt(document.getElementById('rot').value, 10) || 0;
      var mir = document.getElementById('mir').checked;
      var c = await api('/scene/calibrate', {pixels:pts, rotate:rot, mirror:mir});
      if (!c.ok){ pointEl('sceneHint').textContent = '未能标定桌面：' + (c.error || '请重试。'); return; }
      log('<b>✓ 桌面标定完成</b> 残差 ' + c.rms_mm + ' mm，' + c.mm_per_px + ' mm/px');
      document.getElementById('sceneHint').textContent =
        '已标定：残差 ' + c.rms_mm + ' mm（' + c.mm_per_px + ' mm/px）。'
        + '到机械臂工作台查看物体与桌面叠图；如果对不上，请调整方向或镜像后重试。';
    }
  }
  if (picking) updatePickHint();
}
document.addEventListener('DOMContentLoaded', function(){
  var img = pointEl('view');
  img.addEventListener('click', function(ev){
    if (!picking || !img.naturalWidth) return;
    var r = img.getBoundingClientRect();
    var scale = Math.min(r.width / img.naturalWidth, r.height / img.naturalHeight);
    var offX = r.left + (r.width - img.naturalWidth * scale) / 2;
    var offY = r.top + (r.height - img.naturalHeight * scale) / 2;
    submitPoint((ev.clientX - offX) / scale, (ev.clientY - offY) / scale);
  });
  function confirmPoint(){
    submitPoint(pointEl('vision-x').valueAsNumber, pointEl('vision-y').valueAsNumber);
  }
  pointEl('vision-confirm').addEventListener('click', confirmPoint);
  pointEl('vision-x').addEventListener('keydown', function(ev){
    if (ev.key === 'Enter'){ ev.preventDefault(); confirmPoint(); }
  });
  pointEl('vision-y').addEventListener('keydown', function(ev){
    if (ev.key === 'Enter'){ ev.preventDefault(); confirmPoint(); }
  });
  pointEl('vision-undo').addEventListener('click', function(){
    if (picking && corners.length){ corners.pop(); pointEl('vision-x').focus(); updatePickHint(); }
  });
  pointEl('vision-cancel').addEventListener('click', function(){ cancelPick('已取消点选。'); });
  document.addEventListener('keydown', function(ev){
    if (ev.key === 'Escape' && picking) cancelPick('已取消点选。');
  });
});

buildGrid();
poll();
timer = setInterval(poll, 800);
log('页面已打开。先打开相机，再选择魔方识别或桌面映射。');
</script>
</body>
</html>
"""
