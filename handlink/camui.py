"""摄像头页面：http://127.0.0.1:8766/camera

左边是实时画面（MJPEG，不依赖任何前端库），右边是设备 / 参数 / 识别。
识别结果走同一套接口返回，识别不开也照常能看画面。
"""

from .webui import TASK_CSS, task_nav


HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>摄像头与录音 · handlink</title>
<style>
""" + TASK_CSS + r"""
  :root{--bg:#0b1020;--panel:#141c33;--line:#24304f;--txt:#e6ecff;--dim:#aebcda;
        --ok:#4ade80;--warn:#fbbf24;--err:#f87171;--accent:#60a5fa}
  .badge.on{color:var(--ok);border-color:#14532d;background:#052e16}
  .badge.err{color:var(--err);border-color:#7f1d1d;background:#2a0f0f}
  .wrap{display:grid;grid-template-columns:minmax(0,1.65fr) minmax(0,1fr)}
  .camera-work{min-width:0}
  #stream,#mic{flex:1 1 220px}
  .secondary-tasks{align-self:start}
  .pick-controls input{width:9ch}
  @media(max-width:840px){.wrap{grid-template-columns:minmax(0,1fr)}}
  #stage{position:relative;background:#05080f;border-radius:12px;overflow:hidden;min-height:clamp(160px,40vw,320px);
         display:flex;align-items:center;justify-content:center}
  #view{display:block;width:100%;height:auto;max-height:72vh;object-fit:contain}
  #btnTrack[aria-disabled=true],#track-confirm[aria-disabled=true]{opacity:.55;cursor:wait}
  #track-outline{position:absolute;pointer-events:none;border:2px solid #fcd34d;
                 box-shadow:inset 0 0 0 1px #111827;box-sizing:border-box}
  #placeholder{position:absolute;inset:0;display:flex;flex-direction:column;gap:8px;
               align-items:center;justify-content:center;color:var(--dim);font-size:14px;text-align:center;padding:20px}
  table{width:100%;border-collapse:collapse;font-size:14px}
  th,td{text-align:left;padding:5px 4px;border-bottom:1px solid #1d2743}
  th{color:var(--dim);font-weight:500;width:38%}
  td{font-variant-numeric:tabular-nums}
  .flex{display:grid;grid-template-columns:auto 1fr auto;gap:8px;align-items:center;font-size:12px}
  .bar{height:6px;background:#1d2743;border-radius:99px;overflow:hidden}
  .bar>i{display:block;height:100%;background:linear-gradient(90deg,#60a5fa,#a78bfa);width:0}
  #log{height:110px;overflow:auto;font:12px/1.5 ui-monospace,Consolas,monospace;color:#9fb0d0;white-space:pre-wrap}
  #log b{color:var(--ok)} #log i{color:var(--err);font-style:normal}
</style>
</head>
<body>
""" + task_nav("/camera") + r"""
<header>
  <h1>摄像头与录音</h1>
  <p class="muted">查看画面、识别手部，或单独使用麦克风。看魔方或对齐桌面请去<a href="/vision">视觉标定</a>。</p>
</header>
<main class="wrap" id="main" tabindex="-1">
  <div class="col camera-work">
    <section class="card" aria-labelledby="cam-setup">
      <h2 id="cam-setup">选择并打开摄像头</h2>
      <label for="stream">摄像头与取流方式</label>
      <div class="row">
        <select id="stream" aria-describedby="phys"></select>
        <button onclick="scan()">重新扫描</button>
      </div>
      <p class="muted" id="phys">正在读取设备…</p>
      <div class="row">
        <button class="primary" id="btnOpen" onclick="openCam()">打开摄像头</button>
        <button id="btnClose" onclick="closeCam()" disabled>关闭摄像头</button>
        <span class="badge off" id="live">未打开</span>
        <span class="badge" id="res">-</span>
        <span class="badge" id="fps">-</span>
      </div>
      <p class="muted" id="hint" role="status"></p>
    </section>
    <section class="card" aria-labelledby="cam-preview">
      <h2 id="cam-preview">查看实时画面</h2>
      <div id="stage">
        <img id="view" alt="摄像头实时画面" draggable="false" hidden>
        <div id="track-outline" aria-hidden="true" hidden></div>
        <div id="placeholder">摄像头未打开<br><span class="muted">先选择设备，再点「打开摄像头」。</span></div>
      </div>
      <div class="row" style="margin-top:12px">
        <button onclick="shot()">下载截图（PNG）</button>
        <button onclick="reconnect()" aria-describedby="reconnect-note">重连画面</button>
      </div>
      <p class="muted" id="reconnect-note">摄像头已打开时只重新加载画面；未打开时会尝试打开摄像头。</p>
    </section>
    <details class="card">
      <summary>调整画面 · 旋转、镜像与分辨率</summary>
      <div class="row">
        <label class="muted" for="rotate">旋转</label>
        <select id="rotate" onchange="applyCfg()">
          <option value="0">0°</option><option value="90">90°</option>
          <option value="180">180°</option><option value="270">270°</option>
        </select>
        <label class="muted" for="mirror">镜像</label>
        <select id="mirror" onchange="applyCfg()">
          <option value="0">关</option><option value="1">开</option>
        </select>
      </div>
      <div class="row">
        <label class="muted" for="size">分辨率</label>
        <select id="size" onchange="applyCfg()">
          <option value="640x480">640×480（默认）</option>
          <option value="1280x720">1280×720</option>
          <option value="1280x800">1280×800</option>
          <option value="960x600">960×600</option>
          <option value="640x360">640×360</option>
        </select>
      </div>
      <div class="muted">画面已打开时，修改任一设置会重开摄像头。</div>
    </details>
    <details class="card" id="diagnostics">
      <summary>问题排查 · 设备状态和接口日志</summary>
      <table>
        <tr><th scope="row">取流方式 / 设备编号</th><td id="sBackend">-</td></tr>
        <tr><th scope="row">分辨率</th><td id="sRes">-</td></tr>
        <tr><th scope="row">帧率</th><td id="sFps">-</td></tr>
        <tr><th scope="row">累计帧 / 错误</th><td id="sFrames">-</td></tr>
        <tr><th scope="row">最近错误</th><td id="sErr">-</td></tr>
      </table>
      <p class="muted">实时画面接口：<code>/camera.mjpg</code>（MJPEG）。</p>
      <div id="log" tabindex="0" aria-label="接口日志">等待操作…</div>
    </details>
  </div>
  <div class="col secondary-tasks">
    <section class="card" aria-labelledby="cam-hands">
      <h2 id="cam-hands">识别手部</h2>
      <p class="muted">人手会显示各指弯曲量；机械手跟踪只给出位置和置信度。</p>
      <div class="row">
        <button id="btnRecog" class="primary" onclick="toggleRecog()">开始识别人手</button>
        <span class="badge" id="recog">识别未开</span>
        <button id="btnTrack" aria-expanded="false" aria-controls="track-point" onclick="pickTrack()">选取机械手模板</button>
      </div>
      <div class="pick-controls" id="track-point" hidden role="group" aria-label="机械手模板" aria-describedby="track-help track-status">
        <div class="row">
          <label for="track-mode">模板选取方式</label>
          <select id="track-mode"><option value="palm">点选掌心</option><option value="rect">矩形框选</option></select>
        </div>
        <p class="muted" id="track-help">坐标从当前画面左上角起算，单位为原图像素。矩形可点选两个对角，也可填写左上角和宽高。输入后按 Enter 确认，Esc 取消。</p>
        <div class="row">
          <label for="track-x" id="track-x-label">掌心横向像素</label><input type="number" id="track-x" min="0" step="1">
          <label for="track-y" id="track-y-label">掌心纵向像素</label><input type="number" id="track-y" min="0" step="1">
        </div>
        <div class="row" id="track-size" hidden>
          <label for="track-w">模板宽度</label><input type="number" id="track-w" min="16" step="1">
          <label for="track-h">模板高度</label><input type="number" id="track-h" min="16" step="1">
        </div>
        <div class="row"><button id="track-confirm" type="button">确认掌心</button></div>
      </div>
      <p class="muted" id="track-status" role="status"></p>
      <p class="muted" id="recogHint" role="status"></p>
      <div id="handBox" class="muted">没有识别结果。</div>
      <div id="flexBox"></div>
    </section>
    <section class="card" id="records" aria-labelledby="cam-audio">
      <h2 id="cam-audio">麦克风与录音</h2>
      <p class="muted">录音与摄像头分开操作；先选麦克风，再试录或正式录音。</p>
      <label for="mic">麦克风</label>
      <div class="row">
        <select id="mic"></select>
        <button id="btnMicTest" onclick="micTest()">试录 2 秒</button>
      </div>
      <div class="row">
        <button class="primary" id="btnMic" onclick="micToggle()">开始录音</button>
        <span class="muted" id="micState">未在录制</span>
      </div>
      <div class="flex"><span class="muted">音量</span>
        <div class="bar"><i id="micLevel" style="width:0%"></i></div>
        <span class="muted" id="micDb">-90 dB</span></div>
      <div class="muted" id="micLast" style="margin-top:8px">USB 摄像头的麦克风一般显示为「麦克风 (USB2.0 MIC)」。</div>
    </section>
  </div>
</main>

<script>
const FINGER_NAMES = {"102":"拇指1","107":"拇指2","103":"食指","104":"中指","105":"无名指","106":"小指"};
const STORE = "handlink.cam";
let cfg = loadCfg(), streaming = false, timer = null;

function loadCfg(){
  try{ return Object.assign({index:0,backend:"any",width:640,height:480,rotate:0,mirror:false,saved:false},
                            JSON.parse(localStorage.getItem(STORE)||"{}")); }
  catch(e){ return {index:0,backend:"any",width:640,height:480,rotate:0,mirror:false,saved:false}; }
}
function saveCfg(){ try{ localStorage.setItem(STORE, JSON.stringify(cfg)); }catch(e){} }

function log(msg, cls){
  const box = document.getElementById("log");
  const line = document.createElement("div");
  line.innerHTML = cls ? `<${cls}>${msg}</${cls}>` : msg;
  box.prepend(line);
  while (box.children.length > 40) box.lastChild.remove();
}
async function api(path, body){
  const opt = body === undefined ? {} : {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body)};
  const r = await fetch(path, opt);
  let j;
  try{ j = await r.json(); }catch(e){ j = {ok:false, error:"HTTP "+r.status}; }
  if (j.ok === false) log(`<i>✗ ${path} ${j.error||("HTTP "+r.status)}</i>`);
  return j;
}

// ---- 设备列表
async function scan(){
  log("扫描摄像头…");
  const j = await api("/camera/devices?force=1");
  fillStreams(j.streams || []);
  showPhysical(j.devices || []);
  log(`扫到 ${(j.streams||[]).length} 路取流方式`);
  if (!j.streams || !j.streams.length) log("<i>没扫到能出图的设备</i>");
}
function fillStreams(list){
  const sel = document.getElementById("stream");
  sel.innerHTML = "";
  for (const s of list){
    const o = document.createElement("option");
    o.value = `${s.backend}:${s.index}:${s.width}x${s.height}`;
    const fps = s.measured_fps ? ` · ${s.measured_fps} fps` : "";
    o.textContent = `${s.backend_label} #${s.index} · ${s.width}×${s.height}${fps}${s.frame?"":"（无画面）"}`;
    if (s.backend === cfg.backend && s.index === cfg.index) o.selected = true;
    sel.appendChild(o);
  }
  if (!list.length) sel.innerHTML = '<option value="">没有可用设备</option>';
}
function showPhysical(list){
  const box = document.getElementById("phys");
  if (!list.length){ box.textContent = "注册表里没找到 UVC 摄像头。"; return; }
  box.innerHTML = list.map(d =>
    `${d.present ? "●" : "○"} ${d.name}<span class="muted"> · ${d.vidpid}</span>`).join("<br>");
}
function readSelect(){
  const v = document.getElementById("stream").value;
  const m = /^(\w+):(\d+):(\d+)x(\d+)$/.exec(v||"");
  if (m){ cfg.backend = m[1]; cfg.index = +m[2]; }
  const s = /^(\d+)x(\d+)$/.exec(document.getElementById("size").value||"");
  if (s){ cfg.width = +s[1]; cfg.height = +s[2]; }
  cfg.rotate = +document.getElementById("rotate").value || 0;
  cfg.mirror = document.getElementById("mirror").value === "1";
  saveCfg();
}

// ---- 开关
async function openCam(){
  readSelect();
  cfg.saved = true; saveCfg();
  const j = await api("/camera/open", cfg);
  if (!j.ok){
    document.getElementById("hint").textContent = `未能打开摄像头：${j.error || "原因未知"}。请检查设备是否被占用，或重新扫描后重试。`;
    log(`<i>✗ 打不开：${j.error}</i>`); return;
  }
  document.getElementById("hint").textContent = j.fallback ? `所选设备没有画面，服务切换到了 ${j.used}。` : "";
  if (j.fallback) log(`<b>↪ 自动切到</b> ${j.used}（原选的那路没画面）`);
  if (j.native_size) log(`<b>↪ 改用设备原生分辨率</b> ${j.width}×${j.height}（页面存的那个它不支持）`);
  syncControls(j);
  startView();
  log(`<b>✓ 已打开</b> ${cfg.backend} #${cfg.index} ${j.width}×${j.height}`);
}
async function closeCam(){
  await api("/camera/close", {});
  stopView();
  log("已关闭摄像头");
}
async function applyCfg(){
  readSelect();
  if (streaming) await openCam();
}
function startView(){
  if (picking) endTrackPick("画面已重新加载，选取已取消，请等待新画面后重选。");
  streaming = true;
  const img = document.getElementById("view");
  img.hidden = false;
  document.getElementById("placeholder").hidden = true;
  img.src = "/camera.mjpg?t=" + Date.now();
  document.getElementById("btnOpen").disabled = true;
  document.getElementById("btnClose").disabled = false;
  img.onerror = () => {
    if (picking) endTrackPick("画面已断开，选取已取消，请重连后重选。");
    document.getElementById("hint").textContent = "画面已断开，可尝试「重连画面」。";
    log("<i>画面断了</i>");
  };
}
function stopView(){
  streaming = false;
  if (picking) endTrackPick("摄像头已关闭，选取已取消。");
  const img = document.getElementById("view");
  img.hidden = true;
  img.removeAttribute("src");
  document.getElementById("placeholder").hidden = false;
  document.getElementById("btnOpen").disabled = false;
  document.getElementById("btnClose").disabled = true;
  document.getElementById("live").className = "badge off";
  document.getElementById("live").textContent = "未连接";
}
async function reconnect(){ if (streaming) startView(); else openCam(); }
function shot(){
  if (!streaming) return log("<i>先打开摄像头</i>");
  const a = document.createElement("a");
  a.href = "/camera/snapshot.png?t=" + Date.now();
  a.download = "handlink-" + Date.now() + ".png";
  a.click();
}

// ---- 识别
let picking = false, trackBusy = false, trackCorner = null;
const trackById = id => document.getElementById(id);
const trackInputs = ["track-x", "track-y", "track-w", "track-h"];
function setTrackPick(active){
  picking = active;
  trackCorner = null;
  trackById("btnTrack").textContent = active ? "取消选取模板" : "选取机械手模板";
  trackById("btnTrack").setAttribute("aria-expanded", String(active));
  trackById("track-point").hidden = !active;
  trackById("view").style.cursor = active ? "crosshair" : "";
  trackById("track-outline").hidden = true;
}
function endTrackPick(message){
  const returnFocus = trackById("track-point").contains(document.activeElement);
  setTrackPick(false);
  if (returnFocus) trackById("btnTrack").focus();
  trackById("track-status").textContent = message;
}
function trackRectMode(){ return trackById("track-mode").value === "rect"; }
function trackGeometry(){
  const img = trackById("view"), r = img.getBoundingClientRect();
  const scale = Math.min(r.width / img.naturalWidth, r.height / img.naturalHeight);
  return {scale, left:r.left + (r.width - img.naturalWidth * scale) / 2,
          top:r.top + (r.height - img.naturalHeight * scale) / 2};
}
function trackPoint(clientX, clientY){
  const g = trackGeometry();
  return {x:(clientX - g.left) / g.scale, y:(clientY - g.top) / g.scale};
}
function trackBox(x, y, w, h){
  const img = trackById("view");
  if (!Number.isFinite(x) || !Number.isFinite(y) || x < 0 || y < 0 || x >= img.naturalWidth || y >= img.naturalHeight)
    throw new Error("坐标不在画面内，请重新选择。");
  if (!trackRectMode()){
    const s = img.naturalWidth / 640;
    w = Math.round(140 * s); h = Math.round(110 * s);
    x -= 70 * s; y -= 55 * s;
    // 与服务端模板裁剪规则一致。
    w = Math.max(16, Math.min(w, img.naturalWidth - 1));
    h = Math.max(16, Math.min(h, img.naturalHeight - 1));
    x = Math.max(0, Math.min(Math.round(x), img.naturalWidth - w));
    y = Math.max(0, Math.min(Math.round(y), img.naturalHeight - h));
  }
  const box = {x, y, w, h};
  if (![x,y,w,h].every(Number.isInteger) || box.w < 16 || box.h < 16 ||
      box.w >= img.naturalWidth || box.h >= img.naturalHeight ||
      box.x + box.w > img.naturalWidth || box.y + box.h > img.naturalHeight)
    throw new Error("请输入整数像素：宽高各至少 16，且各小于画面宽高，矩形不得超出画面。");
  return box;
}
function readTrackBox(){
  return trackBox(...trackInputs.map(id => trackById(id).valueAsNumber));
}
function previewTrack(){
  const outline = trackById("track-outline");
  outline.hidden = true;
  if (!picking) return;
  try{
    const b = readTrackBox(), g = trackGeometry(), stage = trackById("stage").getBoundingClientRect();
    Object.assign(outline.style, {left:(g.left - stage.left + b.x * g.scale)+"px",
      top:(g.top - stage.top + b.y * g.scale)+"px", width:b.w * g.scale+"px", height:b.h * g.scale+"px"});
    outline.hidden = false;
  }catch(e){}
}
function changeTrackMode(){
  trackCorner = null;
  const rect = trackRectMode();
  trackById("track-size").hidden = !rect;
  trackById("track-x-label").textContent = rect ? "左上角横向像素" : "掌心横向像素";
  trackById("track-y-label").textContent = rect ? "左上角纵向像素" : "掌心纵向像素";
  trackById("track-confirm").textContent = rect ? "确认矩形模板" : "确认掌心";
  const img = trackById("view");
  const step = rect ? "矩形框选第 1/2 步，请点第一个对角，或直接填写矩形坐标和宽高。" :
                      "点画面里的掌心，或输入掌心像素。按 Enter 确认，Esc 取消。";
  trackById("track-status").textContent = `当前画面 ${img.naturalWidth}×${img.naturalHeight} 像素。${step}`;
  previewTrack();
}
async function pickTrack(){
  const hint = trackById("track-status"), img = trackById("view");
  if (trackBusy) return;
  if (picking){
    endTrackPick("已取消选取，模板未提交。");
    return;
  }
  if (!streaming || !img.naturalWidth){ hint.textContent = "请先打开摄像头并等待画面。"; return; }
  setTrackPick(true);
  trackById("track-x").value = Math.floor(img.naturalWidth / 2);
  trackById("track-y").value = Math.floor(img.naturalHeight / 2);
  trackById("track-w").value = Math.min(140, img.naturalWidth - 1);
  trackById("track-h").value = Math.min(110, img.naturalHeight - 1);
  changeTrackMode();
  trackById("track-mode").focus();
}
async function submitTrack(){
  const hint = trackById("track-status");
  if (!picking || !streaming || trackBusy) return;
  let box;
  try{ box = readTrackBox(); }catch(e){ hint.textContent = e.message; return; }
  trackBusy = true;
  trackById("btnTrack").setAttribute("aria-disabled", "true");
  trackById("btnRecog").disabled = true;
  trackById("track-point").setAttribute("aria-busy", "true");
  // 保留键盘焦点；事件中的 trackBusy 闸门防止重复提交。
  trackById("track-confirm").setAttribute("aria-disabled", "true");
  hint.textContent = "正在保存模板（1/2）…";
  try{
    const j = await api("/camera/track", box);
    if (!j.ok) throw new Error(`保存模板失败：${j.error || "原因未知"}`);
    // 关闭/重连画面会取消当前选取，旧请求不能继续开启识别。
    if (!picking || !streaming) return;
    hint.textContent = "模板已保存，正在开启跟踪（2/2）…";
    const k = await api("/camera/detect", {enable:true, mode:"robot", every:3});
    if (!picking || !streaming) return;
    if (!k.ok) throw new Error(`模板已保存，开启跟踪失败：${k.error || "原因未知"}`);
    endTrackPick("正在跟踪机械手。");
    log("已框住机械手模板 " + (j.rect || [box.x, box.y, box.w, box.h]).map(Number).join(", "));
  }catch(e){
    if (picking && streaming) hint.textContent = `提交未完成：${e.message || "请求失败"}。选区已保留，可重试或按 Esc 取消。`;
  }finally{
    trackBusy = false;
    trackById("btnTrack").removeAttribute("aria-disabled");
    trackById("btnRecog").disabled = false;
    trackById("track-point").removeAttribute("aria-busy");
    trackById("track-confirm").removeAttribute("aria-disabled");
  }
}
document.addEventListener("DOMContentLoaded", () => {
  const img = trackById("view");
  img.addEventListener("click", ev => {
    if (!picking || trackBusy || !img.naturalWidth) return;
    const p = trackPoint(ev.clientX, ev.clientY);
    if (!Number.isFinite(p.x) || !Number.isFinite(p.y) || p.x < 0 || p.y < 0 || p.x >= img.naturalWidth || p.y >= img.naturalHeight){
      trackById("track-status").textContent = "请点画面内的模板位置。"; return;
    }
    if (trackRectMode()){
      if (!trackCorner){
        trackCorner = p;
        trackById("track-status").textContent = "矩形框选第 2/2 步，请点另一个对角。按 Esc 取消。";
        return;
      }
      const x = Math.round(Math.min(trackCorner.x, p.x));
      const y = Math.round(Math.min(trackCorner.y, p.y));
      trackById("track-x").value = x;
      trackById("track-y").value = y;
      trackById("track-w").value = Math.round(Math.max(trackCorner.x, p.x)) - x;
      trackById("track-h").value = Math.round(Math.max(trackCorner.y, p.y)) - y;
      trackCorner = null;
      try{
        readTrackBox();
        trackById("track-status").textContent = "矩形已选好，可调整坐标和宽高，再确认提交。";
      }catch(e){ trackById("track-status").textContent = `${e.message} 可调整输入或重新点选两个对角。`; }
      previewTrack();
      trackById("track-confirm").focus();
    }else{
      trackById("track-x").value = p.x;
      trackById("track-y").value = p.y;
      submitTrack();
    }
  });
  trackById("track-mode").addEventListener("change", changeTrackMode);
  for (const id of trackInputs)
    trackById(id).addEventListener("input", () => { trackCorner = null; previewTrack(); });
  trackById("track-confirm").addEventListener("click", submitTrack);
  trackById("track-point").addEventListener("keydown", ev => {
    if (ev.key !== "Enter" || ev.isComposing || ev.target.tagName !== "INPUT") return;
    ev.preventDefault(); submitTrack();
  });
  document.addEventListener("keydown", ev => {
    if (ev.key !== "Escape" || !picking || trackBusy) return;
    ev.preventDefault(); pickTrack();
  });
  window.addEventListener("resize", previewTrack);
});

async function toggleRecog(){
  const on = document.getElementById("btnRecog").dataset.on === "1";
  const j = await api("/camera/detect", {enable: !on, mode: "hand"});
  if (!j.ok){ document.getElementById("recogHint").textContent = j.error || "识别不可用"; return; }
  if (!picking) trackById("track-status").textContent = "";
  const on2 = !on;
  const btn = document.getElementById("btnRecog");
  btn.dataset.on = on2 ? "1" : "0";
  btn.textContent = on2 ? "停止识别" : "开始识别人手";
  document.getElementById("recogHint").textContent = on2 ? (j.recognizer && j.recognizer.name || "") : "";
  if (!on2) document.getElementById("flexBox").innerHTML = "";
}

// ---- 轮询
async function poll(){
  try{
    const j = await api("/camera/state");
    const running = !!j.running;
    document.getElementById("live").className = "badge " + (running ? "on" : "off");
    document.getElementById("live").textContent = running ? "摄像头已打开" : "未连接";
    document.getElementById("res").textContent = running ? `${j.width}×${j.height}` : "-";
    document.getElementById("fps").textContent = running ? `${j.fps} fps` : "-";
    document.getElementById("sBackend").textContent = `${j.config.backend} #${j.config.index}`;
    document.getElementById("sRes").textContent = running ? `${j.width}×${j.height}` : "-";
    document.getElementById("sFps").textContent = running ? `${j.fps} fps` : "-";
    document.getElementById("sFrames").textContent = `${j.frames} / ${j.errors}`;
    document.getElementById("sErr").textContent = j.last_error || "-";
    if (running && !streaming) startView();
    if (!running && streaming) stopView();

    const rec = j.recognizer || {};
    const enabled = !!rec.enabled;
    const badge = document.getElementById("recog");
    badge.className = "badge " + (enabled ? "on" : "off");
    badge.textContent = enabled ? `识别中 · ${rec.detect_ms||0} ms` : "识别未开";
    const btn = document.getElementById("btnRecog");
    btn.dataset.on = enabled ? "1" : "0";
    btn.textContent = enabled ? "停止识别" : "开始识别人手";
    if (enabled && rec.result) renderResult(rec.result);
  }catch(e){
    document.getElementById("live").className = "badge err";
    document.getElementById("live").textContent = "服务断开";
  }
}
function renderResult(res){
  const box = document.getElementById("handBox");
  const flex = document.getElementById("flexBox");
  if (!res.hands){
    const score = (res.score === null || res.score === undefined) ? "" : ` · 最近得分 ${res.score}`;
    box.innerHTML = `<span class="muted">没找到${score}</span>`;
    flex.innerHTML = "";
    return;
  }
  const b = res.bbox || [0,0,0,0];
  if (res.center){
    box.innerHTML = `掌心 <b>(${res.center[0]}, ${res.center[1]})</b> · 置信度 <b>${res.score}</b>` +
                    `<div class="muted">框 [${b.join(", ")}]</div>`;
  } else {
    box.innerHTML = `手 × ${res.hands} · 置信度 ${res.score} · 框 [${b.join(", ")}]`;
  }
  const f = res.flex || {};
  flex.innerHTML = Object.keys(f).sort().map(k =>
    `<div class="flex"><span>${FINGER_NAMES[k]||k}</span>
     <div class="bar"><i style="width:${Math.min(100, f[k]*100)}%"></i></div>
     <span class="muted">${f[k].toFixed(2)}</span></div>`).join("");
}

// ---- 麦克风
let micRunning = false, micDevices = [], micTesting = false;

async function loadMics(){
  const j = await api("/audio/devices");
  const sel = document.getElementById("mic");
  micDevices = j.devices || [];
  sel.innerHTML = "";
  if (!micDevices.length){
    sel.innerHTML = '<option value="">没有找到麦克风</option>';
    if (j.windows === false) document.getElementById("micLast").textContent = "这个系统上录音还没做（目前只支持 Windows）。";
    else document.getElementById("micLast").textContent = "系统里没有录音设备：插一个带麦的 USB 摄像头，或检查系统麦克风权限。";
    return;
  }
  for (const d of micDevices){
    const o = document.createElement("option");
    o.value = String(d.index);
    o.textContent = `#${d.index} ${d.name}`;
    sel.appendChild(o);
  }
  const usb = micDevices.find(d => /usb/i.test(d.name));
  if (usb) sel.value = String(usb.index);
  document.getElementById("micLast").textContent =
    `共 ${micDevices.length} 个输入：${micDevices.map(d => `#${d.index} ${d.name}`).join(" · ")}`;
}
async function micToggle(){
  if (micRunning) return micStop();
  const idx = +document.getElementById("mic").value || 0;
  const j = await api("/audio/start", {index: idx});
  if (!j.ok){ document.getElementById("micState").textContent = j.error || "开不了麦"; return; }
  log(`<b>● 开始录音</b> #${idx} ${j.rate} Hz · 最长 ${j.max_seconds} 秒`);
  micPoll();
}
async function micStop(){
  const j = await api("/audio/stop", {});
  if (!j.ok){ document.getElementById("micState").textContent = j.error || "没在录"; return; }
  showClip(j);
  log(`<b>■ 录音结束</b> ${j.seconds} 秒 · 峰值 ${j.peak_db} dB`);
}
function showClip(j){
  const name = (j.path || "").replace(/^.*[\\/]/, "");
  if (!name) return;
  const size = j.seconds ? `${j.seconds} 秒` : "";
  document.getElementById("micLast").innerHTML =
    `上一段：<a href="/audio/file/${encodeURIComponent(name)}" download>${name}</a>` +
    `<span class="muted"> · ${size}${j.peak_db !== undefined ? ` · 峰值 ${j.peak_db} dB` : ""}</span>`;
}
async function micTest(){
  if (micTesting || micRunning) return;
  const btn = document.getElementById("btnMicTest");
  const idx = +document.getElementById("mic").value || 0;
  micTesting = true;
  btn.disabled = true;
  document.getElementById("micState").textContent = "试录中…（说句话）";
  const j = await api("/audio/test", {index: idx, seconds: 2});
  micTesting = false;
  btn.disabled = false;
  if (!j.ok){ document.getElementById("micState").textContent = j.error || "试录失败"; return; }
  document.getElementById("micState").textContent = `${j.signal} · 峰值 ${j.peak_db} dB`;
  showClip(j);
  log(`<b>♪ 试录</b> ${j.seconds} 秒 · ${j.signal} · 峰值 ${j.peak_db} dB`);
}
async function micPoll(){
  try{
    const j = await api("/audio/state");
    const lv = Math.round((j.level || 0) * 100);
    document.getElementById("micLevel").style.width = Math.min(100, lv) + "%";
    document.getElementById("micDb").textContent = `${(j.level_db ?? -90).toFixed(1)} dB`;
    const on = !!j.running;
    const btn = document.getElementById("btnMic");
    btn.textContent = on ? "停止录音" : "开始录音";
    btn.className = on ? "danger" : "primary";
    document.getElementById("btnMicTest").disabled = on || micTesting;
    if (on){
      document.getElementById("micState").textContent = `录音中 ${j.seconds.toFixed(1)} 秒`;
    } else if (micRunning){
      document.getElementById("micState").textContent = "未在录制";
      if (j.last && j.last.path) showClip(j.last);
    }
    micRunning = on;
  }catch(e){ /* 服务没起来时静默 */ }
}

// ---- 启动
function syncControls(j){
  // 把服务端实际在跑的那一路同步到控件上：不然页面还拿着旧 index/分辨率，
  // 点一次「打开」就把你切到别的摄像头去了。
  cfg.index = j.config.index; cfg.backend = j.config.backend;
  cfg.width = j.width; cfg.height = j.height;
  cfg.rotate = j.config.rotate; cfg.mirror = !!j.config.mirror;
  saveCfg();
  const size = document.getElementById("size");
  const opt = `${j.width}x${j.height}`;
  if (![...size.options].some(o => o.value === opt)) size.appendChild(new Option(`${j.width}×${j.height}（设备实际）`, opt));
  size.value = opt;
  document.getElementById("rotate").value = String(cfg.rotate);
  document.getElementById("mirror").value = cfg.mirror ? "1" : "0";
  const sel = document.getElementById("stream");
  const want = `${cfg.backend}:${cfg.index}:`;
  for (const o of sel.options) if (o.value.startsWith(want)) { sel.value = o.value; break; }
}

async function boot(){
  document.getElementById("rotate").value = String(cfg.rotate||0);
  document.getElementById("mirror").value = cfg.mirror ? "1" : "0";
  document.getElementById("size").value = `${cfg.width}x${cfg.height}`;
  const j = await api("/camera/state");
  if (!j.cv2){
    document.getElementById("hint").textContent = "缺少 OpenCV，只能列出设备。";
  }
  await scan();
  await loadMics();
  setInterval(micPoll, 300);
  if (j.running){ syncControls(j); startView(); log(`摄像头已在运行，接管画面（${j.config.backend} #${j.config.index} ${j.width}×${j.height}）`); }
  else if (cfg.saved){ openCam(); }
  else { document.getElementById("hint").textContent = "选好设备后点「打开摄像头」。"; }
  poll(); timer = setInterval(poll, 900);
}
boot();
</script>
</body>
</html>
"""
