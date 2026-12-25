"""内置网页演示：http://127.0.0.1:8766/demo

一个页面把 handlink 的接口全用上：拉 /state、点按钮发 /pose、套厂家点位、
播放动作、录制并出分析。它直接反映总线的真实状态——只是当前总线是仿真手。
"""

# These four standalone pages share a small task shell, not device state.
_TASKS = (
    ("/sim", "开始练习"), ("/demo", "灵巧手"), ("/arm3d", "机械臂"),
    ("/camera", "摄像头"), ("/vision", "视觉标定"), ("/plan", "上手指南"),
)


def task_nav(current):
    links = []
    for path, label in _TASKS:
        active = ' aria-current="page"' if path == current else ''
        links.append(f'<a href="{path}"{active}>{label}</a>')
    return ('<a class="skip" href="#main">跳到主要内容</a>'
            '<nav class="task-nav" aria-label="工作台任务">' + ''.join(links) + '</nav>')


TASK_CSS = r"""
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--txt);font:16px/1.6 system-ui,"Microsoft YaHei",sans-serif;overflow-wrap:anywhere}
  [hidden]{display:none!important}
  .skip{position:absolute;left:12px;top:12px;z-index:5;padding:8px 12px;background:var(--panel);transform:translateY(-180%)}
  .skip:focus{transform:none}
  :focus-visible{outline:3px solid #fcd34d;outline-offset:3px}
  .task-nav{display:flex;flex-wrap:wrap;gap:4px 8px;padding:8px max(12px,calc((100% - 1260px)/2));border-bottom:1px solid var(--line);background:#0e1526}
  .task-nav a,.button-link{display:inline-flex;align-items:center;min-height:44px;padding:5px 11px;border-radius:8px}
  .task-nav a[aria-current=page]{background:#233758;color:#fff;text-decoration:none;font-weight:700}
  .button-link{border:1px solid #7181a6}
  header{max-width:1300px;margin:auto;padding:18px clamp(12px,3vw,22px) 4px}
  header h1{font-size:clamp(24px,4vw,34px);line-height:1.2;margin:0 0 6px}
  header p,.card p{margin:0 0 12px}
  .wrap{padding:clamp(12px,3vw,22px);max-width:1300px;margin:0 auto;gap:16px}
  .col{display:flex;flex-direction:column;gap:16px;min-width:0}
  .card{min-width:0;background:var(--panel);border:1px solid var(--line);border-radius:14px;padding:clamp(12px,2vw,20px);scroll-margin-top:12px}
  .card h2{font-size:20px;line-height:1.35;margin:0 0 10px;color:var(--txt)}
  .row{display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin:0 0 10px}
  .row:last-child{margin-bottom:0}
  button,select,input{font:inherit;color:var(--txt);max-width:100%}
  button,select,input:not([type=checkbox],[type=range]){min-height:44px;border:1px solid #7181a6;border-radius:8px;padding:6px 10px}
  button{cursor:pointer;background:#1b2844}
  button:hover{border-color:var(--accent);color:#fff}
  button.primary{background:#1d4ed8;border-color:#93c5fd}
  button.danger{background:#7f1d1d;border-color:#fca5a5}
  button:disabled{opacity:.55;cursor:not-allowed}
  select,input:not([type=checkbox],[type=range]){background:#0e1526}
  select{min-width:0}
  a{color:#9dccff;text-underline-offset:.16em}
  summary{cursor:pointer;min-height:44px;padding:9px 0;font-weight:650}
  details[open]>summary{margin-bottom:8px}
  .muted,.badge{color:var(--dim);font-size:14px}
  .badge{display:inline-block;padding:3px 9px;border-radius:99px;border:1px solid var(--line)}
  .scroll{max-width:100%;overflow:auto;padding:4px}
  #log{overflow-wrap:anywhere}
  @media(max-width:840px){.wrap{grid-template-columns:minmax(0,1fr)}}
"""

HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>灵巧手工作台 · handlink</title>
<style>
""" + TASK_CSS + r"""
  :root{--bg:#0b1020;--panel:#141c33;--line:#24304f;--txt:#e6ecff;--dim:#aebcda;
        --ok:#4ade80;--warn:#fbbf24;--err:#f87171;--accent:#60a5fa}
  .badge.sim{border-color:#7c5cff33;color:#c4b5fd;background:#7c5cff1a}
  .badge.ok{border-color:#4ade8040;color:#86efac;background:#4ade801a}
  .badge.bad{border-color:#f8717140;color:#fca5a5;background:#f871711a}
  .wrap{display:grid;grid-template-columns:minmax(0,1fr)}
  .feedback>div{min-width:0}
  .feedback{display:grid;grid-template-columns:minmax(0,240px) minmax(0,1fr);gap:12px;align-items:center}
  .workflows{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:16px}
  .action-deck{display:grid;grid-template-columns:minmax(0,1fr) auto;gap:12px;align-items:start}
  #aiText{width:100%;margin-bottom:10px}
  #stats table{min-width:420px}
  @media(max-width:680px){.feedback,.workflows,.action-deck{grid-template-columns:minmax(0,1fr)}}
  table{width:100%;border-collapse:collapse;font-size:14px}
  th,td{text-align:right;padding:5px 6px;border-bottom:1px solid #1d2743}
  th:first-child,td:first-child{text-align:left}
  th{color:var(--dim);font-weight:500}
  .bar{height:6px;background:#1d2743;border-radius:99px;overflow:hidden;min-width:30px}
  .bar>i{display:block;height:100%;background:linear-gradient(90deg,#60a5fa,#a78bfa)}
  input[type=range]{width:100%;min-width:60px;accent-color:#60a5fa;vertical-align:middle}
  #log{height:132px;overflow:auto;font:12px/1.5 ui-monospace,Consolas,monospace;color:#9fb0d0;white-space:pre-wrap}
  #log b{color:var(--ok)} #log i{color:var(--err);font-style:normal}
  svg{display:block;margin:0 auto;max-width:100%;height:auto}
  .stat{display:flex;flex-wrap:wrap;gap:8px 18px;font-size:14px;color:var(--dim);margin-top:8px}
  .stat b{color:var(--txt);font-weight:600}
</style>
</head>
<body>
""" + task_nav("/demo") + r"""
<header>
  <h1>灵巧手工作台</h1>
  <p class="muted">查看手指反馈，选择预设动作，或录制一段手部动作。</p>
</header>
<main class="wrap" id="main" tabindex="-1">
  <section class="card" aria-labelledby="hand-connection">
    <h2 id="hand-connection">手部设备</h2>
    <div class="row">
      <span class="badge sim" id="bus">正在检查连接…</span>
      <button class="primary" id="btnLink" title="连接机械手：打开 CAN 适配器连接实体灵巧手；掉线后可重连">连接实体灵巧手</button>
    </div>
    <p class="muted" id="linkMsg" role="status">还没确认连接；如需使用实体灵巧手，请先连接。</p>
  </section>
  <section class="card" aria-labelledby="hand-actions">
    <h2 id="hand-actions">选一个动作</h2>
    <p class="muted">预设动作会发到当前手部通路。停止会结束当前手部动作；实体手保持当前位置，模拟手回零。</p>
    <div class="action-deck">
      <div class="row" id="actions"><span class="badge" id="playing" hidden>动作播放中</span></div>
      <button class="danger" onclick="stop()">停止手部动作</button>
      <button onclick="resumeHand()">恢复手部控制</button>
      <span id="handStopStatus" role="status"></span>
    </div>
    <div class="row">
      <button onclick="track('动作一', true)">查看「动作一」时间线</button>
      <button onclick="track('动作一')">播放「动作一」</button>
    </div>
    <p id="trackSummary" class="muted" role="status" hidden></p>
  </section>
  <section class="card" aria-labelledby="hand-feedback">
    <h2 id="hand-feedback">查看反馈与逐指调节</h2>
    <p class="muted">滑块松开时发送；用键盘方向键调整时，每次变更也会发送。只改一根手指，其余电机保持原位。</p>
    <div class="feedback">
      <svg id="hand" viewBox="0 0 260 320" width="230" height="300" role="img" aria-label="灵巧手姿态示意图，具体角度见反馈表"></svg>
      <div>
        <div class="scroll" role="region" aria-label="手指角度与电流" tabindex="0">
          <table><thead><tr><th scope="col">手指</th><th scope="col">角度</th><th scope="col">调节</th><th scope="col">电流</th></tr></thead>
          <tbody id="rows"></tbody></table>
        </div>
        <div class="stat"><span>已提交指令：<b id="cmds">0</b></span><span>最近指令：<b id="reason">-</b></span></div>
      </div>
    </div>
  </section>
  <div class="workflows">
    <section class="card" aria-labelledby="hand-ai">
      <h2 id="hand-ai">用文字编排动作</h2>
      <label for="aiText">描述想让灵巧手做的动作</label>
      <input id="aiText" placeholder="先张开，再握拳，然后食指指一下" aria-describedby="ai-usage">
      <p class="muted" id="ai-usage">可先查看计划；执行会发送动作。支持张开、握拳、捏、剪刀、食指指、指定角度和保持。</p>
      <div class="row">
        <button class="primary" onclick="aiSend(true)">只看计划</button>
        <button onclick="aiSend(false)">执行文字指令</button>
      </div>
      <div id="aiPlan" class="muted" role="status"></div>
    </section>
    <section class="card" id="records" aria-labelledby="hand-records">
      <h2 id="hand-records">录制与查看记录</h2>
      <div class="row">
        <button onclick="recStart()">开始录制</button>
        <button onclick="recStop()">结束录制并分析</button>
        <span class="badge" id="rec" role="status">未录制</span>
      </div>
      <div id="stats" class="scroll" role="region" aria-label="录制统计" tabindex="0">录制结束后显示行程、峰值速度、峰值电流和占用率。</div>
    </section>
  </div>
  <details class="card" id="diagnostics">
    <summary>问题排查 · 接口日志</summary>
    <div id="log" tabindex="0" aria-label="接口日志">等待操作…</div>
  </details>
</main>

<script>
const MOTORS = [
  {id:102, name:"拇指1", max:100, x:64,  y:214, len1:34, len2:22, sign:1,  base:-32},
  {id:107, name:"拇指2", max:45,  x:64,  y:214, len1:20, len2:14, sign:1,  base:-32},
  {id:103, name:"食指",  max:180, x:88,  y:172, len1:46, len2:30, sign:1},
  {id:104, name:"中指",  max:180, x:108, y:168, len1:52, len2:34, sign:1},
  {id:105, name:"无名指",max:180, x:128, y:172, len1:46, len2:30, sign:-1},
  {id:106, name:"小指",  max:180, x:148, y:178, len1:38, len2:24, sign:-1}
];
const state = {};
let cmds = 0;

// ---- 画手：每根手指 = 近节 + 远节，curl 越大弯得越多
const NS = "http://www.w3.org/2000/svg";
function el(tag, attrs, parent){
  const e = document.createElementNS(NS, tag);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  if (parent) parent.appendChild(e);
  return e;
}
function buildHand(){
  const svg = document.getElementById("hand");
  el("rect", {x:62, y:168, width:118, height:98, rx:26, fill:"#1b2440", stroke:"#2c3a5e"}, svg);
  el("rect", {x:72, y:262, width:98, height:16, rx:8, fill:"#161f38", stroke:"#2c3a5e"}, svg);
  for (const m of MOTORS){
    if (m.id === 107) continue;              // 拇指2 与拇指1 共用一条链
    const g = el("g", {id:"f"+m.id}, svg);
    el("rect", {x:-9, y:-m.len1, width:18, height:m.len1, rx:9, fill:"#2b3a63", stroke:"#3d4f7d"}, g);
    const g2 = el("g", {id:"g"+m.id}, g);
    el("rect", {x:-8, y:-m.len2, width:16, height:m.len2, rx:8, fill:"#334575", stroke:"#41568a"}, g2);
  }
}
function setCurl(){
  for (const m of MOTORS){
    if (m.id === 107) continue;
    const g = document.getElementById("f"+m.id);
    if (!g) continue;
    const st = state[m.id] || {angle:0};
    const flex = Math.min(1, Math.max(0, st.angle / m.max));
    const a = (m.base || 0) + m.sign * flex * 150;
    g.setAttribute("transform", `translate(${m.x},${m.y}) rotate(${a})`);
    document.getElementById("g"+m.id)
      .setAttribute("transform", `translate(0,${-m.len1}) rotate(${m.sign * flex * 70})`);
  }
}

// ---- 表格
function buildRows(){
  const tb = document.getElementById("rows");
  tb.innerHTML = "";
  for (const m of MOTORS){
    const tr = document.createElement("tr");
    tr.innerHTML = `<th scope="row">${m.name}<div class="muted">${m.id}</div></th>
      <td id="v${m.id}">-</td>
      <td><input type="range" id="s${m.id}" min="0" max="${m.max}" step="1" value="0" aria-label="调节${m.name}角度（度）"></td>
      <td><div class="bar"><i id="c${m.id}" style="width:0%"></i></div><span class="muted" id="a${m.id}">-</span></td>`;
    tb.appendChild(tr);
  }
  for (const m of MOTORS){
    const s = document.getElementById("s"+m.id);
    s.addEventListener("change", () => pose({[m.id]: +s.value}));
  }
}
function render(){
  setCurl();
  for (const m of MOTORS){
    const st = state[m.id]; if (!st) continue;
    document.getElementById("v"+m.id).textContent = st.angle.toFixed(1) + "°";
    document.getElementById("a"+m.id).textContent = st.current.toFixed(2) + "A";
    document.getElementById("c"+m.id).style.width = Math.min(100, 100*st.current/st.current_limit) + "%";
    const s = document.getElementById("s"+m.id);
    if (document.activeElement !== s) s.value = Math.round(st.angle);
  }
}

// ---- 接口
function log(msg, cls){
  const box = document.getElementById("log");
  const line = document.createElement("div");
  line.innerHTML = cls ? `<${cls}>${msg}</${cls}>` : msg;
  box.prepend(line);
  while (box.children.length > 60) box.lastChild.remove();
}
async function post(path, body){
  const r = await fetch(path, {method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify(body||{})});
  const j = await r.json();
  cmds++; document.getElementById("cmds").textContent = cmds;
  if (j.ok === false || r.status >= 400){
    const msg = (j.issues && j.issues[0] && j.issues[0].message) || j.error || ("HTTP " + r.status);
    log(`<i>✗ ${path} ${msg}</i>`);
  } else {
    log(`<b>✓ ${path}</b> ${JSON.stringify(j).slice(0,120)}`);
  }
  if (j.reason) document.getElementById("reason").textContent = j.reason;
  return j;
}
async function pose(partial){
  return post("/pose", {motors: partial, reason:"webui"});
}
async function point(name){
  const r = await fetch("/points/"+encodeURIComponent(name));
  const j = await r.json();
  if (!j.ok) return log(`<i>✗ 没有点位 ${name}</i>`);
  const motors = {};
  for (const m of j.motors) motors[m.motorId] = {angle:m.angle, speed:m.speed, torque:m.torque};
  return post("/pose", {motors, reason:"point:"+name});
}
async function randomPose(){
  const motors = {};
  for (const m of MOTORS) motors[m.id] = {angle: Math.round(Math.random()*m.max*0.85), speed:60, torque:0.3};
  return post("/pose", {motors, reason:"random"});
}
async function track(name, dry){
  const j = await post("/track", {name, dry_run:!!dry});
  if (dry){
    const summary = document.getElementById("trackSummary");
    summary.hidden = false;
    summary.textContent = j.timeline ? `时间线：${j.timeline.length} 步，共 ${j.duration_ms} 毫秒` : `未能查看时间线：${j.error || "暂无数据"}`;
    if (j.timeline) log(summary.textContent);
  }
}
async function runAction(name){ return post("/action", {name}); }
async function loadActions(){
  try{
    const r = await fetch("/actions");
    const j = await r.json();
    if (!j.ok) return;
    const box = document.getElementById("actions");
    const playing = document.getElementById("playing");
    for (const a of j.actions){
      const b = document.createElement("button");
      b.textContent = a.label;
      b.title = a.poses.join(" → ");
      b.onclick = () => runAction(a.name);
      box.insertBefore(b, playing);
    }
    log(`已加载 ${j.actions.length} 组预设动作`);
  }catch(e){ log("<i>动作组加载失败</i>"); }
}
async function stop(){
  const status = document.getElementById("handStopStatus");
  status.textContent = "正在请求停止…";
  try {
    const j = await post("/stop", {});
    status.textContent = j.ok ? "已请求停止，停稳须核对反馈。再次操作前请恢复控制。" : "停止未获确认。";
  } catch (_) { status.textContent = "停止未获确认，请检查服务连接。"; }
}
async function resumeHand(){
  if (!confirm("恢复后，当前控制来源可再次发送手部动作。确认恢复？")) return;
  const status = document.getElementById("handStopStatus");
  try {
    const j = await post("/hand/resume", {});
    status.textContent = j.ok ? "已恢复手部控制。" : (j.error || "恢复未获确认。");
  } catch (_) { status.textContent = "恢复未获确认，请检查服务连接。"; }
}
async function aiSend(dry){
  const text = document.getElementById("aiText").value.trim();
  const box = document.getElementById("aiPlan");
  if (!text) return;
  box.textContent = "解析中…";
  const j = await post("/ai", {text, dry_run: !!dry});
  if (!j.ok && !j.plan){ box.innerHTML = `<i>${j.error || "失败"}</i>`; return; }
  const src = j.plan ? j.plan.source : "?";
  box.innerHTML = `<b style="color:var(--accent)">${src}</b> · ${j.explain || ""}` +
    (j.ok ? "" : ` <i>（${j.error || "未执行"}）</i>`);
}
async function recStart(){
  const j = await post("/record/start", {path:"demo/live-"+Date.now()+".jsonl", hz:20});
  document.getElementById("rec").textContent = j.ok ? "录制中" : "录制失败";
  document.getElementById("rec").style.color = j.ok ? "var(--ok)" : "var(--err)";
}
async function recStop(){
  const j = await post("/record/stop", {});
  document.getElementById("rec").textContent = "未录制";
  document.getElementById("rec").style.color = "";
  if (!j.ok) return;
  const s = j.stats, rows = Object.entries(s.motors).map(([id,m]) =>
    `<tr><td>${m.name}</td><td>${m.angle_min}°</td><td>${m.angle_max}°</td><td>${m.rom}°</td>
     <td>${m.speed_max}</td><td>${m.current_max}A</td><td>${(m.current_peak_ratio*100).toFixed(0)}%</td></tr>`).join("");
  document.getElementById("stats").innerHTML =
    `<div class="muted">${s.samples} 帧 / ${s.duration_s}s</div>
     <table><thead><tr><th>手指</th><th>最小</th><th>最大</th><th>行程</th><th>峰速</th><th>峰值电流</th><th>占用</th></tr></thead><tbody>${rows}</tbody></table>`;
}

// ---- 连接机械手：真的去开 CAN，看到心跳才算连上
let linked = false;
function setLink(j){
  const badge = document.getElementById("bus");
  const msg = document.getElementById("linkMsg");
  const btn = document.getElementById("btnLink");
  const ok = !!(j && j.ok && j.connected);
  linked = ok;
  const kind = (j && j.bus) || "?";
  badge.className = "badge " + (ok ? "ok" : "bad");
  const source = kind === "sim" ? "模拟手" : kind === "can" ? "实体灵巧手（CAN）" : kind;
  badge.textContent = (ok ? "已连接 · " : "未连接 · ") + source;
  const parts = [];
  if (j && j.detail) parts.push(j.detail);
  if (j && j.hand_id) parts.push("设备 ID 0x" + j.hand_id.toString(16).toUpperCase());
  if (j && j.bus === "can" && j.motors) parts.push("六指 " + j.motors + " 路有回传");
  const detail = parts.join(" · ") || (ok ? "已收到手部反馈。" : "如需使用实体灵巧手，请先连接。");
  if (msg.textContent !== detail) msg.textContent = detail;
  btn.textContent = ok && kind === "can" ? "重连实体灵巧手" : "连接实体灵巧手";
}
async function handStatus(){
  try{
    const r = await fetch("/hand/status");
    setLink(await r.json());
  }catch(e){
    const badge = document.getElementById("bus");
    badge.className = "badge bad"; badge.textContent = "服务断开";
  }
}
async function linkHand(){
  const btn = document.getElementById("btnLink");
  const msg = document.getElementById("linkMsg");
  btn.disabled = true; btn.textContent = "连接中…";
  if (msg) msg.textContent = "正在打开 CAN 适配器，等第一帧心跳（约 1 秒）…";
  try{
    const j = await post("/hand/attach", {bus:"can"});
    setLink(j);
    if (!j.ok && msg) msg.innerHTML = `<i>连不上：${j.error || "未知原因"}</i>` +
      (j.detail ? ` <span class="muted">${j.detail}</span>` : "");
  }catch(e){
    if (msg) msg.innerHTML = `<i>请求失败：${e.message}</i>`;
  }finally{
    btn.disabled = false;
    if (!linked) btn.textContent = "连接实体灵巧手";
  }
}

// ---- 轮询
async function poll(){
  try{
    const r = await fetch("/state");
    const j = await r.json();
    Object.assign(state, j.motors);
    render();
  }catch(e){
    const badge = document.getElementById("bus");
    badge.className = "badge bad"; badge.textContent = "服务断开";
  }
}
document.getElementById("btnLink").onclick = linkHand;
buildHand(); buildRows(); loadActions();
poll(); setInterval(poll, 120);
handStatus(); setInterval(handStatus, 1000);
log("页面已打开。请确认手部设备来源，再选择动作或调节手指。");
</script>
</body>
</html>
"""
