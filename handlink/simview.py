"""拟真环境入口页：http://127.0.0.1:8766/sim

常驻虚拟 Nova 5（armsim.VirtualDobot）的独立入口，2026-12-11 起按新规矩工作：

* **常驻**：服务一起来虚拟机就备好（懒启动），随时能进，不用 ``--sim-arm`` 重启；
* **单独入口**：拟真只从这页进出，不跟真机页混在一起；
* **先拟真后真机**：标定类流程先在这里自检跑绿，再上真机；
* **显示规则**：真机页没连上真机时不拿拟真冒充真机——拟真的东西只在这页和
  拟真调试页（``/sim/debug``）里。

页面上做的每一步都对应一个接口，脚本 / notebook 可以照抄：

    GET  /sim/state         常驻拟真的状态（端口 / 模式 / 关节 / 队列）
    POST /sim/enter         进入独立拟真实例，返回 api_base、epoch、attached
    POST /sim/exit          仅退出当前拟真实例
    POST /sim/selfcheck     竖直握笔标定全流程拟真自检（不写盘）
"""

from .webui import TASK_CSS, task_nav


HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>拟真练习 · 拟真环境 · handlink</title>
<style>
""" + TASK_CSS + r"""
  :root{--bg:#0b1020;--panel:#141c33;--line:#24304f;--txt:#e6ecff;--dim:#aebcda;
        --ok:#4ade80;--warn:#fbbf24;--err:#f87171;--accent:#60a5fa;--sim:#c4b5fd}
  .badge.on{color:var(--ok);border-color:#14532d;background:#052e16}
  .badge.sim{color:var(--sim);border-color:#4c1d95;background:#1e1140}
  .wrap{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);align-items:start}
  .full{grid-column:1/-1}
  .notice{padding:12px;border-inline-start:4px solid var(--warn);background:#222335}
  @media(max-width:840px){.wrap{grid-template-columns:minmax(0,1fr)}}
  table{width:100%;border-collapse:collapse;font-size:14px}
  th,td{text-align:left;padding:4px 4px;border-bottom:1px solid #1d2743}
  th{color:var(--dim);font-weight:500;width:42%}
  td{font-variant-numeric:tabular-nums}
  .ok{color:var(--ok)} .warn{color:var(--warn)} .err{color:var(--err)}
  ol li{margin:6px 0}
  code{overflow-wrap:anywhere;background:#0e1526;border:1px solid var(--line);border-radius:6px;padding:1px 6px;font-size:12px}
  #report{max-height:340px;overflow:auto}
  .step-ok::before{content:"✓ ";color:var(--ok)}
  .step-bad::before{content:"✗ ";color:var(--err)}
</style>
</head>
<body>
""" + task_nav("/sim") + r"""
<header>
  <h1>拟真练习</h1>
  <p class="muted">用虚拟 Nova 5 练习机械臂操作，或自检握笔与纸面标定流程。</p>
</header>
<main class="wrap" id="main" tabindex="-1">
  <section class="card full" aria-labelledby="sim-route">
    <h2 id="sim-route">进入或退出拟真</h2>
    <p class="notice">拟真工作台只使用独立的虚拟机械臂、模拟手和拟真场景；在这里进入或退出，不切换真机工作台。</p>
    <div class="row">
      <button class="primary" id="btnEnter">进入拟真练习</button>
      <button id="btnExit" disabled>退出拟真</button>
      <span class="badge sim" id="bSim">虚拟 Nova 5</span>
      <span class="badge off" id="bRun">正在检查运行状态…</span>
      <span class="badge off" id="bAttach">正在检查拟真实例…</span>
    </div>
    <p class="muted">进入只初始化拟真，不自动开始运动或采集；自检和执行需要手动触发。</p>
    <p class="muted" id="enterMsg" role="status"></p>
  </section>
  <section class="card" aria-labelledby="sim-check">
    <h2 id="sim-check">运行标定自检</h2>
    <p class="muted">自检使用临时虚拟臂走两个纸角，检查竖直握笔、纸面范围和中心点；不改变当前练习实例，不写入标定配置，也不替代真机标定。</p>
    <div class="row">
      <button class="primary" id="btnCheck" disabled>自检竖直握笔标定</button>
      <span class="muted" id="checkStat" role="status"></span>
    </div>
    <div id="report" tabindex="0" role="region" aria-label="自检明细"></div>
    <div class="row">
      <a class="button-link" href="/sim/debug?panel=trace">打开拟真调试工作台</a>
      <a class="button-link" href="/arm3d">返回机械臂工作台</a>
    </div>
    <p class="muted">打开工作台时会尝试进入拟真；无法进入时会显示失败原因。</p>
  </section>
  <section class="card" aria-labelledby="sim-state">
    <h2 id="sim-state">查看实际状态</h2>
      <table>
        <tr><th scope="row">虚拟机</th><td id="tRun">—</td></tr>
        <tr><th scope="row">拟真实例</th><td id="tAttach">—</td></tr>
        <tr><th scope="row">控制端口 / 反馈端口</th><td id="tPorts">—</td></tr>
        <tr><th scope="row">模式 / 使能</th><td id="tMode">—</td></tr>
        <tr><th scope="row">关节角</th><td id="tJoints">—</td></tr>
        <tr><th scope="row">法兰位姿</th><td id="tPose">—</td></tr>
        <tr><th scope="row">指令队列 / 速度因子</th><td id="tQueue">—</td></tr>
        <tr><th scope="row">运行时长</th><td id="tUp">—</td></tr>
      </table>
      <p class="muted" id="hint">—</p>
  </section>
  <details class="card full">
    <summary>技术规约与模型边界</summary>
      <ol>
        <li><b>先拟真后真机</b>：毛笔字相关功能，尤其是标定类流程，先在拟真里
          整条链路跑通（用上面的自检），再上真机。拟真是开发流程里的一道闸门，
          不是摆设——「标定位置时角度不能歪」那次就是拟真被跳过的反例。</li>
        <li><b>拟真常驻、单独入口</b>：虚拟机随服务常驻（懒启动，不用
          <code>--sim-arm</code> 重启），入口就是本页 <code>/sim</code>。
          老的 <code>python -m handlink serve --sim-arm</code> 仍然可用，
          效果 = 启动即进入拟真模式。</li>
        <li><b>不冒充真机</b>：真机页（<code>/arm3d</code>）没连上真机时，
          模型只是界面状态，明确标「真机未连接」并半透明显示；拟真的模型只出现在
          拟真页和拟真调试页里。拟真调试的机械臂来源可看
           <code>/sim/api/arm/state</code> 的 <code>sim</code> 字段和反馈。</li>
        <li><b>协议拟真的能力边界</b>（见 <code>docs/拟真环境.md</code> 第 7 节）：
          力学、视觉/标定误差、多机协同时序、温度漂移都不建模——这几样必须
          真机实测。自检跑绿 ≠ 真机标定不用做。</li>
      </ol>
  </details>
  <details class="card full" id="diagnostics">
    <summary>接口说明 · 供脚本调用</summary>
      <table>
        <tr><th scope="row">GET /sim/state</th><td>状态包含 <code>api_base</code>、<code>epoch</code>、<code>attached</code>（本页轮询）</td></tr>
        <tr><th scope="row">POST /sim/enter</th><td>进入拟真实例，响应包含 <code>api_base</code>、<code>epoch</code>、<code>attached</code></td></tr>
        <tr><th scope="row">POST /sim/exit</th><td>仅退出拟真实例</td></tr>
        <tr><th scope="row">POST /sim/selfcheck</th><td>竖直握笔标定全流程自检（内存，不写盘）</td></tr>
        <tr><th scope="row">GET /sim/debug</th><td>拟真调试页（arm3d 的拟真模式）</td></tr>
      </table>
      <p class="muted">向 <code>/sim/api/…</code> 提交 POST 时须发送 <code>X-Handlink-Sim-Epoch</code>。
        退出、自检也发送当前实例的 epoch；过期返回 409，不应自动重试动作。</p>
      <p class="muted">不动网页也能跑：
        <code>python -m handlink serve</code> 之后
        <code>curl -X POST http://127.0.0.1:8766/sim/enter</code>。</p>
  </details>
</main>

<script>
const $ = id => document.getElementById(id);
const SIM_EPOCH_HEADER = "X-Handlink-Sim-Epoch";
let currentSession = null;
let operation = "";
let stateVersion = 0;
let pollBusy = false;

function sessionOf(s) {
  if (s.attached !== true || s.api_base !== "/sim/api" || typeof s.epoch !== "string" || !s.epoch.trim()) return null;
  return Object.freeze({ epoch: s.epoch });
}

function syncButtons() {
  $("btnEnter").disabled = !!operation;
  $("btnExit").disabled = !!operation || !currentSession;
  $("btnCheck").disabled = !!operation || !currentSession;
}

async function post(url, session, { acceptReport = false } = {}) {
  const headers = { "Content-Type": "application/json" };
  if (session) headers[SIM_EPOCH_HEADER] = session.epoch;
  const r = await fetch(url, { method: "POST", headers, body: "{}", redirect: "error" });
  const j = await r.json().catch(() => null);
  if (acceptReport && r.status === 422 && j?.ok === false) return j;
  if (!r.ok || j?.ok !== true) {
    throw new Error(j?.code === "sim_epoch_mismatch"
      ? "拟真实例已变更，未自动重试此操作。" : j?.error || j?.reason || ("HTTP " + r.status));
  }
  return j;
}

function begin(action) {
  if (operation) return false;
  operation = action;
  stateVersion++;
  syncButtons();
  return true;
}

function end() {
  operation = "";
  syncButtons();
  pollState();
}

function fmtJoints(a) {
  return (a || []).map(v => Number(v).toFixed(1)).join(" / ");
}

async function pollState() {
  if (pollBusy || operation) return;
  pollBusy = true;
  const version = stateVersion;
  try {
    const r = await fetch("/sim/state", { cache: "no-store", redirect: "error", signal: AbortSignal.timeout(2000) });
    if (!r.ok) throw new Error("HTTP " + r.status);
    const s = await r.json();
    if (operation || version !== stateVersion) return;
    currentSession = sessionOf(s);
    const attached = !!currentSession;
    $("bRun").className = "badge " + (s.resident ? "on" : "off");
    $("bRun").textContent = s.resident ? "运行中" : "未启动";
    $("bAttach").className = "badge " + (attached ? "sim" : "off");
    $("bAttach").textContent = attached ? "拟真已进入" : "未进入";
    $("tRun").textContent = s.resident ? "常驻运行" : "还没启动（点「进入拟真练习」可启动）";
    $("btnEnter").textContent = attached && s.feedback_fresh !== true
      ? "恢复拟真反馈" : "进入拟真练习";
    $("tAttach").textContent = !attached ? "未进入拟真实例"
      : s.feedback_fresh === true ? "拟真实例已进入 · 反馈新鲜"
      : "拟真实例已进入 · 反馈过期或未知，不能执行";
    $("tPorts").textContent = s.resident
      && s.ports ? (s.ports.control + " / " + s.ports.feedback) : "—";
    $("tMode").textContent = s.resident
      ? ("模式 " + s.mode + " · " + (s.enabled ? "已使能" : "未使能")) : "—";
    $("tJoints").textContent = s.resident ? fmtJoints(s.joints) : "—";
    $("tPose").textContent = s.resident && s.pose
      ? s.pose.map(v => Number(v).toFixed(0)).join(", ") : "—";
    $("tQueue").textContent = s.resident
      ? (s.queue_len + " / " + s.queue_capacity + " · " + Number(s.speed_factor).toFixed(0) + " %") : "—";
    $("tUp").textContent = s.resident ? Number(s.uptime_s).toFixed(0) + " s" : "—";
    $("hint").textContent = s.hint || "";
  } catch (e) {
    if (operation || version !== stateVersion) return;
    currentSession = null;
    for (const id of ["bRun", "bAttach"]) $(id).className = "badge off";
    $("bRun").textContent = "虚拟机状态未知";
    $("bAttach").textContent = "拟真实例状态未知";
    $("hint").textContent = "无法更新状态；表格仍显示上次读数。";
  } finally {
    pollBusy = false;
    syncButtons();
    if (!operation && version !== stateVersion) pollState();
  }
}

$("btnEnter").onclick = async () => {
  if (!begin("enter")) return;
  const msg = $("enterMsg");
  msg.textContent = "正在进入拟真…"; msg.className = "muted";
  try {
    currentSession = sessionOf(await post("/sim/enter"));
    if (!currentSession) throw new Error("服务未确认有效的拟真实例");
    msg.textContent = "已进入拟真，可打开拟真调试工作台。";
    msg.className = "muted ok";
  } catch (e) {
    currentSession = null;
    msg.textContent = "进入拟真失败：" + e.message; msg.className = "muted err";
  } finally { end(); }
};

$("btnExit").onclick = async () => {
  const session = currentSession;
  if (!session || !begin("exit")) return;
  const msg = $("enterMsg");
  msg.textContent = "正在退出拟真…"; msg.className = "muted";
  try {
    await post("/sim/exit", session);
    msg.textContent = "已退出拟真实例。"; msg.className = "muted ok";
  } catch (e) {
    msg.textContent = "退出未获确认：" + e.message; msg.className = "muted err";
  } finally { currentSession = null; end(); }
};

$("btnCheck").onclick = async () => {
  const session = currentSession;
  if (!session || !begin("selfcheck")) return;
  $("checkStat").textContent = "正在自检…（约需数秒）";
  $("report").innerHTML = "";
  try {
    const j = await post("/sim/selfcheck", session, { acceptReport: true });
    const st = $("checkStat");
    st.textContent = j.ok ? ("标定链路通过 · " + j.seconds + " 秒") : "标定链路未通过" + (j.seconds == null ? "" : " · " + j.seconds + " 秒");
    st.className = j.ok ? "muted ok" : "muted err";
    let html = "";
    if (j.error) html += "<p class='err'>" + j.error + "</p>";
    for (const s of (j.steps || [])) {
      html += "<p class='" + (s.ok ? "step-ok ok" : "step-bad err") + "'>" + s.step +
        (s.detail ? " — <span class='muted'>" + s.detail + "</span>" : "") + "</p>";
    }
    if (j.solve && j.solve.ok) {
      html += "<table>" +
        "<tr><th>工作区</th><td>" + Number(j.solve.width_mm).toFixed(0) + " × " +
        Number(j.solve.height_mm).toFixed(0) + " mm · 转 " +
        Number(j.solve.rot_deg).toFixed(1) + "°</td></tr>" +
        "<tr><th>法兰 z（纸面）</th><td>" + Number(j.solve.flange_z).toFixed(1) + " mm</td></tr>" +
        "<tr><th>反解种子</th><td>" + fmtJoints(j.solve.seed_joints) + "</td></tr></table>";
    }
    for (const w of (j.solve && j.solve.warnings) || []) html += "<p class='warn'>" + w + "</p>";
    if (j.ok) html += "<p class='muted'>" + (j.note || "") +
      "。仅表示拟真标定链路通过，不代表真机已校准或已写字。</p>";
    $("report").innerHTML = html;
  } catch (e) {
    currentSession = null;
    $("checkStat").textContent = "请求失败：" + e.message;
    $("checkStat").className = "muted err";
  } finally {
    end();
  }
};

pollState();
setInterval(pollState, 1200);
</script>
</body>
</html>
"""
