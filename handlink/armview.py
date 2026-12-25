"""三维机械臂视图：http://127.0.0.1:8766/arm3d

模型不是拼出来的胶囊了：``handlink/static/nova/`` 下是越疆 Nova 5 的**原厂 STL**
（base_link + Link1~Link6，来自 nova5_2f85_description，和 ``kin.py`` 的关节原点同源），
每段连杆按 URDF 坐标系直接挂到正解出来的位姿上，螺钉、线槽、关节罩都在。

场景是**安全环境**，不是展示台：

* 工位：桌面、料盒、相机立柱、防护栏、站在桌前的操作员、禁入柱（``handlink/cell.py``）；
* 机械臂的碰撞代理：从 STL 生成的胶囊链（``static/nova/proxies.json``），
  实时算到工位每样东西的最小间距，最近的一对用红点标出来；
* SSM：按 ISO/TS 15066 的简化式算"当前速度需要多大间距"，和实测间距并排显示；
* 下发闸门：``POST /arm/check`` 先把 MovJ 的整条关节插值路径扫一遍，
  服务端的 ``arm_move`` 也会再拦一次——不是只做个动画。

数据源和以前一样：在线就每 100 ms 拉 30004 的关节角，不在线就拖滑块。
"""
from __future__ import annotations

HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>handlink · 三维机械臂</title>
<style>
  :root{--bg:#0a0f1c;--panel:#121a2d;--card:#0f1728;--line:#233150;--line2:#1b2540;
        --txt:#e8eeff;--dim:#8fa0c4;--dim2:#64748b;
        --ok:#4ade80;--warn:#fbbf24;--err:#f87171;--accent:#5b9bff;--blue:#3d72c4}
  *{box-sizing:border-box}
  html,body{height:100%;margin:0}
  body{background:var(--bg);color:var(--txt);
       font:13px/1.5 "Segoe UI","Microsoft YaHei",sans-serif;overflow:hidden;
       display:grid;grid-template-rows:52px 1fr 118px}

  /* ── 顶栏：只有状态与全局开关 ── */
  header{display:flex;align-items:center;gap:10px;padding:0 16px;background:#0c1322;
         border-bottom:1px solid var(--line)}
  header h1{font-size:14.5px;margin:0 6px 0 0;font-weight:600}
  .badge{font-size:12px;padding:3px 10px;border-radius:99px;border:1px solid var(--line);
         color:var(--dim);white-space:nowrap;display:inline-flex;align-items:center;gap:6px}
  .badge.sim{border-color:#7c5cff55;background:#7c5cff1a;color:#c4b5fd}
  .badge.live{border-color:#4ade8055;background:#4ade801a;color:#86efac}
  .badge.ok{border-color:#4ade8055;background:#4ade801a;color:#86efac}
  .badge.warn{border-color:#fbbf2455;background:#fbbf241a;color:#fde68a}
  a.badge{text-decoration:none}
  a.badge:hover{border-color:var(--accent);color:#fff}
  .sp{flex:1}
  .enbox{display:flex;align-items:center;gap:6px;padding:3px 4px 3px 11px;border-radius:99px;
         border:1px solid var(--line);background:#141d31}
  .enbox span{font-size:12px;color:var(--dim)}
  .enbox input{width:46px;background:#0e1526;border:1px solid var(--line);color:var(--txt);
               border-radius:6px;padding:2px 5px;text-align:right;
               font:12px ui-monospace,Consolas,monospace}

  /* ── 主体三栏 ── */
  main{display:grid;grid-template-columns:66px 1fr 420px;min-height:0}

  /* 左图标栏：工作域选择器，一次只展开一个 */
  .rail{background:#0c1322;border-right:1px solid var(--line);display:flex;
        flex-direction:column;align-items:center;padding:8px 0;gap:2px;overflow:auto}
  .ritem{width:58px;padding:7px 0 6px;border:0;background:transparent;color:var(--dim2);
         cursor:pointer;border-radius:10px;display:flex;flex-direction:column;align-items:center;
         gap:3px;font:10.5px/1.2 inherit;position:relative}
  .ritem:hover{background:#151f36;color:#cbd6f0}
  .ritem.on{background:#17233d;color:#fff}
  .ritem.on:before{content:"";position:absolute;left:-8px;top:9px;bottom:9px;width:2.5px;
                   border-radius:9px;background:var(--accent)}
  .ritem .n{position:absolute;top:2px;right:3px;font-size:9px;min-width:14px;padding:0 3px;
            border-radius:9px;background:#1d4ed8;color:#fff;line-height:14px;
            font-family:ui-monospace,Consolas,monospace}
  .ritem .n.w{background:#a16207}.ritem .n.g{background:#15803d}
  .rail .sep{width:32px;height:1px;background:var(--line);margin:5px 0;flex:none}

  /* 三维舞台 */
  #stage{position:relative;min-width:0;overflow:hidden;background:#080d18}
  canvas{display:block}
  #readout{position:absolute;left:14px;top:12px;font:12px/1.7 ui-monospace,Consolas,monospace;
           color:#9fb0d0;white-space:pre;pointer-events:none;text-shadow:0 1px 2px #000}
  #hint{position:absolute;left:14px;bottom:12px;color:#3f4d6b;font-size:11px;pointer-events:none}
  #hud{position:absolute;right:16px;top:14px;min-width:200px;padding:11px 13px;border-radius:12px;
       background:#0b1220dd;border:1px solid var(--line);backdrop-filter:blur(6px);
       pointer-events:none}
  #hud .state{font-size:11px;letter-spacing:.14em;color:var(--dim)}
  #hud .num{font:600 32px/1.1 ui-monospace,Consolas,monospace;margin:1px 0}
  #hud .pair{font-size:11.5px;color:var(--dim)}
  #hud .bar{height:5px;border-radius:99px;background:#1b2438;margin-top:8px;overflow:hidden}
  #hud .bar i{display:block;height:100%;width:0;background:var(--ok);transition:width .18s}
  #viewbar{position:absolute;left:50%;transform:translateX(-50%);bottom:12px;display:flex;gap:4px;
           background:#0b1220dd;border:1px solid var(--line);border-radius:99px;padding:4px;
           backdrop-filter:blur(6px)}

  /* 右侧上下文面板 */
  .panel{background:var(--panel);border-left:1px solid var(--line);display:flex;
         flex-direction:column;min-height:0}
  .phead{display:flex;align-items:center;gap:8px;padding:11px 14px;border-bottom:1px solid var(--line)}
  .phead h2{margin:0;font-size:13px;font-weight:600;letter-spacing:.03em}
  .phead .sub{font-size:11.5px;color:var(--dim2)}
  .pbody{overflow:auto;padding:10px 14px 16px;flex:1}

  /* 卡片（可折叠） */
  .card{border:1px solid var(--line);border-radius:10px;margin-bottom:9px;background:var(--card);
        overflow:hidden}
  .card>h2{font-size:12.5px;margin:0;padding:9px 11px;color:var(--dim);font-weight:600;
           cursor:pointer;display:flex;align-items:center;gap:8px;user-select:none}
  .card>h2:hover{background:#131d33;color:#fff}
  .card>h2:before{content:"";width:0;height:0;border-left:4.5px solid currentColor;
                  border-top:3.5px solid transparent;border-bottom:3.5px solid transparent;
                  transition:transform .15s;flex:none}
  .card.open>h2:before{transform:rotate(90deg)}
  .card>h2 .sp{flex:1}
  .card>h2 .tag{font-size:11px;color:var(--dim2);font-family:ui-monospace,Consolas,monospace;
                font-weight:400}
  .card .sec{display:none;padding:2px 11px 11px;border-top:1px solid var(--line2)}
  .card.open .sec{display:block}

  .row{display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin:7px 0}
  .row:first-child{margin-top:9px}
  .muted{color:var(--dim2);font-size:11.5px}
/* 折叠区：专业参数默认收起来，界面只留核心动作。点摘要才展开。 */
details.adv{margin-top:8px;border-top:1px dashed var(--line2);padding-top:7px}
details.adv>summary{cursor:pointer;font-size:11.5px;color:var(--dim2);list-style:none;
  padding:2px 0;user-select:none}
details.adv>summary::-webkit-details-marker{display:none}
details.adv>summary:before{content:"▸ ";color:var(--dim2)}
details.adv[open]>summary:before{content:"▾ "}
details.adv>summary:hover{color:#fff}

  /* 控件 */
  button{cursor:pointer;border:1px solid var(--line);background:#1a2540;color:var(--txt);
         padding:5px 10px;border-radius:8px;font:12.5px inherit;white-space:nowrap}
  button:hover{border-color:var(--accent);color:#fff}
  button.on{background:#1d4ed8;border-color:#2563eb;color:#fff}
  button:disabled{opacity:.38;cursor:not-allowed}
  button.danger{background:#3a1620;border-color:#7f1d1d;color:#fecaca}
  button.sm{padding:3px 8px;font-size:12px}
  button.ghost{background:transparent}
  #viewbar button{border:0;background:transparent;border-radius:99px;padding:4px 11px;color:var(--dim)}
  #viewbar button.on{background:#1d4ed8;color:#fff}
  input.txt,select.txt{background:#0e1526;border:1px solid var(--line);color:var(--txt);
                       border-radius:7px;padding:5px 8px;font:12px inherit;min-width:0}
  input.txt:focus,select.txt:focus{outline:none;border-color:var(--accent)}
  input[type=range]{width:100%;accent-color:#5b9bff}
  input[type=checkbox]{accent-color:#5b9bff}

  /* 键值 */
  .kv{display:flex;justify-content:space-between;gap:8px;font-size:12px;padding:2.5px 0}
  .kv>span:first-child{color:var(--dim)}
  .kv>b{font-weight:600;font-family:ui-monospace,Consolas,monospace}
  .pill{display:inline-flex;align-items:center;gap:6px;font-size:12px}
  .dot{width:7px;height:7px;border-radius:50%;background:var(--dim2);
       box-shadow:0 0 8px currentColor}
  .dot.ok{background:var(--ok);color:var(--ok)}
  .dot.warn{background:var(--warn);color:var(--warn)}
  .dot.err{background:var(--err);color:var(--err)}
  .check{display:flex;align-items:center;gap:7px;font-size:12.5px;color:#cbd6f0;margin:5px 0}

  /* 参数表 */
  table.pt{width:100%;border-collapse:collapse;font-size:12px;margin-top:2px}
  table.pt th{text-align:left;color:var(--dim2);font-weight:500;font-size:10.5px;
              letter-spacing:.07em;padding:4px 0 5px;border-bottom:1px solid var(--line2)}
  table.pt td{padding:3px 0;border-bottom:1px solid #151f31;vertical-align:middle}
  table.pt tr:last-child td{border-bottom:0}
  table.pt td.k{color:var(--dim);width:41%}
  table.pt td.k em{font-style:normal;color:var(--dim2);font-size:10.5px;
                   font-family:ui-monospace,Consolas,monospace;display:block}
  table.pt td.v{width:36%}
  table.pt td.a{width:23%;text-align:right}
  table.pt input.pv{width:100%;background:#0e1526;border:1px solid var(--line);color:var(--txt);
                    border-radius:6px;padding:3px 6px;font:12px ui-monospace,Consolas,monospace;
                    text-align:right}
  table.pt input.pv:focus{outline:none;border-color:var(--accent)}
  table.pt input.pv.pair{width:46%}
  table.pt .val{font-family:ui-monospace,Consolas,monospace;color:#cbd6f0;text-align:right;
                display:block}
  table.pt tr.grp td{padding:9px 0 3px;border:0;color:var(--dim2);font-size:10.5px;
                     letter-spacing:.08em}
  table.pt .ro{color:var(--dim2);font-size:10px;border:1px solid #334155;border-radius:4px;
               padding:0 4px}

  /* 关节滑块 */
  .joint{display:grid;grid-template-columns:26px 1fr 56px;gap:8px;align-items:center;margin:5px 0;
         font-size:12.5px}
  .joint b{color:var(--dim);font-weight:600}
  .joint output{text-align:right;font:12px ui-monospace,Consolas,monospace;color:#cbd6f0}

  /* 姿态 chip */
  .saved{display:flex;flex-wrap:wrap;gap:6px;margin-top:8px}
  .saved .empty{font-size:12px;color:var(--dim2)}
  .chip{display:inline-flex;border:1px solid var(--line);border-radius:8px;overflow:hidden}
  .chip button{border:0;border-radius:0;padding:4px 9px;font-size:12px}
  .chip button.del{padding:4px 7px;color:#fca5a5;background:#2a1522}
  .chip button.del:hover{background:#3a1620;color:#fff}

  /* 画板 */
  #pad{width:100%;height:150px;display:block;border-radius:10px;background:#0b1220;
       border:1px solid #2a3a5c;cursor:crosshair;touch-action:none;margin-top:9px}

  /* 录制步骤表 */
  table.st{width:100%;border-collapse:collapse;font:12px ui-monospace,Consolas,monospace}
  table.st th{text-align:left;color:var(--dim2);font-weight:500;font-size:10.5px;
              padding:3px 0;border-bottom:1px solid var(--line2)}
  table.st td{padding:3px 0;border-bottom:1px solid #151f31;color:#cbd6f0}
  table.st td.i{color:var(--dim2);width:24px}
  table.st td.h{text-align:right;color:var(--dim2);width:52px}
  table.st .x{border:0;background:transparent;color:#fca5a5;padding:0 3px;font-size:13px}

  /* ── 底部动作台 ── */
  footer{background:#0c1322;border-top:1px solid var(--line);display:grid;
         grid-template-columns:300px 1fr 340px;align-items:center;gap:16px;padding:0 16px}
  .target{display:flex;flex-direction:column;gap:3px}
  .target .lab{font-size:10.5px;letter-spacing:.12em;color:#5f6d8f}
  .target select{background:#0e1526;border:1px solid var(--line);color:var(--txt);
                 border-radius:7px;padding:4px 8px;font:12.5px inherit;max-width:290px}
  .target .meta{font-size:11.5px;color:var(--dim2);font-family:ui-monospace,Consolas,monospace}
  .steps{display:flex;align-items:center}
  .step{display:flex;align-items:center;gap:7px;padding:0 3px}
  .step .n{width:20px;height:20px;border-radius:50%;display:grid;place-items:center;font-size:11px;
           border:1px solid var(--line);color:var(--dim2);background:#111a2c;
           font-family:ui-monospace,Consolas,monospace}
  .step.done .n{background:#15803d;border-color:#22c55e;color:#fff}
  .step.now .n{background:#1d4ed8;border-color:#3b82f6;color:#fff;
               box-shadow:0 0 0 3px #1d4ed833}
  .step .lbl{font-size:12px;color:var(--dim2)}
  .step.now .lbl{color:#fff;font-weight:600}
  .link{width:22px;height:1px;background:var(--line);margin:0 2px}
  /* ── 写字流程 4 步向导：界面上唯一的主线 ── */
  .wiz{border:1px solid var(--line);border-radius:10px;margin-bottom:8px;background:var(--card);
       overflow:hidden}
  .wiz .wh{display:flex;align-items:center;gap:8px;padding:8px 10px;cursor:pointer;user-select:none}
  .wiz .wh .n{width:20px;height:20px;border-radius:50%;display:grid;place-items:center;font-size:11px;
              border:1px solid var(--line);color:var(--dim2);background:#111a2c;flex:none;
              font-family:ui-monospace,Consolas,monospace}
  .wiz .wh .t{font-size:12.5px;font-weight:600;color:var(--dim)}
  .wiz .wh .s{margin-left:auto;font-size:11px;color:var(--dim2);text-align:right;
              font-family:ui-monospace,Consolas,monospace;max-width:55%;overflow:hidden;
              text-overflow:ellipsis;white-space:nowrap}
  .wiz .wb{display:none;padding:0 10px 10px;border-top:1px solid var(--line2)}
  .wiz.open .wb{display:block}
  .wiz.open .wh .n{background:#1d4ed8;border-color:#3b82f6;color:#fff}
  .wiz.open .wh .t{color:#fff}
  .wiz.done .wh .n{background:#15803d;border-color:#22c55e;color:#fff}
  .wiz.done .wh .s{color:#4ade80}
  .wiz.warn .wh .n{background:#92400e;border-color:#f59e0b;color:#fff}
  .wiz.warn .wh .s{color:#fbbf24}
  .wiz.skip .wh .n{background:#1b2438;color:var(--dim2)}
  .wiz.skip .wh .t{color:var(--dim2);font-weight:500}
  .wiz.now .wh .n{background:#1d4ed8;border-color:#3b82f6;color:#fff;
                  box-shadow:0 0 0 3px #1d4ed833}
  .acts{display:flex;flex-direction:column;gap:6px}
  .acts .btns{display:flex;gap:6px;justify-content:flex-end}
  .acts .btns button{min-width:88px}
  .res{font-size:11.5px;color:var(--dim2);text-align:right;
       font-family:ui-monospace,Consolas,monospace}
  .res b{color:var(--ok)}
  .prog{height:3px;border-radius:99px;background:#1b2438;overflow:hidden}
  .prog i{display:block;height:100%;width:0;background:linear-gradient(90deg,#15803d,#4ade80);
          transition:width .2s}
  .flash{animation:fl 1.6s ease-out}
  @keyframes fl{0%{box-shadow:0 0 0 0 #7c5cffaa}70%{box-shadow:0 0 0 6px #7c5cff00}
                100%{box-shadow:0 0 0 0 #7c5cff00}}
  :root{--dim2:#a0adca;--line:#344669}
  html,body{min-height:100%;height:auto}
  body{display:block;overflow:auto;font-size:14px}
  header{display:block;padding:14px clamp(12px,2.5vw,32px)}
  .global-nav,.source-row{display:flex;flex-wrap:wrap;align-items:center;gap:8px}
  .global-nav{margin-bottom:12px}
  .global-nav a,.skip{color:#c1d9ff;padding:7px 9px;border-radius:5px}
  .global-nav a[aria-current=page]{background:#263d65;color:#fff}
  .skip:not(:focus){position:absolute;top:-100px}
  header h1{font-size:clamp(20px,3vw,30px);margin-bottom:4px}
  header p{margin:4px 0 11px;color:var(--dim2)}
  button,input,select,summary{font-family:inherit}
  :is(button,input,select,summary,a,[tabindex]):focus-visible{outline:3px solid #fbd477;outline-offset:2px}
  .badge{white-space:normal}
  .enbox{max-width:100%;flex-wrap:wrap}
  main{grid-template-columns:118px minmax(0,1fr) minmax(320px,415px);min-height:550px}
  .rail{align-items:stretch;overflow:visible;padding:8px}
  .ritem{width:100%;min-height:44px;align-items:flex-start;text-align:left;padding:7px 24px 7px 8px}
  #stage{min-height:380px}
  #hud{min-width:0;max-width:46%;right:8px;padding:7px}
  #hud .num{font-size:clamp(16px,2.3vw,28px)}
  #hud .pair{overflow-wrap:anywhere}
  #hint{bottom:76px;color:#a4b6d5;left:8px}
  #readout{left:8px;max-width:49%;white-space:pre-wrap;font-size:10.5px}
  #viewbar{border-radius:12px;max-width:calc(100% - 12px);width:max-content;flex-wrap:wrap;justify-content:center}
  #viewbar button{min-height:40px;padding:4px 8px}
  .panel{min-width:0;max-height:640px}
  .pbody{overflow-wrap:anywhere;min-width:0}
  .phead{align-items:flex-start;flex-wrap:wrap}
  .card h2:focus-visible,.wiz .wh:focus-visible{outline-offset:-3px}
  .primary{background:#214ea0;border-color:#719aff;color:white;min-height:44px}
  #btnHanziPlan,#btnPadPreview,#btnArmStop{min-height:44px}
  footer{padding:12px clamp(12px,2vw,24px);grid-template-columns:minmax(150px,.6fr) minmax(185px,.7fr) minmax(310px,1.4fr);gap:8px 16px}
  .acts .btns,.steps{flex-wrap:wrap;justify-content:flex-start}
  .target select{max-width:100%;width:100%}
  .res{text-align:left;overflow-wrap:anywhere}
  .stop-strip{position:sticky;bottom:0;z-index:4;display:flex;align-items:center;gap:8px 12px;flex-wrap:wrap;
    padding:6px clamp(12px,2vw,24px);background:#171523;border-top:1px solid #a35563}
  .stop-strip p{flex:1 1 180px;margin:0;line-height:1.3;font-size:12px;overflow-wrap:anywhere}
  #tblAll,#tblTrace{table-layout:fixed}
  #tblAll input,#tblTrace input{min-width:0}
  #recSteps{overflow:auto}
  @media(max-width:900px){main{grid-template-columns:minmax(0,1fr) minmax(300px, .9fr);min-height:0}
    .rail{grid-column:1/-1;flex-direction:row;flex-wrap:wrap;border-bottom:1px solid var(--line)}
    .ritem{width:auto;min-width:68px}.rail .sep{display:none}}
  @media(max-width:650px){main{display:block}.panel{max-height:none}.pbody{overflow:visible;padding-inline:9px}
    #stage{height:clamp(300px,64vw,395px);min-height:0}.rail{gap:4px}.ritem{min-width:0}
    footer{display:flex;flex-direction:column;align-items:stretch}.acts .btns button{min-width:0}.stop-strip{padding:5px 8px}
    html{scroll-padding-bottom:120px}}
  @media(prefers-reduced-motion:reduce){*,*::before,*::after{animation:none!important;transition:none!important}}
</style>
<script type="importmap">
{ "imports": { "three": "/static/three.module.js" } }
</script>
</head>
<body>
<script>
// 全局 JS 报错横幅：以前页面脚本一崩，按钮全没反应、屏幕上却什么提示都没有。
// 任何未捕获错误都在页面顶端红条里显示，同时打 console，方便远程排查。
(function () {
  function show(msg) {
    var el = document.getElementById("jserr");
    if (!el) {
      el = document.createElement("div");
      el.id = "jserr";
      el.style.cssText = "position:fixed;top:0;left:0;right:0;z-index:9999;background:#7f1d1d;"
        + "color:#fecaca;font:12.5px/1.5 Consolas,monospace;padding:4px 12px;white-space:pre-wrap;"
        + "max-height:38vh;overflow:auto;display:none";
      (document.body || document.documentElement).appendChild(el);
    }
    el.style.display = "block";
    el.textContent += (el.textContent ? "\n" : "") + msg;
  }
  window.addEventListener("error", function (ev) {
    // 浏览器把 ResizeObserver 同步回调里发生的尺寸抖动作为良性事件上报，
    // 不是页面故障；真正的渲染异常由各页面自己的 try/catch 呈现。
    if (/ResizeObserver loop/.test(ev.message || "")) return;
    show("JS 错误: " + (ev.message || "?") + " @ "
      + (ev.filename || "?").split("/").pop() + ":" + (ev.lineno || "?"));
  });
  window.addEventListener("unhandledrejection", function (ev) {
    var r = ev.reason;
    show("异步错误: " + ((r && (r.stack || r.message)) || String(r)));
  });
})();
</script>
<a class="skip" href="#workArea">跳到当前任务</a>
<header>
  <nav class="global-nav" aria-label="各工作台">
    <a href="/sim">开始练习</a><a href="/demo">灵巧手</a><a href="/arm3d" aria-current="page">机械臂</a>
    <a href="/camera">摄像头</a><a href="/vision">视觉标定</a><a href="/plan">上手指南</a>
  </nav>
  <h1 id="workspaceTitle">三维机械臂工作台</h1>
  <p id="sourceNotice" role="status">正在查询设备来源；此时只能查看模型。</p>
  <div class="source-row">
  <button type="button" class="badge warn" id="src" aria-pressed="true">机械臂：正在检查</button>
  <span class="badge" id="followLabel">画面：本地模型</span>
  <button id="btnReconnect" class="sm" title="重新连接真机（192.168.5.1）">重新连接</button>
  <span class="badge" id="mode">—</span>
  <span class="enbox">
    <span>速度</span>
    <input id="enSpeed" aria-label="执行速度百分比" type="number" min="1" max="100" step="1" value="20">
    <span>%</span>
    <button id="btnEnable" class="sm" disabled>上使能</button>
    <button id="btnDisable" class="sm danger" disabled>下使能</button>
  </span>
  <span class="pill"><span class="dot" id="enDot"></span><span id="enText">使能状态未知</span></span>
  <span class="sp"></span>
  <span class="badge" id="srcBadge">模型最小间距 <b id="srcBadgeVal">—</b></span>
  <span class="badge">手腕 <b id="twBadge">—</b></span>
  <span class="badge">手 <b id="handBadge">—</b></span>
  </div>
</header>

<main id="workArea" tabindex="-1">
  <nav class="rail" id="rail" aria-label="机械臂任务">
    <button class="ritem on" data-pg="pg1"><span>写字与画线</span><span class="n" id="tagTrace">0</span></button>
    <button class="ritem" data-pg="pg2"><span>查看姿态</span></button>
    <button class="ritem" data-pg="pg3"><span>录制动作</span><span class="n" id="tagRec">0</span></button>
    <button class="ritem" data-pg="pg4"><span>动作库</span></button>
    <div class="sep"></div>
    <button class="ritem" data-pg="pg5"><span>间距检查</span><span class="n" id="tagSafe">?</span></button>
    <button class="ritem" data-pg="pg6"><span>视觉</span><span class="n w" id="tagVis" style="display:none">!</span></button>
    <div class="sep"></div>
    <button class="ritem" data-pg="pg7"><span>工程参数</span></button>
  </nav>

  <div id="stage">
    <div id="readout"></div>
    <div id="hud">
      <div class="state" id="hudState">未计算间距</div>
      <div class="num" id="hudDist">—</div>
      <div class="pair" id="hudPair">—</div>
      <div class="bar"><i id="hudBar"></i></div>
    </div>
    <div id="hint">左键旋转 · 滚轮缩放 · 右键平移</div>
    <div id="viewbar">
      <button class="cam on" data-cam="iso">斜视</button>
      <button class="cam" data-cam="top">俯视</button>
      <button class="cam" data-cam="front">前视</button>
      <button class="cam" data-cam="side">侧视</button>
      <button class="cam" data-cam="paper">纸面</button>
      <button id="btnZoomIn" aria-label="放大三维画面">＋</button>
      <button id="btnZoomOut" aria-label="缩小三维画面">－</button>
    </div>
  </div>

  <aside class="panel">
    <div class="phead">
      <h2 id="ptitle" tabindex="-1">写字与画线</h2>
      <span class="sp"></span>
      <span class="sub" id="psub"></span>
      <button class="sm ghost" id="btnCollapse" title="收起/展开全部">折叠</button>
    </div>
    <div class="pbody" id="pbody">

      <!-- ═════ 写字流程：一条 4 步主线，别的东西全部收进折叠区 ═════ -->
      <div class="pg" id="pg1">
        <div class="card open" id="cardTrace">
          <h2>写字流程<span class="sp"></span><span class="tag" id="padStat">—</span><span class="tag" id="wizMode">…</span></h2>
          <div class="sec">

            <!-- 第 1 步：拖动示教，掰到纸的左上、右下两个对角 -->
            <div class="wiz" id="wiz1">
              <div class="wh"><span class="n">1</span><span class="t">确定工作区</span><span class="s" id="w1stat">…</span></div>
              <div class="wb">
                <div class="row">
                  <button id="btnTeachDrag">进入拖动</button>
                  <button id="btnTeachSimTL" hidden disabled>移动到模拟左上角</button>
                  <button id="btnTeachSimBR" hidden disabled>移动到模拟右下角</button>
                  <button id="btnTeachCorner">记下这个角</button>
                  <button id="btnTeachClear" class="sm">重来</button>
                </div>
                <div class="row">
                  <span class="muted">纸</span>
                  <input id="numAspectW" type="number" class="pv" value="297" step="1"
                         style="width:56px" title="纸宽">
                  <span class="muted">×</span>
                  <input id="numAspectH" type="number" class="pv" value="210" step="1"
                         style="width:56px" title="纸高">
                  <span class="muted">mm</span>
                  <button id="btnTeachSolve" class="sm" title="两个角记完会自动解；这里手动重解">重新求解</button>
                </div>
                <div id="teachSeq" class="muted" style="font-size:11px">—</div>
                <div id="teachTilt" class="muted" style="font-size:11px">—</div>
                <div class="row">
                  <label for="gripView" class="muted">握笔预览</label>
                  <select id="gripView" class="txt">
                    <option value="little">桌面俯写 · 小指侧出锋</option>
                    <option value="thumb">反向对照 · 拇指侧出锋</option>
                    <option value="axial">旧模型 · 沿法兰 +Z</option>
                  </select>
                </div>
                <div id="gripViewTilt" class="muted" style="font-size:11px">拳握示意 · 未标定，不参与记角</div>
                <div id="teachMsg" class="muted" style="font-size:11px;line-height:1.5"></div>
              </div>
            </div>

            <!-- 第 2 步：拖动示教把笔按到纸面，定写字高度 -->
            <div class="wiz" id="wiz2">
              <div class="wh"><span class="n">2</span><span class="t">写字高度</span><span class="s" id="w2stat">…</span></div>
              <div class="wb">
                <div class="row">
                  <button id="btnTeachHeight">定这个高度</button>
                  <button id="btnTeachApply" class="sm"
                          title="把已标定的工作区重新装回参数（改了参数/换机器后用）">重置到已标定</button>
                  <button id="btnTeachForget" class="sm" title="连工作区文件一起删（换纸/换桌子）">忘掉</button>
                </div>
                <div id="heightMsg" class="muted" style="font-size:11px;line-height:1.5">—</div>
              </div>
            </div>

            <!-- 第 3 步：输入汉字（自动笔顺）或手绘，然后预览 -->
            <div class="wiz" id="wiz3">
              <div class="wh"><span class="n">3</span><span class="t">规划轨迹</span><span class="s" id="w3stat">…</span></div>
              <div class="wb">
                <div class="row">
                  <input id="txtHanzi" aria-label="要书写的汉字" class="txt" placeholder="输入要写的字，如 永" maxlength="12"
                         style="flex:1;min-width:0">
                  <button id="btnHanziPlan" class="primary">生成笔顺预览</button>
                  <button id="btnHanziExample" hidden>填入离线示例「十」</button>
                </div>
                <div class="row">
                  <span class="muted">字号</span>
                  <input id="numEm" aria-label="字号（毫米）" type="number" class="pv" value="120" min="30" max="280" step="10"
                         style="width:64px">
                  <span class="muted">mm</span>
                  <span class="muted" style="margin-left:6px">间距</span>
                  <input id="numGap" aria-label="字间距（毫米）" type="number" class="pv" value="18" min="0" max="80" step="2"
                         style="width:56px">
                  <span class="muted">mm</span>
                </div>

                <div class="row">
                  <span class="muted" style="font-size:11px">手绘</span>
                  <button id="btnPadUndo" title="删掉最后一笔">撤销</button>
                  <button id="btnPadClear">清空</button>
                </div>
                <canvas id="pad" width="380" height="150" style="margin-top:6px" aria-label="手绘画板"></canvas>
                <details class="adv"><summary>用坐标画线（支持键盘）</summary>
                  <p class="muted">从画板左上角起算，输入距离左边、上边的百分比。每笔最少两点。</p>
                  <div class="row">
                    <label>横向 % <input class="txt" id="padPointX" type="number" min="0" max="100" value="10" style="width:65px"></label>
                    <label>纵向 % <input class="txt" id="padPointY" type="number" min="0" max="100" value="20" style="width:65px"></label>
                    <button id="btnPadPoint">加一点</button><button id="btnPadStroke">结束这一笔</button>
                  </div>
                  <p class="muted" id="padPointStatus" role="status"></p>
                </details>
                <div class="row">
                  <button id="btnPadPreview">预览画线</button>
                  <button id="btnPadHome">抬升</button>
                  <button id="btnPadReset" title="回基准位姿，并清掉手腕累计扭转">重置</button>
                  <label class="check" style="margin-left:auto"><input type="checkbox" id="cbPadClosed"> 闭合</label>
                  <label class="check" title="只做 mujoco 物理回放（峰值接触力/稳态拖笔力/滑移），不下发真机">
                    <input type="checkbox" id="cbPadPhysics"> 物理仿真</label>
                </div>
                <details class="adv"><summary>高级：平滑与采样</summary>
                  <table class="pt" id="tblTrace"></table>
                  <div class="row"><button id="btnTraceParamSave" class="sm" disabled>保存修改</button>
                    <button id="btnTraceParamReload" class="sm">重读并放弃修改</button>
                    <span class="muted" id="traceParamStat" role="status"></span></div>
                </details>
              </div>
            </div>

            <!-- 第 4 步：下发执行（校验、下发都在底部动作台，这里只是入口） -->
            <div class="wiz" id="wiz4">
              <div class="wh"><span class="n">4</span><span class="t">执行</span><span class="s" id="w4stat">…</span></div>
              <div class="wb">
                <div class="row">
                  <button id="btnWizSend">前往执行台</button>
                  <span class="muted">执行前核对来源、纸面与预览内容。</span>
                </div>
                <div class="row">
                  <span class="muted">播放</span>
                  <button class="sm spd" data-spd="1">1×</button>
                  <button class="sm spd on" data-spd="4">4×</button>
                  <button class="sm spd" data-spd="8">8×</button>
                  <button class="sm spd" data-spd="16">16×</button>
                  <button class="sm spd" data-spd="0">到位</button>
                  <b id="padSpeedHint" class="muted" style="margin-left:auto">—</b>
                  <span id="spdStat" style="display:none">4×</span>
                </div>
                <div id="padMsg" role="status" class="muted" style="font-size:11px;line-height:1.5">—</div>
                <div id="padPhys" class="muted" style="font-size:11px;line-height:1.5"></div>
              </div>
            </div>

            <!-- 握笔：直写（竖直握笔）只用手势种子；笔尖高度随第 2 步的法兰高度走，
                 不用再标笔尖。笔尖三轴偏移只有换夹具/斜握时才动。 -->
            <details class="adv"><summary>高级：握笔手势与笔尖</summary>
              <div class="row" style="margin-top:6px;flex-wrap:wrap;gap:4px">
                <span class="muted">手势</span>
                <input id="numP102" type="number" class="pv" value="55" step="2" style="width:52px" title="拇指1">
                <input id="numP107" type="number" class="pv" value="35" step="2" style="width:52px" title="拇指2">
                <input id="numP103" type="number" class="pv" value="118" step="2" style="width:52px" title="食指">
                <input id="numP104" type="number" class="pv" value="122" step="2" style="width:52px" title="中指">
                <input id="numP105" type="number" class="pv" value="128" step="2" style="width:52px" title="无名指">
                <input id="numP106" type="number" class="pv" value="132" step="2" style="width:52px" title="小指">
              </div>
              <div class="row" style="margin-top:6px">
                <button id="btnPenState">读当前笔尖</button>
                <button id="btnPenGrasp" title="按下述手势合手（仿真总线也能看）">按手势握笔</button>
                <button id="btnPenUpright" title="把笔杆方向钉成竖直（直写要求）">竖直握笔</button>
                <button id="btnPenTune" title="逐指慢合，用它自己停住的角度反推握姿">自动微调手势</button>
              </div>
              <div class="row" style="margin-top:6px">
                <span class="muted">笔尖</span>
                <input id="numTipX" type="number" class="pv" value="0" step="1" style="width:56px">
                <input id="numTipY" type="number" class="pv" value="0" step="1" style="width:56px">
                <input id="numTipZ" type="number" class="pv" value="297" step="1" style="width:62px">
                <span class="muted">mm（工具系）</span>
                <button id="btnPenSave">存</button>
              </div>
              <div class="row" style="margin-top:6px">
                <button id="btnPenTouch" title="把「笔尖正好落在纸面」的这个姿态记为一个触点">记一个触点</button>
                <button id="btnPenClearTouches">清触点</button>
                <button id="btnPenSolve" title="至少 3 个触点，roll 和 pitch 都要不一样">标定笔尖</button>
              </div>
              <div id="penMsg" class="muted" style="margin-top:6px;font-size:11px;line-height:1.5"></div>
            </details>
          </div>
        </div>
        <div class="card" id="cardPadMore">
          <h2>映射与手型<span class="sp"></span><span class="tag" id="mirrorStat">正</span></h2>
          <div class="sec">
            <div class="row">
              <span class="muted">方向</span>
              <button class="sm on" data-dir="none">正</button>
              <button class="sm" data-dir="x">左右</button>
              <button class="sm" data-dir="y">上下</button>
              <button class="sm" data-dir="xy">全镜像</button>
            </div>
            <input type="hidden" id="cbMirrorX"><input type="hidden" id="cbMirrorY">
            <div class="row">
              <span class="muted">手型</span>
              <select id="selHandPose" class="txt">
                <option value="fist">握拳</option><option value="open">张开</option>
                <option value="pinch">捏</option><option value="point">食指指</option>
              </select>
            </div>
            <div class="row">
              <button class="sm" id="btnHandFist" title="当场让（仿真）手握拳——拳握式握笔，手里出现笔杆">握笔（拳握）</button>
              <button class="sm" id="btnHandOpen" title="当场张手，笔杆收起">松开</button>
              <span class="muted" id="handApplyStat"></span>
            </div>
            <div class="check"><input type="checkbox" id="cbHome"> 执行前回固定高位</div>
            <div class="check"><input type="checkbox" id="cbPadPaper" checked> 显示纸面框</div>
            <div class="kv"><span>可达区</span><b id="padRegion">—</b></div>
          </div>
        </div>
      </div>

      <!-- ═════ 姿态 ═════ -->
      <div class="pg" id="pg2" style="display:none">
        <div class="card open">
          <h2>关节角<span class="sp"></span><span class="tag">度</span></h2>
          <div class="sec">
            <div id="joints"></div>
            <div class="row" style="margin-top:9px">
              <span class="muted">预设</span>
              <button class="sm" data-pose="home">零位</button>
              <button class="sm" data-pose="ready">预备</button>
              <button class="sm" data-pose="reach">前伸</button>
              <button class="sm" data-pose="side">侧伸</button>
              <button class="sm" data-pose="fold">折叠</button>
            </div>
            <div class="row">
              <button id="btnDrag" disabled>拖动示教</button>
              <span class="pill" style="margin-left:auto">
                <span class="dot" id="dragDot"></span><span id="dragText">未进入</span>
              </span>
            </div>
            <div class="kv"><span>模式</span><b id="enMode">—</b></div>
            <div class="kv"><span>速度因子</span><b id="enSpeedNow">—</b></div>
            <div class="kv"><span>结果</span><span id="enMsg" class="muted">—</span></div>
          </div>
        </div>
        <div class="card">
          <h2>保存的姿态<span class="sp"></span><span class="tag" id="poseCount">0</span></h2>
          <div class="sec">
            <div class="row">
              <input id="poseName" class="txt" type="text" maxlength="40" autocomplete="off"
                     placeholder="名字（留空自动编号）" style="flex:1">
              <button id="btnSavePose">保存当前</button>
            </div>
            <div class="row"><button id="btnReloadPoses" class="sm">刷新</button></div>
            <div class="saved" id="savedPoses"></div>
            <div class="kv" style="margin-top:8px"><span>结果</span>
              <span id="saveMsg" class="muted">—</span></div>
            <div class="kv"><span>文件</span>
              <span id="posePath" class="muted" style="word-break:break-all;text-align:right">—</span></div>
          </div>
        </div>
        <div class="card">
          <h2>末端位姿<span class="sp"></span><span class="tag">mm / °</span></h2>
          <div class="sec">
            <table id="pose"></table>
            <div class="muted" id="poseSrc">模型正解</div>
          </div>
        </div>
      </div>

      <!-- ═════ 录制 ═════ -->
      <div class="pg" id="pg3" style="display:none">
        <div class="card open">
          <h2>录制<span class="sp"></span><span class="tag" id="recStat">未开始</span></h2>
          <div class="sec">
            <div class="row">
              <button id="btnRecStart">开始</button>
              <button id="btnRecCap" class="on">记一段</button>
              <button id="btnRecUndo" class="sm">撤销</button>
              <button id="btnRecClear" class="sm danger">清空</button>
            </div>
            <div class="row">
              <input id="recHold" class="txt" type="number" min="0" max="6000" step="50"
                     value="0" style="width:70px" title="停顿（毫秒）">
              <span class="muted">ms 停顿</span>
              <input id="recLabel" class="txt" type="text" maxlength="40"
                     placeholder="段落名（可空）" style="flex:1">
            </div>
            <div id="recSteps"></div>
            <div class="kv"><span>合计</span><b id="recMeta">0 段</b></div>
            <div class="kv"><span>结果</span><span id="recMsg" class="muted">—</span></div>
          </div>
        </div>
        <div class="card open">
          <h2>存为组动作<span class="sp"></span><span class="tag" id="recStoreStat">0</span></h2>
          <div class="sec">
            <div class="row">
              <input id="recName" class="txt" type="text" maxlength="40" autocomplete="off"
                     placeholder="名字（留空自动编号）" style="flex:1">
              <button id="btnRecSave">保存</button>
            </div>
            <div class="saved" id="recList"></div>
            <div class="kv" style="margin-top:8px"><span>已选</span>
              <span id="recSel" class="muted">—</span></div>
          </div>
        </div>
      </div>

      <!-- ═════ 动作库 ═════ -->
      <div class="pg" id="pg4" style="display:none">
        <div class="card open">
          <h2>组动作<span class="sp"></span><span class="tag" id="actStat">—</span></h2>
          <div class="sec">
            <div class="row" id="actRow"></div>
            <div class="kv" style="margin-top:8px"><span>进度</span>
              <span id="actMsg" class="muted">—</span></div>
          </div>
        </div>
      </div>

      <!-- ═════ 安全 ═════ -->
      <div class="pg" id="pg5" style="display:none">
        <div class="card open">
          <h2>间距<span class="sp"></span><span class="tag" id="safeStat">—</span></h2>
          <div class="sec">
            <div class="kv"><span>最小间距</span><b id="sMin">—</b></div>
            <div class="kv"><span>最近的一对</span><b id="sPair">—</b></div>
            <div class="kv"><span>到操作员</span><b id="sHuman">—</b></div>
            <div class="kv"><span>SSM 要求</span><b id="sSsm">—</b></div>
            <div class="kv"><span>TCP 速度</span><b id="sSpeed">—</b></div>
            <div class="kv"><span>红线 / 提醒</span><b><span id="thSafe">60</span> / <span id="thWarn">150</span> mm</b></div>
          </div>
        </div>
        <div class="card">
          <h2>手腕走线<span class="sp"></span><span class="tag">±360°</span></h2>
          <div class="sec">
            <div class="kv"><span>J4 累计扭转</span><b id="tw4">—</b></div>
            <div class="kv"><span>J6 累计扭转</span><b id="tw6">—</b></div>
            <div class="row"><button id="btnCableMark" class="sm">标记为未缠</button></div>
          </div>
        </div>
        <div class="card">
          <h2>场景显示<span class="sp"></span><span class="tag" id="sObs">—</span></h2>
          <div class="sec">
            <div class="check"><input type="checkbox" id="cbProxies"> 碰撞代理（胶囊）</div>
            <div class="check"><input type="checkbox" id="cbKeepout" checked> 禁入区</div>
            <div class="check"><input type="checkbox" id="cbTrail"> 上次校验轨迹</div>
          </div>
        </div>
      </div>

      <!-- ═════ 视觉 ═════ -->
      <div class="pg" id="pg6" style="display:none">
        <div class="card open">
          <h2>桌面标定<span class="sp"></span><span class="tag" id="scStat">—</span></h2>
          <div class="sec">
            <div class="kv"><span>重投影误差</span><b id="scRms">—</b></div>
            <div class="kv"><span>桌上物体</span><b id="scCount">—</b></div>
            <div class="kv"><span>视觉延迟</span><b id="scAge">—</b></div>
            <div class="kv"><span>标定</span><b id="scCal">—</b></div>
            <div class="check"><input type="checkbox" id="cbCam" checked> 桌面叠加画面</div>
            <div class="row"><a class="badge" href="/vision">去 /vision 标定 →</a></div>
          </div>
        </div>
      </div>

      <!-- ═════ 参数 ═════ -->
      <div class="pg" id="pg7" style="display:none">
        <div class="card open">
          <h2>全部参数<span class="sp"></span><span class="tag" id="paramStat">—</span></h2>
          <div class="sec">
            <table class="pt" id="tblAll"></table>
            <div class="row" style="margin-top:8px">
              <button id="btnParamSave" class="sm" disabled>保存修改</button>
              <button id="btnParamReload" class="sm">重读并放弃修改</button>
              <span class="muted" id="paramPath" style="word-break:break-all;font-size:10.5px"></span>
            </div>
          </div>
        </div>
      </div>

    </div>
  </aside>
</main>

<footer>
  <div class="target">
    <label class="lab" for="selTarget">执行台 · 选定任务</label>
    <select id="selTarget">
      <option value="trace">文字或手绘</option>
      <option value="record">录制的组动作</option>
      <option value="action">动作库</option>
      <option value="joints">当前姿态</option>
    </select>
    <span class="meta" id="targetMeta">—</span>
  </div>
  <div class="steps" id="steps">
    <div class="step" data-s="1"><span class="n">1</span><span class="lbl">规划</span></div>
    <div class="link"></div>
    <div class="step" data-s="2"><span class="n">2</span><span class="lbl">预览</span></div>
    <div class="link"></div>
    <div class="step" data-s="3"><span class="n">3</span><span class="lbl">执行</span></div>
    <div class="link"></div>
    <div class="step" data-s="4"><span class="n">4</span><span class="lbl">完成</span></div>
  </div>
  <div class="acts">
    <div class="btns">
      <button id="btnDockCheck" disabled>检查计划</button>
      <button id="btnDockPlay">播放预览</button>
      <button id="btnDockHome">抬升</button>
      <button id="btnDockReset">重置</button>
      <button id="btnDockSend" class="primary" disabled>执行</button>

    </div>
    <p class="muted" id="dockHint">请先生成预览。</p>
    <div class="res" id="dockRes" role="status">还没有提交任务</div>
    <details class="adv"><summary>高级：放宽检查</summary>
      <p class="muted">强制执行会放宽碰撞间距和视觉时效检查，不是排障捷径。</p>
      <button id="btnDockForce" class="danger" disabled>强制执行</button>
    </details>
    <div class="prog"><i id="dockProg"></i></div>
  </div>
</footer>
<section class="stop-strip" aria-label="机械臂运动停止">
  <button id="btnArmStop" class="danger">停止机械臂运动</button>
  <p id="stopStatus" role="status">只请求停止机械臂，不等于停止灵巧手、下使能或物理急停。</p>
</section>

<script>
  window.__booted = false;
  window.addEventListener("error", (e) => {
    if (/ResizeObserver loop/.test(e.message || "")) return;
    const el = document.getElementById("readout");
    if (el) el.textContent = "JS 错误：" + (e.message || e.type) + (e.filename ? "\n" + e.filename : "");
  }, true);
  setTimeout(() => {
    if (!window.__booted) {
      const el = document.getElementById("readout");
      el.textContent = "模块没有启动（多半是 /static/ 下的 three.js 没取到）";
    }
  }, 4000);
</script>

<script type="module">
import * as THREE from "three";
import { OrbitControls } from "/static/OrbitControls.js";
import { RoomEnvironment } from "/static/RoomEnvironment.js";

window.__booted = true;

const DEG = Math.PI / 180;
const stage = document.getElementById("stage");
const $ = (id) => document.getElementById(id);

let MODEL = null;
let CELL = null;
let PROXIES = [];
let TOOLCAPS = [];
let TH = { safe_mm: 40, warn_mm: 100 };

let joints = [0, 0, 0, 0, 0, 0];
let target = [0, 0, 0, 0, 0, 0];
let following = true;
// 地址只代表本页意图；实际设备以服务端最新 /arm/state 为准。
const SIM_MODE = /^\/sim\/debug\/?$/.test(location.pathname);
let appArmError = "";
let live = false;
let armSim = null;
let armState = null;
let armStatusSeq = 0;
let armStatusApplied = 0;
let pollBusy = false;
let lastConfirmedArmSim = null;
let stopBusy = false;
let stopVersion = 0;
let simTransition = "";
let simIssue = "";
let simLoading = false;
let simSession = null;             // 本页只绑定一次；不会用状态轮询替换 epoch。
const SIM_EPOCH_HEADER = "X-Handlink-Sim-Epoch";
const SIM_MANAGEMENT = new Set(["/sim/state", "/sim/enter", "/sim/exit", "/sim/selfcheck"]);

async function apiFetch(path, options) {
  if (!SIM_MODE || /^\/static\/nova\/[a-zA-Z0-9_-]+\.STL$/.test(path)) return fetch(path, options);
  const session = simSession;
  const management = SIM_MANAGEMENT.has(path);
  if (!management && (!session || (simTransition && !(simLoading && (!options?.method || options.method === "GET"))))) {
    throw new Error(simTransition || simIssue || "拟真实例尚未就绪");
  }
  // 不接受任意 URL、已带前缀的 URL，或在拟真工作台调用真机管理和相机接口。
  if (!management && (path === "/arm/attach" || !/^\/(?:arm\/[a-z0-9/_-]+|teach\/[a-z0-9/_-]+|pen\/[a-z0-9/_-]+|scene\/state|action)$/.test(path))) {
    throw new Error("该接口不属于拟真工作台");
  }
  const headers = new Headers(options?.headers);
  if (session && (!management || path === "/sim/exit" || path === "/sim/selfcheck")) {
    headers.set(SIM_EPOCH_HEADER, session.epoch);
  }
  const r = await fetch(management ? path : session.apiBase + path, {
    ...options, headers, cache: "no-store", redirect: "error",
  });
  if (r.status === 409 && session && simSession === session) {
    const j = await r.clone().json().catch(() => null);
    if (j?.code === "sim_epoch_mismatch") {
      invalidateSim("拟真实例已变更。旧操作未重试；请重新打开拟真工作台。");
    }
  }
  if (session && session !== simSession) throw new Error(simIssue);
  if (session && !management) {
    const readJson = r.json.bind(r);
    // 响应头到达后，读取响应体仍可能跨过退出或 epoch 冲突。
    r.json = async () => {
      const value = await readJson();
      if (session !== simSession || (simTransition && !simLoading)) {
        throw new Error(simIssue || simTransition);
      }
      return value;
    };
  }
  return r;
}

function invalidateSim(reason) {
  simSession = null; simIssue = reason;
  armStatusApplied = ++armStatusSeq;
  armState = null; armSim = null; lastConfirmedArmSim = null;
  live = false; armEnabled = false; armDragging = false; tcpSpeed = 0;
  stopVersion++; checkedPath = null; REC.previewed = false; ACT_PREVIEW = false;
  padDropPlan(); setGhost("faint");
  renderSource(); updateEnableUI(); syncDock();
}

async function enterSim() {
  $("workspaceTitle").textContent = "拟真练习工作台";
  document.title = "拟真练习工作台 · handlink";
  $("btnReconnect").textContent = "管理／退出拟真";
  $("btnReconnect").title = "管理或退出拟真实例";
  $("btnReconnect").onclick = () => armReconnect();
  $("cbCam").checked = false;
  $("cbCam").disabled = true;
  $("cbCam").parentElement.title = "拟真不使用真实相机画面";
  $("btnTeachDrag").hidden = true;
  $("btnTeachSimTL").hidden = $("btnTeachSimBR").hidden = false;
  document.querySelectorAll('a[href="/camera"], a[href="/vision"], a[href="/demo"]').forEach(a => { a.hidden = true; });
  simTransition = "正在进入拟真…";
  renderSource();
  try {
    const j = await jpost("/sim/enter", {});
    if (!j.ok || j.attached !== true || j.api_base !== "/sim/api"
        || typeof j.epoch !== "string" || !j.epoch.trim()) {
      throw new Error(j.error || "服务未确认有效的拟真实例");
    }
    simSession = Object.freeze({ apiBase: j.api_base, epoch: j.epoch });
    simLoading = true;
    simTransition = "正在加载拟真工作台…";
    renderSource();
  } catch (e) {
    simIssue = "进入拟真失败：" + e.message + "。请到「开始练习」检查。";
    simTransition = "";
    renderSource();
    throw e;
  }
}

let armEnabled = false;
let armModeName = "";
let armSpeedScaling = 0;
let armBusy = false;
let armDragging = false;
let handCurl = [0.25, 0.25, 0.25, 0.25, 0.3];
let tcpSpeed = 0;
let FPS = 0;
let checkedPath = null;          // 上次校验通过的姿态
let trailLine = null;

// ---------------------------------------------------------------- 3x3 / FK
const I3 = [[1,0,0],[0,1,0],[0,0,1]];
const mv = (R, v) => [R[0][0]*v[0]+R[0][1]*v[1]+R[0][2]*v[2],
                      R[1][0]*v[0]+R[1][1]*v[1]+R[1][2]*v[2],
                      R[2][0]*v[0]+R[2][1]*v[1]+R[2][2]*v[2]];
const mm3 = (A, B) => A.map(r => [0,1,2].map(j => r[0]*B[0][j] + r[1]*B[1][j] + r[2]*B[2][j]));
const add3 = (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]];

function rpyMat(r, p, y) {
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  return [
    [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
    [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
    [-sp,   cp*sr,            cp*cr],
  ];
}
function rotZMat(a) {
  const c = Math.cos(a), s = Math.sin(a);
  return [[c,-s,0],[s,c,0],[0,0,1]];
}

/** 7 个连杆坐标系（URDF 基座系，米）：base_link + Link1..Link6。 */
function linkFrames(q) {
  let R = [[1,0,0],[0,1,0],[0,0,1]];
  let p = [0,0,0];
  const out = [{ p: p.slice(), R: R.map(r => r.slice()) }];
  for (let i = 0; i < 6; i++) {
    const o = MODEL.joint_origins[i];
    p = add3(p, mv(R, o.xyz));
    R = mm3(R, rpyMat(o.rpy[0], o.rpy[1], o.rpy[2]));
    R = mm3(R, rotZMat(q[i] * DEG));
    out.push({ p: p.slice(), R: R.map(r => r.slice()) });
  }
  return out;
}
function toMatrix4(fr) {
  const m = new THREE.Matrix4();
  m.set(fr.R[0][0], fr.R[0][1], fr.R[0][2], fr.p[0],
        fr.R[1][0], fr.R[1][1], fr.R[1][2], fr.p[1],
        fr.R[2][0], fr.R[2][1], fr.R[2][2], fr.p[2],
        0, 0, 0, 1);
  return m;
}

// ---------------------------------------------------------------- 场景
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(2, devicePixelRatio || 1));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.12;
stage.appendChild(renderer.domElement);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x080d18);
scene.fog = new THREE.Fog(0x080d18, 3.6, 9.5);

const camera = new THREE.PerspectiveCamera(42, 1, 0.01, 100);
camera.position.set(-1.90, 1.45, 2.05);

const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0.10, 0.46, 0.02);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.minDistance = 0.55;
controls.maxDistance = 6.5;
controls.maxPolarAngle = Math.PI * 0.495;
controls.autoRotate = false;          // 不自动环绕：视角只跟用户操作走
controls.update();

const pmrem = new THREE.PMREMGenerator(renderer);
scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
scene.environmentIntensity = 0.62;

scene.add(new THREE.HemisphereLight(0x9fc0ff, 0x080d18, 0.72));
const key = new THREE.DirectionalLight(0xffffff, 2.15);
key.position.set(-2.2, 3.6, 2.4);
key.castShadow = true;
key.shadow.mapSize.set(2048, 2048);
key.shadow.camera.left = -1.9; key.shadow.camera.right = 1.9;
key.shadow.camera.top = 1.9; key.shadow.camera.bottom = -1.9;
key.shadow.camera.near = 0.2; key.shadow.camera.far = 12;
key.shadow.bias = -0.0005;
key.shadow.normalBias = 0.02;
key.shadow.radius = 3;
scene.add(key);
const rim = new THREE.DirectionalLight(0x7aa2ff, 1.0);
rim.position.set(-2.4, 1.6, -2.2);
scene.add(rim);
const fill = new THREE.DirectionalLight(0xffe9d0, 0.5);
fill.position.set(0.4, 1.4, 3.2);
scene.add(fill);

// URDF 是 Z 向上，three 是 Y 向上：整个场景一起转，物体内部仍用 URDF 坐标
const world = new THREE.Group();
world.rotation.x = -Math.PI / 2;
scene.add(world);

// 地面 + 网格（three 世界坐标，不算在 world 里）
const FLOOR = -0.72;
const floorMesh = new THREE.Mesh(
  new THREE.CircleGeometry(4.2, 72),
  new THREE.MeshStandardMaterial({ color: 0x0d1422, roughness: 0.96, metalness: 0.04 })
);
floorMesh.rotation.x = -Math.PI / 2;
floorMesh.position.y = FLOOR;
floorMesh.receiveShadow = true;
scene.add(floorMesh);
const grid = new THREE.GridHelper(9, 45, 0x1d3a63, 0x131e33);
grid.position.y = FLOOR + 0.0015;
grid.material.transparent = true;
grid.material.opacity = 0.55;
scene.add(grid);

// ---------------------------------------------------------------- 材质
const MAT = {
  white:  new THREE.MeshPhysicalMaterial({ color: 0xe9ebf1, roughness: 0.38, metalness: 0.06,
            clearcoat: 0.45, clearcoatRoughness: 0.45, envMapIntensity: 1.0 }),
  blue:   new THREE.MeshPhysicalMaterial({ color: 0x3d72c4, roughness: 0.42, metalness: 0.08,
            clearcoat: 0.35, clearcoatRoughness: 0.5 }),
  dark:   new THREE.MeshStandardMaterial({ color: 0x272c35, roughness: 0.42, metalness: 0.55 }),
  steel:  new THREE.MeshStandardMaterial({ color: 0xb7bec9, roughness: 0.26, metalness: 0.92 }),
  table:  new THREE.MeshStandardMaterial({ color: 0xcfd6e2, roughness: 0.55, metalness: 0.12 }),
  leg:    new THREE.MeshStandardMaterial({ color: 0x59637a, roughness: 0.5, metalness: 0.55 }),
  wood:   new THREE.MeshStandardMaterial({ color: 0x6b7f9e, roughness: 0.8 }),
  crate:  new THREE.MeshStandardMaterial({ color: 0x2f6f8f, roughness: 0.62, metalness: 0.1 }),
  fence:  new THREE.MeshStandardMaterial({ color: 0x33415c, roughness: 0.5, metalness: 0.55,
            transparent: true, opacity: 0.92 }),
  human:  new THREE.MeshStandardMaterial({ color: 0x4b5f83, roughness: 0.75 }),
  head:   new THREE.MeshStandardMaterial({ color: 0xc9a68b, roughness: 0.8 }),
  keepout:new THREE.MeshBasicMaterial({ color: 0xff5a5a, transparent: true, opacity: 0.10,
            side: THREE.DoubleSide, depthWrite: false }),
};

function mesh(geo, mat, cast = true) {
  const m = new THREE.Mesh(geo, mat);
  m.castShadow = cast; m.receiveShadow = true;
  return m;
}

// ---------------------------------------------------------------- 工位
const cellGroup = new THREE.Group();
world.add(cellGroup);
const keepoutMeshes = [];

function boxAt(name, size, center, mat) {
  const m = mesh(new THREE.BoxGeometry(size[0], size[1], size[2]), mat);
  m.position.set(center[0], center[1], center[2]);
  m.name = name;
  cellGroup.add(m);
  return m;
}
function cylAt(name, r, h, base, mat) {
  const m = mesh(new THREE.CylinderGeometry(r, r, h, 28), mat);
  m.rotation.x = Math.PI / 2;
  m.position.set(base[0], base[1], base[2] + h / 2);
  m.name = name;
  cellGroup.add(m);
  return m;
}

function buildCell() {
  const table = CELL.table;
  boxAt("桌面", table.size, table.center, MAT.table);
  // 桌腿：从地面到桌面下沿
  const lx = table.size[0] / 2 - 0.06, ly = table.size[1] / 2 - 0.06;
  const legH = -0.04 - FLOOR;
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) {
    const leg = mesh(new THREE.CylinderGeometry(0.022, 0.026, legH, 16), MAT.leg);
    leg.position.set(sx * lx, sy * ly, FLOOR + legH / 2);
    leg.rotation.x = Math.PI / 2;
    cellGroup.add(leg);
  }
  // 障碍物
  for (const ob of (CELL.obstacles || [])) {
    if (ob.type === "box") boxAt(ob.name, ob.size, ob.center,
                                 ob.name === "料盒" ? MAT.crate : MAT.fence);
    else if (ob.type === "cylinder") cylAt(ob.name, ob.radius, ob.height, ob.base, MAT.leg);
  }
  // 人
  const human = CELL.human;
  if (human) {
    for (const cap of human.capsules) {
      const a = cap[0], b = cap[1], r = cap[2];
      const dir = new THREE.Vector3(b[0]-a[0], b[1]-a[1], b[2]-a[2]);
      const len = dir.length();
      const m = mesh(new THREE.CapsuleGeometry(r, Math.max(0.01, len), 8, 20), MAT.human);
      m.position.set((a[0]+b[0])/2, (a[1]+b[1])/2, (a[2]+b[2])/2);
      m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
      cellGroup.add(m);
    }
    // 头
    const headCap = human.capsules[2] || human.capsules[0];
    const hx = (headCap[0][0] + headCap[1][0]) / 2;
    const hy = (headCap[0][1] + headCap[1][1]) / 2;
    const hz = (headCap[0][2] + headCap[1][2]) / 2;
    const head = mesh(new THREE.SphereGeometry(0.105, 28, 20), MAT.head);
    head.position.set(hx, hy, hz);
    cellGroup.add(head);
    // 禁入柱
    const r = human.keepout_radius, top = human.keepout_top;
    const ko = new THREE.Mesh(new THREE.CylinderGeometry(r, r, top - FLOOR, 40, 1, true),
                              MAT.keepout);
    ko.rotation.x = Math.PI / 2;
    ko.position.set(human.capsules[0][0][0], human.capsules[0][0][1], (top + FLOOR) / 2);
    cellGroup.add(ko);
    keepoutMeshes.push(ko);
  }
}

// ---------------------------------------------------------------- 相机实时环境
//
// 数据来自 /scene/state（见 handlink/scene.py）：桌面平面单应 H 把像素换到基座
// 坐标，相机看到的物体已经算好世界位姿。这里只负责画：
//   * liveGroup：桌上的实时物体（橙=视觉，青=手动放置），和 cell.py 的静态工位分开，
//     但会合并进本地安全 HUD 的 CELL.obstacles，保证 HUD 和服务端算法一致；
//   * camPlane：把 /camera 的画面按 H 反投影贴回桌面——魔方贴纸和方块对上了，
//     说明标定是对的；对不上就是角点顺序/旋转选错了。
const LIVE_MAT = new THREE.MeshStandardMaterial({
  color: 0xff9f43, transparent: true, opacity: 0.55, roughness: 0.5, metalness: 0.05,
  side: THREE.DoubleSide });
const LIVE_MAT_MANUAL = new THREE.MeshStandardMaterial({
  color: 0x35d0c0, transparent: true, opacity: 0.5, roughness: 0.55, metalness: 0.05,
  side: THREE.DoubleSide });
const LIVE_EDGE = new THREE.LineBasicMaterial({ color: 0xffc078, transparent: true, opacity: 0.9 });
const liveGroup = new THREE.Group();
world.add(liveGroup);

let SCENE = null;
let BASE_OBS = null;
let liveSig = "";
let camPlane = null, camTexture = null, camImg = null, camOn = true;

function liveObstacle(o) {
  if (o.kind === "cylinder") {
    return { name: o.name, type: "cylinder", radius: o.size[0], height: o.size[1],
             base: [o.center[0], o.center[1], 0] };
  }
  const w = o.size[0], d = o.size[1], h = o.size[2];
  const c = Math.abs(Math.cos((o.yaw || 0) * DEG));
  const s = Math.abs(Math.sin((o.yaw || 0) * DEG));
  return { name: o.name, type: "box", size: [w * c + d * s, w * s + d * c, h],
           center: [o.center[0], o.center[1], h / 2] };
}

function disposeGroup(g) {
  for (const c of g.children.slice()) {
    g.remove(c);
    if (c.geometry) c.geometry.dispose();
  }
}

function buildLive() {
  const objs = (SCENE && SCENE.objects) || [];
  const sig = JSON.stringify(objs.map(o => [o.name, o.kind, o.center, o.size, o.yaw, o.source]));
  if (sig === liveSig) return;
  liveSig = sig;
  disposeGroup(liveGroup);
  for (const o of objs) {
    const mat = o.source === "vision" ? LIVE_MAT : LIVE_MAT_MANUAL;
    let geo, m;
    if (o.kind === "cylinder") {
      geo = new THREE.CylinderGeometry(o.size[0], o.size[0], o.size[1], 24);
      m = new THREE.Mesh(geo, mat);
      m.position.set(o.center[0], o.center[1], o.size[1] / 2);
      m.rotation.x = Math.PI / 2;
    } else {
      geo = new THREE.BoxGeometry(o.size[0], o.size[1], o.size[2]);
      m = new THREE.Mesh(geo, mat);
      m.position.set(o.center[0], o.center[1], o.size[2] / 2);
      m.rotation.z = (o.yaw || 0) * DEG;
    }
    m.castShadow = true; m.receiveShadow = true;
    liveGroup.add(m);
    const edge = new THREE.LineSegments(new THREE.EdgesGeometry(geo), LIVE_EDGE);
    edge.position.copy(m.position);
    edge.rotation.copy(m.rotation);
    liveGroup.add(edge);
  }
}

function setupCamPlane() {
  const size = (CELL.table && CELL.table.size) || [1.4, 0.9, 0.04];
  const geo = new THREE.PlaneGeometry(size[0], size[1], 28, 18);
  camImg = new Image();
  camTexture = new THREE.Texture(camImg);
  camTexture.colorSpace = THREE.SRGBColorSpace;
  camTexture.minFilter = THREE.LinearFilter;
  camTexture.magFilter = THREE.LinearFilter;
  camImg.onload = () => {
    camTexture.needsUpdate = true;
    if (camPlane && camPlane.visible) applyCamUV();
  };
  camPlane = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({
    map: camTexture, transparent: true, opacity: 0.62, depthWrite: false,
    side: THREE.DoubleSide }));
  camPlane.position.set(0, 0, 0.002);
  camPlane.renderOrder = 2;
  camPlane.visible = false;
  world.add(camPlane);
}

/** 桌面网格的每个顶点按 H⁻¹ 算回像素坐标，作为纹理 UV（分段线性近似投影贴图）。 */
function applyCamUV() {
  if (!camPlane || !SCENE || !SCENE.inverse || !camImg || !camImg.naturalWidth) return;
  const H = SCENE.inverse;
  const W = camImg.naturalWidth, Hh = camImg.naturalHeight;
  const pos = camPlane.geometry.attributes.position;
  const uv = camPlane.geometry.attributes.uv;
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i), y = pos.getY(i);
    const w = H[2][0] * x + H[2][1] * y + H[2][2];
    if (Math.abs(w) < 1e-9) continue;
    const u = (H[0][0] * x + H[0][1] * y + H[0][2]) / w;
    const v = (H[1][0] * x + H[1][1] * y + H[1][2]) / w;
    uv.setXY(i, u / W, 1 - v / Hh);
  }
  uv.needsUpdate = true;
}

function updateSceneUI() {
  const cal = (SCENE && SCENE.calibration) || {};
  const ok = !!(SCENE && SCENE.calibrated);
  $("scCal").textContent = ok ? "已标定" : "未标定";
  $("scCal").style.color = ok ? "#86efac" : "#fca5a5";
  $("scRms").textContent = (cal.rms_mm != null) ? (cal.rms_mm + " mm") : "—";
  const objs = (SCENE && SCENE.objects) || [];
  $("scCount").textContent = objs.length
    ? objs.length + " 个：" + objs.map(o => o.name).join(" · ")
    : "—（相机没认出物体）";
  const age = SCENE && SCENE.vision ? SCENE.vision.age : null;
  $("scAge").textContent = (age == null) ? "—" : age.toFixed(1) + " s";
  const stale = !!(SCENE && SCENE.summary && SCENE.summary.vision_stale);
  $("scAge").style.color = stale ? "#f87171" : "#cbd6f0";
  $("sObs").textContent = ((CELL && CELL.obstacles) || []).map(o => o.name).join(" · ");
}

let scenePollBusy = false;
async function pollScene() {
  if (scenePollBusy || (SIM_MODE && (!simSession || simTransition))) return;
  scenePollBusy = true;
  const session = simSession;
  try {
    const r = await apiFetch("/scene/state", { signal: AbortSignal.timeout(1500) });
    if (!r.ok) return;
    const j = await r.json();
    if (session !== simSession) return;
    SCENE = j;
  } catch (e) {
    return;
  } finally { scenePollBusy = false; }
  // 本地 HUD 和服务端用同一份障碍物：静态工位 + 相机看到的
  if (BASE_OBS) {
    CELL.obstacles = BASE_OBS.concat(((SCENE && SCENE.objects) || []).map(liveObstacle));
  }
  updateSceneUI();
  buildLive();
  const vis = !!(!SIM_MODE && SCENE && SCENE.calibrated && camOn
                 && SCENE.camera && SCENE.camera.running);
  if (camPlane) {
    camPlane.visible = vis;
    if (vis) applyCamUV();
  }
}

function pollCamFrame() {
  if (SIM_MODE || !camPlane || !camPlane.visible) return;
  camImg.src = "/camera/frame.jpg?t=" + Date.now();
}

// ---------------------------------------------------------------- 机械臂
const robot = new THREE.Group();
world.add(robot);
const linkMeshes = [];
const linkMat = new THREE.MeshPhysicalMaterial({
  vertexColors: true, roughness: 0.38, metalness: 0.10,
  clearcoat: 0.4, clearcoatRoughness: 0.45, envMapIntensity: 1.0,
});
// 真机页没连上真机时的「幽灵」材质：模型半透明，明确表示这不是真机在动。
// （拟真模式不幽灵——拟真页里模型就该实实在在画出来。）
const GHOST_MAT = new THREE.MeshPhysicalMaterial({
  vertexColors: true, transparent: true, opacity: 0.22, roughness: 0.5, metalness: 0.05,
});
let ghosted = false;
function setGhost(mode) {            // "off" | "faint"(离线) | "dim"(离线播放预览)
  const on = mode !== "off";
  if (on) GHOST_MAT.opacity = mode === "dim" ? 0.55 : 0.22;
  if (ghosted === on) return;
  ghosted = on;
  for (const m of linkMeshes) m.material = on ? GHOST_MAT : linkMat;
}

/** 离线时各处提示文案：拟真模式说「拟真」，真机页说「真机」。 */
function offlineLabel() { return SIM_MODE ? "拟真未连接" : "真机不在线"; }

function parseSTL(buf) {
  const dv = new DataView(buf);
  const n = dv.getUint32(80, true);
  const pos = new Float32Array(n * 9);
  const nor = new Float32Array(n * 9);
  let o = 84;
  for (let i = 0; i < n; i++) {
    const nx = dv.getFloat32(o, true), ny = dv.getFloat32(o + 4, true), nz = dv.getFloat32(o + 8, true);
    o += 12;
    for (let v = 0; v < 3; v++) {
      const k = i * 9 + v * 3;
      pos[k] = dv.getFloat32(o, true);
      pos[k+1] = dv.getFloat32(o + 4, true);
      pos[k+2] = dv.getFloat32(o + 8, true);
      nor[k] = nx; nor[k+1] = ny; nor[k+2] = nz;
      o += 12;
    }
    o += 2;
  }
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.BufferAttribute(pos, 3));
  g.setAttribute("normal", new THREE.BufferAttribute(nor, 3));
  g.computeBoundingSphere();
  return g;
}

const COL = {
  white: new THREE.Color(0xe9ebf1),
  blue:  new THREE.Color(0x3d72c4),
  dark:  new THREE.Color(0x252a33),
  steel: new THREE.Color(0xaeb6c2),
};
function smooth(a, b, x) {
  const t = Math.max(0, Math.min(1, (x - a) / (b - a)));
  return t * t * (3 - 2 * t);
}
/** 按连杆自身的局部坐标刷颜色：白壳 + 蓝罩，位置和真机同款。 */
function paintLink(name, geo) {
  const pos = geo.attributes.position;
  const colors = new Float32Array(pos.count * 3);
  const c = new THREE.Color();
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i), y = pos.getY(i), z = pos.getZ(i);
    let base = COL.white, accent = COL.white, t = 0;
    if (name === "base_link") {
      base = COL.white; accent = COL.blue;
      t = smooth(0.090, 0.096, z) * (1 - smooth(0.110, 0.116, z));
      if (z < 0.008) { base = COL.dark; accent = COL.dark; }
    } else if (name === "Link1") {
      base = COL.white; accent = COL.blue;
      t = smooth(-0.004, 0.010, z);
    } else if (name === "Link2") {
      base = COL.blue; accent = COL.blue;
    } else if (name === "Link3") {
      base = COL.white; accent = COL.white;
      // 靠近手腕的一端有一点灰
      t = smooth(-0.34, -0.37, x) * 0.8;
      accent = COL.steel;
    } else if (name === "Link4") {
      base = COL.white; accent = COL.blue;
      t = smooth(0.012, 0.020, z) * (1 - smooth(0.030, 0.036, z));
    } else if (name === "Link5") {
      base = COL.white; accent = COL.blue;
      t = smooth(0.016, 0.026, z);
    } else {
      base = COL.white; accent = COL.steel;
      t = 1 - smooth(-0.012, -0.004, z);
    }
    c.copy(base).lerp(accent, t);
    colors[i*3] = c.r; colors[i*3+1] = c.g; colors[i*3+2] = c.b;
  }
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  return geo;
}

const FILES = ["base_link", "Link1", "Link2", "Link3", "Link4", "Link5", "Link6"];

async function buildRobot() {
  for (let i = 0; i < 7; i++) {
    const res = await apiFetch("/static/nova/" + FILES[i] + ".STL");
    if (!res.ok) throw new Error("取不到 " + FILES[i] + ".STL");
    const geo = paintLink(FILES[i], parseSTL(await res.arrayBuffer()));
    const m = new THREE.Mesh(geo, linkMat);
    m.castShadow = true; m.receiveShadow = true;
    m.matrixAutoUpdate = true;
    robot.add(m);
    linkMeshes.push(m);
  }
  linkMeshes[6].add(buildHand());
}

// ---------------------------------------------------------------- 灵巧手
const fingerChains = [];
let penHeld = null;               // 手里的笔杆（拳握式握笔可视化，buildHand 里建）

function phalanx(len, r0, r1, mat) {
  const g = new THREE.CylinderGeometry(r1, r0, len, 16);
  const m = mesh(g, mat);
  m.rotation.x = Math.PI / 2;
  m.position.z = len / 2;
  return m;
}

function buildHand() {
  const hand = new THREE.Group();
  hand.name = "LG-603";

  // 法兰 + 黑色腕部
  const flange = mesh(new THREE.CylinderGeometry(0.036, 0.036, 0.008, 32), MAT.steel);
  flange.rotation.x = Math.PI / 2; flange.position.z = 0.004; hand.add(flange);
  const wrist = mesh(new THREE.CylinderGeometry(0.031, 0.034, 0.040, 28), MAT.dark);
  wrist.rotation.x = Math.PI / 2; wrist.position.z = 0.028; hand.add(wrist);

  // 掌：把胶囊压扁
  const palm = mesh(new THREE.CapsuleGeometry(0.023, 0.050, 10, 24), MAT.white);
  palm.scale.set(1.65, 1.0, 0.62);
  palm.rotation.x = Math.PI / 2;
  palm.position.set(0, 0, 0.078);
  hand.add(palm);

  // 掌背的黑色腱鞘
  const back = mesh(new THREE.BoxGeometry(0.060, 0.010, 0.040), MAT.dark);
  back.position.set(0, -0.016, 0.076);
  hand.add(back);

  const xs = [-0.030, -0.010, 0.010, 0.030];
  for (let i = 0; i < 4; i++) {
    const base = new THREE.Group();
    base.position.set(xs[i], 0, 0.108);
    hand.add(base);

    const knuckle = mesh(new THREE.SphereGeometry(0.0095, 14, 10), MAT.dark);
    base.add(knuckle);

    const seg1 = new THREE.Group(); base.add(seg1);
    seg1.add(phalanx(0.030, 0.0085, 0.0078, MAT.steel));
    const j2 = new THREE.Group(); j2.position.z = 0.031; seg1.add(j2);
    j2.add(mesh(new THREE.SphereGeometry(0.0082, 12, 9), MAT.dark));
    j2.add(phalanx(0.024, 0.0076, 0.0070, MAT.steel));
    const j3 = new THREE.Group(); j3.position.z = 0.025; j2.add(j3);
    j3.add(mesh(new THREE.SphereGeometry(0.0076, 12, 9), MAT.dark));
    j3.add(phalanx(0.019, 0.0070, 0.0060, MAT.steel));
    const pad = mesh(new THREE.SphereGeometry(0.0072, 12, 9), MAT.dark);
    pad.position.z = 0.020; pad.scale.set(1, 0.8, 1.2); j3.add(pad);

    fingerChains.push({ seg1, j2, j3, idx: i });
  }

  // 拇指：从掌侧斜着出去
  const thumb = new THREE.Group();
  thumb.position.set(-0.040, 0.002, 0.052);
  thumb.rotation.set(0.35, -0.55, 0);
  hand.add(thumb);
  thumb.add(mesh(new THREE.SphereGeometry(0.011, 14, 10), MAT.dark));
  const t1 = new THREE.Group(); thumb.add(t1);
  t1.add(phalanx(0.030, 0.0105, 0.0095, MAT.white));
  const tj = new THREE.Group(); tj.position.z = 0.031; t1.add(tj);
  tj.add(mesh(new THREE.SphereGeometry(0.0095, 12, 9), MAT.dark));
  tj.add(phalanx(0.024, 0.0090, 0.0078, MAT.steel));
  const tp = mesh(new THREE.SphereGeometry(0.0082, 12, 9), MAT.dark);
  tp.position.z = 0.026; tp.scale.set(1, 0.85, 1.15); tj.add(tp);
  fingerChains.push({ seg1: t1, j2: tj, j3: null, idx: 4 });

  hand.userData.back = back;

  // 笔自身 +Z 从尾端指向笔尖。握法只变换这个子模型，不旋转法兰或修改 TCP。
  const pen = new THREE.Group();
  pen.name = "pen";
  const shaft = mesh(new THREE.CylinderGeometry(0.004, 0.004, 0.150, 20), MAT.white);
  shaft.rotation.x = Math.PI / 2;          // 轴向 y → z
  shaft.position.z = 0.075;
  pen.add(shaft);
  const tip = mesh(new THREE.ConeGeometry(0.0045, 0.028, 16), MAT.dark);
  tip.rotation.x = Math.PI / 2;            // 锥尖朝 +z（指向纸面）
  tip.position.z = 0.164;
  pen.add(tip);
  setGripView(pen, "little");
  pen.visible = false;
  hand.add(pen);
  penHeld = pen;
  return hand;
}

const gripDirection = new THREE.Vector3();
function setGripView(pen, mode) {
  // 四指沿局部 X 排列、向 -Y 卷曲。用拳心作支点，不用历史姿态强制朝下。
  const sign = mode === "little" ? 1 : -1;
  if (mode === "axial") pen.position.set(-0.006, 0, 0.075);
  else pen.position.set(-sign * 0.070, -0.023, 0.102);
  pen.rotation.y = mode === "axial" ? 0 : sign * Math.PI / 2;
  pen.userData.gripView = mode;
}

function updateHand() {
  const mode = $("gripView")?.value || "little";
  const curl4 = Math.min(...handCurl.slice(0, 4));
  // 只在显示层将四指收成包住笔管的弧形；拇指从食指外侧兜向掌心。
  const wrap = mode === "axial" ? 0 : THREE.MathUtils.smoothstep(curl4, 0.55, 0.95);
  for (const f of fingerChains) {
    const c = handCurl[f.idx] || 0;
    if (f.j3) {
      f.seg1.rotation.x = 0.12 + c * (0.95 - 0.20 * wrap);
      f.j2.rotation.x = 0.10 + c * (1.05 + 0.40 * wrap);
      f.j3.rotation.x = 0.08 + c * (0.85 + 0.38 * wrap);
    } else {
      const oppose = wrap * THREE.MathUtils.smoothstep(c, 0, 0.4);
      f.seg1.parent.rotation.set(0.35, -0.55 + 0.40 * oppose, 0);
      f.seg1.rotation.x = THREE.MathUtils.lerp(0.12 + c * 0.95, 0.16, oppose);
      f.j2.rotation.set(THREE.MathUtils.lerp(0.10 + c * 1.05, 0.44, oppose), 0.25 * oppose, 0);
    }
  }
  // 拳握 = 握笔：四指（idx 0~3）全都卷过半就亮出笔杆，张手就收起。
  // 旧粉线是配置偏移而非实测笔杆，仅在旧模型中叠加。
  if (penHeld) {
    const held = curl4 > 0.55;
    penHeld.visible = held;
    if (penHeld.userData.gripView !== mode) setGripView(penHeld, mode);
    if (PAD.penLine) PAD.penLine.visible = held && mode === "axial";
    const badge = $("gripViewTilt");
    if (badge) {
      // linkMeshes[6] 的旋转已在基座系中；不带场景相机和 world 的显示旋转。
      gripDirection.set(0, 0, 1).applyQuaternion(penHeld.quaternion)
        .applyQuaternion(linkMeshes[6].quaternion);
      const tilt = Math.acos(THREE.MathUtils.clamp(-gripDirection.z, -1, 1)) * 180 / Math.PI;
      const text = (held ? "模型笔尖朝向与向下夹角 " + tilt.toFixed(1) + "°" : "未握拳 · 笔杆隐藏")
        + " · 仅示意，不参与记角";
      if (badge.textContent !== text) badge.textContent = text;
    }
  }
}

// ---------------------------------------------------------------- 碰撞代理可视化
let proxyLines = null;
function buildProxyLines() {
  const verts = [];
  for (const link of PROXIES) {
    for (const c of link.capsules) verts.push(c[0], c[1], c[2], c[3], c[4], c[5]);
  }
  for (const c of TOOLCAPS) verts.push(c[0][0], c[0][1], c[0][2], c[1][0], c[1][1], c[1][2]);
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(verts, 3));
  const m = new THREE.LineBasicMaterial({ color: 0x54e6ff, transparent: true, opacity: 0.55 });
  proxyLines = new THREE.LineSegments(g, m);
  proxyLines.visible = false;
  world.add(proxyLines);
}

// 最近的一对：红线 + 两个小球
const nearGroup = new THREE.Group();
world.add(nearGroup);
const nearGeo = new THREE.BufferGeometry();
nearGeo.setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0, 0, 0, 0], 3));
const nearLine = new THREE.Line(nearGeo,
  new THREE.LineBasicMaterial({ color: 0xff5a5a }));
const nearBallA = mesh(new THREE.SphereGeometry(0.012, 14, 10),
  new THREE.MeshBasicMaterial({ color: 0xff5a5a }), false);
const nearBallB = nearBallA.clone();
nearGroup.add(nearLine, nearBallA, nearBallB);
nearGroup.visible = false;

// ---------------------------------------------------------------- 安全计算
function worldCapsules(q) {
  const F = linkFrames(q);
  const out = [];
  for (let i = 0; i < PROXIES.length; i++) {
    const p = F[i].p, R = F[i].R;
    for (const c of PROXIES[i].capsules) {
      out.push({
        index: i, link: PROXIES[i].name,
        a: add3(p, mv(R, [c[0], c[1], c[2]])),
        b: add3(p, mv(R, [c[3], c[4], c[5]])),
        r: c[6],
      });
    }
  }
  const p6 = F[6].p, R6 = F[6].R;
  for (const c of TOOLCAPS) {
    out.push({
      index: 6, link: "灵巧手",
      a: add3(p6, mv(R6, c[0])),
      b: add3(p6, mv(R6, c[1])),
      r: c[2],
    });
  }
  return out;
}

function sub3(a, b) { return [a[0]-b[0], a[1]-b[1], a[2]-b[2]]; }
function dot3(a, b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
function len3(a) { return Math.sqrt(dot3(a, a)); }

function segSeg(p1, q1, p2, q2) {
  const d1 = sub3(q1, p1), d2 = sub3(q2, p2), r = sub3(p1, p2);
  const a = dot3(d1, d1), e = dot3(d2, d2), f = dot3(d2, r);
  const eps = 1e-12;
  let s = 0, t = 0;
  if (a <= eps && e <= eps) return len3(r);
  if (a <= eps) {
    s = 0; t = Math.min(1, Math.max(0, f / e));
  } else {
    const c = dot3(d1, r);
    if (e <= eps) {
      t = 0; s = Math.min(1, Math.max(0, -c / a));
    } else {
      const b = dot3(d1, d2);
      const den = a * e - b * b;
      s = den > eps ? Math.min(1, Math.max(0, (b * f - c * e) / den)) : 0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = Math.min(1, Math.max(0, -c / a)); }
      else if (t > 1) { t = 1; s = Math.min(1, Math.max(0, (b - c) / a)); }
    }
  }
  const c1 = [p1[0] + d1[0]*s, p1[1] + d1[1]*s, p1[2] + d1[2]*s];
  const c2 = [p2[0] + d2[0]*t, p2[1] + d2[1]*t, p2[2] + d2[2]*t];
  return { d: len3(sub3(c1, c2)), a: c1, b: c2 };
}

function pointBoxDist(p, center, size, out) {
  const dx = Math.max(Math.abs(p[0]-center[0]) - size[0]/2, 0);
  const dy = Math.max(Math.abs(p[1]-center[1]) - size[1]/2, 0);
  const dz = Math.max(Math.abs(p[2]-center[2]) - size[2]/2, 0);
  out[0] = p[0]; out[1] = p[1]; out[2] = p[2];
  return Math.sqrt(dx*dx + dy*dy + dz*dz);
}
const _tmpP = [0, 0, 0];

function capsuleBox(cap, box) {
  let best = 1e9, bp = null;
  for (let k = 0; k < 5; k++) {
    const t = k / 4;
    const p = [cap.a[0] + (cap.b[0]-cap.a[0])*t,
               cap.a[1] + (cap.b[1]-cap.a[1])*t,
               cap.a[2] + (cap.b[2]-cap.a[2])*t];
    const d = pointBoxDist(p, box.center, box.size, _tmpP);
    if (d < best) { best = d; bp = p; }
  }
  return { d: best - cap.r, p: bp };
}

function planeDist(cap, z) {
  return Math.min(cap.a[2], cap.b[2]) - z - cap.r;
}

/** 当前姿态下，机械臂与工位/自身的最小间距。 */
function evaluate(q) {
  const caps = worldCapsules(q);
  let best = 1e9, pair = ["", ""], bestA = null, bestB = null;
  let humanBest = 1e9;

  const obstacles = (CELL.obstacles || []);
  const human = CELL.human ? CELL.human.capsules : [];

  for (const cap of caps) {
    for (const ob of obstacles) {
      if (ob.type === "box") {
        const hit = capsuleBox(cap, ob);
        if (hit.d < best) {
          best = hit.d; pair = [cap.link, ob.name]; bestA = hit.p;
          const qp = hit.p, c = ob.center, s = ob.size;
          bestB = [Math.min(c[0]+s[0]/2, Math.max(c[0]-s[0]/2, qp[0])),
                   Math.min(c[1]+s[1]/2, Math.max(c[1]-s[1]/2, qp[1])),
                   Math.min(c[2]+s[2]/2, Math.max(c[2]-s[2]/2, qp[2]))];
        }
      } else if (ob.type === "cylinder") {
        const oc = { a: ob.base, b: [ob.base[0], ob.base[1], ob.base[2] + ob.height], r: ob.radius };
        const hit = segSeg(cap.a, cap.b, oc.a, oc.b);
        const d = hit.d - cap.r - oc.r;
        if (d < best) { best = d; pair = [cap.link, ob.name]; bestA = hit.a; bestB = hit.b; }
      }
    }
    for (let i = 0; i < human.length; i++) {
      const hc = human[i];
      const hit = segSeg(cap.a, cap.b, hc[0], hc[1]);
      const d = hit.d - cap.r - hc[2];
      if (d < humanBest) humanBest = d;
      if (d < best) { best = d; pair = [cap.link, "操作员"]; bestA = hit.a; bestB = hit.b; }
    }
    // 底座和肩柱贴着安装面，胶囊又外扩，算桌面会得到恒定假告警，跳过
    if (cap.link !== "base_link" && cap.link !== "Link1") {
      let d = planeDist(cap, CELL.table_top || 0);
      if (d < best) { best = d; pair = [cap.link, "桌面"]; bestA = null; }
      d = planeDist(cap, CELL.floor_z);
      if (d < best) { best = d; pair = [cap.link, "地面"]; bestA = null; }
    }
  }

  // 自碰撞：只查隔了两段以上的连杆
  for (let i = 0; i < caps.length; i++) {
    for (let j = i + 1; j < caps.length; j++) {
      if (Math.abs(caps[i].index - caps[j].index) <= 2) continue;
      const hit = segSeg(caps[i].a, caps[i].b, caps[j].a, caps[j].b);
      const d = hit.d - caps[i].r - caps[j].r;
      if (d < best) {
        best = d; pair = [caps[i].link, caps[j].link];
        bestA = hit.a; bestB = hit.b;
      }
    }
  }
  return { min: best, pair, human: humanBest, a: bestA, b: bestB, caps };
}

// ---------------------------------------------------------------- 渲染循环
let last = performance.now(), acc = 0, frames = 0;
let safety = null, safetyAt = 0;

let resizeQueued = false;
function resize() {
  resizeQueued = false;
  const w = stage.clientWidth, h = stage.clientHeight;
  if (!w || !h) return;
  const size = renderer.getSize(new THREE.Vector2());
  if (size.x === w && size.y === h) return;
  renderer.setSize(w, h);
  camera.aspect = w / Math.max(1, h);
  camera.updateProjectionMatrix();
}
function queueResize() {
  if (resizeQueued) return;
  resizeQueued = true;
  requestAnimationFrame(resize);
}
new ResizeObserver(queueResize).observe(stage);

function updateRobot() {
  const F = linkFrames(joints);
  for (let i = 0; i < 7; i++) {
    const m4 = toMatrix4(F[i]);
    linkMeshes[i].position.setFromMatrixPosition(m4);
    linkMeshes[i].quaternion.setFromRotationMatrix(m4);
  }
  updateHand();
}

function updateProxyLines(caps) {
  if (!proxyLines) return;
  const arr = proxyLines.geometry.attributes.position.array;
  let k = 0;
  for (const c of caps) {
    arr[k++] = c.a[0]; arr[k++] = c.a[1]; arr[k++] = c.a[2];
    arr[k++] = c.b[0]; arr[k++] = c.b[1]; arr[k++] = c.b[2];
  }
  proxyLines.geometry.attributes.position.needsUpdate = true;
}

function updateNearMarker(ev) {
  if (!ev || !ev.a || !ev.b || ev.min > 0.35) { nearGroup.visible = false; return; }
  nearGroup.visible = true;
  const arr = nearLine.geometry.attributes.position.array;
  arr[0] = ev.a[0]; arr[1] = ev.a[1]; arr[2] = ev.a[2];
  arr[3] = ev.b[0]; arr[4] = ev.b[1]; arr[5] = ev.b[2];
  nearLine.geometry.attributes.position.needsUpdate = true;
  nearBallA.position.set(ev.a[0], ev.a[1], ev.a[2]);
  nearBallB.position.set(ev.b[0], ev.b[1], ev.b[2]);
}

function tick(now) {
  const dt = Math.min(0.05, (now - last) / 1000);
  last = now;

  if (!following) {
    const k = 1 - Math.exp(-dt * 12);
    for (let i = 0; i < 6; i++) joints[i] += (target[i] - joints[i]) * k;
  }
  try {
    updateRobot();
    controls.update();
    renderer.render(scene, camera);
  } catch (err) {
    $("readout").textContent = "渲染错误：" + (err && err.message || err);
    return;
  }

  // 安全评估 8 Hz，够快也不占渲染
  if (now - safetyAt > 120) {
    safetyAt = now;
    safety = evaluate(joints);
    updateHud(safety);
    if (proxyLines && proxyLines.visible) updateProxyLines(safety.caps);
    updateNearMarker(safety);
  }

  acc += dt; frames++;
  if (acc > 0.5) {
    FPS = frames / acc;
    acc = 0; frames = 0;
  }
  updateReadout();
  requestAnimationFrame(tick);
}

// ---------------------------------------------------------------- HUD
function fmtMm(v) {
  if (!isFinite(v)) return "—";
  return (v * 1000).toFixed(0) + " mm";
}
function updateHud(ev) {
  if (!ev) return;
  const mm = ev.min * 1000;
  const el = $("hudDist");
  if (!Number.isFinite(mm)) {
    el.textContent = "—";
    $("hudState").textContent = "无代理";
    $("hudPair").textContent = "缺少用于估算间距的模型";
    $("tagSafe").textContent = "?";
    $("tagSafe").style.background = "";
    $("safeStat").textContent = "未计算";
    $("hudBar").style.width = "0";
    $("sMin").textContent = "—";
    $("sPair").textContent = "—";
    return;
  }
  el.textContent = fmtMm(ev.min);
  const state = ev.min <= 0 ? ["碰撞", "err"] : (mm < TH.safe_mm ? ["危险", "err"]
    : (mm < TH.warn_mm ? ["间距较小", "warn"] : ["模型间距高于阈值", "ok"]));
  $("hudState").textContent = state[0];
  $("hudState").style.color = state[1] === "ok" ? "#4ade80" : (state[1] === "warn" ? "#fbbf24" : "#f87171");
  el.style.color = state[1] === "ok" ? "#4ade80" : (state[1] === "warn" ? "#fbbf24" : "#f87171");
  $("hudPair").textContent = ev.pair[0] + " ↔ " + ev.pair[1];
  const frac = Math.max(0, Math.min(1, mm / (TH.warn_mm * 2)));
  const bar = $("hudBar");
  bar.style.width = (frac * 100).toFixed(0) + "%";
  bar.style.background = state[1] === "ok" ? "#4ade80" : (state[1] === "warn" ? "#fbbf24" : "#f87171");

  $("sMin").textContent = fmtMm(ev.min);
  $("sPair").textContent = ev.pair[0] + " ↔ " + ev.pair[1];
  $("sHuman").textContent = fmtMm(ev.human);

  // 顶栏一个胶囊 + 安全页一个角标，两处都跟着间距走
  if ($("srcBadgeVal")) {
    $("srcBadgeVal").textContent = fmtMm(ev.min);
    $("srcBadgeVal").style.color = state[1] === "ok" ? "#86efac"
      : (state[1] === "warn" ? "#fde68a" : "#fecaca");
  }
  const tag = $("tagSafe");
  if (tag) {
    tag.textContent = state[1] === "ok" ? "估" : (state[1] === "warn" ? "!" : "×");
    tag.className = "n " + (state[1] === "ok" ? "g" : "");
    tag.style.background = state[1] === "ok" ? "#15803d"
      : (state[1] === "warn" ? "#a16207" : "#b91c1c");
  }
  if ($("safeStat")) {
    $("safeStat").textContent = state[0];
    $("safeStat").style.color = el.style.color;
  }

  const ssm = ssmRequired(tcpSpeed);
  $("sSsm").textContent = fmtMm(ssm);
  $("sSpeed").textContent = (tcpSpeed * 1000).toFixed(0) + " mm/s";
  $("sSsm").style.color = ev.human < ssm ? "#f87171" : "#cbd6f0";
}

function ssmRequired(v) {
  // ISO/TS 15066 的简化式：v·t反应 + v²/(2a) + C，参数见 docs / cell.py
  const t = 0.20, a = 3.0, c = 0.10;
  return v * t + (v * v) / (2 * a) + c;
}

function updateCable(c) {
  if (!c || !c.twist_deg) return;
  const lim = Number(c.limit_deg || 360);
  for (const [id, key] of [["tw4", "J4"], ["tw6", "J6"]]) {
    const el = $(id);
    if (!el) continue;
    const v = c.twist_deg[key];
    if (v == null) { el.textContent = "—"; continue; }
    el.textContent = (v >= 0 ? "+" : "") + Number(v).toFixed(0) + "° / ±" + lim.toFixed(0) + "°";
    const frac = Math.min(1, Math.abs(Number(v)) / lim);
    el.style.color = frac > 0.9 ? "#f87171" : (frac > 0.7 ? "#fbbf24" : "#cbd6f0");
  }
  // 顶栏只显示「最糟的那个」，细节在安全页
  const worst = Math.max(Math.abs(Number(c.twist_deg.J4 || 0)),
                         Math.abs(Number(c.twist_deg.J6 || 0)));
  const badge = $("twBadge");
  if (badge) {
    badge.textContent = worst.toFixed(0) + "°";
    badge.style.color = worst / lim > 0.9 ? "#f87171"
                      : (worst / lim > 0.7 ? "#fbbf24" : "#cbd6f0");
  }
}

function updateReadout() {
  const F = linkFrames(joints);
  const p = F[6].p;
  $("readout").textContent =
    "J  " + joints.map(v => (v >= 0 ? " " : "") + v.toFixed(1)).join(" ") + "\n" +
    "XYZ " + [p[0]*1000, p[1]*1000, p[2]*1000].map(v => v.toFixed(0).padStart(5)).join(" ") + "\n" +
    "最小间距 " + fmtMm(safety ? safety.min : NaN) + "  ·  " + (safety ? safety.pair.join(" ↔ ") : "");
}

function poseOf(F) {
  const R = F[6].R;
  const sp = Math.max(-1, Math.min(1, -R[2][0]));
  const p = F[6].p;
  return [p[0]*1000, p[1]*1000, p[2]*1000,
          Math.atan2(R[2][1], R[2][2]) / DEG, Math.asin(sp) / DEG, Math.atan2(R[1][0], R[0][0]) / DEG];
}
function updatePoseTable(pose, fromServer) {
  const rows = [["X","mm",pose[0]],["Y","mm",pose[1]],["Z","mm",pose[2]],
                ["RX","°",pose[3]],["RY","°",pose[4]],["RZ","°",pose[5]]];
  $("pose").innerHTML = rows.map(([k,u,v]) =>
    `<tr><td>${k}</td><td>${Number(v).toFixed(1)} ${u}</td></tr>`).join("");
  $("poseSrc").textContent = fromServer ? "来自真机 30004" : "模型正解（与真机差 ~1.6 mm）";
}

// ---------------------------------------------------------------- 保存的姿态
let savedPoses = [];
let savingPose = false;

/** 「当前姿态」指哪个：跟随时是真机实测角，手动 / 仿真时是滑块上正在摆的那个。 */
function poseToSave() {
  const src = (following && live) ? joints : target;
  return src.map(v => +Number(v).toFixed(2));
}

function renderSavedPoses() {
  $("poseCount").textContent = savedPoses.length + " 个";
  const box = $("savedPoses");
  box.innerHTML = "";
  if (!savedPoses.length) {
    const span = document.createElement("span");
    span.className = "empty";
    span.textContent = "还没有保存过姿态：把臂摆到想要的位置，点「保存当前姿态」。";
    box.appendChild(span);
    return;
  }
  savedPoses.forEach(p => {
    const chip = document.createElement("span");
    chip.className = "chip";
    const open = document.createElement("button");
    open.textContent = p.name;
    open.title = "回填到滑块：J " + (p.joints || []).map(v => Number(v).toFixed(1)).join(" / ")
      + "\n末端 " + (p.pose || []).map(v => Number(v).toFixed(0)).join(", ");
    open.onclick = () => recallPose(p);
    const del = document.createElement("button");
    del.className = "del";
    del.textContent = "×";
    del.title = "删除「" + p.name + "」";
    del.onclick = () => removeSavedPose(p.name);
    chip.appendChild(open);
    chip.appendChild(del);
    box.appendChild(chip);
  });
}

async function loadSavedPoses(announce) {
  try {
    const j = await (await apiFetch("/arm/poses")).json();
    savedPoses = j.poses || [];
    $("posePath").textContent = j.path || "—";
    $("posePath").title = j.path || "";
    renderSavedPoses();
    if (announce) {
      $("saveMsg").textContent = "已重新读取：" + savedPoses.length + " 个姿态";
      $("saveMsg").style.color = "";
    }
  } catch (e) {
    savedPoses = [];
    renderSavedPoses();
    $("saveMsg").textContent = "读不到姿态文件（服务没起来？）";
    $("saveMsg").style.color = "#fca5a5";
  }
}

async function savePose() {
  if (savingPose) return;
  savingPose = true;
  const btn = $("btnSavePose");
  btn.disabled = true;
  const name = ($("poseName").value || "").trim();
  const values = poseToSave();
  const fromRobot = following && live;
  $("saveMsg").textContent = "保存中…";
  $("saveMsg").style.color = "";
  try {
    const r = await apiFetch("/arm/poses", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ name: name, joints: values,
                             source: fromRobot ? "robot" : "model" }),
    });
    const j = await r.json();
    if (!j.ok) {
      $("saveMsg").textContent = "保存失败：" + (j.error || "未知错误");
      $("saveMsg").style.color = "#fca5a5";
      return;
    }
    savedPoses = j.poses || savedPoses;
    renderSavedPoses();
    $("poseName").value = "";
    const p = j.pose || {};
    $("saveMsg").textContent = (j.replaced ? "已更新「" : "已保存「") + (p.name || name) + "」："
      + (p.joints || values).map(v => Number(v).toFixed(1)).join(" / ")
      + (fromRobot ? "（真机实测）" : "（滑块）")
      + (j.clamped ? "；有角度被限位夹过" : "");
    $("saveMsg").style.color = "#86efac";
  } catch (e) {
    $("saveMsg").textContent = "请求失败：" + ((e && e.message) || e);
    $("saveMsg").style.color = "#fca5a5";
  } finally {
    savingPose = false;
    btn.disabled = false;
  }
}

function recallPose(p) {
  setFollow(false);
  target = (p.joints || []).slice();
  syncSliders();
  checkedPath = null;
  $("btnDockSend").disabled = true;
  setDockResTarget().textContent = "已回填「" + p.name + "」，先校验到当前姿态";
  setDockResTarget().style.color = "";
  $("saveMsg").textContent = "已回填「" + p.name + "」到滑块（J "
    + (p.joints || []).map(v => Number(v).toFixed(1)).join(" / ") + "）";
  $("saveMsg").style.color = "#86efac";
}

async function removeSavedPose(name) {
  if (!confirm("删除保存的姿态「" + name + "」？姿态文件里也会删掉。")) return;
  try {
    const j = await (await apiFetch("/arm/poses/delete", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ name: name }),
    })).json();
    if (!j.ok) {
      $("saveMsg").textContent = "删除失败：" + (j.error || "未知错误");
      $("saveMsg").style.color = "#fca5a5";
      return;
    }
    savedPoses = j.poses || [];
    renderSavedPoses();
    $("saveMsg").textContent = "已删除「" + name + "」";
    $("saveMsg").style.color = "";
  } catch (e) {
    $("saveMsg").textContent = "请求失败：" + ((e && e.message) || e);
    $("saveMsg").style.color = "#fca5a5";
  }
}

// ---------------------------------------------------------------- UI
const POSES = {
  home:  [0, 0, 0, 0, 0, 0],
  ready: [0, -25, -40, 0, 65, 0],
  reach: [0, -60, -55, 0, 20, 0],
  side:  [80, -35, -50, 0, 60, 0],
  fold:  [0, -60, -120, 120, 80, 0],
};

function buildJoints() {
  const box = $("joints");
  box.innerHTML = "";
  for (let i = 0; i < 6; i++) {
    const lim = MODEL.limits[i];
    const row = document.createElement("div");
    row.className = "joint";
    row.innerHTML = `<b>${MODEL.names[i]}</b>
      <input type="range" min="${lim[0]}" max="${lim[1]}" step="0.5" value="${target[i]}" data-i="${i}">
      <output>${target[i].toFixed(1)}°</output>`;
    box.appendChild(row);
    row.querySelector("input").addEventListener("input", (e) => {
      if (following) setFollow(false);
      target[i] = parseFloat(e.target.value);
      row.querySelector("output").textContent = target[i].toFixed(1) + "°";
      checkedPath = null;
      $("btnDockSend").disabled = true;
      setDockResTarget().textContent = "姿态变了，先重新校验";
    });
  }
}

function syncSliders() {
  document.querySelectorAll("#joints input").forEach((input, i) => {
    input.value = target[i];
    input.parentElement.querySelector("output").textContent = Number(target[i]).toFixed(1) + "°";
  });
}

let ARM_IP = "";

function sayChanged(el, text) {
  if (el && el.textContent !== text) el.textContent = text;
}

function handSource(s) {
  const match = /^总线 \/state（(sim|handsim|can)）$/.exec(s?.hand?.source || "");
  return match ? (match[1] === "can" ? "real" : "sim") : "unknown";
}

function targetIssue(s, needsHand = false, needsArm = true) {
  if (simTransition) return SIM_MODE ? simTransition : "正在切换机械臂来源，请等待新反馈。";
  if (SIM_MODE && !simSession) return simIssue || "拟真实例尚未就绪。";
  if (needsArm) {
    if (!s || typeof s.sim !== "boolean") return "机械臂来源未知，请先确认连接和反馈。";
    if (s.sim !== SIM_MODE) return SIM_MODE
      ? "当前机械臂通路不在拟真环境，操作已拒绝。请去「开始练习」确认接入。"
      : "当前机械臂通路是拟真，操作已拒绝。请去拟真工作台，或明确重连真机。";
    if (s.online !== true || s.pose_source !== "robot") return "机械臂没有最新反馈，只能预览。";
  }
  if (needsHand) {
    const h = handSource(s);
    if (h === "unknown") return "灵巧手来源未知，涉及摆手的操作已拒绝。";
    if (SIM_MODE && h !== "sim") return "灵巧手仍是实体 CAN 手，拟真工作台不会摆动它。";
  }
  return "";
}

function reportTargetIssue(msg, statusId) {
  setDockRes(msg, "#fca5a5");
  const el = statusId && $(statusId);
  if (el) { sayChanged(el, msg); el.style.color = "#fca5a5"; }
}

async function readArmStatus() {
  if (SIM_MODE && (!simSession || simTransition)) return null;
  const session = simSession;
  const seq = ++armStatusSeq;
  let s = null;
  try {
    const r = await apiFetch("/arm/state", { cache: "no-store", signal: AbortSignal.timeout(1500) });
    const j = await r.json();
    if (r.ok && j.ok) s = j;
  } catch (e) { /* 超时或读失败时，来源和使能都不能沿用旧值。 */ }
  if (seq < armStatusApplied || session !== simSession || (SIM_MODE && simTransition)) return null;
  armStatusApplied = seq;
  const prev = armState;
  armState = s;
  armSim = typeof s?.sim === "boolean" ? s.sim : null;
  if (armSim !== null) lastConfirmedArmSim = armSim;
  live = s?.online === true && s.pose_source === "robot" && Array.isArray(s.joints);
  armEnabled = live && s.enabled === true;
  armModeName = live ? (s.mode_name || "") : "";
  if (s && !s.sim && s.ip) ARM_IP = s.ip;
  appArmError = s?.error || "";
  armSpeedScaling = live ? Number(s.speed_scaling || 0) : 0;
  armDragging = live && s.mode === 6;
  tcpSpeed = live ? (s.tcp_speed_m_s || 0) : 0;
  if (prev && ((prev.online && !live) || prev.sim !== armSim || prev.ip !== s?.ip
      || handSource(prev) !== handSource(s))) {
    padDropPlan(); checkedPath = null; REC.previewed = false; ACT_PREVIEW = false;
    setDockRes("设备状态有变化，请重新预览或检查当前任务。", "#fde68a");
  }
  renderSource(); updateEnableUI(); syncDock(); wizRender();
  return s;
}

// 普通操作要求本页目标与新反馈吻合。真实设备确认后再读一次，避免使用弹窗前的状态。
async function askReal(tip, statusId, { hand = false, arm = true, enabled = false, force = false } = {}) {
  const stoppedAt = stopVersion;
  let s = await readArmStatus();
  const issue = () => stopBusy || stoppedAt !== stopVersion ? "已请求停止，请重新检查任务。"
    : (targetIssue(s, hand, arm) || (enabled && !s?.enabled ? "机械臂未就绪，请先上使能。" : ""));
  let why = issue();
  if (why) { reportTargetIssue(why, statusId); return false; }
  if (force || (tip && ((arm && !SIM_MODE) || (hand && handSource(s) === "real")))) {
    if (!confirm(tip)) return false;
    s = await readArmStatus(); why = issue();
    if (why) { reportTargetIssue(why, statusId); return false; }
  }
  return true;
}

function renderSource() {
  const b = $("src");
  const kind = armSim === true ? "拟真" : (armSim === false ? "真机" : "来源未知");
  const label = simTransition || (SIM_MODE && !simSession ? "拟真：不可用" : "") || (!armState ? "机械臂：状态未知" : "机械臂：" + kind
    + (live ? " · 反馈在线" : " · 无新反馈"));
  b.className = "badge " + (!live ? "warn" : (armSim === true ? "sim" : (armSim === false ? "live" : "warn")));
  sayChanged(b, label);
  b.title = appArmError || "点击切换跟随设备反馈和本地摆模型";
  b.setAttribute("aria-pressed", String(following));
  sayChanged($("followLabel"), live && following && !PAD.playing ? "画面：跟随反馈" : "画面：本地模型");
  sayChanged($("mode"), live ? (armModeName || "模式未知") : "等待设备反馈");
  const kindHand = handSource(armState);
  const h = armState?.hand;
  if (Array.isArray(h?.curl) && h.curl.length === 5) handCurl = h.curl;
  sayChanged($("handBadge"), kindHand === "unknown" ? "来源未知"
    : ((kindHand === "sim" ? "模拟总线" : "实体 CAN") + " · " + (h.shape || "无读值")));
  sayChanged($("sourceNotice"), simIssue || targetIssue(armState)
    || "预览和播放只改变模型。执行前请核对设备与工作区。");
}

function setFollow(on) {
  following = on;
  renderSource();
}

function updateEnableUI() {
  const blocked = !!targetIssue(armState) || stopBusy;
  $("enDot").className = "dot " + (!live ? "" : (armEnabled ? "ok" : "warn"));
  sayChanged($("enText"), !live ? "使能状态未知" : (armEnabled ? "已使能" : "未使能"));
  sayChanged($("enMode"), live ? (armModeName || "—") : "—");
  $("enSpeedNow").textContent = live ? (Number(armSpeedScaling).toFixed(0) + " %") : "—";
  $("btnEnable").disabled = armBusy || blocked || armEnabled;
  $("btnDisable").disabled = armBusy || blocked || !armEnabled;
  $("enSpeed").disabled = armBusy;
  $("btnTeachDrag").disabled = $("btnDrag").disabled = armBusy || blocked || (!armEnabled && !armDragging);
  $("btnDrag").textContent = armDragging ? "退出拖动（保持姿态）" : "拖动示教";
  $("dragDot").className = "dot " + (live && armDragging ? "ok" : "");
  sayChanged($("dragText"), !live ? "状态未知" : (armDragging ? "拖动中" : "未进入拖动"));
  $("dragText").style.color = live && armDragging ? "#86efac" : "";
  if (SIM_MODE) teachSimRender();
}

async function stopArmMotion() {
  if (stopBusy) return;
  const el = $("stopStatus");
  if ((SIM_MODE && !simSession) || simTransition || (lastConfirmedArmSim !== null && lastConfirmedArmSim !== SIM_MODE) || (SIM_MODE && lastConfirmedArmSim !== true)) {
    sayChanged(el, "未发送停止：本页目标与当前通路未确认一致。请到对应工作台；如有危险请使用物理急停。");
    return;
  }
  stopBusy = true; stopVersion++;
  $("btnArmStop").disabled = true;
  padDropPlan(); checkedPath = null; REC.previewed = false; ACT_PREVIEW = false;
  updateEnableUI(); syncDock();
  sayChanged(el, "正在请求停止机械臂运动…");
  try {
    const r = await apiFetch("/arm/stop", { method: "POST", headers: { "Content-Type": "application/json" },
      body: "{}", signal: AbortSignal.timeout(12000) });
    const j = await r.json();
    if (!r.ok || !j.ok) throw new Error(j.error || j.reason || ("HTTP " + r.status));
    sayChanged(el, j.stopped_confirmed === true
      ? "最新设备反馈已确认机械臂空闲。"
      : "停止请求已返回，实际是否停稳须核对反馈；紧急情况请使用物理急停。");
  } catch (e) {
    sayChanged(el, "停止未获确认：" + e.message + "。如有危险请使用物理急停。");
  } finally {
    stopBusy = false; $("btnArmStop").disabled = false;
    updateEnableUI(); syncDock(); poll();
  }
}

async function setArmDrag(on) {
  if (!await askReal(on ? "即将进入拖动示教：电机变柔顺。确认周围没人、线缆没有夹住？" : null, "enMsg")) return;
  armBusy = true;
  updateEnableUI();
  $("dragText").textContent = on ? "进入中…" : "退出中…";
  try {
    const r = await apiFetch("/arm/drag", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ on: !!on }),
    });
    const j = await r.json();
    if (j.ok) {
      armDragging = !!on;
      $("dragText").textContent = on
        ? (SIM_MODE ? "已进入模拟拖动；确定纸角请使用写字流程里的移动按钮" : "已进入拖动示教，现在用手掰")
        : "已退出，姿态保持" + (j.mode_name ? "（" + j.mode_name + "）" : "");
      $("dragText").style.color = "#86efac";
      armModeName = j.mode_name || armModeName;
    } else {
      $("dragText").textContent = "失败：" + (j.error || "未知错误");
      $("dragText").style.color = "#fca5a5";
    }
  } catch (e) {
    $("dragText").textContent = "请求失败：" + ((e && e.message) || e);
    $("dragText").style.color = "#fca5a5";
  } finally {
    armBusy = false;
    updateEnableUI();
    poll();
  }
}

async function setArmEnabled(on) {
  const pct = Math.max(1, Math.min(100, Math.round(Number($("enSpeed").value) || 20)));
  if (!await askReal(on ? "即将上使能：电机通电、抱闸松开。确认工作空间里没有人？" : null, "enMsg")) return;
  armBusy = true;
  updateEnableUI();
  $("enMsg").textContent = on ? "使能中…" : "下使能中…";
  $("enMsg").style.color = "";
  try {
    const r = await apiFetch("/arm/enable", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify(on ? { on: true, speed: pct } : { on: false }),
    });
    const j = await r.json();
    if (j.ok) {
      $("enMsg").textContent = on
        ? ("已使能，速度因子 " + Number(j.speed_scaling || pct).toFixed(0) + " %")
        : "已下使能（抱闸抱住当前位置）";
      $("enMsg").style.color = "#86efac";
      if (!on) {
        checkedPath = null;
        $("btnDockSend").disabled = true;
      }
    } else {
      $("enMsg").textContent = "失败：" + (j.error || "未知错误");
      $("enMsg").style.color = "#fca5a5";
    }
  } catch (e) {
    $("enMsg").textContent = "请求失败：" + ((e && e.message) || e);
    $("enMsg").style.color = "#fca5a5";
  } finally {
    armBusy = false;
    updateEnableUI();
    poll();
  }
}

async function poll() {
  if (pollBusy) return;
  pollBusy = true;
  try {
    const s = await readArmStatus();
    setGhost(live && following && !PAD.playing ? "off" : (PAD.playing ? "dim" : "faint"));
    // 播放期间模型归播放器管，不用设备反馈覆盖动画帧。
    if (s && following && live && !PAD.playing) {
      joints = s.joints.slice(); target = s.joints.slice();
      syncSliders(); updatePoseTable(s.pose, true);
    } else if (!following || !live) {
      updatePoseTable(poseOf(linkFrames(joints)), false);
    }
    if (s?.cable) updateCable(s.cable);
  } finally { pollBusy = false; }
}

function drawTrail(q0, q1) {
  if (trailLine) { world.remove(trailLine); trailLine.geometry.dispose(); trailLine = null; }
  if (!q0 || !q1) return;
  const pts = [];
  const n = 40;
  for (let i = 0; i <= n; i++) {
    const t = i / n;
    const q = q0.map((v, k) => v + (q1[k] - v) * t);
    const p = linkFrames(q)[6].p;
    pts.push(new THREE.Vector3(p[0], p[1], p[2]));
  }
  const g = new THREE.BufferGeometry().setFromPoints(pts);
  trailLine = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0x54e6ff,
    transparent: true, opacity: 0.85 }));
  trailLine.visible = $("cbTrail").checked;
  world.add(trailLine);
}

async function checkPath() {
  const btn = $("btnDockCheck");
  btn.disabled = true; btn.textContent = "校验中…";
  try {
    const r = await apiFetch("/arm/check", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        joints: target.map(v => +v.toFixed(2)),
        from: joints.map(v => +v.toFixed(2)),
      }),
    });
    const j = await r.json();
    if (!j.ok) {
      setDockResTarget().textContent = "校验失败：" + (j.error || "未知");
      setDockResTarget().style.color = "#fca5a5";
      return;
    }
    checkedPath = j.safe ? target.slice() : null;
    const mm = (j.min_m * 1000).toFixed(0);
    const cableNote = (j.cable && j.cable.notes && j.cable.notes.length)
      ? "；" + j.cable.notes.join("；") : "";
    setDockResTarget().textContent = (j.safe
      ? `路径安全：最小 ${mm} mm（${j.pair[0]} ↔ ${j.pair[1]}，${j.samples} 个采样点）`
      : `不通过：最小 ${mm} mm（${j.pair[0]} ↔ ${j.pair[1]}），低于红线`) + cableNote;
    setDockResTarget().style.color = j.safe ? "#86efac" : "#fca5a5";
    if (j.safe && !armEnabled) setDockResTarget().textContent += "；先使能机械臂";
    $("btnDockSend").disabled = !j.safe || !live || !armEnabled;
    drawTrail(joints, j.adjusted_joints || target);
  } catch (e) {
    setDockResTarget().textContent = "请求失败";
  } finally {
    btn.disabled = false; btn.textContent = "校验到当前滑块的路径";
  }
}

async function sendToRobot(force) {
  const warn = force
    ? "⚠ 强制下发（force=true）：会跳过碰撞红线和视觉时效检查，服务端仍会拦手腕超缠、"
      + "未使能、报警、运动中。\n\n确认工作空间里没有人，而且你清楚这条路径的间距？"
    : "真机会按 MovJ 走到这个姿态，确认工作空间里没有人？";
  if (!await askReal(warn, null, { enabled: true, force })) return;
  setDockResTarget().textContent = force ? "强制下发中…" : "下发中…";
  setDockResTarget().style.color = "";
  try {
    const r = await apiFetch("/arm/joints", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ joints: target.map(v => +v.toFixed(2)), apply: true,
                             force: !!force }),
    });
    const j = await r.json();
    const mm = j.clearance && j.clearance.min_m != null
      ? "，路径最小 " + (j.clearance.min_m * 1000).toFixed(0) + " mm" : "";
    setDockResTarget().textContent = j.moved
      ? ((force ? "已强制下发 MovJ（force=true，跳过了红线）" : "已下发 MovJ") + mm)
      : ("未执行：" + (j.reason || j.error || ""));
    setDockResTarget().style.color = j.moved ? "#86efac" : "#fca5a5";
  } catch (e) {
    setDockResTarget().textContent = "请求失败";
  }
}

// ---------------------------------------------------------------- 二维手绘
// strokes = 已提交的笔画（每笔是 [u,v] 数组）；pts = 正在画的那一笔。
// 一次 pointerdown 开一笔，pointerup 提交，笔与笔之间**不连**——连线由服务端按
// 「竖抬 → 空中横移 → 竖落」补出来，那是另一个高度上的事。
const PAD = { canvas: null, ctx: null, strokes: [], pts: [], drawing: false, busy: false,
              speed: 4, steps: null, durationMs: 0, previewed: false,
              kinds: [], tipCount: 0, airLine: null, plan: null, revision: 0, running: false,
              playing: false, progress: 0 };
let padTipLine = null;

/** 已有几笔（正在画的那一笔也算，只要点够了）。 */
function padStrokeCount() {
  return PAD.strokes.length + (PAD.pts.length >= 2 ? 1 : 0);
}

/** 画板上所有已完成的笔画 + 正在画的那一笔。 */
function padAllStrokes() {
  const all = PAD.strokes.map(s => s.slice());
  if (PAD.pts.length >= 2) all.push(PAD.pts.slice());
  return all;
}

/** 清掉「已经画出来的计划」：三维里的线、动画状态、下发按钮的门槛。 */
function padDropPlan() {
  const hadPlan = !!PAD.plan;
  PAD.revision++; PAD.plan = null; WIZ.note3 = null;
  if (hadPlan) {
    $("padStat").textContent = "请重新预览";
    setDockRes("旧预览已作废，请重新预览当前输入。");
    setStep(1); setDockProg(0);
  }
  padClearTip();
  stopTrace();
  PAD.steps = null; PAD.durationMs = 0; PAD.previewed = false;
  PAD.kinds = []; PAD.airLine = null;
  padShowPhysics(null);
  syncDock();
}

/** 物理仿真结果：三个数比一句「成功」有用——峰值接触力 / 稳态拖笔力 / 滑移。 */
function padShowPhysics(phys) {
  const el = $("padPhys");
  if (!el) return;
  if (!phys) { el.textContent = ""; el.style.color = ""; return; }
  const n = (v, unit) => (v == null ? "—" : (Math.round(Number(v) * 100) / 100) + " " + unit);
  const warns = phys.warnings || [];
  el.textContent = "峰值接触力 " + n(phys.peak_contact_n, "N")
    + " · 稳态拖笔力 " + n(phys.steady_force_n, "N")
    + " · 滑移 " + n(phys.slip_mm, "mm")
    + (warns.length ? " · 警告 " + warns.join("；") : "");
  el.style.color = warns.length ? "#fbbf24" : "#86efac";
}

function padInit() {
  const c = $("pad");
  if (!c) return;
  PAD.canvas = c;
  PAD.ctx = c.getContext("2d");
  padRedraw();
  const pos = (e) => {
    const r = c.getBoundingClientRect();
    const x = (e.clientX - r.left) / r.width;
    const y = (e.clientY - r.top) / r.height;
    return [Math.min(1, Math.max(0, x)), Math.min(1, Math.max(0, y))];
  };
  c.addEventListener("pointerdown", (e) => {
    e.preventDefault();
    c.setPointerCapture(e.pointerId);
    padDropPlan();
    PAD.drawing = true;
    PAD.pts = [pos(e)];          // 新的一笔；已提交的笔画留在 PAD.strokes 里
    padRedraw();
  });
  c.addEventListener("pointermove", (e) => {
    if (!PAD.drawing) return;
    const p = pos(e);
    const last = PAD.pts[PAD.pts.length - 1];
    if (last && Math.hypot(p[0]-last[0], p[1]-last[1]) < 0.004) return;
    PAD.pts.push(p);
    padRedraw();
  });
  const end = (e) => {
    if (!PAD.drawing) return;
    PAD.drawing = false;
    if (PAD.pts.length >= 2) {
      PAD.strokes.push(PAD.pts.slice());      // 这一笔画完了，提交
      PAD.pts = [];
      padPlan("preview");
    } else {
      PAD.pts = [];
    }
    padRedraw();
  };
  $("btnPadPoint").onclick = () => {
    if (PAD.drawing) return;
    const fields = [$("padPointX"), $("padPointY")];
    if (fields.some(el => !el.value || !el.checkValidity())) {
      $("padPointStatus").textContent = "请输入 0 到 100 之间的整数。";
      return;
    }
    padDropPlan();
    PAD.pts.push(fields.map(el => Number(el.value) / 100));
    $("padPointStatus").textContent = "这一笔已有 " + PAD.pts.length + " 点。";
    padRedraw();
  };
  $("btnPadStroke").onclick = () => {
    if (PAD.drawing) return;
    if (PAD.pts.length < 2) { $("padPointStatus").textContent = "这一笔至少要有两点。"; return; }
    PAD.strokes.push(PAD.pts); PAD.pts = [];
    $("padPointStatus").textContent = "已记下第 " + PAD.strokes.length + " 笔。";
    padRedraw(); padPlan("preview");
  };
  c.addEventListener("pointerup", end);
  c.addEventListener("pointercancel", end);
  c.addEventListener("pointerleave", end);
  $("btnPadClear").onclick = () => { PAD.strokes = []; PAD.pts = []; padDropPlan();
    padRedraw();
    $("padMsg").textContent = "—"; $("padStat").textContent = "—"; };
  $("btnPadUndo").onclick = () => {
    if (PAD.pts.length >= 2) { PAD.pts = []; }       // 正在画的这一笔先撤掉
    else if (PAD.strokes.length) { PAD.strokes.pop(); }
    else return;
    padDropPlan(); padRedraw();
    if (padAllStrokes().length) padPlan("preview");
    else { $("padStat").textContent = "—"; $("padMsg").textContent = "已撤销，画板空了"; }
  };
  $("btnPadHome").onclick = () => padHome();
  $("btnPadReset").onclick = () => padReset();
  $("btnPadPreview").onclick = () => padPlan("preview");
  $("btnHanziPlan").onclick = () => hanziPlan();
  if ($("btnTeachDrag")) $("btnTeachDrag").onclick = () => teachToggleDrag();
  if (SIM_MODE) {
    $("btnTeachSimTL").onclick = () => teachSimCorner("tl");
    $("btnTeachSimBR").onclick = () => teachSimCorner("br");
  }
  if ($("btnTeachHeight")) $("btnTeachHeight").onclick = () => teachHeight();
  if ($("btnWizSend")) $("btnWizSend").onclick = () => wizSend();
  document.querySelectorAll(".wiz > .wh").forEach((w) => {
    bindDisclosure(w);
  });
  // ?auto=永 —— 载入后自动按这个字走一遍规划，用来远程自检整条链路。
  if (SIM_MODE && $("txtHanzi")) {
    $("txtHanzi").placeholder = "离线示例：十";
    const example = $("btnHanziExample");
    example.hidden = false;
    example.onclick = () => {
      $("txtHanzi").value = "十";
      $("numEm").value = "30";
      padDropPlan();
      $("txtHanzi").focus();
    };
  }
  const autoText = new URLSearchParams(location.search).get("auto");
  if (!SIM_MODE && autoText && $("txtHanzi")) {
    $("txtHanzi").value = autoText;
    setTimeout(() => hanziPlan(), 600);
  }
  if ($("btnTeachCorner")) $("btnTeachCorner").onclick = () => teachCorner();
  if ($("btnTeachSolve")) $("btnTeachSolve").onclick = () => teachSolve();
  if ($("btnTeachClear")) $("btnTeachClear").onclick = () => teachClear();
  if ($("btnTeachApply")) $("btnTeachApply").onclick = () => teachApply();
  if ($("btnTeachForget")) $("btnTeachForget").onclick = () => teachForget();
  if (SIM_MODE) {
    // 对照握姿只留在独立预览；在线拟真用与记角完全相同的小指侧模型。
    for (const id of ["gripView", "btnPenUpright", "btnPenSave", "btnPenSolve", "btnPenTouch",
                      "numTipX", "numTipY", "numTipZ"]) {
      if ($(id)) { $(id).disabled = true; $(id).title = "拟真固定使用小指侧拳握模型，不读取旧轴向标定"; }
    }
    if ($("gripView")) $("gripView").value = "little";
  }
  if ($("btnPenState")) $("btnPenState").onclick = () => penRefresh(true);
  if ($("btnPenGrasp")) $("btnPenGrasp").onclick = () => penGrasp();
  if ($("btnPenUpright")) $("btnPenUpright").onclick = () => penUpright();
  if ($("btnPenTune")) $("btnPenTune").onclick = () => penTune();
  if ($("btnPenSave")) $("btnPenSave").onclick = () => penSave();
  if ($("btnPenTouch")) $("btnPenTouch").onclick = () => penTouch();
  if ($("btnPenClearTouches")) $("btnPenClearTouches").onclick = () => {
    PEN.touches = []; penSay("触点已清空");
  };
  if ($("btnPenSolve")) $("btnPenSolve").onclick = () => penSolve();
  penRefresh(false);
  if ($("txtHanzi")) {
    $("txtHanzi").addEventListener("keydown", (e) => {
      if (e.key === "Enter" && !e.isComposing && e.keyCode !== 229) { e.preventDefault(); hanziPlan(); }
    });
  }
  for (const id of ["txtHanzi", "numEm", "numGap", "cbPadClosed", "cbPadPhysics", "cbHome", "selHandPose", "enSpeed"]) {
    $(id).addEventListener("input", () => padDropPlan());
  }
  document.querySelectorAll("button.cam").forEach((b) => {
    b.onclick = () => setCamPreset(b.dataset.cam);
  });
  $("cbPadPaper").onchange = (e) => {
    if (PAD.paperLine) PAD.paperLine.visible = e.target.checked;
  };
  // 「方向」四选一：替代原来的两个镜像复选框 + 对调按钮
  const replan = () => {
    padDropPlan();
    if (PAD.cfg) { PAD.cfg.mirror = { x: $("cbMirrorX").checked, y: $("cbMirrorY").checked }; }
    buildPaperRegion();
    if (padAllStrokes().length) padPlan("preview");
  };
  document.querySelectorAll("[data-dir]").forEach((b) => {
    b.onclick = () => {
      document.querySelectorAll("[data-dir]").forEach((x) => x.classList.remove("on"));
      b.classList.add("on");
      const d = b.dataset.dir;
      $("cbMirrorX").checked = (d === "x" || d === "xy");
      $("cbMirrorY").checked = (d === "y" || d === "xy");
      $("mirrorStat").textContent = b.textContent;
      replan();
    };
  });
  document.querySelectorAll("button.spd").forEach((b) => {
    b.onclick = () => {
      document.querySelectorAll("button.spd").forEach((x) => x.classList.remove("on"));
      b.classList.add("on");
      PAD.speed = Number(b.dataset.spd) || 0;
      $("spdStat").textContent = b.textContent;
      // 正在播就按新倍速**接着**播（resume），不用再点一次「播放」，
      // 也不会把动画拽回起点
      if (PAD.steps && PAD.playing) startPadPlayback({ resume: true });
      else updatePadSpeedHint();
    };
  });
}

function padClearTip() {
  if (padTipLine) { world.remove(padTipLine); padTipLine.geometry.dispose(); padTipLine = null; }
  if (PAD.ghostLine) { world.remove(PAD.ghostLine); PAD.ghostLine.geometry.dispose(); PAD.ghostLine = null; }
  if (PAD.airLine) { world.remove(PAD.airLine); PAD.airLine.geometry.dispose(); PAD.airLine = null; }
  if (PAD.penLine) { world.remove(PAD.penLine); PAD.penLine.geometry.dispose(); PAD.penLine = null; }
  PAD.tipCount = 0;
}

// 把「笔」画出来：法兰 → 笔尖的一根线，外加指尖的一个小十字。
//
// 为什么一定要画：笔尖那 3 个数是**毫米级的工具系坐标**，正负号错了画面
// 看上去一样（都是一个点），但真机上笔会戳进纸里或者悬在半空。画出这条线，
// 「笔尖在指尖下面还是上面」一眼就能看出来，不用拿臂去试。
function padShowPen(fran, tipTool) {
  if (PAD.penLine) { world.remove(PAD.penLine); PAD.penLine.geometry.dispose(); PAD.penLine = null; }
  if (!fran || !tipTool) return;
  // 工具系 +Z 沿工具轴指向指尖：Δbase = R · tip_tool
  const r = fran.rpy.map((d) => d * Math.PI / 180);
  const cr = Math.cos(r[0]), sr = Math.sin(r[0]);
  const cp = Math.cos(r[1]), sp = Math.sin(r[1]);
  const cy = Math.cos(r[2]), sy = Math.sin(r[2]);
  const R = [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
  const d = [0, 1, 2].map((i) => (R[i][0] * tipTool[0] + R[i][1] * tipTool[1]
    + R[i][2] * tipTool[2]) / 1000);
  const a = new THREE.Vector3(fran.pos[0] / 1000, fran.pos[1] / 1000, fran.pos[2] / 1000);
  const b = new THREE.Vector3(a.x + d[0], a.y + d[1], a.z + d[2]);
  const g = new THREE.BufferGeometry().setFromPoints([a, b]);
  PAD.penLine = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0xff7bd5 }));
  world.add(PAD.penLine);
  PAD.penTip = b;
}

// 纸面区域画进三维场景：画布上的框，在桌面上就是这个矩形
function buildPaperRegion() {
  const cfg = PAD.cfg;
  if (!cfg || !cfg.region) return;
  if (PAD.paperLine) { world.remove(PAD.paperLine); PAD.paperLine.geometry.dispose();
    PAD.paperLine = null; }
  const useQuad = !!(PAD.area && PAD.area.ready && PAD.area.corners
                     && PAD.area.corners.length === 4);
  const [dx, dy, dz] = (useQuad && PAD.area.tip_delta_mm) || [0, 0, 0];
  const z = (useQuad ? PAD.area.flange_z + dz : (cfg.paper_z ?? 250)) / 1000;
  let pts, x0, x1, y0, y1;
  if (useQuad) {
    // 教过的纸是真四边形：可能斜着摆、也可能不在旧矩形的范围里。
    // 还按轴对齐矩形画，框和实际的纸对不上——人对着一块空桌面写字。
    const ring = PAD.area.corners.map((c) =>
      new THREE.Vector3((c[0] + dx) / 1000, (c[1] + dy) / 1000, z));
    pts = ring.concat([ring[0]]);
    x0 = Math.min(...PAD.area.corners.map((c) => c[0]));
    x1 = Math.max(...PAD.area.corners.map((c) => c[0]));
    y0 = Math.min(...PAD.area.corners.map((c) => c[1]));
    y1 = Math.max(...PAD.area.corners.map((c) => c[1]));
  } else {
    [x0, x1] = cfg.region.x;
    [y0, y1] = cfg.region.y;
    pts = [
      new THREE.Vector3(x0 / 1000, y0 / 1000, z),
      new THREE.Vector3(x1 / 1000, y0 / 1000, z),
      new THREE.Vector3(x1 / 1000, y1 / 1000, z),
      new THREE.Vector3(x0 / 1000, y1 / 1000, z),
      new THREE.Vector3(x0 / 1000, y0 / 1000, z),
    ];
  }
  const g = new THREE.BufferGeometry().setFromPoints(pts);
  PAD.paperLine = new THREE.Line(g, new THREE.LineBasicMaterial({
    color: 0x7c5cff, transparent: true, opacity: 0.85 }));
  world.add(PAD.paperLine);

  // 画布左上角在纸面上的真实位置：用一个红球标出来，方便对方向。
  // 教过工作区时直接用教的那个左上角——这才是画布的 (0,0)。
  let cx, cy;
  if (useQuad) {
    cx = pts[0].x;
    cy = pts[0].y;
  } else {
    const mirrorX = $("cbMirrorX") && $("cbMirrorX").checked;
    const mirrorY = $("cbMirrorY") && $("cbMirrorY").checked;
    cx = (mirrorX ? x1 : x0) / 1000;
    cy = (mirrorY ? y0 : y1) / 1000;
  }
  if (PAD.cornerBall) { world.remove(PAD.cornerBall); }
  if (typeof THREE.SphereGeometry === "function") {
    const ball = new THREE.Mesh(
      new THREE.SphereGeometry(0.012, 12, 10),
      new THREE.MeshBasicMaterial({ color: 0xff5a5a }));
    ball.position.set(cx, cy, z);
    PAD.cornerBall = ball;
    world.add(ball);
  } else {
    PAD.cornerAnchor = new THREE.Vector3(cx, cy, z);   // 测试桩没有 Mesh，退化成点
  }
  if (useQuad) {
    const a = PAD.area;
    $("padRegion").textContent = (a.tilted ? "纸面（斜 " + a.skew_deg.toFixed(0) + "°）  "
                                            : "纸面  ")
      + a.width_mm.toFixed(0) + "×" + a.height_mm.toFixed(0) + " mm"
      + "  z=" + (z * 1000).toFixed(1);
  } else {
    $("padRegion").textContent = "x " + x0 + ".." + x1 + "  y " + y0 + ".." + y1
      + "  z=" + (cfg.paper_z || 250);
  }
}

// 画布：纸面网格 + 已画的线 + 反解回来的指尖轨迹（两者应该重合）
function padRedraw() {
  const c = PAD.canvas;
  if (!c || !PAD.ctx) return;
  const W = c.width, H = c.height, g = PAD.ctx;
  g.clearRect(0, 0, W, H);
  // 网格按**纸的真实宽高比**分格：教过工作区之后，画板上的比例要和实际那张纸
  // 对得上，否则「画个圆」到了纸上会变成椭圆。
  let nx = 6, ny = 6;
  if (PAD.area && PAD.area.ready && PAD.area.width_mm > 0 && PAD.area.height_mm > 0) {
    const ratio = PAD.area.width_mm / PAD.area.height_mm;   // 纸的宽/高
    const canvasRatio = W / H;
    if (ratio >= canvasRatio) ny = Math.max(2, Math.round(nx * canvasRatio / ratio));
    else nx = Math.max(2, Math.round(ny * ratio / canvasRatio));
  }
  g.strokeStyle = "#1b2740"; g.lineWidth = 1;
  for (let i = 1; i < nx; i++) {
    const x = W * i / nx;
    g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke();
  }
  for (let i = 1; i < ny; i++) {
    const y = H * i / ny;
    g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke();
  }
  const done = PAD.strokes, live = PAD.pts;
  if (!done.length && live.length < 2) return;
  g.lineJoin = "round"; g.lineCap = "round";
  const drawStroke = (pts, style, width) => {
    if (pts.length < 2) return;
    g.strokeStyle = style; g.lineWidth = width;
    g.beginPath();
    pts.forEach((p, i) => {
      const x = p[0] * W, y = p[1] * H;
      if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
    });
    g.stroke();
  };
  done.forEach((s) => drawStroke(s, "#5b9bff", 2));
  drawStroke(live, "#93c5fd", 2);          // 正在画的那一笔浅一点
  // 每一笔的起点画个小点：多笔时靠它数笔顺
  done.concat(live.length >= 2 ? [live] : []).forEach((s) => {
    const x = s[0][0] * W, y = s[0][1] * H;
    g.fillStyle = "#86efac";
    g.beginPath(); g.arc(x, y, 2.6, 0, Math.PI * 2); g.fill();
  });
}

async function padPlan(mode) {
  if (PAD.drawing) return;
  const strokes = padAllStrokes();

  if (!strokes.length) { setDockRes("请先在画板里画线。", "#fde68a"); return; }
  await previewWriting("trace", strokes, mode);
}

// 只送可写入的场景参数，不能把 config 响应（嵌套、舍入的显示值）回灌。
// seed 保持未指定：两条路线均由服务端优先使用已教纸面的种子，而不是模型滑块。
function writingInput(kind, strokes) {
  const config = { mirror_x: $("cbMirrorX").checked, mirror_y: $("cbMirrorY").checked };
  const home = $("cbHome").checked;
  const hand = $("selHandPose").value;
  const speed = Math.max(1, Math.min(100, Number($("enSpeed").value) || 20));
  if (kind === "text") {
    return { text: $("txtHanzi").value.trim(), em_mm: Number($("numEm").value) || 120,
      gap_mm: $("numGap").value === "" ? 18 : Number($("numGap").value), speed,
      config: { ...config, home_enabled: home, hand_home_pose: hand } };
  }
  return { strokes, closed: $("cbPadClosed").checked, home, hand_pose: hand, speed,
    sim: $("cbPadPhysics").checked ? "physics" : "", config };
}

async function previewWriting(kind, strokes, mode) {
  if (PAD.busy) return;
  selectTarget("trace");
  padDropPlan();
  const revision = PAD.revision;
  const body = writingInput(kind, strokes);
  const endpoint = kind === "text" ? "/arm/text" : "/arm/trace";
  PAD.busy = true;
  WIZ.note3 = "正在生成预览…";
  $("padMsg").textContent = WIZ.note3;
  setDockRes(WIZ.note3);
  syncDock(); wizRender();
  try {
    const j = await jpost(endpoint, { ...body, apply: false });
    if (revision !== PAD.revision) return;
    if (!j.ok || !j.steps?.length) throw new Error(j.reason || j.error || "没有可预览的轨迹");
    const rep = j.report;
    PAD.plan = { kind, endpoint, body, token: j.preview_token, nStrokes: rep.n_strokes || j.n_strokes || 1,
      // 物理按钮不支持文字接口，不能把一次物理操作悄悄转为文字下发。
      hand: j.config?.hand?.enabled !== false, failed: Number(rep.failed || 0) };
    PAD.steps = j.steps;
    PAD.durationMs = Math.max(800, (rep.duration_s || 8) * 1000);
    PAD.previewed = true;
    WIZ.note3 = null;
    PAD.kinds = j.kinds || [];
    if (j.config?.region) $("padRegion").textContent = trace2dRegionText(j.config);
    padShowTip(j.tip_path || [], j.z_write, j.z_travel);
    if (kind === "trace" && PAD.steps[0].joints) {
      const pose = poseOf(linkFrames(PAD.steps[0].joints));
      padShowPen({ pos: pose.slice(0, 3), rpy: pose.slice(3) }, PAD.cfg && PAD.cfg.tip_effective);
    }
    padShowPhysics(j.physics);
    const label = (kind === "text" ? "文字「" + body.text + "」" : "手绘 · ") + PAD.plan.nStrokes + " 笔";
    $("padStat").textContent = label;
    const note = label + " · " + rep.n_joints + " 点 · " + rep.length_mm + " mm 书写 + "
      + (rep.travel_mm || 0) + " mm 空中 · " + rep.duration_s + " s"
      + (rep.failed ? " · 未解点 " + rep.failed + "，不能执行" : "")
      + (j.warnings?.length ? " · " + j.warnings.join("；") : "");
    $("padMsg").textContent = note;
    $("padMsg").style.color = (rep.failed || j.warnings?.length) ? "#fde68a" : "#86efac";
    setStep(2);
    if (mode === "play") startPadPlayback();
    else { stopTrace(); padTraceTo(PAD.steps.length - 1); }
    setDockRes((j.physics ? "物理模型回放 · " : "只预览，设备未动 · ") + note, $("padMsg").style.color);
    setDockProg(1);
  } catch (e) {
    if (revision !== PAD.revision) return;
    WIZ.note3 = "预览失败";
    reportTargetIssue("预览失败：" + e.message, "padMsg");
  } finally { PAD.busy = false; syncDock(); wizRender(); }
}

// 把反解回来的指尖轨迹画进三维视图（米制，和世界坐标一致）。
// 两层的走法：灰色虚线是"要走的整条"，绿色实线随着动画一截截长出来。
function trace2dRegionText(cfg) {
  if (!cfg || !cfg.region) return "";
  return "x " + cfg.region.x[0] + "…" + cfg.region.x[1]
    + "  y " + cfg.region.y[0] + "…" + cfg.region.y[1];
}

// 计划路径分两层画：纸面上的书写段（琥珀实线）+ 空中的抬笔/横移（青色虚线）。
// 两个高度在三维里必须**看得见**——否则「抬笔多高」就是个只能靠想象的参数。
function padShowTip(tipPath, zWrite, zTravel) {
  padClearTip();
  if (!tipPath.length) return;
  const pts = tipPath.map((p) => new THREE.Vector3(p[0] / 1000, p[1] / 1000, p[2] / 1000));
  const kinds = PAD.kinds || [];
  const isAir = (i) => { const k = kinds[i];
    return k && k !== "write" && k !== "lead" && k !== "retract"; };
  const zLow = (zWrite != null) ? zWrite / 1000 : null;
  const zHigh = (zTravel != null) ? zTravel / 1000 : null;

  // ① 整条路线：灰色虚线，告诉你笔一共要走哪些地方
  const ghost = new THREE.BufferGeometry().setFromPoints(pts);
  PAD.ghostLine = new THREE.Line(ghost, new THREE.LineDashedMaterial({
    color: 0x3d5a80, dashSize: 0.006, gapSize: 0.004, transparent: true, opacity: 0.9 }));
  if (PAD.ghostLine.computeLineDistances) PAD.ghostLine.computeLineDistances();
  world.add(PAD.ghostLine);

  // ② 抬高到空中的那一段：单独一条青色线，画在高处，和纸面分得开
  if (zHigh != null && kinds.length === pts.length) {
    const air = [];
    for (let i = 0; i < pts.length; i++) {
      if (isAir(i) || (i > 0 && isAir(i - 1))) {
        air.push(new THREE.Vector3(pts[i].x, pts[i].y, zHigh));
      }
    }
    if (air.length >= 2) {
      const ag = new THREE.BufferGeometry().setFromPoints(air);
      PAD.airLine = new THREE.Line(ag, new THREE.LineBasicMaterial({
        color: 0x22d3ee, transparent: true, opacity: 0.7 }));
      world.add(PAD.airLine);
    }
  }

  const g = new THREE.BufferGeometry().setFromPoints(pts);
  // 计划中的轨迹用琥珀色；真正走起来（仿真播放 / 真机）才切成绿色。
  padTipLine = new THREE.Line(g, new THREE.LineBasicMaterial({
    color: 0xfbbf24, transparent: true, opacity: 0.98 }));
  if (g.setDrawRange) g.setDrawRange(0, 1);     // 先只画起点，随动画长出来
  world.add(padTipLine);
  PAD.tipCount = pts.length;
  if (zLow != null) {
    $("padRegion").textContent += "  书写 z=" + zWrite + " / 抬笔 z=" + zTravel;
  }
}

// 动画走到第 k 段时，绿色轨迹长到第 k 个点
function padTraceTo(k) {
  if (!padTipLine || !PAD.tipCount) return;
  const g = padTipLine.geometry;
  if (!g.setDrawRange) return;
  g.setDrawRange(0, Math.max(2, Math.min(PAD.tipCount, k + 1)));
}

// ---------------------------------------------------------------- 拖动示教工作区
//
// 这是**最省事**的一条路：不用知道笔尖偏移是多少。书写时笔杆姿态不变，
// 所以「笔尖 - 法兰」是个常数偏移；四个角都让笔尖碰到纸，就把
// 区域、高度、朝向一次全定下来了。
//
// 唯一的硬要求：**四个角的姿态必须一样**。姿态一变，「R·t 是常数」这个前提
// 就不成立，笔尖高度会随姿态漂。所以每次只掰位置、不翻手腕。
// 两个薄封装：只在这里判 HTTP 状态，别处的错误信息才统一。
async function jget(url) {
  const r = await apiFetch(url);
  const j = await r.json();
  if (!r.ok) throw Object.assign(new Error(j?.error || j?.reason || ("HTTP " + r.status)), { code: j?.code });
  return j;
}
async function jpost(url, body) {
  const r = await apiFetch(url, {
    method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body || {}),
  });
  const j = await r.json();
  if (!r.ok) throw Object.assign(new Error(j?.error || j?.reason || ("HTTP " + r.status)),
    { code: j?.code, stage: j?.stage });
  return j;
}
const TEACH = { poses: 0, next: "tl", dragging: false, live: false, area: null };
const TEACH_LABEL = { tl: "左上", tr: "右上", br: "右下", bl: "左下" };
let teachSimBusy = false;
let teachSimReady = null;

function teachSimCanRecord() {
  return !!teachSimReady && teachSimReady.corner === TEACH.next
    && teachSimReady.session === simSession && teachSimReady.stopVersion === stopVersion;
}

function teachSimRender() {
  const blocked = teachSimBusy || stopBusy || !!targetIssue(armState);
  $("btnTeachSimTL").disabled = blocked || TEACH.next !== "tl";
  $("btnTeachSimBR").disabled = blocked || TEACH.next !== "br";
  $("btnTeachCorner").disabled = blocked || TEACH.poses >= 2 || !teachSimCanRecord();
  $("btnTeachClear").disabled = teachSimBusy;
}

function teachSimHint(corner) {
  return "先点「移动到模拟" + TEACH_LABEL[corner] + "角」，确认到位后再记角。";
}

async function teachSimCorner(corner) {
  if (!SIM_MODE || teachSimBusy || TEACH.poses >= 2 || corner !== TEACH.next
      || (corner !== "tl" && corner !== "br")) return;
  teachSimBusy = true;
  teachSimReady = null;
  teachSimRender();
  const session = simSession;
  const stoppedAt = stopVersion;
  const label = TEACH_LABEL[corner];
  try {
    if (!await askReal(null, "teachMsg")) return;
    teachSay("正在移动到模拟" + label + "角…");
    const j = await jpost("/teach/sim-corner", { corner });
    if (j?.ok !== true || j.moved === false || j.arrived === false) {
      throw new Error(j?.error || j?.reason || "未确认到位");
    }
    if (session !== simSession || stoppedAt !== stopVersion || corner !== TEACH.next) {
      throw new Error("状态已变化，请重新移动");
    }
    teachSimReady = { corner, session, stopVersion: stoppedAt };
    teachSay("已到模拟" + label + "角。请点「记下" + label + "角」读取反馈并记角。", "#86efac");
  } catch (e) {
    teachSay("移动到模拟" + label + "角失败：" + e.message + "；未记角。", "#fca5a5");
  } finally {
    teachSimBusy = false;
    teachSimRender();
  }
}

function teachSay(msg, color) {
  const el = $("teachMsg");
  if (!el) return;
  el.textContent = msg;
  el.style.color = color || "";
}

function teachRender(j) {
  TEACH.poses = j.done || 0;
  TEACH.next = j.next || null;
  TEACH.dragging = !!j.dragging;
  TEACH.live = !!j.live;
  TEACH.active = !!j.active;
  // 工作区一有变化就重画纸面：3D 的框、画板网格、文字读数都得跟着走，
  // 否则界面上还是那块手填的旧矩形，跟实际的纸对不上。
  const changed = JSON.stringify(j.area || null) !== JSON.stringify(TEACH.area || null);
  TEACH.area = j.area || null;
  PAD.area = TEACH.area;
  if (changed) {
    buildPaperRegion();
    if (typeof padRedraw === "function") padRedraw();
  }
  const seq = [];
  for (const k of ["tl", "br"]) {
    const i = ["tl", "br"].indexOf(k);
    seq.push((i < TEACH.poses ? "✓ " : (i === TEACH.poses ? "▶ " : "· ")) + TEACH_LABEL[k]);
  }
  if ($("teachSeq")) $("teachSeq").textContent = seq.join("   ");
  // 实时「笔杆正不正」标记：绿了才能记角（服务端闸门在 /teach/corner 执行）。
  // 拳握的手要正、笔杆竖直朝下——歪的超容差服务端会直接拒，不用等报错才纠正。
  teachTiltBadge(j);
  if ($("btnTeachDrag")) {
    $("btnTeachDrag").textContent = TEACH.dragging ? "退出拖动（保持姿态）" : "进入拖动";
    $("btnTeachDrag").style.color = TEACH.dragging ? "#86efac" : "";
  }
  if ($("btnTeachCorner")) {
    const nx = TEACH_LABEL[TEACH.next] || "";
    $("btnTeachCorner").disabled = TEACH.poses >= 2;
    $("btnTeachCorner").textContent = TEACH.poses >= 2 ? "两角已记" : "记下" + nx + "角";
  }
  if ($("btnTeachSolve")) $("btnTeachSolve").disabled = TEACH.poses < 2;
  if (SIM_MODE) teachSimRender();
  else if (!TEACH.live && $("teachMsg") && !$("teachMsg").textContent) {
    teachSay("演示模式：跳过 1、2 步，直接从「规划轨迹」开始；真机接入后再标定。", "#fbbf24");
  }
}

// 「笔杆正不正」徽标：teachRender（事件全量刷新）和 teachLive（300ms 轻量轮询）共用。
function teachTiltBadge(j) {
  const tiltEl = $("teachTilt");
  if (!tiltEl) return;
  if (typeof j.tilt_now_deg === "number") {
    const tol = (typeof j.tilt_tol_deg === "number") ? j.tilt_tol_deg : 5;
    const ok = j.tilt_now_deg <= tol;
    const axis = j.tilt_axis === "+X" ? "拟真拳握 +X" : "法兰 +Z";
    tiltEl.textContent = "记角检查 · " + axis + " 向下偏差 " + j.tilt_now_deg.toFixed(1) + "°（容差 "
      + tol + "°）" + (ok ? " · 角度合格" : " · 超过容差") + "，非实测笔杆";
    tiltEl.style.color = ok ? "#86efac" : "#fca5a5";
  } else {
    tiltEl.textContent = "—";
    tiltEl.style.color = "";
  }
}

// 拖动过程中的轻量轮询：只拉 /teach/state 更新偏差徽标和拖动按钮，
// 不走 teachRefresh——那边每次都会把 teachSay 的提示文本整个重写，
// 放进轮询会把刚弹出的报错盖掉。拖动时人在掰机械臂，
// 徽标必须跟着手走，不能等点按钮才动。
let teachPollBusy = false;
async function teachLive() {
  if (teachPollBusy || (SIM_MODE && (!simSession || simTransition))) return;
  teachPollBusy = true;
  const session = simSession;
  try {
    const r = await apiFetch("/teach/state", { signal: AbortSignal.timeout(1500) });
    if (!r.ok) return;
    const j = await r.json();
    if (session !== simSession) return;
    teachTiltBadge(j);
    if (typeof j.dragging === "boolean" && j.dragging !== TEACH.dragging) {
      TEACH.dragging = j.dragging;
      armDragging = j.dragging;
      if ($("btnTeachDrag")) {
        $("btnTeachDrag").textContent = TEACH.dragging ? "退出拖动（保持姿态）" : "进入拖动";
        $("btnTeachDrag").style.color = TEACH.dragging ? "#86efac" : "";
      }
    }
  } catch (e) { /* 服务还没起来 */ }
  finally { teachPollBusy = false; }
}

async function teachRefresh() {
  try {
    const j = await (await apiFetch("/teach/state")).json();
    teachRender(j);
    const a = j.area || {};
    if ($("btnTeachApply")) $("btnTeachApply").disabled = !a.ready;
    if ($("btnTeachForget")) $("btnTeachForget").disabled = !a.ready;
    if (a && a.ready) {
      const head = j.active ? "在用：" : "已标定但**没在用**：";
      const detail = "纸 " + a.width_mm.toFixed(0) + "×" + a.height_mm.toFixed(0)
        + " mm，法兰 z=" + a.flange_z.toFixed(1)
        + "，不平度 " + a.flatness_mm.toFixed(1) + " mm"
        + (a.tilted ? "，斜 " + a.skew_deg.toFixed(0) + "°" : "");
      const probs = (j.problems || []);
      teachSay(head + detail + (probs.length ? " · " + probs.join("；") : ""),
        j.active ? (a.flatness_mm > 3 ? "#fbbf24" : "#86efac") : "#fca5a5");
    } else {
      if ($("btnTeachApply")) $("btnTeachApply").disabled = true;
      if ($("btnTeachForget")) $("btnTeachForget").disabled = true;
      teachSay(SIM_MODE && TEACH_LABEL[TEACH.next] && !teachSimCanRecord()
        ? teachSimHint(TEACH.next) : "还没标定过工作区", "#fbbf24");
    }
  } catch (e) { /* 服务还没起来 */ }
}

async function teachToggleDrag() {
  if (SIM_MODE) return;
  if (!await askReal(TEACH.dragging ? null : "进入拖动示教，确认周围无人或障碍？", "teachMsg")) return;
  try {
    const r = await apiFetch("/arm/drag", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ on: !TEACH.dragging })
    });
    const j = await r.json();
    if (!j.ok) { teachSay("拖动切换失败：" + (j.error || "未知"), "#fca5a5"); return; }
    TEACH.dragging = !!j.on;
    armDragging = !!j.on;
    teachSay(TEACH.dragging
      ? "已进入拖动：用手掰到纸的" + (TEACH_LABEL[TEACH.next] || "") + "角，笔尖刚好碰到纸面"
      : "已退出拖动（姿态保持住），现在可以「记下这个角」", "#86efac");
    teachRefresh();
  } catch (e) {
    teachSay("拖动切换失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

async function teachCorner() {
  if (!SIM_MODE && !await askReal(null, "teachMsg")) return;
  if (SIM_MODE) {
    if (teachSimBusy || !teachSimCanRecord()) return;
    teachSimBusy = true;
    teachSimRender();
  }
  try {
    if (SIM_MODE) {
      if (!await askReal(null, "teachMsg") || !teachSimCanRecord()) {
        teachSimReady = null;
        return;
      }
      teachSimReady = null;
    }
    const j = await (await apiFetch("/teach/corner", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({})
    })).json();
    if (!j.ok) {
      if (SIM_MODE) {
        const error = j.stage === "upright" ? "模拟笔杆偏差超过容差，未记录纸角。" : (j.error || "未记录纸角。");
        teachSay(error + " " + teachSimHint(TEACH.next), "#fca5a5");
      } else { teachSay(j.error || "记不了", "#fca5a5"); teachRender(j); }
      return;
    }
    teachRender(j);
    const done = j.done || 0;
    if (done >= 2) {
      // 两个对角点齐了：直接求解并落盘，不用再点一次按钮。
      teachSay("两个对角点齐了，正在求解工作区…", "#86efac");
      if (SIM_MODE) await teachSolve(); else teachSolve();
      return;
    }
    teachSay(SIM_MODE ? "已记下左上角。" + teachSimHint(j.next)
      : "记下第 " + done + " 个角。下一个：" + (TEACH_LABEL[j.next] || "—")
        + "（掰过去，笔尖刚好碰到纸面、笔杆保持竖直，再点「记下"
        + (TEACH_LABEL[j.next] || "") + "角」）");
  } catch (e) {
    teachSay("记角失败：" + ((e && e.message) || e), "#fca5a5");
  } finally {
    if (SIM_MODE) {
      teachSimBusy = false;
      teachSimRender();
    }
  }
}

async function teachSolve() {
  padDropPlan();
  try {
    const w = Number(($("numAspectW") || {}).value) || 297;
    const h = Number(($("numAspectH") || {}).value) || 210;
    const j = await (await apiFetch("/teach/solve", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ save: true, aspect: w / h })
    })).json();
    if (!j.ok) { teachSay(j.error || "标定失败", "#fca5a5"); return; }
    const warn = [...(j.warnings || []), ...(j.problems || [])];
    if (j.applied !== true) warn.push("尚未应用，纸角已保留，可重新求解");
    teachSay("纸 " + j.width_mm.toFixed(0) + "×" + j.height_mm.toFixed(0)
      + " mm，桌子转了 " + j.rot_deg.toFixed(1) + "°，法兰 z=" + j.flange_z.toFixed(1)
      + "，不平度 " + j.flatness_mm.toFixed(1) + " mm"
      + (warn.length ? " · " + warn.join("；") : " · 已写进参数，规划立刻用它"),
      warn.length ? "#fbbf24" : "#86efac");
    if (SIM_MODE) await teachRefresh(); else teachRefresh();
    loadConfig(false);
  } catch (e) {
    teachSay("标定失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

// 把已标定的工作区重新装回参数。改了参数、换了机器、或者只是发现
// 「按法兰高度」被关掉了——都用这个，不要手改那两个开关。
async function teachApply() {
  padDropPlan();
  try {
    const j = await jpost("/teach/apply", {});
    if (!j.ok) {
      teachSay(j.error || (j.problems || []).join("；") || "重置失败", "#fca5a5");
      return;
    }
    const a = j.area || {};
    teachSay("已重置到标定工作区：" + a.width_mm.toFixed(0) + "×"
      + a.height_mm.toFixed(0) + " mm，法兰 z=" + a.flange_z.toFixed(1), "#86efac");
    await teachRefresh();
    loadConfig(false);
  } catch (e) {
    teachSay("重置失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

// 忘掉工作区：换纸、换桌子。**同时关掉那两个开关**——只删文件的话，
// 参数还停在「按法兰高度」上，那是给旧纸用的。
async function teachForget() {
  if (!confirm("忘掉已保存的纸面标定？")) return;
  padDropPlan();
  try {
    const j = await jpost("/teach/forget", {});
    teachSay("已忘掉工作区" + (j.removed ? "" : "（本来就没有文件）")
      + "，参数已退回手填矩形", "#fbbf24");
    await teachRefresh();
    loadConfig(false);
  } catch (e) {
    teachSay("忘掉失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

async function teachClear() {
  if (SIM_MODE) {
    if (teachSimBusy) return;
    teachSimReady = null;
    teachSimBusy = true;
    teachSimRender();
  }
  try {
    const r = await apiFetch("/teach/clear", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({})
    });
    const j = await r.json();
    if (SIM_MODE && (!r.ok || !j.ok)) throw new Error(j.error || "未清空纸角");
    teachRender(j);
    teachSay(SIM_MODE ? "已清空。" + teachSimHint("tl") : "已清空，从左上角重新开始");
  } catch (e) {
    teachSay("清空失败：" + ((e && e.message) || e), "#fca5a5");
  } finally {
    if (SIM_MODE) {
      teachSimBusy = false;
      teachSimRender();
    }
  }
}

// ---------------------------------------------------------------- 写字高度（第 2 步）
//
// 直写（笔杆竖直）时「笔尖-法兰」是常数偏移，写字高度就是**此刻的法兰 z**。
// 所以定高度不需要标笔尖：拖动示教把笔按到纸面上，点一下按钮就行。
async function teachHeight() {
  const el = $("heightMsg");
  const say = (m, c) => { if (el) { el.textContent = m; el.style.color = c || ""; } };
  if (!await askReal(null, "heightMsg")) return;
  padDropPlan();
  say("读取中…");
  try {
    const j = await jpost("/teach/height", {});
    if (!j.ok) { say(j.error || "定高度失败", "#fca5a5"); return; }
    say("写字高度已定：法兰 z=" + Number(j.flange_z).toFixed(1) + " mm"
      + (j.applied ? "（已写进参数，规划立刻用）"
                   : "（工作区还没标定——高度先记着，做完第 1 步一起生效）"),
      j.applied ? "#86efac" : "#fbbf24");
    teachRefresh();
  } catch (e) {
    say(SIM_MODE && e.stage === "upright" ? "模拟笔杆偏差超过容差，未记录写字高度。"
      : "定高度失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

// ---------------------------------------------------------------- 4 步向导状态
//
// 界面只有一条主线：① 工作区两角 → ② 写字高度 → ③ 规划 → ④ 执行。
// 演示模式（真机不在线）自动跳过 1、2，从规划开始；每完成一步自动展开下一步。
const WIZ = { cur: -1, note3: null };

function wizSet(i, cls, stat) {
  const el = $("wiz" + i);
  if (!el) return;
  const open = el.classList.contains("open");
  el.className = "wiz" + (cls ? " " + cls : "") + (open ? " open" : "");
  const s = el.querySelector(".s");
  if (s) { s.textContent = stat; s.title = stat; }
}

function wizRender() {
  if (!$("wiz1")) return;
  const demo = !!targetIssue(armState);
  if ($("wizMode")) {
    $("wizMode").textContent = demo ? "只预览" : (armSim ? "拟真" : "真机");
    $("wizMode").style.color = demo ? "#a5b4fc" : "#4ade80";
  }
  const a = TEACH.area;
  const cal = !demo && a && a.ready && TEACH.active;

  let c1, s1;
  if (demo) { c1 = "skip"; s1 = "跳过"; }
  else if (cal) { c1 = "done"; s1 = a.width_mm.toFixed(0) + "×" + a.height_mm.toFixed(0) + " mm"; }
  else if (a && a.ready) { c1 = "warn"; s1 = "已标定·未启用"; }
  else { c1 = ""; s1 = SIM_MODE ? "移动并记角：左上 → 右下" : "拖动示教：左上 → 右下"; }
  wizSet(1, c1, s1);

  let c2, s2;
  if (demo) { c2 = "skip"; s2 = "跳过"; }
  else if (cal) { c2 = "done"; s2 = "写字高度 z=" + a.flange_z.toFixed(1); }
  else { c2 = ""; s2 = SIM_MODE ? "从模拟反馈读取高度" : "拖动示教按笔到纸面"; }
  wizSet(2, c2, s2);

  const nSteps = (PAD.steps && PAD.steps.length) || 0;
  // note3 = 瞬时状态（规划中/失败）。轮询 150ms 一次会把默认文案盖回去，
  // 「规划中…」闪一下就没了、看起来就是「点了没反应」——所以先锁存，规划成功才清。
  const s3 = WIZ.note3 && !nSteps
    ? WIZ.note3
    : (nSteps ? "已规划 " + nSteps + " 段" : "写字或手绘后点「预览」");
  wizSet(3, nSteps ? "done" : "", s3);

  let c4 = "", s4 = "待命";
  if (PAD.running) { c4 = "now"; s4 = "提交中…"; } else if (PAD.playing) { s4 = "只播放模型"; }
  else if (nSteps) { s4 = "请核对执行台"; }
  wizSet(4, c4, s4);

  // 当前步 = 第一个没做完的；换步时自动收起做完的、展开当前的。
  const cur = (c1 === "done" || c1 === "skip" || c1 === "warn")
    ? ((c2 === "done" || c2 === "skip") ? 3 : 2) : 1;
  if (WIZ.cur !== cur) {
    WIZ.cur = cur;
    for (let i = 1; i <= 4; i++) {
      const el = $("wiz" + i);
      if (el && !el.contains(document.activeElement)) { el.classList.toggle("open", i === cur); syncDisclosure(el); }
    }
  }
}

// 第 4 步的「开始写」只是入口：真正的校验/下发仍在底部动作台，两边不重复造轮子。
function wizSend() {
  selectTarget("trace");
  const send = $("btnDockSend");
  (send.disabled ? $("selTarget") : send).focus();
}

// ---------------------------------------------------------------- 握笔与笔尖
//
// 两件互相独立的事，顺序不能反：
//   ① 手势——手怎么捏住笔。用「自动微调」逐指慢合，看它自己在哪一度停住；
//   ② 笔尖——笔在手里的位置。现场点 3 个以上触点，用触纸法解出来。
// 没做②就写字，等于在用「指尖」当「笔尖」，笔会戳进纸里一整个笔杆的长度。
const PEN = { grip: null, touches: [], live: false };

function penSay(msg, color) {
  const el = $("penMsg");
  if (!el) return;
  el.textContent = msg;
  el.style.color = color || "";
}

async function penRefresh(verbose) {
  try {
    const j = await jget("/pen/state");
    PEN.grip = j.grip || null;
    PEN.live = !!j.live;
    if (PEN.grip) {
      $("numTipX").value = PEN.grip.tip_tool[0];
      $("numTipY").value = PEN.grip.tip_tool[1];
      $("numTipZ").value = PEN.grip.tip_tool[2];
    }
    if (verbose) {
      const g = PEN.grip || {};
      penSay("笔尖 (" + (g.tip_tool || []).join(", ") + ") mm，"
        + (SIM_MODE ? "小指侧拳握示意，非实测，" : "伸出指尖 " + (g.extend_mm ?? "?") + " mm，")
        + "来源 " + (g.source || "default")
        + (g.residual_mm != null ? "，标定残差 " + g.residual_mm + " mm" : ""),
        g.source === "calibrated" ? "#86efac" : "#fbbf24");
    }
    // 用当前的笔把这个姿态画出来：方向对不对一眼就能看出来
    if (PEN.grip && typeof joints !== "undefined" && joints) {
      const pose = poseOf(linkFrames(joints));
      padShowPen({ pos: pose.slice(0, 3), rpy: pose.slice(3) }, PEN.grip.tip_tool);
    }
  } catch (e) {
    penSay("读笔尖失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

// 切到竖直握笔：笔杆方向和笔尖位置分开存，笔尖不再隐式决定倾斜。
async function penUpright() {
  padDropPlan();
  try {
    const tip = [$("numTipX").value, $("numTipY").value, $("numTipZ").value].map(Number);
    const j = await jpost("/pen/upright", { tip_tool: tip, save: true });
    penRefresh(false);
    penSay("已切到竖直握笔：笔杆倾角 " + j.grip.tilt_deg.toFixed(1) + "°，"
      + "笔尖 (" + j.grip.tip_tool.join(", ") + ") mm", "#86efac");
  } catch (e) {
    penSay("切换失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

async function penGrasp() {
  if (!await askReal("灵巧手将合拢，确认手指间没有异物？", "penMsg", { arm: false, hand: true })) return;
  const pose = {};
  [["102", "numP102"], ["107", "numP107"], ["103", "numP103"],
   ["104", "numP104"], ["105", "numP105"], ["106", "numP106"]]
    .forEach(([id, el]) => { if ($(el)) pose[id] = Number($(el).value); });
  try {
    const j = await jpost("/pen/grasp", { pose });
    penSay("握姿已下发：" + Object.entries(j.pose || {}).map(
      ([k, v]) => k + "=" + v + "°").join(" "), "#86efac");
  } catch (e) {
    penSay("握笔失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

async function penTune() {
  if (!await askReal("灵巧手将合拢，确认手指间没有异物？", "penMsg", { arm: false, hand: true })) return;
  penSay("正在逐指慢合探测接触位置…（手会动，注意安全）", "#fbbf24");
  try {
    const j = await jpost("/pen/tune", { step_deg: 6, overlap_deg: 4, apply: true });
    if (j.pose) {
      $("numP102").value = j.pose["102"]; $("numP107").value = j.pose["107"];
      $("numP103").value = j.pose["103"]; $("numP104").value = j.pose["104"];
      $("numP105").value = j.pose["105"]; $("numP106").value = j.pose["106"];
    }
    const miss = (j.missed || []).length;
    penSay(miss
      ? "有 " + miss + " 根手指没碰到笔：" + (j.error || "")
      : "手势调好了：" + Object.entries(j.pose || {}).map(
          ([k, v]) => k + "=" + v + "°").join(" "),
      miss ? "#fbbf24" : "#86efac");
  } catch (e) {
    penSay("微调失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

async function penSave() {
  padDropPlan();
  // 手填的笔尖：改了就直接写盘，source 标成 manual（不是标定出来的）
  const tip = [$("numTipX").value, $("numTipY").value, $("numTipZ").value].map(Number);
  try {
    const j = await jpost("/pen/calibrate", { method: "manual", touches: [], tip_tool: tip });
    penRefresh(false);
    penSay("已保存笔尖 (" + tip.join(", ") + ") mm", "#86efac");
  } catch (e) {
    penSay("保存失败：" + ((e && e.message) || e), "#fca5a5");
  }
}

function penTouch() {
  // 记一个触点：当前法兰位姿 + 当前设定的纸面高度。
  const pose = poseOf(linkFrames(joints));
  PEN.touches.push({ pose, z: Number((PAD.cfg && PAD.cfg.paper_z) || 0) });
  penSay("已记 " + PEN.touches.length + " 个触点"
    + (PEN.touches.length < 3 ? "（至少要 3 个，而且姿态要不一样）" : ""));
}

async function penSolve() {
  padDropPlan();
  if (PEN.touches.length < 3) {
    penSay("还差 " + (3 - PEN.touches.length) + " 个触点", "#fbbf24");
    return;
  }
  try {
    const j = await jpost("/pen/calibrate", {
      method: "plane", table_z: Number((PAD.cfg && PAD.cfg.paper_z) || 0),
      touches: PEN.touches, save: true,
    });
    penRefresh(false);
    const warn = (j.warnings || []);
    penSay("笔尖 (" + j.tip_tool.join(", ") + ") mm，残差 " + j.max_residual_mm
      + " mm" + (warn.length ? " · " + warn.join("；") : ""),
      warn.length ? "#fbbf24" : "#86efac");
  } catch (e) {
    penSay("标定失败：" + ((e && e.message) || e), "#fca5a5");
  }
}
async function hanziPlan(mode) {
  if (!$("txtHanzi").value.trim()) {
    $("txtHanzi").focus();
    WIZ.note3 = "请先输入要写的字";
    wizRender();
    return;
  }
  if ($("cbPadPhysics").checked) {
    reportTargetIssue("接触力回放目前只支持手绘。生成文字预览前请取消「物理回放」。", "padMsg");
    return;
  }
  await previewWriting("text", null, mode);
}

async function padSend(force) {
  const plan = PAD.plan;
  if (PAD.busy || !plan || !PAD.previewed || plan.failed) {
    reportTargetIssue("请先生成当前输入的可用预览。", "padMsg");
    return;
  }
  const physics = plan.body.sim === "physics";
  const config = { ...plan.body.config, hand_home_enabled: plan.hand };
  const warn = force
    ? "强制执行会放宽碰撞与视觉检查。确认工作区没有人，而且你清楚路径的间距？"
    : "机械臂会沿当前书写计划运动。确认工作空间里没有人、纸面已空？";
  if (!physics && !await askReal(warn, "padMsg", { hand: plan.hand, enabled: true, force })) return;
  // 等待设备状态或确认期间仍可编辑，过时计划不能继续提交。
  if (PAD.plan !== plan || PAD.busy) return;
  PAD.busy = true; PAD.running = !physics;
  const startedStop = stopVersion;
  setStep(physics ? 2 : 3);
  $("padMsg").textContent = physics ? "物理模型回放中…" : "正在向" + (SIM_MODE ? "拟真" : "真机") + "提交书写…";
  const t0 = performance.now();
  try {
    const r = await apiFetch(plan.endpoint, {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ ...plan.body, config, preview_token: plan.token,
        apply: !physics, force: !physics && !!force }),
    });
    const j = await r.json();
    if (startedStop !== stopVersion) return;
    padShowPhysics(j.physics);
    if (physics && j.ok && j.physics) {
      $("padMsg").textContent = j.reason || "物理模型回放完成，设备未动";
      $("padMsg").style.color = "#86efac";
      setDockRes("物理模型回放完成 · 设备未动 · 结果见写字板", "#86efac");
      return;
    }
    j.ok = r.ok && j.ok && j.moved === true && !physics;
    const d = j.dispatch || {};
    const tm = j.timings || {};
    const step = (j.report && j.report.max_joint_step_deg) || 0;
    const spent = ((performance.now() - t0) / 1000).toFixed(1);
    $("padMsg").textContent = j.ok
      ? ("已下发 " + (j.steps_done || 0) + " 段 · "
         + (d.strokes || 1) + " 笔（书写 " + (d.write || 0) + " / 空中 " + (d.air || 0) + "）· "
         + (d.blend || ("cp=" + (d.cp == null ? "?" : d.cp)))
         + (d.accel ? (" 加速度=" + d.accel) : "")
         + " 限流=" + (d.throttle || "?")
         + (d.blend_fallback ? (" · " + d.blend_fallback + " 点退回停车") : "")
         + " · 关节跳变 " + step.toFixed(2) + "°"
         + " · 耗时 " + spent + "s"
         + "（接近 " + (tm.approach == null ? "?" : tm.approach)
         + " / 书写 " + (tm.start == null || tm.write == null ? "?" : (tm.write - tm.start).toFixed(1))
         + "）")
      : ("执行未确认：" + (j.reason || j.error || "未知"));
    $("padMsg").style.color = j.ok ? "#86efac" : "#fca5a5";
    if (PAD.plan === plan) { PAD.previewed = false; }
    // 结果行统一用「点 / 混合 / 跳变 / 耗时」四项，和录制、动作库一致
    if (j.ok) {
      setStep(j.complete === true || j.arrived === true ? 4 : 3);
      setDockRes((j.steps_done || 0) + " 点 · "
        + (d.blend || ("cp=" + (d.cp == null ? "?" : d.cp)))
        + (d.blend_fallback ? " · " + d.blend_fallback + " 点退回停车" : "")
        + " · 跳变 " + step.toFixed(2) + "°"
        + " · " + spent + " s"
        + " · 接近 " + (tm.approach == null ? "?" : tm.approach) + " s", "#86efac");
      setDockProg(1);
    } else {
      setStep(1);
      const prefix = j.motion_status === "partial_or_unknown"
        ? "可能已移动，请核对反馈后再操作：" : "执行未确认：";
      setDockRes(prefix + (j.reason || j.error || "未知"), "#fca5a5");
    }
    syncDock();
    poll();
  } catch (e) {
    if (startedStop !== stopVersion) return;
    if (PAD.plan === plan) PAD.previewed = false;
    $("padMsg").textContent = "结果未知：" + e.message + "。请先核对反馈，不要直接重试。";
    $("padMsg").style.color = "#fca5a5";
  } finally {
    PAD.busy = false; PAD.running = false; syncDock(); wizRender();
  }
}

// ---------------------------------------------------------------- 组动作
let armActBusy = false;
let actTimer = null;

async function loadArmActions() {
  try {
    const j = await (await apiFetch("/arm/actions")).json();
    const row = $("actRow");
    row.innerHTML = "";
    (j.actions || []).forEach(a => {
      const b = document.createElement("button");
      b.textContent = a.label;
      b.title = a.description || "";
      b.dataset.act = a.name;
      b.onclick = () => {
        document.querySelectorAll("#actRow button").forEach(x => x.classList.remove("on"));
        b.classList.add("on");
        ACT_NAME = a.name;
        ACT_PREVIEW = false;
        selectTarget("action");
        runArmAction(a.name, false);
      };
      row.appendChild(b);
    });
    if ($("actStat")) $("actStat").textContent = (j.actions || []).length + " 个";
  } catch (e) { /* 服务没起来：按钮区空着就行 */ }
}

// 播放倍速：0 表示直接到位（不播动画）
function padPlayMs() {
  const rate = PAD.speed > 0 ? PAD.speed : 0;
  if (!rate) return 0;
  return Math.max(260, (PAD.durationMs || 4000) / rate);
}

function updatePadSpeedHint() {
  if (!PAD.durationMs) return;
  const ms = padPlayMs();
  const txt = PAD.speed > 0
    ? (PAD.speed + "× 播放 " + (ms / 1000).toFixed(1) + " s（原速 " + (PAD.durationMs / 1000).toFixed(1) + " s）")
    : "直接到位（不播动画）";
  $("padSpeedHint").textContent = txt;
}

// opts.resume：从当前进度接着播（换倍速走这条）；默认从第一点重新长。
function startPadPlayback(opts) {
  const steps = PAD.steps;
  if (!steps || !steps.length) return;
  if (!PAD.speed) {
    // 直接到位：跳到最后一个点，轨迹补满
    stopTrace();
    const last = steps[steps.length - 1].joints;
    joints = last.slice(); target = last.slice();
    syncSliders(); updatePoseTable(poseOf(linkFrames(joints)), false);
    padTraceTo(steps.length - 1);
    $("actMsg").textContent = "已直接到终点（真机没动）";
    updatePadSpeedHint();
    return;
  }
  // 换倍速时接着往下播：把动画拽回起点，看着就是「播放突然倒了一下」。
  if ((opts && opts.resume) && PAD.playing && PAD.progress > 0) {
    playTrace(steps, padPlayMs(), PAD.progress);
  } else {
    padTraceTo(0);          // 从起点重新长，别接着预览时画满的那条
    playTrace(steps, padPlayMs(), 0);
  }
  updatePadSpeedHint();
}

async function padHome() { await homeOrReset(false); }
async function padReset() { await homeOrReset(true); }

async function homeOrReset(reset) {
  if (dockBusy || PAD.busy || stopBusy) return;
  dockBusy = true; syncDock();
  const label = reset ? "重置" : "抬升";
  const startedStop = stopVersion;
  try {
    const s = await readArmStatus();
    if (s?.online !== true) {
      // /arm/home 带 hand 时即使 apply:false 也会摆手；离线只动本地模型。
      const home = PAD.cfg?.home?.joints;
      if (!Array.isArray(home)) throw new Error("未取得高位姿态参数，请先重读参数");
      padDropPlan(); setFollow(false);
      joints = home.slice(); target = home.slice();
      syncSliders(); updatePoseTable(poseOf(linkFrames(joints)), false);
      setDockRes("已摆放本地模型，未移动设备或清除设备手腕累计。", "#86efac");
      return;
    }
    if (startedStop !== stopVersion || !await askReal(reset ? "机械臂将抬至基准位置、摆手并清除手腕累计。确认工作区无人？"
      : "机械臂将抬至高位，灵巧手将变为选定手型。确认工作区无人？", "padMsg", { hand: true, enabled: true })) return;
    padDropPlan();
    setDockRes(label + "请求已提交…");
    const j = await jpost(reset ? "/arm/reset" : "/arm/home", { apply: true, hand: $("selHandPose").value });
    if (startedStop !== stopVersion) return;
    if (!j.ok || !j.moved) throw new Error(j.reason || j.error || "服务未确认机械臂动作");
    const note = reset ? " · 偏差 " + Number(j.max_delta_deg).toFixed(1) + "°" : "";
    setDockRes(label + "已返回结果" + note + "；输入保留，执行前请重做预览。", "#86efac");
  } catch (e) { if (startedStop === stopVersion) reportTargetIssue(label + "未获确认：" + e.message, "padMsg"); }
  finally { dockBusy = false; syncDock(); poll(); }
}

async function armReconnect() {
  const btn = $("btnReconnect");
  if (btn.disabled || simTransition || dockBusy || PAD.busy || armBusy || armActBusy || stopBusy) return;
  if (SIM_MODE && !simSession) { location.href = "/sim"; return; }
  if (!confirm(SIM_MODE ? "确认退出当前拟真实例？"
    : "重新连接实际机械臂会影响使用本服务的其他页面。确认重连？")) return;
  btn.disabled = true;
  simIssue = ""; simTransition = SIM_MODE ? "正在退出拟真…" : "正在重连机械臂…";
  padDropPlan(); checkedPath = null; REC.previewed = false; ACT_PREVIEW = false;
  renderSource(); updateEnableUI(); syncDock();
  try {
    const j = await jpost(SIM_MODE ? "/sim/exit" : "/arm/attach", SIM_MODE ? {} : { ip: ARM_IP || "192.168.5.1" });
    if (!j.ok) throw new Error(j.error || j.reason || "接口未确认");
    if (SIM_MODE) { simSession = null; location.href = "/sim"; return; }
    setDockRes("重连请求完成；请核对设备反馈。");
  } catch (e) {
    if (SIM_MODE && e.code === "sim_busy") simIssue = e.message;
    else if (SIM_MODE) invalidateSim("退出未获确认：" + e.message + "。请到「开始练习」查看状态。");
    else simIssue = "切换未获确认：" + e.message;
  }
  finally { simTransition = ""; btn.disabled = false; if (!SIM_MODE) await poll(); renderSource(); }
}

// ---------------------------------------------------------------- 视角预设
// 站位会变，所以给几个固定视角；俯视用来核对画布和纸面是不是同一个方向。
const CAM_PRESETS = {};

function padCamTarget() {
  const cfg = PAD.cfg;
  if (!cfg || !cfg.region) return { cx: 0.05, cy: -0.33, z: 0.25 };
  if (PAD.area?.ready && PAD.area.tip_delta_mm) {
    const [dx, dy, dz] = PAD.area.tip_delta_mm, [tl, , br] = PAD.area.corners;
    return { cx: ((tl[0]+br[0])/2+dx)/1000, cy: ((tl[1]+br[1])/2+dy)/1000,
      z: (PAD.area.flange_z + dz)/1000 };
  }
  const [x0, x1] = cfg.region.x;
  const [y0, y1] = cfg.region.y;
  return { cx: (x0 + x1) / 2000, cy: (y0 + y1) / 2000, z: (cfg.paper_z ?? 250) / 1000 };
}

function setCamPreset(name) {
  const t = padCamTarget();
  const d = 0.95;
  document.querySelectorAll("button.cam").forEach((b) => {
    b.classList.toggle("on", b.dataset.cam === name);
  });
  // 相机方向有个必须守住的约束：**屏幕右侧必须是 +x**，否则写出来的字是镜像的。
  // 之前 front / side / paper 三个视角的相机都摆在纸面的 +y 一侧（也就是站在
  // 操作者背后往回看），投影出来 +x 落在屏幕左边，整幅字左右反了——2026-12-03
  // 用投影公式逐个视角算出来的，只有 top 是对的。
  // 现在统一站到 -y 一侧（基座那头往前看纸面），屏幕右 = +x、屏幕上 = +y。
  if (name === "top") {
    // 正俯视：屏幕上方 = +y（远端），屏幕右侧 = +x，和纸面坐标完全一致
    camera.up.set(0, 1, 0);
    camera.position.set(t.cx, t.cy - 0.001, t.z + d * 1.15);
  } else if (name === "front") {
    // 正面斜看纸面（最常用的操作视角）：站在基座这一侧
    camera.up.set(0, 0, 1);
    camera.position.set(t.cx, t.cy - d * 1.25, t.z + d * 0.42);
  } else if (name === "side") {
    // 侧视：从 +x 一侧看，屏幕右 = +y（转向 90°，不是镜像）
    camera.up.set(0, 0, 1);
    camera.position.set(t.cx + d * 1.25, t.cy, t.z + d * 0.42);
  } else if (name === "paper") {
    // 贴到纸面附近，看细节
    camera.up.set(0, 0, 1);
    camera.position.set(t.cx, t.cy - d * 0.62, t.z + d * 0.55);
  } else {
    camera.up.set(0, 1, 0);
    camera.position.set(-1.90, 1.45, 2.05);
    controls.target.set(0.10, 0.46, 0.02);
    controls.update();
    return;
  }
  controls.target.set(t.cx, t.cy, t.z);
  controls.update();
}

// ---------------------------------------------------------------- 轨迹播放
// 三维模型要"连续地动"，不能一格一格跳：按时间在相邻两个路点之间插值。
const nowMs = () => (typeof performance !== "undefined" && performance.now)
  ? performance.now() : Date.now();
const raf = (typeof requestAnimationFrame === "function")
  ? requestAnimationFrame : (fn) => setTimeout(() => fn(nowMs()), 16);

// 每次播放领一个编号。只拿 PAD.playing 这个布尔当刹车是不够的：
// stopTrace() 先把它置 false，playTrace() 紧接着又置回 true，于是上一轮
// **已经排进 rAF 队列**的 frame 一看「还在播」就接着跑——两条循环同时往
// joints / 轨迹线上写，看着就是播放到一半来回卡。编号变了就自己退场。
let padPlayGen = 0;

function stopTrace() {
  PAD.playing = false;
  PAD.progress = 0;
  padPlayGen++;
  if (actTimer) { clearTimeout(actTimer); actTimer = null; }
}

// fromU = 从整条轨迹的哪个位置（0..1）开始播。换倍速时传当前进度，
// 动画接着走而不是倒回起点；从静止开始播放时传 0。
function playTrace(steps, totalMs, fromU) {
  stopTrace();
  if (!steps || steps.length < 2) return;
  if (padTipLine && padTipLine.material) padTipLine.material.color.setHex(0x4ade80);
  // 播放的是**规划出来的**轨迹，不是真机当前姿态，所以先离开「跟随真机」：
  // 否则播完的那一刻 poll() 会把 joints 拽回真机的实测角，模型当场弹回起点，
  // 看起来就是「播到最后又跳回去了」。和 animateArmSteps() 一个做法。
  setFollow(false);
  const gen = padPlayGen;
  const n = steps.length;
  const dur = Math.max(500, totalMs || 4000);
  const u0 = Math.max(0, Math.min(1, Number(fromU) || 0));
  PAD.playing = true;
  PAD.progress = u0;
  const t0 = nowMs() - u0 * dur;      // 把已经走过的那一段补进时间基准
  let shownStep = -1;          // 上一次写进 actMsg 的「第几点」
  let poseAt = 0;              // 上一次刷姿态表的时刻
  const frame = () => {
    if (!PAD.playing || gen !== padPlayGen) return;
    const u = Math.min(1, (nowMs() - t0) / dur);
    PAD.progress = u;
    const pos = u * (n - 1);
    const i = Math.min(n - 2, Math.floor(pos));
    const f = pos - i;
    const a = steps[i].joints, b = steps[i + 1].joints;
    joints = a.map((v, k) => v + (b[k] - v) * f);
    target = joints.slice();
    syncSliders();
    // 姿态表是 innerHTML 重建，60 fps 每帧重写没意义还拖渲染：压到 ~12 Hz
    const t = nowMs();
    if (t - poseAt > 80) { poseAt = t; updatePoseTable(poseOf(linkFrames(joints)), false); }
    padTraceTo(Math.floor(pos));
    const step = Math.round(pos);
    if (step !== shownStep) {
      shownStep = step;
      $("actMsg").textContent = "轨迹播放 " + (step + 1) + "/" + n;
    }
    if (u < 1) {
      raf(frame);
    } else {
      PAD.playing = false;
      padTraceTo(n - 1);
      updatePoseTable(poseOf(linkFrames(joints)), false);   // 末帧姿态别被节流吞掉
      $("actMsg").textContent = "播放完（真机没动）· 视图在仿真，点顶栏可回到跟随真机";
    }
  };
  raf(frame);
}

// 仿真里按路点走一遍：三维视图在 sim 模式下就是按 joints 画的。
// intervalMs 为空时用原来的节拍（组动作）；轨迹会传一个和预计时长匹配的值。
function animateArmSteps(steps, intervalMs) {
  if (actTimer) clearTimeout(actTimer);
  // 这里只清了 actTimer，没清轨道路径的 rAF 循环：录制的预览一旦在手绘播放
  // 中途启动，两个动画会同时往 joints / 轨迹线写（互相盖），表现为来回跳。
  stopTrace();
  setFollow(false);
  let i = 0;
  let poseAt = 0;
  const tick = () => {
    if (i >= steps.length) {
      updatePoseTable(poseOf(linkFrames(joints)), false);
      $("actMsg").textContent = "预览完（真机没动）";
      return;
    }
    const s = steps[i++];
    joints = (s.joints || joints).slice();
    target = joints.slice();
    syncSliders();
    const t = nowMs();
    if (t - poseAt > 80) { poseAt = t; updatePoseTable(poseOf(linkFrames(joints)), false); }
    padTraceTo(i - 1);                  // 绿色轨迹跟着指尖一起长
    $("actMsg").textContent = "预览 " + (s.label || "") + "（" + i + "/" + steps.length + "）";
    // 轨迹可能有几百个点，按 260 ms/段播要几分钟；按动画帧节奏走才像"写字"。
    const wait = (s.hold_ms != null && s.hold_ms > 0) ? s.hold_ms
               : (intervalMs != null ? intervalMs : (steps.length > 40 ? 16 : 260));
    actTimer = setTimeout(tick, wait);
  };
  tick();
}

async function runArmAction(name, apply = false, force = false) {
  if (!name || armActBusy) return;
  if (apply && !await askReal(force ? "强制执行会放宽检查，确认周围无人？" : "即将执行选定动作，确认周围无人？", "actMsg", { enabled: true, force })) return;
  if (ACT_NAME !== name || armActBusy) return;
  const startedStop = stopVersion;
  armActBusy = true; ACT_PREVIEW = false; syncDock();
  setStep(apply ? 3 : 1);
  try {
    const j = await jpost("/arm/action", { name, apply, force: apply && force, speed: Number($("enSpeed").value) || 20 });
    if (startedStop !== stopVersion || ACT_NAME !== name) return;
    if (!j.ok || (apply && !j.moved)) throw new Error(j.reason || j.error || "服务未确认");
    if (apply) {
      $("actMsg").textContent = "执行反馈：" + (j.steps_done || []).length + "/" + j.steps.length + " 段";
      setDockRes($("actMsg").textContent); setStep(j.complete ? 4 : 3);
    } else {
      ACT_PREVIEW = true; animateArmSteps(j.steps); setStep(2);
      setDockRes("模型预览 · 设备未动", "#86efac");
    }
  } catch (e) {
    if (startedStop === stopVersion) reportTargetIssue((apply ? "执行未获确认：" : "预览失败：") + e.message, "actMsg");
  } finally { armActBusy = false; syncDock(); poll(); }
}

// ---------------------------------------------------------------- 工作域与卡片
const PAGES = {
  pg1: ["写字与画线", "准备纸面 → 预览 → 执行"],
  pg2: ["查看姿态", "摆模型、检查位置、保存姿态"],
  pg3: ["录制动作", "记一段 → 保存 → 预览"],
  pg4: ["动作库", "程序动作"],
  pg5: ["间距检查", "模型估算，不替代现场安全检查"],
  pg6: ["视觉", "标定 / 叠加"],
  pg7: ["工程参数", "纸面、速度、笔法与反解等设置"],
};

function showPage(id, focus = false) {
  for (const k of Object.keys(PAGES)) {
    const el = $(k);
    if (el) el.style.display = (k === id) ? "block" : "none";
  }
  document.querySelectorAll(".ritem").forEach(b => {
    const active = b.dataset.pg === id;
    b.classList.toggle("on", active);
    b.setAttribute("aria-pressed", String(active));
    b.setAttribute("aria-controls", b.dataset.pg);
  });
  const meta = PAGES[id];
  if (meta) { $("ptitle").textContent = meta[0]; $("psub").textContent = meta[1]; }
  if (focus) $("ptitle").focus();
  if (focus) {
    const url = new URL(location.href);
    url.searchParams.set("panel", id === "pg1" ? "trace" : id);
    history.replaceState(null, "", url);
  }
}

function syncDisclosure(el) {
  const h = el.firstElementChild;
  h.setAttribute("aria-expanded", String(el.classList.contains("open")));
}
function bindDisclosure(h) {
  const box = h.parentElement;
  h.tabIndex = 0;
  h.setAttribute("role", "button");
  syncDisclosure(box);
  h.onclick = () => { box.classList.toggle("open"); syncDisclosure(box); };
  h.onkeydown = (e) => {
    if (e.target === h && (e.key === "Enter" || e.key === " ")) { e.preventDefault(); h.click(); }
  };
}
function initCards() {
  document.querySelectorAll(".card>h2").forEach(h => {
    bindDisclosure(h);
  });
  $("btnCollapse").onclick = () => {
    const cards = [...document.querySelectorAll(".pbody .card")].filter(c => c.offsetParent !== null);
    const anyOpen = cards.some(c => c.classList.contains("open"));
    cards.forEach(c => { c.classList.toggle("open", !anyOpen); syncDisclosure(c); });
    $("btnCollapse").textContent = anyOpen ? "展开" : "折叠";
  };
  document.querySelectorAll(".ritem").forEach(b => {
    b.onclick = () => showPage(b.dataset.pg, true);
  });
}

// ---------------------------------------------------------------- 参数表
let PARAMS = [];
let PARAM_VALUES = {};

function fmtVal(v) {
  if (Array.isArray(v)) return v.join(" / ");
  if (typeof v === "number") return Number.isInteger(v) ? String(v) : v.toFixed(2);
  return String(v);
}

let paramDraft = {}, paramSaving = false;
function draftParams(update) {
  Object.assign(paramDraft, update);
  $("btnParamSave").disabled = $("btnTraceParamSave").disabled = paramSaving;
  sayChanged($("paramStat"), "有未保存修改");
  sayChanged($("traceParamStat"), "有未保存修改");
}

function paramInput(spec, value) {
  if (Object.hasOwn(paramDraft, spec.key)) value = paramDraft[spec.key];
  const k = spec.key;
  let el;
  if (spec.kind === "num") {
    el = document.createElement("input");
    el.type = "number"; el.className = "pv";
    el.min = spec.min; el.max = spec.max; el.step = spec.step || 1;
    el.value = value;
    el.onchange = () => draftParams({ [k]: el.valueAsNumber });
  } else if (spec.kind === "bool") {
    el = document.createElement("input");
    el.type = "checkbox"; el.checked = !!value;
    el.onchange = () => draftParams({ [k]: el.checked });
  } else if (spec.kind === "choice") {
    el = document.createElement("select");
    el.className = "pv";
    (spec.choices || []).forEach(c => {
      const o = document.createElement("option");
      o.value = c; o.textContent = c;
      el.appendChild(o);
    });
    el.value = value;
    el.onchange = () => draftParams({ [k]: el.value });
  } else if (spec.kind === "pair" || spec.kind === "joints") {
    el = document.createElement("div");
    el.style.display = "flex"; el.style.gap = "4px";
    const count = spec.kind === "pair" ? 2 : (spec.count || 6);
    const inputs = [];
    for (let i = 0; i < count; i++) {
      const inp = document.createElement("input");
      inp.type = "number"; inp.className = "pv pair";
      inp.value = (Array.isArray(value) ? value[i] : 0);
      if (spec.min != null) inp.min = spec.min;
      if (spec.max != null) inp.max = spec.max;
      if (spec.step != null) inp.step = spec.step;
      inp.onchange = () => draftParams({ [k]: inputs.map(x => x.valueAsNumber) });
      inputs.push(inp);
      el.appendChild(inp);
    }
  } else {
    el = document.createElement("span");
    el.className = "val";
    el.textContent = fmtVal(value);
  }
  return el;
}

function renderParamTable(host, specs) {
  host.innerHTML = "";
  const head = document.createElement("tr");
  head.innerHTML = '<th>参数</th><th>值</th><th style="text-align:right">单位</th>';
  host.appendChild(head);
  let group = null;
  specs.forEach(spec => {
    if (spec.group && spec.group !== group) {
      group = spec.group;
      const row = document.createElement("tr");
      row.className = "grp";
      row.innerHTML = '<td colspan="3">' + group + "</td>";
      host.appendChild(row);
    }
    const tr = document.createElement("tr");
    const tdK = document.createElement("td");
    tdK.className = "k";
    tdK.innerHTML = spec.label + '<em>' + spec.key + "</em>";
    const tdV = document.createElement("td");
    tdV.className = "v";
    tdV.appendChild(paramInput(spec, PARAM_VALUES[spec.key]));
    const tdA = document.createElement("td");
    tdA.className = "a";
    tdA.innerHTML = '<span class="muted" style="font-size:10.5px">' + (spec.unit || "") + "</span>";
    tr.appendChild(tdK); tr.appendChild(tdV); tr.appendChild(tdA);
    host.appendChild(tr);
  });
}

async function pushParams(updates) {
  padDropPlan();
  try {
    const j = await (await apiFetch("/arm/trace/config", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify(updates),
    })).json();
    if (!j.ok) { setDockRes("参数未保存：" + (j.error || ""), "#fca5a5"); return; }
    const saved = await jget("/arm/trace/config");
    if (!saved.ok) throw new Error(saved.error || "无法读回参数");
    applyConfig(saved);
    $("paramStat").textContent = "已保存并读回";
    $("paramStat").style.color = "#86efac";
    return true;
  } catch (e) {
    setDockRes("参数未确认：" + e.message, "#fca5a5");
    return false;
  }
}

function applyConfig(j) {
  if (PAD.cfg && JSON.stringify(PAD.cfg) !== JSON.stringify(j)) padDropPlan();
  PARAMS = j.params || PARAMS;
  PARAM_VALUES = j;
  const easy = PARAMS.filter(s => s.group === "采样与平滑" || s.group === "纸面");
  if ($("tblTrace")) renderParamTable($("tblTrace"), easy);
  if ($("tblAll")) renderParamTable($("tblAll"), PARAMS);
  if ($("paramPath")) $("paramPath").textContent = j.config_path || "";
  PAD.cfg = j;
  // 纸面区域由 buildPaperRegion 统一写：教过工作区就画那个四边形，
  // 没教过才退回手填的矩形。这里别再抢着写，否则后写的会被覆盖成旧矩形。
  buildPaperRegion();
}

// ---------------------------------------------------------------- 执行目标 / 动作台
let dockTarget = "trace";
let dockBusy = false;

function setStep(n) {
  document.querySelectorAll(".step").forEach(el => {
    const s = Number(el.dataset.s);
    el.classList.toggle("done", s < n);
    el.classList.toggle("now", s === n);
  });
}

function setDockRes(text, color) {
  const el = $("dockRes");
  if (!el) return;
  el.textContent = text;
  el.style.color = color || "";
}

function setDockProg(frac) {
  const el = $("dockProg");
  if (el) el.style.width = Math.max(0, Math.min(1, frac)) * 100 + "%";
}

/** 旧代码里对 sendMsg 的写入，落点统一到动作台结果行。 */
function setDockResTarget() {
  return $("dockRes") || { textContent: "", style: {} };
}

function targetMeta() {
  if (dockTarget === "trace") {
    if (PAD.plan?.kind === "text") return "文字「" + PAD.plan.body.text + "」 · " + PAD.plan.nStrokes + " 笔";
    const n = padStrokeCount();
    if (!n) return "画板为空";
    return PAD.steps ? (n + " 笔 · " + PAD.steps.length + " 点") : ("已画 " + n + " 笔");
  }
  if (dockTarget === "record") {
    if (REC.name) return "「" + REC.name + "」";
    return (REC.steps ? REC.steps.length : 0) + " 段草稿";
  }
  if (dockTarget === "action") return ACT_NAME || "未选";
  return "J " + target.map(v => Number(v).toFixed(0)).join(" / ");
}

function previewed(t) {
  if (t === "trace") return PAD.previewed && PAD.plan && !PAD.plan.failed;
  if (t === "record") return REC.previewed;
  if (t === "action") return !!ACT_PREVIEW;
  return !!checkedPath;
}

function selectTarget(kind) { dockTarget = kind; syncDock(); }
function dockReadiness(force = false) {
  if (dockBusy || PAD.busy || armActBusy || armBusy || stopBusy || REC.busy) return "正在处理其他操作";
  if (force && dockTarget === "action") return "动作库不开放强制执行";
  if (force && dockTarget === "trace") return "书写使用普通预览计划，不开放强制执行";
  const can = previewed(dockTarget);
  if (dockTarget === "trace" && can && PAD.plan.body.sim === "physics") return force ? "物理回放无需强制" : "";
  return targetIssue(armState, dockTarget === "trace" && can && PAD.plan.hand)
    || (!armEnabled ? "请先上使能。" : (!can && !(force && dockTarget === "joints" && !following) ? "请先检查或预览当前任务。" : ""));
}
function syncDock() {
  $("selTarget").value = dockTarget;
  sayChanged($("targetMeta"), targetMeta());
  const busy = dockBusy || PAD.busy || armActBusy || armBusy || stopBusy;
  const why = dockReadiness();
  const physics = dockTarget === "trace" && PAD.plan?.body.sim === "physics";
  const send = $("btnDockSend");
  send.disabled = !!why;
  sayChanged(send, physics ? "运行物理回放" : (SIM_MODE ? "在拟真执行" : "在真机执行"));
  sayChanged($("dockHint"), why || (physics ? "只用模型回放，不移动设备。" : "执行会使设备运动。"));
  const forceWhy = dockReadiness(true);
  $("btnDockForce").disabled = !!forceWhy;
  $("btnDockForce").title = forceWhy;
  $("btnDockCheck").disabled = busy || (dockTarget === "joints" && following);
  $("btnDockPlay").disabled = busy || dockTarget === "joints";
  $("btnDockHome").disabled = $("btnDockReset").disabled = busy;
}

// ---------------------------------------------------------------- 录制
const REC = { steps: [], name: "", previewed: false, busy: false };

function renderRecSteps() {
  const box = $("recSteps");
  if (!box) return;
  if (!REC.steps.length) {
    box.className = "muted";
    box.textContent = "还没有段落";
    $("recMeta").textContent = "0 段";
    return;
  }
  box.className = "";
  let html = '<table class="st"><tr><th></th><th>J1..J6</th><th style="text-align:right">停顿</th></tr>';
  REC.steps.forEach((s, i) => {
    html += '<tr><td class="i">' + (i + 1) + "</td><td>"
      + s.joints.map(v => Number(v).toFixed(1)).join(" ") + "</td>"
      + '<td class="h">' + (s.hold_ms || 0) + "ms</td></tr>";
  });
  html += "</table>";
  box.innerHTML = html;
  const total = REC.steps.reduce((a, s) => a + (s.hold_ms || 0), 0);
  $("recMeta").textContent = REC.steps.length + " 段 · 停顿 " + total + " ms";
}

async function recCall(path, body) {
  if (REC.busy) return null;
  REC.busy = true;
  try {
    const j = await (await apiFetch(path, {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body || {}),
    })).json();
    if (path === "/arm/record/play") return j;
    if (j.draft) { REC.steps = j.draft.steps || REC.steps; renderRecSteps(); }
    else if (j.steps && Array.isArray(j.steps)) { REC.steps = j.steps; renderRecSteps(); }
    return j;
  } catch (e) {
    $("recMsg").textContent = "失败：" + ((e && e.message) || e);
    $("recMsg").style.color = "#fca5a5";
    return null;
  } finally {
    REC.busy = false;
    syncDock();
  }
}

async function recLoadStore() {
  try {
    const j = await (await apiFetch("/arm/record")).json();
    REC.steps = (j.draft && j.draft.steps) || [];
    renderRecSteps();
    renderRecStore(j.actions || []);
    $("recStoreStat").textContent = (j.count || 0) + " 条";
    $("tagRec").textContent = String((j.count || 0) + REC.steps.length);
  } catch (e) { /* 服务没起来 */ }
}

function renderRecStore(list) {
  const box = $("recList");
  if (!box) return;
  box.innerHTML = "";
  if (!list.length) {
    box.innerHTML = '<span class="empty">还没有存过</span>';
    return;
  }
  list.forEach(a => {
    const chip = document.createElement("span");
    chip.className = "chip";
    const open = document.createElement("button");
    open.textContent = a.name;
    open.title = a.steps.length + " 段";
    open.className = (REC.name === a.name) ? "on" : "";
    open.onclick = () => { REC.name = a.name; REC.previewed = false;
      $("recSel").textContent = "「" + a.name + "」" + a.steps.length + " 段";
      selectTarget("record"); setDockRes("已选「" + a.name + "」；请播放预览。"); };
    const del = document.createElement("button");
    del.className = "del"; del.textContent = "×"; del.title = "删除";
    del.onclick = async () => {
      if (!confirm("删除「" + a.name + "」？文件里也会删掉。")) return;
      await apiFetch("/arm/record/delete", { method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ name: a.name }) }).then(r => r.json()).catch(() => null);
      if (REC.name === a.name) { REC.name = ""; $("recSel").textContent = "—"; }
      recLoadStore();
    };
    chip.appendChild(open); chip.appendChild(del);
    box.appendChild(chip);
  });
}



// ---------------------------------------------------------------- 演示
// ?demo=wang 会自动画好一组多笔轨迹并播放，用来「让模型动起来」。
// 笔顺按「王」：上横 → 中横 → 一竖 → 下横，四笔，笔与笔之间有完整的抬笔。
const PAD_DEMOS = {
  wang: [
    [[0.20, 0.25], [0.80, 0.25]],
    [[0.26, 0.50], [0.74, 0.50]],
    [[0.50, 0.24], [0.50, 0.78]],
    [[0.20, 0.78], [0.80, 0.78]],
  ],
  two: [
    [[0.20, 0.35], [0.78, 0.35]],
    [[0.30, 0.70], [0.70, 0.70]],
  ],
};

async function padDemo(name) {
  const strokes = PAD_DEMOS[name] || PAD_DEMOS.wang;
  PAD.strokes = strokes.map((s) => s.map((p) => p.slice()));
  PAD.pts = [];
  padRedraw();
  await padPlan("preview");                 // 先规划 + 把轨迹画出来（臂不动）
  if (PAD.steps && PAD.steps.length) startPadPlayback();   // 再按当前倍速走一遍
}

// ---------------------------------------------------------------- 启动
async function main() {
  if (SIM_MODE) await enterSim();
  MODEL = await jget("/arm/model");
  const cellAll = await jget("/arm/cell");
  CELL = cellAll.cell;
  PROXIES = cellAll.proxies || [];
  TOOLCAPS = (CELL.tool && CELL.tool.capsules) || [];
  TH = { safe_mm: cellAll.thresholds.safe_mm, warn_mm: cellAll.thresholds.warn_mm };
  $("thSafe").textContent = TH.safe_mm;
  $("thWarn").textContent = TH.warn_mm;
  $("sObs").textContent = (CELL.obstacles || []).map(o => o.name).join(" · ");

  buildCell();
  BASE_OBS = (CELL.obstacles || []).slice();
  if (!SIM_MODE) setupCamPlane();
  await buildRobot();
  buildProxyLines();
  buildJoints();
  initCards();
  padInit();
  await loadConfig();
  if (SIM_MODE) await teachRefresh();

  target = POSES.ready.slice();
  joints = POSES.ready.slice();
  syncSliders();
  setFollow(true);
  resize();

  const q = new URLSearchParams(location.search);
  const panel = q.get("panel");
  showPage(panel === "trace" ? "pg1" : (PAGES[panel] ? panel : "pg1"));
  if (q.has("joints")) {
    const arr = q.get("joints").split(",").map(Number);
    if (arr.length === 6 && arr.every(Number.isFinite)) {
      joints = arr.slice(); target = arr.slice(); setFollow(false); syncSliders();
    }
  }

  $("btnEnable").onclick = () => setArmEnabled(true);
  $("btnDisable").onclick = () => setArmEnabled(false);
  $("btnDrag").onclick = () => setArmDrag(!armDragging);
  updateEnableUI();

  // ?demo=wang：自动画一组多笔轨迹并播放，用来「让模型动起来」
  if (!SIM_MODE && q.has("demo")) {
    setTimeout(() => { padDemo(q.get("demo") || "wang"); }, 600);
  }
  document.querySelectorAll("[data-pose]").forEach(b => b.onclick = () => {
    setFollow(false);
    target = POSES[b.dataset.pose].slice();
    syncSliders();
    checkedPath = null;
    setDockRes("姿态已改，先校验", "");
    syncDock();
  });
  $("btnSavePose").onclick = savePose;
  $("btnReloadPoses").onclick = () => loadSavedPoses(true);
  $("poseName").addEventListener("keydown", (e) => {
    if (e.key === "Enter") { e.preventDefault(); savePose(); }
  });
  $("btnCableMark").onclick = async () => {
    try {
      const j = await (await apiFetch("/arm/cable/mark", { method: "POST",
        headers: { "Content-Type": "application/json" }, body: "{}" })).json();
      if (j.ok) updateCable(j);
      setDockRes("已把当前姿态标记为未缠", "#86efac");
    } catch (e) {
      setDockRes("标记失败", "#fca5a5");
    }
  };
  $("cbProxies").onchange = (e) => {
    if (proxyLines) proxyLines.visible = e.target.checked;
    if (e.target.checked && safety) updateProxyLines(safety.caps);
  };
  $("cbKeepout").onchange = (e) => {
    keepoutMeshes.forEach(m => { m.visible = e.target.checked; });
  };
  $("cbTrail").onchange = (e) => {
    if (trailLine) trailLine.visible = e.target.checked;
  };
  $("cbCam").onchange = (e) => {
    camOn = e.target.checked;
    const vis = !!(!SIM_MODE && camOn && SCENE && SCENE.calibrated
                   && SCENE.camera && SCENE.camera.running);
    if (camPlane) {
      camPlane.visible = vis;
      if (vis) applyCamUV();
    }
  };

  // ---- 执行目标 / 动作台 ----
  $("selTarget").onchange = (e) => { dockTarget = e.target.value; syncDock(); };
  $("btnDockCheck").onclick = () => {
    if (dockTarget === "joints") checkPath();
    else if (dockTarget === "record") dockPreview(false);
    else if (dockTarget === "action") runArmAction(ACT_NAME, false);
    else if (PAD.plan?.kind === "text" || (!padStrokeCount() && $("txtHanzi").value.trim())) hanziPlan();
    else padPlan("preview");
  };
  $("btnDockPlay").onclick = () => dockPlay();
  $("btnDockHome").onclick = () => padHome();
  $("btnDockReset").onclick = () => padReset();
  $("btnReconnect").onclick = () => armReconnect();
  function zoomView(multiplier) {
    const offset = camera.position.clone().sub(controls.target);
    offset.setLength(Math.max(controls.minDistance, Math.min(controls.maxDistance, offset.length() * multiplier)));
    camera.position.copy(controls.target).add(offset);
    controls.update();
  }
  $("btnZoomIn").onclick = () => zoomView(0.8);
  $("btnZoomOut").onclick = () => zoomView(1.25);
  $("src").onclick = () => { setFollow(!following); if (following) poll(); };

  $("btnDockSend").onclick = () => dockRun(false);
  $("btnDockForce").onclick = () => dockRun(true);

  // ---- 参数页 ----
  $("btnParamSave").onclick = $("btnTraceParamSave").onclick = async () => {
    if (paramSaving || !Object.keys(paramDraft).length) return;
    const submitted = { ...paramDraft };
    const invalid = Object.entries(submitted).find(([, value]) =>
      (Array.isArray(value) ? value : [value]).some(v => typeof v === "number" && !Number.isFinite(v)));
    if (invalid) {
      const message = "请填写有效数字：" + (PARAMS.find(s => s.key === invalid[0])?.label || invalid[0]);
      sayChanged($("paramStat"), message);
      sayChanged($("traceParamStat"), message);
      return;
    }
    paramSaving = true;
    $("btnParamSave").disabled = $("btnParamReload").disabled = true;
    try {
      if (await pushParams(submitted)) {
        for (const key of Object.keys(submitted)) {
          if (paramDraft[key] === submitted[key]) delete paramDraft[key];
        }
        applyConfig(PARAM_VALUES);
      }
    } finally {
      paramSaving = false;
      $("btnParamSave").disabled = $("btnTraceParamSave").disabled = !Object.keys(paramDraft).length;
      $("btnParamReload").disabled = $("btnTraceParamReload").disabled = false;
      sayChanged($("traceParamStat"), $("btnTraceParamSave").disabled ? "已保存并读回" : "有未保存修改");
      if (Object.keys(paramDraft).length) sayChanged($("paramStat"), "有未保存修改");
    }
  };
  $("btnParamReload").onclick = $("btnTraceParamReload").onclick = () => {
    if (paramSaving) return;
    paramDraft = {};
    $("btnParamSave").disabled = $("btnTraceParamSave").disabled = true;
    sayChanged($("traceParamStat"), "已放弃未保存修改");
    if (PARAM_VALUES) applyConfig(PARAM_VALUES);
    loadConfig(true);
  };

  // ---- 录制页 ----
  $("btnRecStart").onclick = async () => {
    const j = await recCall("/arm/record/start",
      { speed: Math.max(1, Math.min(100, Number($("enSpeed").value) || 20)) });
    if (j?.ok) { $("recStat").textContent = "录制中"; $("recStat").style.color = "#86efac"; }
  };
  $("btnRecCap").onclick = async () => {
    const j = await recCall("/arm/record/capture", {
      hold_ms: Math.max(0, Math.min(6000, Number($("recHold").value) || 0)),
      label: $("recLabel").value || "",
    });
    if (!j) return;
    if (j.skipped) {
      $("recMsg").textContent = "没记：" + (j.reason || "");
      $("recMsg").style.color = "#fbbf24";
    } else {
      $("recMsg").textContent = "已记第 " + (j.count || 0) + " 段（" + (j.source === "robot" ? "真机" : "仿真") + "）";
      $("recMsg").style.color = "#86efac";
      $("recStat").textContent = "录制中";
    }
    REC.previewed = false;
    $("tagRec").textContent = String(REC.steps.length);
    $("recLabel").value = "";
  };
  $("btnRecUndo").onclick = () => recCall("/arm/record/undo", {});
  $("btnRecClear").onclick = async () => {
    if (!confirm("清空当前草稿？已保存的动作不受影响。")) return;
    await recCall("/arm/record/clear", {});
    $("recStat").textContent = "未开始";
    $("recStat").style.color = "";
    $("recMsg").textContent = "—";
    REC.previewed = false;
    syncDock();
  };
  $("btnRecSave").onclick = async () => {
    if (!REC.steps.length) { $("recMsg").textContent = "先记几段"; return; }
    const j = await recCall("/arm/record/save",
      { name: $("recName").value || "", speed: Number($("enSpeed").value) || 20 });
    if (!j) return;
    if (!j.ok) {
      $("recMsg").textContent = "保存失败：" + (j.error || "");
      $("recMsg").style.color = "#fca5a5";
      return;
    }
    $("recMsg").textContent = (j.replaced ? "已更新「" : "已保存「")
      + j.action.name + "」" + j.action.steps.length + " 段";
    $("recMsg").style.color = "#86efac";
    $("recName").value = "";
    REC.steps = [];
    renderRecSteps();
    recLoadStore();
    syncDock();
  };

  if (SIM_MODE) {
    if (!simSession) throw new Error(simIssue);
    simLoading = false;
    simTransition = "";
    renderSource(); updateEnableUI(); syncDock();
  }
  requestAnimationFrame(tick);
  poll();
  setInterval(poll, 150);
  loadArmActions();
  loadSavedPoses(false);
  recLoadStore();
  pollScene();
  setInterval(pollScene, 400);
  setInterval(teachLive, 300);
  if (!SIM_MODE) setInterval(pollCamFrame, 450);

  // 当场应用手型（拳握 = 握笔）：发给总线上的手。仿真手直接闭合，
  // 3D 里拳头收拢、笔杆亮出来（显隐在 updateHand 里跟卷曲度绑死）。
  // 注意：真手接上来（--bus can）之后这个按钮会动真手，按之前想清楚。
  const applyHand = async (name) => {
    const el = $("handApplyStat");
    if (!await askReal("灵巧手将改变手型，确认手指周围无人或异物？", "handApplyStat", { hand: true, arm: false })) return;
    try {
      const j = await (await apiFetch("/action", {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ name }),
      })).json();
      if (el) el.textContent = j.ok ? (name === "fist" ? "握拳已下发" : "已下发")
                                   : (j.error || "失败");
    } catch (e) { if (el) el.textContent = "服务没连上"; }
  };
  if ($("btnHandFist")) $("btnHandFist").onclick = () => applyHand("fist");
  if ($("btnHandOpen")) $("btnHandOpen").onclick = () => applyHand("open");
}

async function loadConfig(announce) {
  try {
    const j = await jget("/arm/trace/config");
    if (!j.ok) throw new Error(j.error || "未读取到工作台配置");
    applyConfig(j);
    if (announce) {
      $("paramStat").textContent = "已重读";
      $("paramStat").style.color = "#86efac";
      setTimeout(() => { $("paramStat").textContent = "已同步"; $("paramStat").style.color = ""; }, 1600);
    }
  } catch (e) {
    if (SIM_MODE && simLoading) throw e;
    if (announce) $("paramStat").textContent = "重读失败：" + e.message;
  }
}

// ---------------------------------------------------------------- 动作台：三路汇一
let ACT_NAME = "";
let ACT_PREVIEW = false;

async function dockPlay() {
  if (dockBusy) return;
  if (dockTarget === "trace") {
    if (!PAD.steps && padStrokeCount()) await padPlan("preview");
    else if (!PAD.steps && $("txtHanzi").value.trim()) await hanziPlan();
    if (PAD.steps && PAD.steps.length) startPadPlayback();
    return;
  }
  if (dockTarget === "record") {
    if (!REC.name) { setDockRes("先在「录制」里选一条", "#fbbf24"); return; }
    await dockPreview(true);
    return;
  }
  if (dockTarget === "action") {
    if (!ACT_NAME) { setDockRes("先在「动作库」里选一个动作", "#fbbf24"); return; }
    await runArmAction(ACT_NAME);
    return;
  }
  setDockRes("当前姿态没有可播放的动画", "");
}

async function dockPreview(animate) {
  if (dockTarget !== "record" || !REC.name) return;
  const name = REC.name, startedStop = stopVersion;
  REC.previewed = false;
  const j = await recCall("/arm/record/play", { name, apply: false });
  if (!j || REC.name !== name || stopVersion !== startedStop) return;
  if (!j.ok) { setDockRes("预览失败：" + (j.error || "无法生成计划"), "#fca5a5"); return; }
  REC.previewed = true; setStep(2);
  if (animate) animateArmSteps(j.steps, 200);
  setDockRes("模型预览 · " + j.steps.length + " 段（设备未动）", "#86efac");
  setDockProg(1); syncDock();
}

async function dockRun(force) {
  const why = dockReadiness(force);
  if (why) { reportTargetIssue(why); return; }
  if (dockTarget === "trace") { dockBusy = true; try { await padSend(force); } finally { dockBusy = false; syncDock(); } return; }
  if (dockTarget === "record") {
    if (!REC.name) { setDockRes("先选一条录制的动作", "#fbbf24"); return; }
    const name = REC.name;
    if (!await askReal(force ? "强制执行会放宽碰撞和视觉检查，确认工作区无人？"
      : "机械臂将重放选定的录制动作，确认工作区无人？", "recMsg", { enabled: true, force })) return;
    if (name !== REC.name || dockBusy) return;
    const startedStop = stopVersion;
    REC.previewed = false;
    dockBusy = true; setStep(3);
    try {
      const j = await (await apiFetch("/arm/record/play", {
        method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ name, apply: true, force: !!force,
          speed: Number($("enSpeed").value) || 20 }),
      })).json();
      if (startedStop !== stopVersion) return;
      if (j.ok && j.moved) {
        setStep(j.complete === true || j.arrived === true ? 4 : 3);
        setDockRes("已回放 " + (j.steps_done || []).length + "/" + j.steps.length + " 段"
          + (j.min_clearance_mm != null ? " · 最小 " + j.min_clearance_mm + " mm" : ""), "#86efac");
        setDockProg(1);
      } else {
        setDockRes("未执行：" + (j.error || j.reason || ""), "#fca5a5");
      }
      poll();
    } catch (e) { if (startedStop === stopVersion) setDockRes("执行结果未知：" + e.message, "#fca5a5"); }
    finally { dockBusy = false; syncDock(); }
    return;
  }
  dockBusy = true; syncDock();
  try {
    if (dockTarget === "action") await runArmAction(ACT_NAME, true);
    else await sendToRobot(force);
  } finally { dockBusy = false; syncDock(); }
}


$("btnArmStop").onclick = stopArmMotion;
main().catch(err => {
  if (SIM_MODE) {
    const reason = simIssue || "拟真工作台初始化失败：" + (err?.message || err);
    simLoading = false;
    simTransition = "";
    invalidateSim(reason);
    $("readout").textContent = reason;
  } else $("readout").textContent = "启动失败：" + (err && err.message || err);
});
</script>
</body>
</html>
"""
