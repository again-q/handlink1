"""把 armview 页面里真实的那几个播放函数抽出来，在 node 里跑一遍。

为什么要这么麻烦：这次的问题（播放来回卡）全在浏览器侧，Python 单测碰不到。
把 ``playTrace`` / ``stopTrace`` 原样抽出来、配上最小桩，就能在 CI 里复现
「两条 rAF 循环同时写 joints」这种事。没有 node 就跳过，不挡别人的测试。

    python -m unittest tests.test_armview_playback
"""
from __future__ import annotations

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from handlink import armview  # noqa: E402


def _find_node() -> str | None:
    for name in (os.environ.get("HANDLINK_NODE"), "node", "node.exe"):
        if not name:
            continue
        p = shutil.which(name)
        if p:
            return p
    # DSH 运行时自带的 node（本机 PATH 里没有）
    hits = sorted(Path.home().glob(
        ".dsh/dsh-runtimes/*/dependencies/node/bin/node.exe"))
    if hits:
        return str(hits[0])
    return None


def _body(src: str, name: str) -> str:
    """按大括号配对，把 ``function name(...) {...}`` 整段抠出来（含 function 头）。"""
    key = "function %s(" % name
    i = src.find(key)
    if i < 0:
        raise AssertionError("页面里找不到 function %s" % name)
    if src[i - 6:i] == "async ":
        i -= 6
    j = re.search(r"\)\s*\{", src[i:]).end() + i - 1
    depth = 0
    for k in range(j, len(src)):
        ch = src[k]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return src[i:k + 1]
    raise AssertionError("function %s 的大括号没闭合" % name)


PRELUDE = r"""
'use strict';
// ---- 最小桩：只留播放函数真正用到的东西 ----
let joints = [0, 0, 0, 0, 0, 0];
let target = [0, 0, 0, 0, 0, 0];
let following = true;
let live = true;
let clock = 0;
let queue = [];
let renders = [];
let padPlayGen = 0;
let padTipLine = null;
let actTimer = null;
const clearTimeout = () => { actTimer = null; };
const PAD = { playing: false, progress: 0 };
const setFollow = (on) => { following = on; };
const nowMs = () => clock;
const raf = (fn) => { queue.push(fn); };
const syncSliders = () => {};
const updatePoseTable = () => {};
const padTraceTo = () => {};
const poseOf = () => [0, 0, 0, 0, 0, 0];
const linkFrames = () => [];
const $ = () => ({ textContent: "" });
const realpose = [0, 0, 0, 0, 0, 0];      // 真机/仿真实测姿态：播放期间不动

const STEPS = Array.from({ length: 21 }, (_, i) => ({ joints: [i * 5, 0, 0, 0, 0, 0] }));

// 一帧（16 ms）= 浏览器的一次 rAF：
//   ① setInterval(poll, 150) 到点就先跑一次 → 有「跟随真机」就拿实测角覆盖 joints
//   ② tick() 按当前 joints 画一帧（renders 记的就是**用户看到的角度**）
//   ③ 排队的 rAF 回调依次跑（播放器的 frame 在这里把 joints 推到下一个插值）
// 注意 ② 在 ③ 之前：播放器写进去的值要下一帧才画出来，这正是页面现在的时序。
let pollAcc = 0;
function step(ms) {
  clock += ms;
  pollAcc += ms;
  if (pollAcc >= 150) {                       // poll() 的真实节拍
    pollAcc -= 150;
    if (following && live) {                  // poll() 里那段（修复前没有守卫）
      joints = realpose.slice();
      target = realpose.slice();
    }
  }
  const dt = ms / 1000;
  if (!following) {
    const k = 1 - Math.exp(-dt * 12);
    for (let i = 0; i < 6; i++) joints[i] += (target[i] - joints[i]) * k;
  }
  renders.push(joints[0]);                    // tick() 画出来的这一帧
  const due = queue; queue = [];
  for (const fn of due) fn();
}
function run(ms) { for (let t = 0; t < ms; t += 16) step(16); }
"""

DRIVER = r"""
const out = {};

/** 每个场景从「臂停在起点、页面正处于跟随真机模式」开始。 */
function reset() {
  joints = STEPS[0].joints.slice();
  target = joints.slice();
  renders = [];
  queue = [];
  PAD.playing = false;
  PAD.progress = 0;
  pollAcc = 0;
  following = true;          // 页面默认就是跟随（armview.py 启动时 setFollow(true)）
}

// ① 正常播一遍：必须单调走完，且不会因为 poll() 被拽回起点
reset();
playTrace(STEPS, 2000, 0);
run(2400);
out.mono = renders.slice();
out.afterPlayFollowing = following;

// ② 播到一半换倍速（真的走 startPadPlayback({resume:true})）：不许倒回起点
reset();
PAD.steps = STEPS;
PAD.speed = 1;
PAD.durationMs = 4000;
startPadPlayback();
run(800);
const mid = PAD.progress;
const beforeRestart = joints[0];
renders = [];                       // 只统计续播之后的帧
PAD.speed = 4;                      // 换到 4×，走的是「接着播」那条分支
startPadPlayback({ resume: true });
run(2400);
out.resumeFirst = renders[0];
// 重启后头几帧里最小走到哪：重播会掉回 0°，接着播会停在打断处
out.resumeMin = Math.min.apply(null, renders.slice(0, 6));
out.beforeRestart = beforeRestart;
out.resume = renders.slice();
out.midProgress = mid;

// ③ 反复点「播放」：旧循环必须靠代号退场，不能两条一起往 joints 上写。
//    判据 = 同一时刻排队的播放回调永远只有 1 条（0 = 播完了）。
reset();
playTrace(STEPS, 4000, 0);
run(300);
playTrace(STEPS, 4000, 0);
run(300);
playTrace(STEPS, 4000, 0);
let maxQueued = 0;
for (let i = 0; i < 240; i++) {
  step(16);
  if (queue.length > maxQueued) maxQueued = queue.length;
}
out.maxQueued = maxQueued;
out.repeatEnd = joints[0];

console.log(JSON.stringify(out));
"""


@unittest.skipUnless(_find_node(), "没有 node，跳过浏览器侧播放逻辑的回归测试")
class TestPlaybackLoop(unittest.TestCase):
    def setUp(self):
        src = armview.HTML
        fn = "\n".join(_body(src, n) for n in
                       ("stopTrace", "playTrace", "padPlayMs", "updatePadSpeedHint",
                        "startPadPlayback", "animateArmSteps"))
        self.js = PRELUDE + fn + DRIVER
        self.node = _find_node()

    def _run(self):
        # 沙箱里系统临时目录可能删不掉，脚本挪到 .tmp/ 下，用完自己删
        tmp = ROOT / ".tmp"
        tmp.mkdir(exist_ok=True)
        fd, name = tempfile.mkstemp(suffix=".mjs", dir=str(tmp))
        os.close(fd)
        p = Path(name)
        try:
            p.write_text(self.js, encoding="utf-8")
            r = subprocess.run([self.node, str(p)], capture_output=True, text=True,
                               encoding="utf-8", timeout=120)
        finally:
            p.unlink(missing_ok=True)
        self.assertEqual(r.returncode, 0, r.stderr)
        return json.loads(r.stdout.strip().splitlines()[-1])

    def test_single_pass_is_monotonic(self):
        """播一遍：J1 只能朝前走，不能被 150 ms 一次的 poll 拽回真机姿态。"""
        seq = self._run()["mono"]
        back = [(seq[i - 1], seq[i]) for i in range(1, len(seq)) if seq[i] < seq[i - 1] - 0.2]
        self.assertEqual(back, [], "播放过程中倒退了 %d 帧，头几处：%s" % (len(back), back[:3]))
        self.assertGreater(seq[-1], 95.0, "没播到终点")

    def test_playback_leaves_follow_mode(self):
        """播放的是规划轨迹，必须离开「跟随真机」，否则播完会被拉回实测角。"""
        self.assertFalse(self._run()["afterPlayFollowing"])

    def test_resume_keeps_progress(self):
        """换倍速续播：从当前进度接着走，不许跳回起点。"""
        d = self._run()
        self.assertGreater(d["midProgress"], 0.05)
        self.assertGreater(d["beforeRestart"], 2.0)
        # 重启后头几帧不许掉回起点（重播会掉到 0°）
        self.assertAlmostEqual(d["resumeMin"], d["beforeRestart"], delta=6.0,
                               msg="续播后掉到了 %.1f°，打断时在 %.1f°"
                                   % (d["resumeMin"], d["beforeRestart"]))
        back = [1 for i in range(1, len(d["resume"])) if d["resume"][i] < d["resume"][i - 1] - 0.2]
        self.assertEqual(len(back), 0, "续播过程中倒退了 %d 帧" % len(back))

    def test_repeated_play_has_no_ghost_loop(self):
        """反复点播放：旧循环必须靠代号退场，不能两条一起往 joints 上写。"""
        d = self._run()
        # 任何时刻排队的播放回调都不该超过 1 条；2 条以上就是「幽灵循环」还活着
        self.assertLessEqual(d["maxQueued"], 1,
                             "同一时刻有 %d 条播放循环在跑（旧循环没退场）" % d["maxQueued"])
        self.assertGreater(d["repeatEnd"], 95.0, "最后一次播放没走到终点")


@unittest.skipUnless(_find_node(), "没有 node")
class TestWorkbenchRequests(TestPlaybackLoop):
    # 共用 Node 离线执行器；只注册额外用例，不重复播放测试。
    test_single_pass_is_monotonic = test_playback_leaves_follow_mode = None
    test_resume_keeps_progress = test_repeated_play_has_no_ghost_loop = None

    def test_writing_plan_uses_correct_endpoint_and_invalidates(self):
        src = armview.HTML
        self.js = r'''
const assert = (ok, label) => { if (!ok) throw new Error(label); };
const els = new Map();
const $ = id => { if (!els.has(id)) els.set(id, { value: '', checked: false, style: {} }); return els.get(id); };
const PAD = { revision: 0 };
const WIZ = {};
const SIM_MODE = false;
let stopVersion = 0;
let guard = async () => true;
const askReal = () => guard();
const calls = [];
const step = { joints: [0,0,0,0,0,0] };
const planResponse = { ok: true, preview_token: 'preview-from-service', steps: [step],
  report: { n_strokes: 1 }, config: { hand: { enabled: false } } };
let reply;
const jpost = (path, body) => { calls.push([path, body]); return reply || Promise.resolve(planResponse); };
const fetch = async (path, opts) => {
  calls.push([path, JSON.parse(opts.body)]);
  return { ok: true, json: async () => ({ ok: true, moved: true }) };
};
const apiFetch = (...args) => fetch(...args);
const syncDock = () => {}, wizRender = () => {}, setDockRes = () => {}, setDockProg = () => {},
      setStep = () => {}, selectTarget = () => {}, padShowPhysics = () => {}, poll = () => {},
      padShowTip = () => {}, stopTrace = () => {}, padClearTip = () => {}, padTraceTo = () => {},
      padShowPen = () => {}, poseOf = () => [], linkFrames = () => [], reportTargetIssue = () => {};
$('txtHanzi').value = '永'; $('numGap').value = '0'; $('numEm').value = '100';
$('selHandPose').value = 'fist'; $('cbHome').checked = true;
''' + '\n'.join(_body(src, n) for n in ('padDropPlan', 'writingInput', 'previewWriting', 'padSend')) + r'''
await previewWriting('text', null);
assert(PAD.plan.kind === 'text', 'text plan');
await padSend(false);
assert(calls[0][0] === '/arm/text' && calls[0][1].apply === false, 'preview endpoint');
assert(calls[1][0] === '/arm/text' && calls[1][1].apply === true, 'execute endpoint');
const { force, preview_token, ...execution } = calls[1][1];
assert(preview_token === planResponse.preview_token, 'approved preview token is submitted unchanged');
assert(execution.speed === calls[0][1].speed, 'speed matches approved preview');
assert(execution.config.hand_home_enabled === false, 'preserve preview hand action policy');
const { hand_home_enabled, ...config } = execution.config;
assert(JSON.stringify({...execution, config, apply: false}) === JSON.stringify(calls[0][1]), 'same preview inputs');
assert(execution.gap_mm === 0 && execution.config.home_enabled && !('seed' in execution), 'contract');
const strokes = [[[0.1,0.1],[0.5,0.5]]];
await previewWriting('trace', strokes);
await padSend(false);
assert(calls[3][0] === '/arm/trace' && calls[3][1].apply && calls[3][1].strokes.length === 1, 'draw execute');
assert(calls[3][1].preview_token === planResponse.preview_token, 'drawing sends preview token');
let resolve;
reply = new Promise(r => { resolve = r; });
const pending = previewWriting('text', null);
padDropPlan(); // input / drawing invalidates even if a response is still in flight
resolve(planResponse);
await pending;
await padSend(false);
assert(!PAD.plan && calls.length === 5, 'stale preview revived');
reply = null;
await previewWriting('text', null);
guard = async () => { padDropPlan(); return true; };
await padSend(false);
assert(calls.length === 6, 'submit after editing during state check');
console.log('{}');
'''
        self._run()

    def test_source_gate_and_stop_response(self):
        src = armview.HTML
        self.js = r'''
const assert = (ok, label) => { if (!ok) throw new Error(label); };
let SIM_MODE = true, simTransition = '', stopBusy = false, stopVersion = 0;
let simSession = {epoch: 'unit'};
const apiFetch = (...args) => fetch(...args);
let lastConfirmedArmSim = true, checkedPath = null, ACT_PREVIEW = false;
const REC = {};
const armBusy = true, dockBusy = true;
const nodes = {};
const $ = id => nodes[id] ||= {};
const syncDock = () => {}, updateEnableUI = () => {}, poll = () => {}, padDropPlan = () => {};
let posts = 0, reject = true, why = '';
const fetch = async (url, opts) => {
  assert(url === '/arm/stop' && opts.method === 'POST', 'wrong stop endpoint');
  posts++;
  return { ok: !reject, json: async () => ({ ok: !reject, error: '控制器拒绝' }) };
};
const reportTargetIssue = msg => { why = msg; };
const good = { sim: true, online: true, pose_source: 'robot', enabled: true, hand: { source: '总线 /state（sim）' } };
let snapshot = good;
const readArmStatus = async () => snapshot;
const confirm = () => { throw new Error('sim should not need real confirmation'); };
''' + '\n'.join(_body(src, n) for n in ('sayChanged', 'handSource', 'targetIssue', 'askReal', 'stopArmMotion')) + r'''
assert(await askReal('tip'), 'sim blocked despite matching state');
snapshot = { ...good, sim: false };
assert(!await askReal('tip') && why.includes('不在拟真'), 'real accepted from sim');
snapshot = { ...good, hand: { source: '总线 /state（can）' } };
assert(!await askReal('tip', null, {hand:true}) && why.includes('CAN'), 'wrong hand');
snapshot = { ...good, online:false };
assert(!await askReal('tip'), 'stale arm accepted');
await stopArmMotion();
assert(posts === 1 && $('stopStatus').textContent.includes('控制器拒绝'), 'busy stop or error ignored');
reject = false;
await stopArmMotion();
assert(posts === 2 && $('stopStatus').textContent.includes('是否停稳须核对'), 'false stop confirmation');
lastConfirmedArmSim = false;
await stopArmMotion();
assert(posts === 2, 'stop from wrong workbench');
console.log('{}');
'''
        self._run()


if __name__ == "__main__":
    unittest.main(verbosity=2)
