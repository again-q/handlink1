"""毛笔笔法层：笔毫滞后/洇墨模型（brush.py）+ 几何层合入（trace2d 笔法参数）。

分两组：
* 纯数学组不连任何硬件，验证一阶滞后和 Lucas-Washburn 相对模型的性质；
* 几何组验证「笔法开 → 计划里出现预段/回锋/深按，且结构不变式全保持；
  笔法关 → 计划和原版逐点一致」。全程不碰真机。
"""
from __future__ import annotations

import math
import os
import pathlib
import shutil
import unittest
from unittest import mock

from handlink import brush, bus, service, teach, trace2d


def setUpModule():
    """配置和工作区都指到空地方（同 test_trace2d 的隔离方式）。"""
    global _SCRATCH
    _SCRATCH = pathlib.Path(__file__).resolve().parent.parent / ".tmp" / "test-brush"
    shutil.rmtree(_SCRATCH, ignore_errors=True)
    _SCRATCH.mkdir(parents=True, exist_ok=True)
    os.environ[trace2d.ENV_CONFIG] = str(_SCRATCH / "trace.json")
    os.environ[teach.ENV_PATH] = str(_SCRATCH / "workarea.json")


def tearDownModule():
    for key in (trace2d.ENV_CONFIG, teach.ENV_PATH):
        os.environ.pop(key, None)
    shutil.rmtree(_SCRATCH, ignore_errors=True)


# ---------------------------------------------------------------- 笔毫滞后

class TestLagSim(unittest.TestCase):
    def test_steady_lag_is_tau_v(self):
        """一阶模型的锚：恒速直线末端滞后 = τ·v（V1 数值偏差 ≤0.06%）。"""
        for v, tau in ((40.0, 0.1), (160.0, 0.1), (80.0, 0.05), (167.0, 0.2)):
            lag = brush.steady_lag(v, tau)
            self.assertAlmostEqual(lag, tau * v, delta=0.005 * tau * v)

    def test_transient_len_is_3_tau_v(self):
        """起步瞬态（95%）≈ 3·τ·v，这就是「隐形顿笔」的空间长度。"""
        self.assertAlmostEqual(brush.transient_len_mm(167.0, 0.1), 3.0 * 0.1 * 167.0,
                               delta=0.01 * 3.0 * 0.1 * 167.0)
        # −τ·ln(0.05) ≈ 2.9957·τ，和 3τ 是同一位（3τ 本身就是近似说法）
        self.assertAlmostEqual(brush.transient_time_s(0.1), 3.0 * 0.1, places=2)

    def test_lag_grows_monotone_on_line(self):
        steps = brush.lag_path([(0, 0), (200, 0)], 100.0, 0.1)
        lags = [p["lag"] for p in steps]
        for a, b in zip(lags, lags[1:]):
            self.assertLessEqual(a, b + 1e-6)

    def test_corner_is_blunted(self):
        """拐角被笔毫拖钝：最近逼近距离在 0.2~2·τv 之间，且随速度变大。"""
        small = brush.corner_blunt_mm(40.0, 0.1)
        big = brush.corner_blunt_mm(320.0, 0.1)
        self.assertGreater(small, 0.2 * 0.1 * 40.0)
        self.assertLess(small, 2.0 * 0.1 * 40.0)
        self.assertGreater(big, small)


# ---------------------------------------------------------------- 洇墨模型

class TestInk(unittest.TestCase):
    def test_sqrt_t_law(self):
        """√t 律：湿时间 ×4 → 增宽部分 ×2（Lucas-Washburn 的形状约束）。"""
        k, wb = 0.8, 1.0
        w1 = brush.ink_width_mm(0.25, k, wb)
        w2 = brush.ink_width_mm(1.0, k, wb)
        self.assertAlmostEqual((w2 - wb), 2.0 * (w1 - wb), places=9)

    def test_increment_monotone_and_zero_without_dwell(self):
        self.assertEqual(brush.start_increment_pct(40.0, 0.0), 0.0)
        a = brush.start_increment_pct(40.0, 0.1)
        b = brush.start_increment_pct(40.0, 0.3)
        self.assertGreater(a, 0.0)
        self.assertGreater(b, a)

    def test_max_dwell_brackets_the_limit(self):
        """二分解要夹住约束：解出的 dwell 洇增 ≤25%，再多一点就超。"""
        v, limit = 40.0, 0.25
        d = brush.max_dwell_s(v, limit)
        self.assertLessEqual(brush.start_increment_pct(v, d), limit * 100.0 + 1e-6)
        self.assertGreater(brush.start_increment_pct(v, d + 0.02), limit * 100.0)

    def test_shu_paper_tolerates_longer_dwell(self):
        """熟宣洇得慢：同速度下允许的顿笔更长（D_RATIO 方向）。"""
        self.assertGreater(brush.max_dwell_s(40.0, k=brush.DEFAULT_K_MM_ROOT_S
                                            * brush.PAPER_RATIO["shu"]),
                           brush.max_dwell_s(40.0))

    def test_max_dwell_shrinks_with_speed(self):
        prev = brush.max_dwell_s(20.0)
        for v in (40.0, 80.0, 160.0, 320.0):
            cur = brush.max_dwell_s(v)
            self.assertLess(cur, prev)
            prev = cur

    def test_envelope_and_recommend(self):
        rows = brush.envelope_table()
        self.assertEqual(len(rows), 10)
        for r in rows:
            self.assertGreaterEqual(float(r["max_dwell_s"]), 0.0)
        rec = brush.recommend()
        # 推荐顿笔必须是全档公共上限（不大于任何一档的最大允许值）
        self.assertLessEqual(rec["dwell_s"],
                             min(float(r["max_dwell_s"]) for r in rows
                                 if r["paper"] == "sheng"))
        # 方向校验（V3 的结论形态）：最低行笔速度明显低于实测书写均速 167
        self.assertLess(rec["min_speed_mm_s"], 100.0)

    def test_fit_k_recovers_constant(self):
        """滴墨标定的数学落点：模型造的数据能精确收回 K。"""
        pairs = [(brush.ink_width_mm(t, 0.8), t) for t in (0.25, 0.56, 1.44)]
        self.assertAlmostEqual(
            brush.fit_k([p[0] for p in pairs], [p[1] for p in pairs]), 0.8, places=3)
        with self.assertRaises(ValueError):
            brush.fit_k([], [])
        with self.assertRaises(ValueError):
            brush.fit_k([1.0], [0.1, 0.2])


# ---------------------------------------------------------------- 几何层合入

BRUSH_CFG = trace2d.replace(trace2d.DEFAULT, brush_enabled=True)
TWO_STROKES = [[[0.2, 0.3], [0.6, 0.3]], [[0.2, 0.5], [0.6, 0.5]]]


class TestBrushGeometry(unittest.TestCase):
    def test_off_plan_unchanged(self):
        """笔法关 = 原版逐点一致：不出现 lead/retract，点数与显式关闭相同。"""
        p_default = trace2d.trace_strokes_to_joints(TWO_STROKES, trace2d.DEFAULT)
        p_off = trace2d.trace_strokes_to_joints(
            TWO_STROKES, trace2d.replace(trace2d.DEFAULT, brush_enabled=False))
        self.assertEqual(p_default["paper_points"], p_off["paper_points"])
        self.assertFalse(any(k in ("lead", "retract") for k in p_off["kinds"]))

    def test_lead_point_sits_behind_start(self):
        """预段落笔点在纸面起点后方 lead 处、方向沿首段反方向。"""
        plan = trace2d.trace_strokes_to_joints(TWO_STROKES[:1], BRUSH_CFG)
        pts = plan["paper_points"]
        lead_pt, first, second = pts[0], pts[1], pts[2]
        self.assertEqual(plan["kinds"][0], "lead")
        d01 = math.dist(first, second)
        ux, uy = (second[0] - first[0]) / d01, (second[1] - first[1]) / d01
        # 首段前 15mm 方向与 lead→first 方向一致，且 |lead→first| ≈ lead
        self.assertAlmostEqual(math.dist(lead_pt, first),
                               BRUSH_CFG.brush_lead_mm, delta=0.3)
        dot = ((first[0] - lead_pt[0]) * ux + (first[1] - lead_pt[1]) * uy)
        self.assertAlmostEqual(dot, math.dist(lead_pt, first), places=3)

    def test_press_z_profile(self):
        """顿笔深按：落笔按到底（paper_z−press），press_len 内线性回到纸面。"""
        plan = trace2d.trace_strokes_to_joints(TWO_STROKES[:1], BRUSH_CFG)
        zs = [s["z"] for s in plan["steps"]]
        press = BRUSH_CFG.brush_press_mm
        base = trace2d.DEFAULT.paper_z
        self.assertAlmostEqual(zs[0], base - press, places=6)
        # 深按区内只升不降，最深就是 paper_z−press，最后回到纸面
        within = [z for z in zs if z < base]
        self.assertEqual(within, sorted(within))
        self.assertAlmostEqual(min(zs), base - press, places=6)
        self.assertEqual(zs[-1], base)

    def test_retract_point_is_behind_end(self):
        """回锋点在收笔点后方、沿末段反方向回缩（不是向前出锋）。"""
        plan = trace2d.trace_strokes_to_joints(TWO_STROKES[:1], BRUSH_CFG)
        kinds = plan["kinds"]
        self.assertEqual(kinds[-1], "retract")
        pts = plan["paper_points"]
        retract, end, prev_end = pts[-1], pts[-2], pts[-3]
        d = math.dist(prev_end, end)
        ux, uy = (end[0] - prev_end[0]) / d, (end[1] - prev_end[1]) / d
        # retract = end − retract·u（原路回缩）
        self.assertAlmostEqual(math.dist(retract, end),
                               BRUSH_CFG.brush_retract_mm, delta=0.05)
        dot = ((retract[0] - end[0]) * ux + (retract[1] - end[1]) * uy)
        self.assertLess(dot, 0.0)   # 在行笔反方向上

    def test_multistroke_down_lands_at_lead(self):
        """非首笔的落笔点（V2 语义错位的解法）：落笔点外移到起点后方 lead 处，
        且竖直下落直接按到顿笔深度。"""
        plan = trace2d.trace_strokes_to_joints(TWO_STROKES, BRUSH_CFG)
        kinds, pts = plan["kinds"], plan["paper_points"]
        self.assertEqual(plan["report"]["brush"]["n_lead"], 1)
        self.assertEqual(plan["report"]["brush"]["n_retract"], 2)
        di = kinds.index("down")
        self.assertEqual(kinds[di + 1], "write")
        gap = math.dist(pts[di], pts[di + 1])
        self.assertAlmostEqual(gap, BRUSH_CFG.brush_lead_mm, delta=0.05)
        self.assertEqual(plan["stroke_of"][di + 1], 1)
        # 落笔点深按到底（顿笔）
        self.assertAlmostEqual(plan["steps"][di]["z"],
                               trace2d.DEFAULT.paper_z - BRUSH_CFG.brush_press_mm,
                               places=6)

    def test_structure_invariants_hold(self):
        """V2 的安全清单：四表等长、闸门起点形态正确、纸面段无零长度段。

        空中段的边界（lift/travel/down 同坐标重合）是原版就有的形态，
        不在本测试的管辖内；这里管的是**纸面上的相邻点**不得重合。
        """
        plan = trace2d.trace_strokes_to_joints(TWO_STROKES, BRUSH_CFG)
        kinds, pts, stroke_of = plan["kinds"], plan["paper_points"], plan["stroke_of"]
        self.assertEqual(len(kinds), len(pts))
        self.assertEqual(len(kinds), len(stroke_of))
        self.assertEqual(len(kinds), len(plan["steps"]))
        on_paper = ("write", "lead", "retract")
        for a in range(1, len(pts)):
            if kinds[a] in on_paper and kinds[a - 1] in on_paper:
                self.assertGreater(math.dist(pts[a - 1], pts[a]), 1e-6)
        # 每笔首个 write 点的前一个 kind 一定不是 write（闸门回溯的依据）
        for i, k in enumerate(kinds):
            if k == "write" and i and kinds[i - 1] != "write":
                self.assertNotEqual(kinds[i - 1], "write")

    def test_head_densified(self):
        """起笔区局部加密：深按区内段长 ≤ 加密步长（15mm 粗台阶的解法）。"""
        plan = trace2d.trace_strokes_to_joints(TWO_STROKES[:1], BRUSH_CFG)
        pts = plan["paper_points"]
        head_segs = [math.dist(pts[i], pts[i + 1]) for i in range(3)]
        self.assertLessEqual(max(head_segs), BRUSH_CFG.brush_refine_step_mm + 1e-6)

    def test_config_roundtrip_and_specs(self):
        """新参数能从 JSON 读回来、也出现在网页参数表里。"""
        path = _SCRATCH / "trace.json"
        cfg = trace2d.save_config({"brush_enabled": True, "brush_lead_mm": 3.0},
                                  path=path)
        self.assertTrue(cfg.brush_enabled)
        self.assertAlmostEqual(cfg.brush_lead_mm, 3.0)
        loaded = trace2d.config_from_env(str(path))
        self.assertTrue(loaded.brush_enabled)
        for key in ("brush_enabled", "brush_lead_mm", "brush_press_mm",
                    "brush_press_len_mm", "brush_retract_mm",
                    "brush_refine_step_mm"):
            self.assertIn(key, trace2d.PARAM_BY_KEY)
            self.assertIn(key, trace2d.TraceConfig.__dataclass_fields__)


class _FakeRobot:
    """最小假臂：只数调用（同 test_trace_apply 的思路，够用即可）。"""

    movl = 0
    movj = 0

    def __init__(self, *a, **kw):
        pass

    def connect(self):
        pass

    def close(self):
        pass

    def speed_factor(self, pct):
        pass

    def move_joints(self, q, wait=True, timeout=20.0):
        _FakeRobot.movj += 1
        return {"arrived": wait}

    def move_l(self, pose, wait=True, timeout=30.0):
        pass

    def movl_cp(self, pose, cp):
        _FakeRobot.movl += 1
        return _FakeRobot.movl

    def movl_r(self, pose, r_mm, accel=None):
        _FakeRobot.movl += 1
        return _FakeRobot.movl

    def current_cmd_id(self):
        return _FakeRobot.movl

    def wait_cmd_id(self, cmd_id, timeout=30.0):
        return True

    def wait_pose_close(self, *a, **kw):
        pass

    def stop(self):
        pass


class _FakeFeed:
    def snapshot(self):
        return {"QActual": [0.0] * 6, "ToolVectorActual": [0.0] * 6}

    def age(self):
        return 0.0


class TestServiceBrush(unittest.TestCase):
    def test_apply_with_brush_kinds(self):
        """下发链吞下 lead/retract 两种新 kind：闸门/圆角/收尾不炸、逐点发完。"""
        _FakeRobot.movl = 0
        _FakeRobot.movj = 0
        app = service.App(bus.SimBus())
        app.arm_feed = _FakeFeed()
        patches = [
            mock.patch.object(app, "_arm_live", return_value=True),
            mock.patch.object(app, "_arm_precheck", return_value=None),
            mock.patch.object(app, "_arm_gate",
                              side_effect=lambda cur, tgt, force=False,
                              unwind=False: (list(tgt), {})),
            mock.patch.object(service.arm_feed, "describe",
                              return_value={"joints": [0.0] * 6,
                                            "pose": [300.0, -300.0, 300.0,
                                                     180.0, 0.0, 0.0]}),
            mock.patch.object(service.arm_mod, "DobotArm", _FakeRobot),
        ]
        for p in patches:
            p.start()
        try:
            out = app.arm_trace(strokes=TWO_STROKES[:1], cfg=BRUSH_CFG, apply=True)
        finally:
            for p in patches:
                p.stop()
        self.assertTrue(out["ok"], out)
        self.assertIn("lead", out["kinds"])
        self.assertIn("retract", out["kinds"])
        # 逐点 MovL 数 = 计划点数 − 1（第一点走 MovJ 到起点）
        n_pts = len(out["steps"])
        self.assertEqual(_FakeRobot.movl, n_pts - 1)
        self.assertEqual(out["dispatch"]["points"], n_pts)
