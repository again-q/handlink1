"""拖动示教工作区的测试。

重点全在「几何到底对不对」：纸斜着摆会不会写到纸外面、四个角的 z 差了能不能看出来、
朝向判断是不是靠猜。
"""
from __future__ import annotations

import math
import os
import pathlib
import shutil
import unittest
from pathlib import Path

from handlink import hanzi, pengrip, teach, trace2d


_SCRATCH = None


def setUpModule():
    """隔离磁盘上的真实配置与工作区。

    config_from_env 现在会读 config/trace.json（以前只有设了环境变量才读），
    所以测试跑在这台机器上就会吃到实际参数和教过的工作区。测的不是
    "这台机器现在怎么配的"，必须先隔离。
    """
    global _SCRATCH
    _SCRATCH = pathlib.Path(__file__).resolve().parent.parent / ".tmp" / "test-teach"
    shutil.rmtree(_SCRATCH, ignore_errors=True)
    _SCRATCH.mkdir(parents=True, exist_ok=True)
    os.environ[trace2d.ENV_CONFIG] = str(_SCRATCH / "trace.json")
    os.environ[teach.ENV_PATH] = str(_SCRATCH / "workarea.json")
    os.environ[pengrip.ENV_PATH] = str(_SCRATCH / "pen.json")


def tearDownModule():
    for key in (trace2d.ENV_CONFIG, teach.ENV_PATH, pengrip.ENV_PATH):
        os.environ.pop(key, None)
    shutil.rmtree(_SCRATCH, ignore_errors=True)



def _rot(x, y, deg):
    a = math.radians(deg)
    return (x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a))


def _poses(x0, y0, x1, y1, deg=0.0, z=-300.0, rpy=(180, 0, 0)):
    """按画布顺序（左上、右上、右下、左下）造四个角的法兰位姿。"""
    pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    out = []
    for (x, y) in pts:
        X, Y = _rot(x, y, deg)
        out.append([X, Y, z, rpy[0], rpy[1], rpy[2]])
    return out


class TestSolveArea(unittest.TestCase):
    def test_basic_rectangle(self):
        o = teach.solve_area(_poses(-150, -250, 150, -450))
        self.assertTrue(o["ok"])
        self.assertAlmostEqual(o["area"]["width_mm"], 300.0, places=3)
        self.assertAlmostEqual(o["area"]["height_mm"], 200.0, places=3)
        self.assertAlmostEqual(o["flatness_mm"], 0.0, places=6)

    def test_top_is_far_detected_from_geometry(self):
        near = teach.solve_area(_poses(-150, -250, 150, -450))
        far = teach.solve_area(_poses(-150, -450, 150, -250))
        self.assertFalse(near["canvas_top_is_far"])
        self.assertTrue(far["canvas_top_is_far"])

    def test_mirror_detected_when_layout_is_flipped(self):
        o = teach.solve_area(_poses(150, -250, -150, -450))
        self.assertTrue(o["mirror"]["x"])

    def test_needs_four_poses(self):
        o = teach.solve_area(_poses(-150, -250, 150, -450)[:3])
        self.assertFalse(o["ok"])
        self.assertIn("4", o["error"])

    def test_uneven_z_is_flagged(self):
        poses = _poses(-150, -250, 150, -450)
        poses[2][2] += 8.0
        o = teach.solve_area(poses)
        self.assertGreater(o["flatness_mm"], teach.FLAT_TOL_MM)
        self.assertTrue(any("纸不平" in w for w in o["warnings"]))

    def test_attitude_drift_is_flagged(self):
        """四个角姿态不一样 → 「R·t 是常数」不成立了，必须报出来。"""
        poses = _poses(-150, -250, 150, -450)
        poses[1][3] += 20.0
        o = teach.solve_area(poses)
        self.assertGreater(o["attitude_spread_deg"], teach.ATTITUDE_TOL_DEG)
        self.assertTrue(any("姿态" in w for w in o["warnings"]))

    def test_tiny_area_is_flagged(self):
        o = teach.solve_area(_poses(-10, -300, 10, -320))
        self.assertTrue(any("太小" in w for w in o["warnings"]))

    def test_angle_wraparound_does_not_look_like_drift(self):
        """179 度和 -181 度是同一个姿态，不能被当成差了 360 度。"""
        a = _poses(-150, -250, 150, -450, rpy=(179, 0, 0))
        b = _poses(-150, -250, 150, -450, rpy=(179, 0, 0))
        b[3][3] = -181.0
        mixed = [a[0], a[1], a[2], b[3]]
        o = teach.solve_area(mixed)
        self.assertLess(o["attitude_spread_deg"], 1.0)

class TestQuadMapping(unittest.TestCase):
    """纸斜着摆时，必须按四边形映射，不能退化成包围盒。"""

    def test_true_size_independent_of_rotation(self):
        for deg in (0.0, 15.0, 30.0, 45.0, -20.0):
            o = teach.solve_area(_poses(-150, -250, 150, -450, deg=deg))
            self.assertAlmostEqual(o["area"]["width_mm"], 300.0, places=2,
                                   msg="deg=%s" % deg)
            self.assertAlmostEqual(o["area"]["height_mm"], 200.0, places=2,
                                   msg="deg=%s" % deg)

    def test_bounding_box_would_be_too_big(self):
        """这条是 WHY：45 度时包围盒 353x353，面积比纸大 108%。"""
        o = teach.solve_area(_poses(-150, -250, 150, -450, deg=45.0))
        a = o["area"]
        bbox_w = a["region_x"][1] - a["region_x"][0]
        bbox_h = a["region_y"][1] - a["region_y"][0]
        self.assertGreater(bbox_w * bbox_h,
                           a["width_mm"] * a["height_mm"] * 1.8, msg="包围盒面积")

    def test_corners_map_to_themselves(self):
        for deg in (0.0, 37.0):
            poses = _poses(-150, -250, 150, -450, deg=deg)
            o = teach.solve_area(poses)
            area = teach.WorkArea(
                corners=tuple(tuple(p[:3]) for p in poses), flange_z=-300.0)
            for (u, v), p in zip([(0, 0), (1, 0), (1, 1), (0, 1)], poses):
                xy = area.xy_of(u, v)
                self.assertAlmostEqual(xy[0], p[0], places=6)
                self.assertAlmostEqual(xy[1], p[1], places=6)

    def test_inverse_round_trips(self):
        quad = [[0.0, 0.0], [300.0, 40.0], [260.0, 230.0], [-30.0, 190.0]]
        for u, v in [(0, 0), (1, 0), (1, 1), (0, 1), (0.5, 0.5), (0.3, 0.8)]:
            xy = teach.quad_uv_to_xy(quad, u, v)
            back = teach.quad_xy_to_uv(quad, xy[0], xy[1])
            self.assertAlmostEqual(back[0], u, places=5)
            self.assertAlmostEqual(back[1], v, places=5)

    def test_skew_deg_reports_tilt(self):
        straight = teach.WorkArea(
            corners=tuple(tuple(p[:3]) for p in _poses(-150, -250, 150, -450)))
        tilted = teach.WorkArea(corners=((0.0, 0.0, 0.0), (300.0, 60.0, 0.0),
                                          (240.0, 240.0, 0.0), (-60.0, 180.0, 0.0)))
        self.assertFalse(straight.is_tilted)
        self.assertTrue(tilted.is_tilted)


class TestBowtie(unittest.TestCase):
    def test_correct_order_is_fine(self):
        o = teach.solve_area(_poses(-150, -250, 150, -450))
        self.assertFalse(any("蝴蝶结" in w for w in o["warnings"]))

    def test_swapped_corners_are_flagged(self):
        """把右上和右下点反了 → 自交成蝴蝶结，必须报出来。"""
        poses = _poses(-150, -250, 150, -450)
        poses[1], poses[2] = poses[2], poses[1]
        o = teach.solve_area(poses)
        self.assertTrue(any("蝴蝶结" in w or "凸四边形" in w
                            for w in o["warnings"]))

class TestTwoPoint(unittest.TestCase):
    """直写两点法：只教左上和右下。"""

    W, H = 300.0, 200.0

    def _pair(self, deg, w=None, h=None, z=-280.0, rpy=(180, 0, 0)):
        w = w or self.W
        h = h or self.H
        def corner(sx, sy):
            X, Y = _rot(sx * w / 2, sy * h / 2, deg)
            return [X, Y, z, rpy[0], rpy[1], rpy[2]]
        return [corner(-1, -1), corner(1, 1)]

    def test_recovers_size_and_rotation_exactly(self):
        for deg in (0.0, 15.0, 30.0, 45.0, -20.0, 120.0):
            o = teach.solve_two(self._pair(deg), aspect=self.W / self.H)
            self.assertTrue(o["ok"])
            self.assertAlmostEqual(o["width_mm"], self.W, places=6, msg=str(deg))
            self.assertAlmostEqual(o["height_mm"], self.H, places=6, msg=str(deg))
            got = o["rot_deg"]
            # 矩形对 180 度对称，转角按 180 取模比较
            self.assertLess(abs(((got - deg) + 90) % 180 - 90), 1e-6, msg=str(deg))

    def test_other_aspects_also_exact(self):
        for w, h in [(210.0, 297.0), (500.0, 120.0), (150.0, 150.0)]:
            o = teach.solve_two(self._pair(37.0, w, h), aspect=w / h)
            self.assertAlmostEqual(o["width_mm"], w, places=6)
            self.assertAlmostEqual(o["height_mm"], h, places=6)

    def test_flange_z_is_the_mean_of_two_corners(self):
        o = teach.solve_two(self._pair(10.0), aspect=self.W / self.H)
        self.assertAlmostEqual(o["flange_z"], -280.0, places=6)

    def test_upright_is_required_and_checked(self):
        """斜握会让笔尖高度随姿态漂，直写的前提就是竖直。"""
        good = teach.solve_two(self._pair(0.0), aspect=self.W / self.H)
        self.assertTrue(good["upright"])
        bad = teach.solve_two(self._pair(0.0, rpy=(150, 0, 0)),
                              aspect=self.W / self.H)
        self.assertFalse(bad["upright"])
        self.assertTrue(any("竖直" in w for w in bad["warnings"]))

    def test_uneven_z_between_corners_is_flagged(self):
        pair = self._pair(0.0)
        pair[1][2] += 9.0
        o = teach.solve_two(pair, aspect=self.W / self.H)
        self.assertTrue(any("纸不平" in w for w in o["warnings"]))

    def test_missing_aspect_is_declared(self):
        o = teach.solve_two(self._pair(0.0))
        self.assertTrue(o["aspect_guessed"])
        self.assertTrue(any("A4" in w for w in o["warnings"]))

    def test_needs_exactly_two(self):
        self.assertFalse(teach.solve_two(self._pair(0.0)[:1])["ok"])
        self.assertFalse(teach.solve_two(self._pair(0.0) * 2)["ok"])

    def test_negative_dy_keeps_both_recorded_corners(self):
        """右下角在左上的下方（dy<0）时，高度方向不能翻过去。

        模拟角的 tl=(+70,+45)、br=(-70,-45) 就是这种情况；旧实现把 vy 又乘了
        y_dir=-1，整张纸跑到了另一侧，教的 br 根本不在四边形里。
        """
        for deg in (-90.0, -150.0, 200.0, 280.0):
            poses = self._pair(deg)
            self.assertLess(poses[1][1] - poses[0][1], 0.0, deg)
            o = teach.solve_two(poses, aspect=self.W / self.H)
            self.assertTrue(o["ok"], deg)
            self.assertAlmostEqual(o["width_mm"], self.W, places=6)
            self.assertAlmostEqual(o["height_mm"], self.H, places=6)
            corners = o["area"]["corners"]
            # corners = tl, tr, br, bl；给定的 tl 和 br 必须原样出现在对角位置
            self.assertAlmostEqual(corners[0][0], poses[0][0], delta=0.01)
            self.assertAlmostEqual(corners[0][1], poses[0][1], delta=0.01)
            self.assertAlmostEqual(corners[2][0], poses[1][0], delta=0.01)
            self.assertAlmostEqual(corners[2][1], poses[1][1], delta=0.01)

    def test_seed_is_recorded_for_planning(self):
        """教点时的**关节角**要存下来——规划时它才是最靠谱的反解种子。"""
        from handlink import kin, trace2d
        poses = self._pair(0.0)
        poses[0][:3] = [50.0, -260.0, -280.0]
        j0 = kin.ik(poses[0], seed=list(trace2d.DEFAULT.seed_joints))
        j1 = kin.ik(poses[1], seed=j0)
        o = teach.solve_two(poses, aspect=self.W / self.H, joints=[j0, j1])
        self.assertEqual(len(o["seed_joints"]), 6)
        for a, b in zip(o["seed_joints"], j0):
            self.assertAlmostEqual(a, b, places=2)

    def test_pose_is_not_mistaken_for_joints(self):
        """位姿和关节角都是 6 个数，很容易搞混——搞混了反解会一路失败。

        这里把**位姿**塞进 joints 的位置，确认它不会被当成关节角用。
        """
        from handlink import kin, trace2d
        # 用可达区里的点（y 在 -180..-420），别用测试默认那对绕原点对称的角
        poses = [[-80.0, -220.0, 250.0, 180, 0, 0], [80.0, -400.0, 250.0, 180, 0, 0]]
        j0 = kin.ik(poses[0], seed=list(trace2d.DEFAULT.seed_joints))
        self.assertIsNotNone(j0)
        o = teach.solve_two(poses, aspect=self.W / self.H, joints=[j0, j0])
        # 存下来的必须是关节角量级的数（几十度），不是几百毫米的坐标
        for v in o["seed_joints"]:
            self.assertLess(abs(v), 400.0)


class TestSeedBeatsDefault(unittest.TestCase):
    """同一个点，默认种子会跳到别的解分支上；标定姿态当种子就能解出来。"""

    def test_taught_seed_solves_points_default_cannot(self):
        from handlink import kin, trace2d
        z = 250.0
        home = [-160.0, -180.0, z, 180.0, 0.0, 0.0]
        seed = kin.ik(home, seed=list(trace2d.DEFAULT.seed_joints))
        self.assertIsNotNone(seed)
        # 沿区域顺下去：从标定姿态起步，每个点都解得出来
        q = list(seed)
        fails = 0
        for i in range(5):
            x = -160.0 + i * 80.0
            sol = kin._ik_once([x, -180.0, z, 180.0, 0.0, 0.0], q, iters=60)
            if sol is None:
                fails += 1
            else:
                q = sol
        self.assertEqual(fails, 0)

class TestSeedSanity(unittest.TestCase):
    """种子必须真的可用，不能把垃圾当种子。"""

    def test_all_zero_joints_is_rejected_as_seed(self):
        """服务没连上臂时 _arm_now 回 [0]*6；拿它当种子会解出错误分支。"""
        poses = [[-80.0, -220.0, 250.0, 180, 0, 0],
                 [80.0, -400.0, 250.0, 180, 0, 0]]
        o = teach.solve_two(poses, aspect=1.4,
                            joints=[[0.0] * 6, [0.0] * 6])
        self.assertTrue(o["ok"])
        # 不能把全 0 当成种子存下来
        self.assertFalse(all(abs(v) < 1e-9 for v in o["seed_joints"]),
                         "全 0 的关节角不该被当成种子")

    def test_real_joints_are_used(self):
        from handlink import kin, trace2d
        poses = [[-80.0, -220.0, 250.0, 180, 0, 0],
                 [80.0, -400.0, 250.0, 180, 0, 0]]
        j0 = kin.ik(poses[0], seed=list(trace2d.DEFAULT.seed_joints))
        o = teach.solve_two(poses, aspect=1.4, joints=[j0, j0])
        for a, b in zip(o["seed_joints"], j0):
            self.assertAlmostEqual(a, b, places=2)


class TestTextOnTaughtPaper(unittest.TestCase):
    """文字预览要排在真正教过的纸面上，而不是默认 740×300 可达区中央。"""

    RAW = {"character": "十",
           "medians": [[[100, 500], [900, 500]], [[500, 100], [500, 900]]],
           "strokes": []}

    def test_text_is_centered_on_the_taught_quad(self):
        corners = ((54.0, -354.0, 488.0), (-82.0, -348.0, 488.0),
                   (-86.0, -445.0, 488.0), (49.0, -451.0, 488.0))
        area = teach.WorkArea(corners=corners, flange_z=488.0, rpy=(180.0, 0.0, 0.0))
        path = teach.area_path()
        try:
            teach.save(area)
            cfg = trace2d.DEFAULT
            strokes = hanzi.text_strokes("十", cfg, em_mm=30.0,
                                        raw_of=lambda _ch: self.RAW)
            pts = [trace2d.canvas_to_paper(u, v, cfg) for s in strokes for u, v in s]
            cx = sum(c[0] for c in corners) / 4.0
            cy = sum(c[1] for c in corners) / 4.0
            xs = [p[0] for p in pts]
            ys = [p[1] for p in pts]
            self.assertAlmostEqual((min(xs) + max(xs)) / 2.0, cx, delta=1.0)
            self.assertAlmostEqual((min(ys) + max(ys)) / 2.0, cy, delta=1.0)
            self.assertAlmostEqual(max(xs) - min(xs), 30.0 * 0.8, delta=1.0)
            self.assertAlmostEqual(max(ys) - min(ys), 30.0 * 0.8, delta=1.0)
        finally:
            try:
                path.unlink()
            except FileNotFoundError:
                pass


class TestUprightGate(unittest.TestCase):
    """教角入口的竖直闸门（2026-12-09 加）：拳握的手要正才能标定。

    2026-12-09 真机实测教训：教角时不看姿态，四个角差出 94.7° 照样收，
    歪的 rpy 均值直接进了 tool_rpy 参数——写出来的字跟着歪。
    闸门挡在**记角那一刻**（/teach/corner、/teach/height），不许歪着存。
    """

    def test_tool_down_is_zero_deviation(self):
        self.assertAlmostEqual(
            teach.upright_deviation_deg([0.0, 0.0, 0.0, 180.0, 0.0, 0.0]),
            0.0, places=6)

    def test_tool_up_is_full_deviation(self):
        self.assertAlmostEqual(
            teach.upright_deviation_deg([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            180.0, places=6)

    def test_deviation_scales_with_pitch(self):
        self.assertAlmostEqual(
            teach.upright_deviation_deg([0.0, 0.0, 0.0, 180.0, 10.0, 0.0]),
            10.0, places=6)

    def test_gate_passes_upright_and_rejects_tilted(self):
        self.assertIsNone(teach.upright_reject([0.0, 0.0, 0.0, 180.0, 3.0, 0.0]))
        err = teach.upright_reject([0.0, 0.0, 0.0, 180.0, 30.0, 0.0])
        self.assertIn("笔杆偏了", err)
        self.assertIn("30.0°", err)
        self.assertIn("掰正", err)

    def test_gate_tolerates_yaw_only(self):
        """绕竖直轴的自转（yaw）不影响正不正；roll 不是自由的。

        rpy 按仓库约定 R = Rz(yaw)·Ry(pitch)·Rx(roll)：roll 偏离 180° 时
        工具轴在 y-z 平面里真的会歪（tilt = acos(−cos pitch·cos roll)），
        所以 (200,0,0) 偏 20° 该被拒；(180,2,-300) 只歪 2° 该放行。
        2026-12-10 修正：最初这条把 roll 也当自由自转，是测试错不是代码错。
        """
        self.assertAlmostEqual(
            teach.upright_deviation_deg([0.0, 0.0, 0.0, 180.0, 0.0, 146.7]),
            0.0, places=6)
        self.assertIsNone(teach.upright_reject([0.0, 0.0, 0.0, 180.0, 2.0, -300.0]))
        self.assertAlmostEqual(
            teach.upright_deviation_deg([0.0, 0.0, 0.0, 200.0, 0.0, 0.0]),
            20.0, places=6)