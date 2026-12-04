"""握笔几何 / 标定 / 手姿的测试。

重点不是"函数能跑"，而是**算法本身对不对**：
标定能不能从合成的触点里把真值解回来、姿态约束是不是真的成立。
"""
from __future__ import annotations

import math
import os
import pathlib
import shutil
import unittest

from handlink import kin, pengrip, poses, spec, teach, trace2d


_SCRATCH = None


def setUpModule():
    """隔离磁盘上的真实配置与工作区。

    config_from_env 现在会读 config/trace.json（以前只有设了环境变量才读），
    所以测试跑在这台机器上就会吃到实际参数和教过的工作区。测的不是
    "这台机器现在怎么配的"，必须先隔离。
    """
    global _SCRATCH
    _SCRATCH = pathlib.Path(__file__).resolve().parent.parent / ".tmp" / "test-pengrip"
    shutil.rmtree(_SCRATCH, ignore_errors=True)
    _SCRATCH.mkdir(parents=True, exist_ok=True)
    os.environ[trace2d.ENV_CONFIG] = str(_SCRATCH / "trace.json")
    os.environ[teach.ENV_PATH] = str(_SCRATCH / "workarea.json")
    os.environ[pengrip.ENV_PATH] = str(_SCRATCH / "pen.json")


def tearDownModule():
    for key in (trace2d.ENV_CONFIG, teach.ENV_PATH, pengrip.ENV_PATH):
        os.environ.pop(key, None)
    shutil.rmtree(_SCRATCH, ignore_errors=True)



def _down_pose(x=0.0, y=0.0, z=400.0):
    """工具竖直朝下（法兰 +Z → 世界 -Z）的标准位姿。"""
    return [x, y, z, 180.0, 0.0, 0.0]


def _tool_z(rpy):
    """法兰 +Z 在基座系的方向（参数是 rpy 三元组）。"""
    R = kin.rpy_to_matrix(math.radians(rpy[0]), math.radians(rpy[1]),
                          math.radians(rpy[2]))
    return [R[0][2], R[1][2], R[2][2]]


class TestPenGeometry(unittest.TestCase):
    def test_default_tip_is_below_flange_when_pointing_down(self):
        tip = pengrip.tip_world(_down_pose(z=400.0))
        self.assertAlmostEqual(tip[0], 0.0, places=6)
        self.assertAlmostEqual(tip[1], 0.0, places=6)
        # 笔尖在法兰下方 247+50 = 297 mm
        self.assertAlmostEqual(tip[2], 400.0 - 297.0, places=6)

    def test_flange_for_tip_round_trips(self):
        for rpy in [(180.0, 0.0, 0.0), (180.0, 30.0, 0.0), (170.0, -20.0, 45.0)]:
            tip = [120.0, -300.0, 8.0]
            pose = pengrip.flange_for_tip(tip, rpy)
            back = pengrip.tip_world(pose)
            for a, b in zip(tip, back):
                self.assertAlmostEqual(a, b, places=6)

    def test_extend_mm_reports_pen_beyond_fingers(self):
        grip = pengrip.PenGrip(tip_tool=(0.0, 0.0, 300.0))
        self.assertAlmostEqual(grip.extend_mm, 300.0 - pengrip.FINGER_LEN_MM)

    def test_short_pen_extend_is_negative(self):
        grip = pengrip.PenGrip(tip_tool=(0.0, 0.0, 200.0))
        self.assertLess(grip.extend_mm, 0.0)

    def test_axis_tool_points_from_tip_to_flange(self):
        grip = pengrip.PenGrip(tip_tool=(0.0, 0.0, 300.0))
        self.assertAlmostEqual(grip.axis_tool[2], -1.0, places=6)

    def test_offset_tip_gives_tilted_axis(self):
        """笔尖偏 +x 时，笔杆轴（笔尖→法兰）就该偏 -x。"""
        grip = pengrip.PenGrip(tip_tool=(30.0, 0.0, 300.0))
        ax = grip.axis_tool
        self.assertLess(ax[0], 0.0)
        self.assertAlmostEqual(math.sqrt(sum(c * c for c in ax)), 1.0, places=9)


class TestCalibrationPlane(unittest.TestCase):
    """触纸法：从合成的触点把真值解回来。"""

    def _touch(self, true_tip, rpy, z_paper):
        """造一个"笔尖正好落在纸面"的法兰位姿。"""
        R = kin.rpy_to_matrix(math.radians(rpy[0]), math.radians(rpy[1]),
                              math.radians(rpy[2]))
        off = [sum(R[i][j] * true_tip[j] for j in range(3)) for i in range(3)]
        # 让笔尖 z 正好等于纸面
        p = [0.0, 0.0, z_paper - off[2]]
        return {"pose": [p[0], p[1], p[2], rpy[0], rpy[1], rpy[2]], "z": z_paper}

    def test_recovers_true_tip_from_three_tilts(self):
        # 注意用 **pitch** 变化，不是 yaw：绕竖直轴转不改变笔尖 z，
        # 对这条方程不提供任何新信息（物理事实，测试里必须守住）。
        # roll 和 pitch 都要变：roll 固定 180° 时 row3(R).y 恒为 0，
        # 笔尖的 y 偏移永远解不出来（秩 2）。
        true_tip = (12.0, -5.0, 310.0)
        touches = [self._touch(true_tip, rpy, 0.0)
                   for rpy in [(180.0, 0.0, 0.0), (200.0, 25.0, 0.0),
                               (160.0, -20.0, 0.0), (150.0, 18.0, 12.0)]]
        out = pengrip.solve_tip_plane(touches, table_z=0.0)
        self.assertTrue(out["ok"], out.get("error"))
        for got, want in zip(out["tip_tool"], true_tip):
            self.assertAlmostEqual(got, want, places=3)
        self.assertLess(out["max_residual_mm"], 1e-6)

    def test_single_attitude_is_rejected(self):
        """同一个姿态点 5 次仍然解不出来——这是这方法唯一的坑，必须报出来。"""
        true_tip = (0.0, 0.0, 300.0)
        touches = [self._touch(true_tip, (180.0, 0.0, 0.0), 0.0)
                   for _ in range(5)]
        out = pengrip.solve_tip_plane(touches, table_z=0.0)
        self.assertFalse(out["ok"])
        self.assertIn("姿态", out["error"])

    def test_too_few_touches_rejected(self):
        out = pengrip.solve_tip_plane([], table_z=0.0)
        self.assertFalse(out["ok"])
        self.assertIn("3", out["error"])

    def test_roll_fixed_cannot_resolve_lateral_offset(self):
        """roll 固定 180°、只改 pitch：秩 2，解不出笔尖的 y 偏移。"""
        touches = [self._touch((0.0, 40.0, 300.0), (180.0, p, 0.0), 0.0)
                   for p in (0.0, 20.0, -20.0, 35.0)]
        out = pengrip.solve_tip_plane(touches, table_z=0.0)
        self.assertFalse(out["ok"])
        self.assertEqual(out["rank"], 2)

    def test_yaw_alone_adds_no_information(self):
        """绕竖直轴转（yaw）不改变笔尖 z：只用 yaw 转的触点解不出笔。

        这条是算法的硬边界，必须明确报错，而不是解出一支长度乱飞的笔。
        """
        true_tip = (0.0, 0.0, 300.0)
        touches = [self._touch(true_tip, (180.0, 0.0, y), 0.0)
                   for y in (0.0, 30.0, 60.0, 90.0)]
        out = pengrip.solve_tip_plane(touches, table_z=0.0)
        self.assertFalse(out["ok"])
        self.assertIn("姿态", out["error"])

    def test_noisy_touch_shows_up_in_residual(self):
        """有一个点笔尖悬空 5 mm → 残差必须报出来，不能装作解出来了。"""
        true_tip = (0.0, 0.0, 300.0)
        touches = [self._touch(true_tip, rpy, 0.0)
                   for rpy in [(180.0, 0.0, 0.0), (200.0, 25.0, 0.0),
                               (160.0, -20.0, 0.0)]]
        bad = self._touch(true_tip, (185.0, -25.0, 0.0), 0.0)
        bad["pose"][2] += 5.0          # 实际上悬空了 5 mm
        touches.append(bad)
        out = pengrip.solve_tip_plane(touches, table_z=0.0)
        self.assertTrue(out["ok"])
        # 4 个方程解 3 个未知数时，那个离群点会被**摊进参数**：残差只有 0.3 mm，
        # 但解出来的笔尖已经偏了 10 mm。所以判据必须是"留一影响"，不是残差。
        self.assertEqual(out["worst_index"], 4)
        self.assertGreater(out["max_influence_mm"], 3.0)
        self.assertTrue(any("第 4 个点" in w for w in out["warnings"]))

    def test_pen_shorter_than_fingers_is_flagged(self):
        touches = [self._touch((0.0, 0.0, 150.0), rpy, 0.0)
                   for rpy in [(180.0, 0.0, 0.0), (200.0, 25.0, 0.0),
                               (160.0, -20.0, 0.0)]]
        out = pengrip.solve_tip_plane(touches, table_z=0.0)
        self.assertTrue(out["ok"])
        self.assertTrue(any("比指尖" in w for w in out["warnings"]))

    def test_missing_z_is_reported(self):
        out = pengrip.solve_tip_plane([{"pose": _down_pose()} for _ in range(3)])
        self.assertFalse(out["ok"])
        self.assertIn("纸面", out["error"])


class TestCalibrationPivot(unittest.TestCase):
    """定点法：不需要纸面高度，但从 3 个姿态点同一个点。"""

    def test_recovers_true_tip(self):
        true_tip = (8.0, -3.0, 305.0)
        q = [120.0, -300.0, 5.0]
        touches = []
        for rpy in [(180.0, 0.0, 0.0), (180.0, 20.0, 0.0),
                    (160.0, 0.0, 30.0), (175.0, 15.0, -20.0)]:
            R = kin.rpy_to_matrix(math.radians(rpy[0]), math.radians(rpy[1]),
                                  math.radians(rpy[2]))
            off = [sum(R[i][j] * true_tip[j] for j in range(3)) for i in range(3)]
            p = [q[i] - off[i] for i in range(3)]
            touches.append({"pose": p + list(rpy)})
        out = pengrip.solve_tip_point(touches)
        self.assertTrue(out["ok"], out.get("error"))
        for got, want in zip(out["tip_tool"], true_tip):
            self.assertAlmostEqual(got, want, places=3)
        for got, want in zip(out["point"], q):
            self.assertAlmostEqual(got, want, places=3)


class TestWritingPose(unittest.TestCase):
    def test_tilt_zero_puts_pen_axis_down(self):
        rpy = pengrip.rpy_for_tilt(pengrip.DEFAULT_GRIP, 0.0)
        z = _tool_z(list(rpy))
        self.assertAlmostEqual(z[2], -1.0, places=5)

    def test_tilt_is_actually_applied(self):
        """笔杆倒 40 度时，工具轴和竖直的夹角必须是 40 度。"""
        for tilt in (20.0, 40.0, 60.0):
            rpy = pengrip.rpy_for_tilt(pengrip.DEFAULT_GRIP, tilt)
            z = _tool_z(list(rpy))
            got = math.degrees(math.acos(max(-1.0, min(1.0, -z[2]))))
            self.assertAlmostEqual(got, tilt, places=4)

    def test_azimuth_rotates_around_vertical(self):
        a = pengrip.rpy_for_tilt(pengrip.DEFAULT_GRIP, 45.0, 0.0)
        b = pengrip.rpy_for_tilt(pengrip.DEFAULT_GRIP, 45.0, 90.0)
        za, zb = _tool_z(list(a)), _tool_z(list(b))
        # 工具轴 = −朝向向量；倒向 +x 和倒向 +y 的两个分量大小相等
        self.assertAlmostEqual(za[0], zb[1], places=4)
        self.assertAlmostEqual(za[0], -math.sin(math.radians(45.0)), places=4)

    def test_plan_writing_pose_puts_tip_where_asked(self):
        tip = [150.0, -320.0, 3.0]
        pose = pengrip.plan_writing_pose(pengrip.DEFAULT_GRIP, tip, 35.0, 10.0)
        back = pengrip.tip_world(pose)
        for a, b in zip(tip, back):
            self.assertAlmostEqual(a, b, places=6)

    def test_spin_keeps_pen_axis(self):
        g = pengrip.DEFAULT_GRIP
        a = _tool_z(list(pengrip.rpy_for_tilt(g, 40.0, 0.0, 0.0)))
        b = _tool_z(list(pengrip.rpy_for_tilt(g, 40.0, 0.0, 55.0)))
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, places=5)


class TestVerify(unittest.TestCase):
    def test_exact_tip_passes(self):
        pose = _down_pose(z=400.0)
        out = pengrip.verify(pengrip.DEFAULT_GRIP, pose, 400.0 - 297.0)
        self.assertTrue(out["ok"])
        self.assertAlmostEqual(out["dz_mm"], 0.0, places=6)

    def test_wrong_height_is_reported_with_direction(self):
        pose = _down_pose(z=400.0)
        out = pengrip.verify(pengrip.DEFAULT_GRIP, pose, 400.0 - 297.0 + 8.0)
        self.assertFalse(out["ok"])
        self.assertAlmostEqual(out["dz_mm"], -8.0, places=6)
        self.assertIn("低", out["hint"])


class TestGraspTuning(unittest.TestCase):
    """tune_grasp 的判据：用假手模拟"某根手指被笔挡住"。"""

    class FakeHand:
        def __init__(self, stops=None):
            #: motor_id -> 被挡住的角度
            self.stops = dict(stops or {})
            self.targets = {}
            self.applied = []

        def apply(self, pose, reason=""):
            for mid, j in pose.items():
                self.targets[int(mid)] = float(j.angle)
            self.applied.append({int(k): float(v.angle) for k, v in pose.items()})
            return {"ok": True}

        def state(self):
            out = {}
            for mid in spec.MOTOR_IDS:
                want = self.targets.get(mid, 0.0)
                cap = self.stops.get(mid)
                got = want if cap is None else min(want, cap)
                blocked = cap is not None and want > cap + 0.5
                out[mid] = type("S", (), {
                    "angle": got,
                    "speed": 0.0 if blocked else 40.0,
                    "current": 1.4 if blocked else 0.2,
                    "target": want,
                    "motor_id": mid,
                })()
            return out

    def test_tuned_pose_sits_just_past_contact(self):
        stops = {102: 40.0, 107: 22.0, 103: 50.0, 104: 62.0, 105: 90.0, 106: 95.0}
        hand = self.FakeHand(stops)
        out = pengrip.tune_grasp(hand, step_deg=6.0, hold_s=0.02,
                                 settle_s=0.0, overlap_deg=4.0)
        self.assertTrue(out["ok"], out.get("error"))
        for mid, stop in stops.items():
            got = out["pose"][str(mid)]
            self.assertAlmostEqual(got, stop + 4.0, delta=6.1,
                                   msg="motor %d" % mid)

    def test_missing_contact_is_reported_not_hidden(self):
        # 只有拇指和食指碰得到笔
        hand = self.FakeHand({102: 40.0, 103: 50.0})
        out = pengrip.tune_grasp(hand, step_deg=6.0, hold_s=0.02, settle_s=0.0)
        self.assertFalse(out["ok"])
        self.assertIn(104, out["missed"])
        self.assertIn("没碰到笔", out["error"])
        # 没接触的手指仍然给出一个可用值（用种子），不能留空
        self.assertIn("104", out["pose"])

    def test_thumb_miss_gets_a_specific_hint(self):
        hand = self.FakeHand({103: 50.0, 104: 60.0, 105: 90.0, 106: 95.0})
        out = pengrip.tune_grasp(hand, step_deg=6.0, hold_s=0.02, settle_s=0.0)
        self.assertIn(102, out["missed"])
        self.assertTrue(any("拇指" in w for w in out.get("warnings", [])))

    def test_never_exceeds_motor_limit(self):
        hand = self.FakeHand({102: 99.0})
        out = pengrip.tune_grasp(hand, step_deg=8.0, hold_s=0.02,
                                 settle_s=0.0, overlap_deg=20.0)
        for mid, val in out["pose"].items():
            self.assertLessEqual(float(val), float(spec.MOTOR_BY_ID[int(mid)].pos_max))


class TestPersistence(unittest.TestCase):
    """落盘的往返。用库里的 scratch 目录，不用系统临时目录——
    这个沙箱里系统 temp 不可写（WinError 5），测试会因为环境而不是代码变红。"""

    def setUp(self):
        import pathlib, shutil
        self.dir = pathlib.Path(__file__).resolve().parent.parent / ".tmp" / "pen-tests"
        shutil.rmtree(self.dir, ignore_errors=True)
        self.dir.mkdir(parents=True, exist_ok=True)

    def tearDown(self):
        import shutil
        shutil.rmtree(self.dir, ignore_errors=True)

    def test_missing_file_falls_back_to_default(self):
        grip = pengrip.load(self.dir / "nope.json")
        self.assertEqual(grip.tip_tool, pengrip.DEFAULT_TIP_TOOL)

    def test_save_then_load_round_trips(self):
        p = self.dir / "pen.json"
        grip = pengrip.PenGrip(tip_tool=(3.0, -2.0, 312.0), name="毛笔",
                               source="calibrated", residual_mm=0.4,
                               samples=4, stamp="2026-12-03 12:00:00")
        pengrip.save(grip, p)
        back = pengrip.load(p)
        self.assertEqual(back.tip_tool, (3.0, -2.0, 312.0))
        self.assertEqual(back.name, "毛笔")
        self.assertAlmostEqual(back.residual_mm, 0.4)

    def test_broken_file_does_not_crash(self):
        p = self.dir / "pen.json"
        p.write_text("{not json", encoding="utf-8")
        grip = pengrip.load(p)
        self.assertEqual(grip.tip_tool, pengrip.DEFAULT_TIP_TOOL)


class TestSeedPose(unittest.TestCase):
    def test_seed_pose_is_a_finger_subset(self):
        for mid, angle in pengrip.PEN_POSE_SEED.items():
            self.assertIn(mid, spec.MOTOR_IDS)
            self.assertGreaterEqual(angle, 0.0)
            self.assertLessEqual(angle, spec.MOTOR_BY_ID[mid].pos_max)

    def test_seed_pose_differs_from_plain_fist(self):
        """握笔不能直接复用握拳——五指全蜷会把笔夹歪。"""
        fist = poses.POSES["fist"]
        diff = sum(1 for mid, ang in pengrip.PEN_POSE_SEED.items()
                   if abs(float(fist.get(mid, 0)) - ang) > 5.0)
        self.assertGreaterEqual(diff, 3)

class TestEffectiveTip(unittest.TestCase):
    """pen_calibrated 打开后，抬笔高度量的是**笔尖**，不是指尖。"""

    def test_off_uses_configured_tip_offset(self):
        cfg = trace2d.TraceConfig(tip_offset=(1.0, 2.0, 3.0), pen_calibrated=False)
        self.assertEqual(trace2d.effective_tip(cfg), (1.0, 2.0, 3.0))

    def test_on_uses_calibrated_pen(self):
        import pathlib, shutil
        d = pathlib.Path(__file__).resolve().parent.parent / ".tmp" / "pen-eff"
        shutil.rmtree(d, ignore_errors=True)
        d.mkdir(parents=True, exist_ok=True)
        try:
            pengrip.save(pengrip.PenGrip(tip_tool=(4.0, 5.0, 333.0)), d / "pen.json")
            old = os.environ.get(pengrip.ENV_PATH)
            os.environ[pengrip.ENV_PATH] = str(d / "pen.json")
            try:
                cfg = trace2d.TraceConfig(tip_offset=(1.0, 2.0, 3.0),
                                          pen_calibrated=True)
                # 工具朝下 (180,0,0) 时，工具系的 +Z 对应基座系的 -Z，
                # 所以笔尖在世界里是 (4, -5, -333)——不是 (4, 5, 333)。
                got = trace2d.effective_tip(cfg)
                for x, y in zip(got, (4.0, -5.0, -333.0)):
                    self.assertAlmostEqual(x, y, places=6)
            finally:
                if old is None:
                    os.environ.pop(pengrip.ENV_PATH, None)
                else:
                    os.environ[pengrip.ENV_PATH] = old
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_flange_accounts_for_the_longer_pen(self):
        """同一笔尖高度，笔越长 → 法兰必须越高（不然笔尖戳进纸里）。"""
        # tip_offset 是**基座系**偏移，工具朝下时笔尖在法兰下方 → dz 是负数
        # （默认就是 -238）。写成正数等于说"笔尖在法兰上方"，臂会往下扎。
        short = trace2d.TraceConfig(tip_offset=(0.0, 0.0, -200.0), pen_calibrated=False)
        long_ = trace2d.TraceConfig(tip_offset=(0.0, 0.0, -320.0), pen_calibrated=False)
        a = trace2d.tip_to_flange(0.0, 0.0, 0.0, short)
        b = trace2d.tip_to_flange(0.0, 0.0, 0.0, long_)
        self.assertGreater(b[2], a[2])
        self.assertAlmostEqual(b[2] - a[2], 120.0, places=6)

    def test_tip_of_joints_round_trips_with_pen(self):
        cfg = trace2d.TraceConfig(tip_offset=(-3.0, 7.0, 310.0), pen_calibrated=False)
        tip = [100.0, -300.0, 5.0]
        pose = trace2d.tip_to_flange(tip[0], tip[1], tip[2], cfg)
        sol = kin.ik(pose, seed=list(cfg.seed_joints))
        self.assertIsNotNone(sol)
        back = trace2d.tip_of_joints(sol, cfg)
        for a, b in zip(tip, back):
            self.assertAlmostEqual(a, b, places=1)


class TestPenCalibratedConfig(unittest.TestCase):
    def test_bool_survives_json_round_trip(self):
        self.assertTrue(trace2d._coerce("pen_calibrated", 1))
        self.assertFalse(trace2d._coerce("pen_calibrated", 0))

    def test_shows_up_in_as_dict(self):
        d = trace2d.TraceConfig(pen_calibrated=True).as_dict()
        self.assertTrue(d["pen_calibrated"])
        self.assertIn("tip_effective", d)

    def test_listed_in_params(self):
        self.assertIn("pen_calibrated", trace2d.PARAM_BY_KEY)


class TestUprightGrip(unittest.TestCase):
    """竖直握笔：笔杆方向和笔尖位置是两个独立量。"""

    def test_side_offset_does_not_fake_a_tilt(self):
        """笔尖侧偏 30 mm 的竖直笔，倾斜必须是 0，不是 5.7 度。"""
        g = pengrip.upright_grip(tip_tool=(30.0, 0.0, 300.0))
        self.assertAlmostEqual(g.tilt_deg, 0.0, places=6)
        self.assertTrue(g.is_upright)
        self.assertAlmostEqual(g.axis_tool[2], -1.0, places=6)

    def test_legacy_grip_without_axis_still_works(self):
        """老数据没有 axis 字段：退回从 tip_tool 反推，行为不变。"""
        g = pengrip.PenGrip(tip_tool=(0.0, 0.0, 300.0))
        self.assertAlmostEqual(g.axis_tool[2], -1.0, places=6)
        self.assertEqual(g.axis, None)

    def test_upright_writing_pose_puts_pen_axis_down(self):
        g = pengrip.upright_grip()
        rpy = pengrip.rpy_for_tilt(g, 0.0)
        z = _tool_z(list(rpy))
        self.assertAlmostEqual(z[2], -1.0, places=5)

    def test_axis_survives_save_and_load(self):
        import pathlib, shutil
        d = pathlib.Path(__file__).resolve().parent.parent / ".tmp" / "upright"
        shutil.rmtree(d, ignore_errors=True)
        d.mkdir(parents=True, exist_ok=True)
        try:
            g = pengrip.PenGrip(tip_tool=(12.0, -4.0, 305.0),
                                axis=(0.0, 0.0, -1.0), name="竖握")
            pengrip.save(g, d / "pen.json")
            back = pengrip.load(d / "pen.json")
            self.assertIsNotNone(back.axis)
            self.assertAlmostEqual(back.tilt_deg, 0.0, places=6)
            self.assertEqual(back.tip_tool, (12.0, -4.0, 305.0))
        finally:
            shutil.rmtree(d, ignore_errors=True)


class TestNoPenCalibrationNeeded(unittest.TestCase):
    """直写的高度来自教点的法兰 z，跟笔尖模型完全无关。"""

    def test_tip_to_flange_ignores_pen_when_z_is_flange(self):
        for tip in [(0.0, 0.0, -238.0), (50.0, -30.0, -400.0)]:
            cfg = trace2d.TraceConfig(tip_offset=tip, z_is_flange=True,
                                      pen_calibrated=False)
            f = trace2d.tip_to_flange(10.0, -300.0, 247.0, cfg)
            self.assertAlmostEqual(f[2], 247.0, places=9)
            self.assertAlmostEqual(f[0], 10.0, places=9)

    def test_config_for_carries_the_taught_height(self):
        area = teach.WorkArea(
            corners=((0.0, -200.0, 247.0), (200.0, -200.0, 247.0),
                     (200.0, -380.0, 247.0), (0.0, -380.0, 247.0)),
            flange_z=247.0)
        cfg = teach.config_for(area)
        self.assertAlmostEqual(cfg["paper_z"], 247.0, places=6)
        self.assertTrue(cfg["z_is_flange"])
        self.assertTrue(cfg["workarea_quad"])