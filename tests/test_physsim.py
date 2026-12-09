"""物理仿真试点（physsim）的测试。

这一批测试有两种命运：

* **系统 python3（x86_64、没有 mujoco）**：凡是碰仿真的一律 skip，只跑
  "import 不炸 + AVAILABLE 是 bool + 没有 mujoco 时回放返回 ok=False +
  URDF 改写正确" 这几条。降级路径本身也是要保的交付物，不能只写在文档里。
* **`.tmp/venv-arm64/bin/python`（arm64、有 mujoco 4.1）**：全跑。
  回放一次模型编译 + 约 4650 步，2 s 左右，所以用 setUpClass 只跑一遍给所有
  用例共用，不要每条各跑一次。
"""
from __future__ import annotations

import os
import pathlib
import shutil
import subprocess
import sys
import unittest

from handlink import physsim, teach, trace2d

#: 回放实测值（2026-12-06，arm64 / mujoco 4.1，见 docs/物理引擎试点-2026-12-06.md）。
#: 写在这里是为了"数字变了要有人看见"：阈值不是从天上掉的，是从哪一次实测来的
#: 必须留在代码里。
MEASURED_SLIP_MM = 1.13
MEASURED_PEAK_N = 1.86


def setUpModule():
    """把 trace2d 的配置和工作区都指到空地方去。

    手法照抄 ``tests/test_trace2d.py``（那边把原因写透了）：``trace.json`` /
    ``workarea.json`` 是**这台机器上的实际状态**，教过工作区之后画布映射就不再
    走手填的 region，测的就不是算法而是"这台机器现在怎么配的"。

    physsim 自己在 ``replay_stroke`` 里已经强制 ``workarea_quad=False``（根本不读
    工作区），这里仍然隔离，是为了将来万一有人把那个强制拆掉时，测试不会静悄悄
    地跟着真机状态变红或变绿。
    """
    global _SCRATCH
    _SCRATCH = pathlib.Path(__file__).resolve().parent.parent / ".tmp" / "test-physsim"
    shutil.rmtree(_SCRATCH, ignore_errors=True)
    _SCRATCH.mkdir(parents=True, exist_ok=True)
    os.environ[trace2d.ENV_CONFIG] = str(_SCRATCH / "trace.json")
    os.environ[teach.ENV_PATH] = str(_SCRATCH / "workarea.json")


def tearDownModule():
    for key in (trace2d.ENV_CONFIG, teach.ENV_PATH):
        os.environ.pop(key, None)
    shutil.rmtree(_SCRATCH, ignore_errors=True)


class TestDegradation(unittest.TestCase):
    """无论哪个解释器都跑：没有 mujoco 时 import 成功、降级路径不抛异常。"""

    def test_available_is_bool(self):
        self.assertIsInstance(physsim.AVAILABLE, bool)

    def test_placeholders_are_sane(self):
        """占位常数本身的量纲/大小关系得站得住，否则仿真的数字没意义。"""
        self.assertGreater(physsim.PEN_RADIUS_M, 0.0)
        self.assertLess(2 * physsim.PEN_RADIUS_M, physsim.PEN_LENGTH_M)
        self.assertGreater(physsim.PEN_MASS_KG, 0.0)
        self.assertGreater(physsim.PRESS_DEPTH_M, 0.0)
        self.assertGreater(physsim.SLIP_WARN_MM, 0.0)

    @unittest.skipIf(physsim.AVAILABLE, "有 mujoco 时由 TestStroke 覆盖")
    def test_replay_without_mujoco_returns_not_ok(self):
        result = physsim.replay_stroke()
        self.assertFalse(result["ok"])
        self.assertEqual(result["peak_contact_n"], 0.0)
        self.assertEqual(result["slip_mm"], 0.0)
        self.assertEqual(result["tip_path_mm"], [])
        self.assertTrue(result["warnings"])
        # 返回的键必须齐——调用方不用按解释器分支
        for key in ("ok", "peak_contact_n", "steady_force_n", "slip_mm",
                    "n_contact_steps", "tip_path_mm", "warnings"):
            self.assertIn(key, result)


class TestUrdfPreprocessing(unittest.TestCase):
    """改写 URDF 是纯 XML 的活（不 import mujoco），所以哪个解释器都跑。"""

    def test_rewrite_has_no_external_paths_and_no_missing_meshes(self):
        path = physsim._prepare_urdf(force=True)
        self.assertTrue(path.exists())
        text = path.read_text(encoding="utf-8")
        self.assertNotIn("file:///home/cpslab", text, "原厂的绝对路径没被改写")
        self.assertNotIn("package://", text, "本地没有的 2F85 网格还留着 package:// 引用")
        for name in ("base_link.STL", "Link1.STL", "Link6.STL"):
            self.assertIn(name, text, "已有的 STL 没被指到本地文件名")
        # 缺网格的 2F85 link 必须变成 primitive，不能再提 .dae/.stl
        self.assertNotIn("robotiq_base.stl", text)
        self.assertNotIn("left_knuckle.dae", text)
        self.assertIn("<box", text)
        # 改写不能动原文件
        self.assertIn("file:///home/cpslab",
                      (physsim.NOVA_DIR / "nova5_2f85.urdf").read_text(encoding="utf-8"))


@unittest.skipUnless(physsim.AVAILABLE, "需要 mujoco（.tmp/venv-arm64）")
class TestStroke(unittest.TestCase):
    """有 mujoco 时的主用例。回放一次，所有断言共用。"""

    @classmethod
    def setUpClass(cls):
        cls.result = physsim.replay_stroke()

    def test_replay_ok_and_contact_exists(self):
        r = self.result
        self.assertTrue(r["ok"], r.get("error"))
        self.assertGreater(r["peak_contact_n"], 0.0, "整笔一次没碰到纸，三个数都不作数")
        self.assertGreater(r["n_contact_steps"], 0)

    def test_slip_is_numeric_and_held(self):
        r = self.result
        self.assertIsInstance(r["slip_mm"], float)
        self.assertGreaterEqual(r["slip_mm"], 0.0)
        # 实测 1.13 mm（2026-12-06）。5 mm 是"还能叫夹住了"的上限；真要放宽，
        # 得把新的实测值写进 MEASURED_SLIP_MM 和文档，而不是只改这个数字。
        self.assertLess(r["slip_mm"], 5.0,
                        "滑移 %.2f mm，超出 5 mm：夹持没稳住（实测基线 %.2f mm）"
                        % (r["slip_mm"], MEASURED_SLIP_MM))

    def test_forces_are_in_writing_range(self):
        r = self.result
        # 真书写笔压 0.2~2 N。占位常数下不追求精确，但量级不能离谱到牛顿百级
        self.assertLess(r["peak_contact_n"], 20.0, "接触力大到不合理，接触参数或压深设错了")
        self.assertGreater(r["steady_force_n"], 0.0)
        self.assertLess(r["steady_force_n"], r["peak_contact_n"] + 1e-9)

    def test_tip_path_is_a_straight_two_hundred_mm_line(self):
        import math
        path = self.result["tip_path_mm"]
        self.assertGreater(len(path), 10)
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        self.assertGreater(max(xs) - min(xs), 180.0, "笔尖没走完 200 mm")
        self.assertLess(max(ys) - min(ys), 5.0, "笔尖左右歪了 %.1f mm，不是直线" % (max(ys) - min(ys)))
        # 笔尖高度要贴着纸面
        self.assertLess(abs(sum(p[2] for p in path) / len(path)
                            - self.result["z_paper_mm"]), 3.0)
        self.assertTrue(math.isfinite(self.result["peak_contact_n"]))

    def test_pen_sits_where_trace2d_expects(self):
        """笔尖到法兰得是 238 mm——对不上就说明笔杆摆位或纸面高度算错了。"""
        self.assertAlmostEqual(self.result["pen_tip_from_flange_mm"],
                               1000.0 * physsim.TIP_FROM_FLANGE_M, delta=5.0)

    def test_cli_exit_code_zero(self):
        """CLI 用**当前解释器**跑（这条只在有 mujoco 的解释器下才会到）。"""
        root = pathlib.Path(__file__).resolve().parent.parent
        env = dict(os.environ)
        old = env.get("PYTHONPATH")
        env["PYTHONPATH"] = str(root) + ((os.pathsep + old) if old else "")
        env["no_proxy"] = "127.0.0.1,localhost"
        # 子进程输出强制 UTF-8（2026-12-09 坑：中文 Windows 上不带这个标志的
        # 子进程按 GBK 写管道，父进程在 UTF-8 模式下解码就炸、stdout 变 None）；
        # 父进程解码也显式给 utf-8，两边都不再随调用方式漂。
        env["PYTHONUTF8"] = "1"
        proc = subprocess.run([sys.executable, "-m", "handlink.physsim", "stroke"],
                              cwd=str(root), env=env, capture_output=True,
                              text=True, encoding="utf-8", errors="replace",
                              timeout=600)
        self.assertEqual(proc.returncode, 0,
                         "CLI 退出码 %d\nstdout:%s\nstderr:%s"
                         % (proc.returncode, proc.stdout[-800:], proc.stderr[-800:]))
        # 三个数得真打出来
        self.assertIn("峰值接触力", proc.stdout)
        self.assertIn("N /", proc.stdout)
        self.assertIn("mm", proc.stdout)


@unittest.skipIf(physsim.AVAILABLE, "有 mujoco 时 CLI 会真跑仿真")
class TestCliWithoutMujoco(unittest.TestCase):
    """没有 mujoco 时 CLI 必须打印安装指引并以 2 退出，不能抛栈。"""

    def test_cli_hints_and_exits_two(self):
        root = pathlib.Path(__file__).resolve().parent.parent
        env = dict(os.environ)
        old = env.get("PYTHONPATH")
        env["PYTHONPATH"] = str(root) + ((os.pathsep + old) if old else "")
        proc = subprocess.run([sys.executable, "-m", "handlink.physsim", "stroke"],
                              cwd=str(root), env=env, capture_output=True,
                              text=True, timeout=120)
        self.assertEqual(proc.returncode, 2)
        self.assertIn("mujoco", proc.stdout)
        self.assertIn("uv pip install", proc.stdout)
        self.assertNotIn("Traceback", proc.stderr)


# ---------------------------------------------------------------- 守卫测试（2026-12-06 追加）
#: 压深扫描的两个设定（毫米）：围着默认 0.2 mm 各 ±0.5 mm。
#: 实测（2026-12-06）峰值力 1.8776 / 1.8226 N——跨 1 mm 只差 2.9%，
#: 压深再扫到 −1.0~+2.0 mm 峰值力也只在 1.80~1.89 N 之间晃（见 docs §2.1）。
PRESS_SCAN_DEPTH_MM = (0.2 - 0.5, 0.2 + 0.5)
#: 允许的相对差上限。15% 是"力基本不随压深变"的宽松版说法，只用来抓
#: 「悄悄改成过盈驱动 / 把接触调硬」这类实现变更，不是精度要求。
PRESS_SCAN_MAX_REL_DIFF = 0.15
#: 100 mm 短线的滑移上限（毫米）。短线实测 0.90 mm。
SHORT_STROKE_SLIP_MAX_MM = 5.0


def _relative_difference(a, b):
    """|a-b| / max(|a|,|b|)：两个力值之间的相对差。"""
    scale = max(abs(a), abs(b))
    return 0.0 if scale <= 0.0 else abs(a - b) / scale


@unittest.skipUnless(physsim.AVAILABLE, "需要 mujoco（.tmp/venv-arm64）")
class TestContactForceIgnoresPressDepth(unittest.TestCase):
    """守卫：接触力对压深不敏感——这是**当前实现的既成事实**，不是"更真实"。

    实测（2026-12-06）：压深 0.0/0.1/0.2/0.4/0.8/−1.0/+2.0 mm 的峰值力
    1.869/1.868/1.865/1.853/1.804/1.889/0.950 N，稳态力恒在 0.419 N。
    力由 MuJoCo **软接触**（`PAPER_SOLREF`/`SOLIMP` 的刚度、阻尼与等效质量）
    加指垫柔度决定，不由压深（几何过盈）决定；压深只决定"接不接触"。

    这条测试钉住这个事实：以后谁把接触改成"过盈驱动"（真机是那样，但这里没标定过
    接触刚度，改了也不等于更真实），或者顺手把 `PAPER_SOLREF` 调硬，两次回放的
    峰值力就会拉开差距、测试变红，而不是静悄悄地"看起来更真实"。
    """

    @classmethod
    def setUpClass(cls):
        base = physsim.PRESS_DEPTH_M
        cls.runs = {}
        try:
            for depth_mm in PRESS_SCAN_DEPTH_MM:
                # `_load_model` 每次调用都现读这个全局常数，所以改它就能换压深。
                physsim.PRESS_DEPTH_M = depth_mm / 1000.0
                cls.runs[depth_mm] = physsim.replay_stroke()
        finally:
            physsim.PRESS_DEPTH_M = base          # 必须还原，别污染别的用例

    def test_peak_force_is_insensitive_to_press_depth(self):
        shallow = self.runs[PRESS_SCAN_DEPTH_MM[0]]
        deep = self.runs[PRESS_SCAN_DEPTH_MM[1]]
        for result in (shallow, deep):
            self.assertTrue(result["ok"], result.get("error"))
            self.assertGreater(result["peak_contact_n"], 0.0,
                               "整笔没碰到纸，这条测试就没意义")
        # 先确认"压深真的改了"：纸面高度差应该正好 1 mm（深的更低）。
        # 不查这一条的话，万一哪天常数被内联或改法失效，两次回放一模一样也会"通过"。
        self.assertAlmostEqual(deep["z_paper_mm"] - shallow["z_paper_mm"], -1.0, delta=0.05,
                               msg="两个压深没生效：纸面高度差不是 1 mm")
        rel = _relative_difference(shallow["peak_contact_n"], deep["peak_contact_n"])
        self.assertLess(rel, PRESS_SCAN_MAX_REL_DIFF,
                        "压深 %+.1f / %+.1f mm 下峰值力 %.3f / %.3f N，相对差 %.1f%%"
                        "（上限 %.0f%%）：接触力变成压深驱动了，或者接触参数被调硬。"
                        "这是实现变更，先把 docs §2.1 和这条测试一起更新，别说成更真实"
                        % (PRESS_SCAN_DEPTH_MM[0], PRESS_SCAN_DEPTH_MM[1],
                           shallow["peak_contact_n"], deep["peak_contact_n"],
                           100.0 * rel, 100.0 * PRESS_SCAN_MAX_REL_DIFF))


@unittest.skipUnless(physsim.AVAILABLE, "需要 mujoco（.tmp/venv-arm64）")
class TestShortStroke(unittest.TestCase):
    """100 mm 的短线：夹持一样得稳（实测 slip 0.90 mm）。

    短线只买一半的书写步数和一半的拖拽距离，是"夹持在更短行程里会不会先松"的
    最低成本探针——顺带也守住 `replay_stroke(strokes=...)` 这个入口能用。
    """

    @classmethod
    def setUpClass(cls):
        # 画布 region_x 宽 740 mm，100 mm ≈ 0.135，居中摆（默认那一笔是 0.365~0.635）。
        cls.result = physsim.replay_stroke(strokes=[[[0.4325, 0.5], [0.5675, 0.5]]])

    def test_hundred_mm_stroke_holds_the_pen(self):
        r = self.result
        self.assertTrue(r["ok"], r.get("error"))
        self.assertGreaterEqual(r["stroke_length_mm"], 95.0, "这不是 100 mm 的线")
        self.assertGreater(r["n_contact_steps"], 0, "一次没碰到纸，滑移数字不作数")
        self.assertLess(r["slip_mm"], SHORT_STROKE_SLIP_MAX_MM,
                        "100 mm 线滑移 %.2f mm ≥ %.1f mm：短线也夹不住（实测基线 0.90 mm）"
                        % (r["slip_mm"], SHORT_STROKE_SLIP_MAX_MM))


@unittest.skipUnless(physsim.AVAILABLE, "需要 mujoco（.tmp/venv-arm64）")
class TestGrip(unittest.TestCase):
    """握持测试：夹爪夹住笔杆（圆柱），合爪 → 保持 → 慢加拉力找打滑临界。

    回放一笔回答"写字时夹不夹得住"；这条回答更基础的"竖直夹住一根圆柱，
    握得多牢"。判定都是量级级的：占位接触参数下不追精确值，但
    ① 合爪后必须真夹住（夹持力 > 0）；② 保持期不能自己往外爬；
    ③ 慢拉要么滑出一个合理的临界拉力，要么拉满上限也没滑——两条都行，
    但"保持期就滑爆"或"夹持力为零"必须红。
    """

    @classmethod
    def setUpClass(cls):
        cls.result = physsim.grip_test()

    def test_grip_holds_the_cylinder(self):
        r = self.result
        self.assertTrue(r["ok"], r.get("error"))
        self.assertGreater(r["grip_force_n"], 0.0,
                           "合爪后夹持力为零：笔根本没被夹住")
        self.assertLess(r["slip_hold_mm"], physsim.SLIP_WARN_MM,
                        "保持期滑移 %.2f mm 已超告警线：没加拉力笔就在往外爬"
                        % r["slip_hold_mm"])

    def test_pull_reports_a_slip_threshold_or_full_hold(self):
        r = self.result
        self.assertGreater(r["max_held_pull_n"], 0.0, "连一点拉力都扛不住")
        # 两条合法出口：滑出临界（1~pull_max 之间），或拉满也没滑。
        if r["slip_at_pull_n"] is None:
            self.assertAlmostEqual(r["max_held_pull_n"], r["pull_max_n"], places=2)
        else:
            self.assertGreater(r["slip_at_pull_n"], 0.0)
            self.assertLessEqual(r["slip_at_pull_n"], r["pull_max_n"] + 1e-9)

    def test_cli_grip_exit_code_zero(self):
        root = pathlib.Path(__file__).resolve().parent.parent
        env = dict(os.environ)
        old = env.get("PYTHONPATH")
        env["PYTHONPATH"] = str(root) + ((os.pathsep + old) if old else "")
        env["no_proxy"] = "127.0.0.1,localhost"
        env["PYTHONUTF8"] = "1"               # 同 test_cli_exit_code_zero 的 GBK 坑
        proc = subprocess.run([sys.executable, "-m", "handlink.physsim", "grip"],
                              cwd=str(root), env=env, capture_output=True,
                              text=True, encoding="utf-8", errors="replace",
                              timeout=600)
        self.assertEqual(proc.returncode, 0,
                         "CLI 退出码 %d\nstdout:%s\nstderr:%s"
                         % (proc.returncode, proc.stdout[-800:], proc.stderr[-800:]))
        self.assertIn("握持测试", proc.stdout)
        self.assertIn("N", proc.stdout)


if __name__ == "__main__":
    unittest.main()
