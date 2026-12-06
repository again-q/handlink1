"""物理仿真（Tier 2）：service 的 ``sim=physics`` 通路。

真回放要 arm64 Python + mujoco（见 docs/arm64-python环境与物理引擎地基-2026-12-06.md），
所以分两层：

* 不需要 mujoco：开关提示、缺依赖提示、打桩走通「规划 → replay_stroke → 挂回 out」、
  不传 sim 时默认路径逐字节照旧；
* 需要 mujoco：``handlink.physsim`` 可 import 且 ``AVAILABLE`` 为真时，跑真引擎。

    没有 mujoco 的环境跑这几个文件即可：
    ``python -m unittest tests.test_service_physsim``（两条真引擎自动 skip）
"""
from __future__ import annotations

import json
import threading
import types
import unittest
import urllib.error
import urllib.request
from unittest import mock

from handlink import bus, service, trace2d

try:                                   # 模块不在 / 没装 mujoco 都算「没有」
    from handlink import physsim
except Exception:                      # noqa: BLE001 - 可选项，失败就当没有
    physsim = None

HAS_PHYSSIM = bool(physsim is not None and getattr(physsim, "AVAILABLE", False))
NEED_MUJOCO = "需要 mujoco（arm64 Python + .tmp/venv-arm64）"

PTS = [[0.2, 0.5], [0.8, 0.5]]
CFG = trace2d.DEFAULT


class FakePhyssim:
    """按约定接口打桩：``AVAILABLE`` + ``replay_stroke(cfg, strokes) -> dict``。"""

    AVAILABLE = True

    def __init__(self):
        self.calls = []

    def replay_stroke(self, cfg, strokes, plan=None):
        self.calls.append((cfg, strokes))
        return {"ok": True, "peak_contact_n": 3.2, "steady_force_n": 1.4,
                "slip_mm": 0.6, "warnings": []}


class TestServeParser(unittest.TestCase):
    """--sim-physics 的解析（和 --sim-arm 同一张表）。"""

    def test_off_by_default(self):
        args = service.serve_parser().parse_args([])
        self.assertFalse(args.sim_physics)
        self.assertFalse(args.sim_arm)

    def test_parses_sim_physics(self):
        args = service.serve_parser().parse_args(["--sim-physics", "--port", "8799"])
        self.assertTrue(args.sim_physics)
        self.assertEqual(args.port, 8799)

    def test_app_remembers_the_switch(self):
        self.assertFalse(service.App(bus.SimBus()).physics_sim)
        self.assertTrue(service.App(bus.SimBus(), physics_sim=True).physics_sim)


class TestPhysicsDisabled(unittest.TestCase):
    """不依赖 mujoco 的两条。"""

    def test_not_started_with_flag_reports_the_flag(self):
        app = service.App(bus.SimBus())                     # 默认 physics_sim=False
        out = app.arm_trace(PTS, cfg=CFG, sim="physics")
        self.assertFalse(out["ok"])
        self.assertIn("--sim-physics", out["reason"])

    def test_enabled_but_no_mujoco_gives_install_hint(self):
        app = service.App(bus.SimBus(), physics_sim=True)
        stub = types.SimpleNamespace(AVAILABLE=False)
        with mock.patch.object(service, "physsim_mod", stub):
            out = app.arm_trace(PTS, cfg=CFG, sim="physics")
        self.assertFalse(out["ok"])
        self.assertIn("mujoco", out["reason"])
        for piece in ("uv python install", "uv venv", "uv pip install"):
            self.assertIn(piece, out["reason"])

    def test_plumbing_uses_the_plan_and_never_moves(self):
        """没 mujoco 也能验：replay_stroke 被调用、结果挂 out["physics"]、moved=False。"""
        app = service.App(bus.SimBus(), physics_sim=True)
        fake = FakePhyssim()
        with mock.patch.object(service, "physsim_mod", fake):
            out = app.arm_trace(PTS, cfg=CFG, sim="physics")
        self.assertTrue(out["ok"], out)
        self.assertFalse(out["moved"])
        self.assertEqual(out["reason"], "物理仿真（未下发真机）")
        self.assertEqual(out["physics"]["peak_contact_n"], 3.2)
        self.assertTrue(out["steps"])                       # 规划结果照常带回
        self.assertEqual(len(fake.calls), 1)
        cfg, shots = fake.calls[0]
        self.assertIs(cfg, CFG)                             # 配置原样透传（规划等价性由真引擎测试钉）
        self.assertEqual(len(shots), 1)
        self.assertEqual(shots[0], PTS)

    def test_engine_error_becomes_a_reason(self):
        class Boom(FakePhyssim):
            def replay_stroke(self, cfg, strokes, plan=None):
                raise RuntimeError("模型没加载")

        app = service.App(bus.SimBus(), physics_sim=True)
        with mock.patch.object(service, "physsim_mod", Boom()):
            out = app.arm_trace(PTS, cfg=CFG, sim="physics")
        self.assertFalse(out["ok"])
        self.assertIn("物理仿真失败", out["reason"])
        self.assertIn("模型没加载", out["reason"])


class TestHttpPassesSimThrough(unittest.TestCase):
    """HTTP 层要照 points/strokes 的读法把 sim 读出来透传（真起一个小服务）。"""

    def test_sim_field_reaches_the_app(self):
        app = service.App(bus.SimBus())                 # physics_sim=False
        httpd = service.make_server(app, "127.0.0.1", 0)
        thread = threading.Thread(target=httpd.serve_forever, daemon=True)
        thread.start()
        try:
            body = json.dumps({"strokes": [PTS], "sim": "physics"}).encode("utf-8")
            req = urllib.request.Request(
                "http://127.0.0.1:%d/arm/trace" % httpd.server_address[1],
                data=body, headers={"Content-Type": "application/json"})
            # 显式绕开系统代理：这个测试不该依赖 no_proxy 环境变量
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                opener.open(req, timeout=30)
            self.assertEqual(ctx.exception.code, 422)
            with ctx.exception as err:               # 关掉响应，别留 ResourceWarning
                out = json.loads(err.read().decode("utf-8"))
            self.assertIn("--sim-physics", out["reason"])
        finally:
            httpd.shutdown()
            httpd.server_close()
            thread.join(5)


class TestDefaultPathUnchanged(unittest.TestCase):
    """不传 sim / sim 为空：还是原来那条 preview 路径。"""

    def test_no_sim_is_still_preview(self):
        app = service.App(bus.SimBus())
        out = app.arm_trace(PTS, cfg=CFG)                   # 一个参数都不多给
        self.assertTrue(out["ok"], out)
        self.assertFalse(out["moved"])
        self.assertEqual(out["reason"], "preview（没下发）")
        self.assertNotIn("physics", out)
        self.assertTrue(out["steps"])
        self.assertEqual(out["n_strokes"], 1)

    def test_empty_sim_is_still_preview(self):
        app = service.App(bus.SimBus())
        out = app.arm_trace(PTS, cfg=CFG, sim="")
        self.assertEqual(out["reason"], "preview（没下发）")
        self.assertNotIn("physics", out)


@unittest.skipUnless(HAS_PHYSSIM, NEED_MUJOCO)
class TestPhysicsWithMujoco(unittest.TestCase):
    """真引擎：三个数字都在、moved=False。"""

    def test_replay_returns_three_numbers(self):
        app = service.App(bus.SimBus(), physics_sim=True)
        out = app.arm_trace(PTS, cfg=CFG, sim="physics")
        self.assertTrue(out["ok"], out)
        self.assertFalse(out["moved"])
        self.assertEqual(out["reason"], "物理仿真（未下发真机）")
        phys = out["physics"]
        self.assertIsInstance(phys, dict)
        for key in ("peak_contact_n", "steady_force_n", "slip_mm"):
            self.assertIsInstance(phys[key], (int, float), phys)

    def test_physics_describes_the_previewed_stroke(self):
        """物理回放量的必须是预览那条线（2026-12-06 监工实测曾差 3.3 倍）。

        旧缺陷：service 只传 strokes，physsim 内部用关掉 workarea_quad 的
        配置重新规划——预览 135 mm、报告的却是 444 mm 那条的力。现在
        service 传同一份 plan，两边长度必须一致。
        """
        app = service.App(bus.SimBus(), physics_sim=True)
        out = app.arm_trace(PTS, cfg=CFG, sim="physics")
        self.assertTrue(out["ok"], out)
        planned = out["report"]["length_mm"]
        replayed = out["physics"].get("stroke_length_mm")
        self.assertIsNotNone(replayed)
        self.assertAlmostEqual(planned, replayed, delta=max(1.0, planned * 0.05),
                               msg="物理回放的不是预览那条线：%s vs %s"
                                   % (planned, replayed))

    def test_service_sees_the_same_engine(self):
        self.assertIsNotNone(service.physsim_mod)
        self.assertTrue(service.physsim_mod.AVAILABLE)


if __name__ == "__main__":
    unittest.main(verbosity=2)
