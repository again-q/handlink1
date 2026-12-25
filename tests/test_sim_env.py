"""拟真环境常驻 + 独立入口（2026-12-11 新规矩）的回归测试。

四件事，全部走真链路（VirtualDobot 真 29999/30004 socket，不 mock）：

1. 常驻：ensure_resident_sim 起一次活整个生命周期；detach_arm 拆主臂通路时
   拟真不死；只有 close_arm 才真正停掉。
2. 入口：/sim、/sim/state、/sim/enter、/sim/exit 走 HTTP 真请求；
   /arm/attach 重连真机不会顺手杀掉常驻拟真。
3. 闸门：sim_selfcheck 把竖直握笔标定全流程在拟真里跑绿，且**不写盘**
   （workarea.json / trace 参数不能被自检碰）。
4. 显示判据：/arm/state 的 sim 字段——真机页据此显示「虚拟机/拟真」，
   不再出现「拟真标成真机」。
"""
from __future__ import annotations

import json
import shutil
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

from handlink import bus, service


def _mkdtemp() -> str:
    return tempfile.mkdtemp(prefix="handlink-sim-")


class TestResidentSim(unittest.TestCase):
    """常驻语义：起一次、detach 不死、close 才停。"""

    def setUp(self):
        self.app = service.App(bus.open_sim())

    def tearDown(self):
        self.app.close_arm()

    def test_ensure_starts_once_and_reuses(self):
        v1 = self.app.ensure_resident_sim()
        v2 = self.app.ensure_resident_sim()
        self.assertIs(v1, v2)

    def test_attach_sim_arm_reuses_the_resident_instance(self):
        resident = self.app.ensure_resident_sim(seed=7)
        self.assertTrue(self.app.attach_sim_arm())
        self.assertIs(self.app.arm_sim, resident)
        self.assertEqual(self.app.arm_port, resident.port)
        self.assertTrue(self.app._arm_live())

    def test_attach_sim_arm_starts_the_resident_when_missing(self):
        self.assertTrue(self.app.attach_sim_arm())
        self.assertIsNotNone(self.app.resident_sim)
        self.assertIs(self.app.arm_sim, self.app.resident_sim)

    def test_detach_keeps_resident_alive_and_reusable(self):
        self.assertTrue(self.app.attach_sim_arm())
        port = self.app.arm_port
        feedback = self.app.resident_sim.feedback_port
        self.app.detach_arm()
        self.assertIsNone(self.app.arm_feed)
        self.assertIsNone(self.app.arm_sim)
        # 常驻拟真还活着：反馈口依然能连上
        from handlink import arm_feed
        feed = arm_feed.Feed("127.0.0.1", port=feedback).open()
        feed.wait_frame(timeout=3.0)
        feed.close()
        # 而且能直接重新接回主臂通路（不用重启虚拟机）
        self.assertTrue(self.app.attach_sim_arm())
        self.assertEqual(self.app.arm_port, port)

    def test_close_arm_stops_the_resident(self):
        self.assertTrue(self.app.attach_sim_arm())
        feedback = self.app.resident_sim.feedback_port
        self.app.close_arm()
        self.assertIsNone(self.app.resident_sim)
        from handlink import arm as arm_mod
        robot = arm_mod.DobotArm(ip="127.0.0.1", port=feedback,
                                 timeout=1.0, read_timeout=0.5)
        with self.assertRaises(arm_mod.ArmError):
            robot.check()
        robot.close()


class TestSelfcheck(unittest.TestCase):
    """拟真自检：竖直握笔标定全流程跑绿，不写盘。"""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="handlink-simcheck-")
        # root 指到临时目录：就算自检意外写盘，也不能碰真实的 workarea.json
        self.app = service.App(bus.open_sim(), root=self.tmp)
        self.assertTrue(self.app.attach_sim_arm())

    def tearDown(self):
        self.app.close_arm()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_full_calibration_flow_passes_in_simulation(self):
        t0 = time.time()
        out = self.app.sim_selfcheck()
        self.assertTrue(out["ok"], json.dumps(out, ensure_ascii=False, indent=2))
        # 每一步都必须是绿的，失败要带人话
        for s in out["steps"]:
            self.assertTrue(s["ok"], s)
        # 两点解出来的工作区参数必须咬合（种子非空、宽度高度合理）
        self.assertTrue(out["solve"]["seed_joints"], out["solve"])
        self.assertGreater(out["solve"]["width_mm"], 40.0)
        self.assertGreater(out["solve"]["height_mm"], 40.0)
        self.assertLess(time.time() - t0, 60.0, "自检太慢就没人愿意跑了")

    def test_selfcheck_does_not_write_any_config(self):
        from handlink import teach as teach_mod, trace2d
        before = {
            "workarea": teach_mod.area_path().exists(),
            "config": trace2d.config_path().read_text(encoding="utf-8")
            if trace2d.config_path().exists() else None,
        }
        self.app.sim_selfcheck()
        after = {
            "workarea": teach_mod.area_path().exists(),
            "config": trace2d.config_path().read_text(encoding="utf-8")
            if trace2d.config_path().exists() else None,
        }
        self.assertEqual(before, after)

    def test_selfcheck_stops_when_writing_pose_is_not_reached(self):
        from unittest import mock
        with mock.patch.object(service.arm_mod.DobotArm, "move_joints",
                               return_value={"arrived": False}) as move:
            out = self.app.sim_selfcheck()
        self.assertFalse(out["ok"], out)
        self.assertIn("未确认到达写字姿态", out["error"])
        move.assert_called_once()

    def test_selfcheck_without_attach_gives_a_usable_hint(self):
        app = service.App(bus.open_sim())
        try:
            out = app.sim_selfcheck()
            self.assertFalse(out["ok"])
            self.assertIn("进入拟真", out["error"])
        finally:
            app.close_arm()

    def test_upright_gate_rejects_a_tilted_pose_in_simulation(self):
        """拟真里复现「标定时角度不能歪」：歪 25° 记角必须被拒，摆正必须放行。

        拒绝理由要说人话并带实测偏差（页面上的角度提示就是这两个数：
        tilt_deg / tol_deg，/teach/state 的 tilt_now_deg / tilt_tol_deg 同源）。
        """
        from handlink import teach as teach_mod
        app = self.app
        self.assertTrue(app.arm_enable(True))
        UPRIGHT = [76.54, 18.22, 79.34, 172.36, 89.96, -13.53]
        TILTED = [77.91, 24.0, 81.21, 189.12, 95.15, -11.07]
        try:
            # 摆正 → 闸门放行
            out = app.arm_move(UPRIGHT, apply=True, timeout=15)
            self.assertTrue(out["ok"], out)
            pose = app.__class__._flange_pose(app._arm_now())
            self.assertIsNone(teach_mod.upright_reject(pose))
            # 歪 25° → 闸门拒绝，偏差报数
            # （force=True 只为绕开碰撞间距阈值对测试的耦合；这里验的是
            #   竖直闸门，不是碰撞闸门——那条由 test_arm_enable/闸门测试负责）
            out = app.arm_move(TILTED, apply=True, timeout=15, force=True)
            self.assertTrue(out["ok"], out)
            pose = app.__class__._flange_pose(app._arm_now())
            err = teach_mod.upright_reject(pose)
            self.assertIsNotNone(err)
            self.assertGreater(teach_mod.upright_deviation_deg(pose),
                               teach_mod.TILT_TOL_DEG)
            self.assertIn("笔杆偏了", err)
        finally:
            app.arm_enable(False)


class TestSimHttp(unittest.TestCase):
    """/sim 入口的 HTTP 面真请求。"""

    def setUp(self):
        self.tmp = _mkdtemp()
        self.hand = bus.open_sim()
        self.app = service.App(self.hand, root=self.tmp)
        self.httpd = service.make_server(self.app, "127.0.0.1", 0)
        self.port = self.httpd.server_address[1]
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.app.close_arm()
        self.hand.close()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def call(self, method, path, body=None, epoch=None):
        data = None if body is None else json.dumps(body).encode()
        headers = {"Content-Type": "application/json"}
        if epoch is not None:
            headers["X-Handlink-Sim-Epoch"] = epoch
        req = urllib.request.Request(
            f"http://127.0.0.1:{self.port}{path}", data=data, method=method,
            headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=10) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read().decode("utf-8"))

    def get_text(self, path):
        with urllib.request.urlopen(
                f"http://127.0.0.1:{self.port}{path}", timeout=5) as resp:
            return resp.read().decode("utf-8")

    def test_sim_page_and_debug_page_are_served(self):
        self.assertIn("拟真环境", self.get_text("/sim"))
        self.assertIn("window.SIM_MODE = true", self.get_text("/sim/debug"))

    def test_state_before_start_says_resident_false(self):
        code, body = self.call("GET", "/sim/state")
        self.assertEqual(code, 200)
        self.assertFalse(body["resident"])
        self.assertIn("启动", body["hint"])

    def test_enter_exit_roundtrip(self):
        code, body = self.call("POST", "/sim/enter", {"force": False})
        self.assertEqual(code, 200, body)
        self.assertTrue(body["ok"])
        self.assertIn("control", body["ports"])

        epoch = body["epoch"]
        code, snap = self.call("GET", "/arm/state")
        self.assertFalse(snap["sim"])
        self.assertFalse(snap["online"])
        code, snap = self.call("GET", body["api_base"] + "/arm/state", epoch=epoch)
        self.assertEqual(code, 200, snap)
        self.assertTrue(snap["sim"])
        self.assertTrue(snap["online"])

        code, st = self.call("GET", "/sim/state")
        self.assertTrue(st["resident"])
        self.assertTrue(st["attached"])

        code, out = self.call("POST", "/sim/exit", {})
        self.assertEqual(code, 200, body)
        self.assertTrue(out["ok"])
        self.assertTrue(out["was_sim"])
        # 退出后拟真还常驻，但主臂通路已拆
        code, st = self.call("GET", "/sim/state")
        self.assertTrue(st["resident"])
        self.assertFalse(st["attached"])
        # /arm/state 恢复「未接真机」，sim 字段熄灭
        code, snap = self.call("GET", "/arm/state")
        self.assertFalse(snap["sim"])
        self.assertFalse(snap["online"])

    def test_reattach_real_arm_keeps_resident_alive(self):
        self.assertTrue(self.app.attach_sim_arm())
        feedback = self.app.resident_sim.feedback_port
        # 模拟「重新连接真机」（连不上也要走 detach 那条路）
        self.app.detach_arm()
        self.app.attach_arm("203.0.113.1", attempts=1)
        # 常驻拟真不死
        from handlink import arm_feed
        feed = arm_feed.Feed("127.0.0.1", port=feedback).open()
        feed.wait_frame(timeout=3.0)
        feed.close()


if __name__ == "__main__":
    unittest.main()
