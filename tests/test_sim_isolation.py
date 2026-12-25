"""Deterministic HTTP isolation tests for the simulator API.

Contract under test (all loopback, all simulated hardware):

* ``/sim/enter`` creates/reuses a dedicated, ``sim_only`` App and returns
  ``api_base="/sim/api"`` plus an epoch. Scoped GET/POST requests must carry
  the current ``X-Handlink-Sim-Epoch`` header; missing or stale epochs return
  ``409 sim_epoch_mismatch``.
* ``/sim/exit`` accepts the current epoch (optional), refuses with
  ``409 sim_busy`` while a scoped request is active, and invalidates the old
  epoch.
* The main App's ``/arm/state`` and its 30004 feed are not the simulator's
  target. Only the isolated child answers ``sim: true``.
* The scoped allow-list never exposes arm/hand attachment or camera routes.
* ``/sim/selfcheck`` owns a separate transient instance.
* Scoped configuration writes stay under the simulator's temporary root.

No real arm, CAN adapter, camera, microphone, or production configuration path
is used. The main App receives a sentinel feed that must never be closed by
simulator operations, and the test fails fast if the main App tries to create a
control client or if CAN is opened.
"""
from __future__ import annotations

import json
import os
import shutil
import threading
import unittest
import urllib.error
import urllib.request
import uuid
from pathlib import Path
from unittest import mock

from handlink import (
    arm_poses,
    arm_record,
    audio as audio_mod,
    bus,
    camera as camera_mod,
    hardware,
    hanzi,
    pengrip,
    scene,
    service,
    tablescan,
    teach,
    trace2d,
)

EPOCH_HEADER = "X-Handlink-Sim-Epoch"
ROOT = Path(__file__).resolve().parent.parent
# Same as tests/test_handlink.py: the sandbox system TEMP uses a 0700 ACL that
# blocks subdirectories. Keep every fixture under the workspace instead.
_TMP = ROOT / ".tmp"
_TMP.mkdir(parents=True, exist_ok=True)


class _SentinelFeed:
    """Minimal 30004 substitute for the main App.

    It must stay open for the whole simulator scenario. ``snapshot()`` may be
    called by status reads; ``close()`` must not be called by /sim/* operations.
    """

    def __init__(self) -> None:
        self.closed = False
        self.snapshot_calls = 0

    def snapshot(self):
        self.snapshot_calls += 1
        return {
            "RobotMode": 5,
            "EnableStatus": 1,
            "ErrorStatus": 0,
            "RunningStatus": 0,
            "BrakeStatus": 0,
            "CollisionState": 0,
            "ToolVectorActual": [400.0, 0.0, 300.0, 180.0, 0.0, 0.0],
            "QActual": [0.0] * 6,
            "IActual": [0.0] * 6,
            "TCPSpeedActual": [0.0, 0.0, 0.0],
            "QDActual": [0.0] * 6,
            "SpeedScaling": 20.0,
            "VRobot": 48.0,
            "RunTime": 1000,
            "SafetyState": 0x3F,
        }

    def age(self):
        return 0.0

    def close(self):
        self.closed = True


class SimIsolationHttpTests(unittest.TestCase):
    def setUp(self):
        self.tmp = _TMP / ("sim-isolation-" + uuid.uuid4().hex)
        self.tmp.mkdir(parents=True)
        self.prod = self.tmp / "production"
        self.prod.mkdir()
        self.prod_contents = {
            "workarea.json": "{}\n",
            "trace.json": '{"paper_z": 77.0}\n',
            "pen.json": "{}\n",
            "arm_poses.json": "{}\n",
            "arm_actions.json": "{}\n",
            "scene.json": "{}\n",
            "scan.json": "{}\n",
            "hanzi/中.json": "{}\n",
        }
        for rel, text in self.prod_contents.items():
            path = self.prod / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")

        self.env = {
            teach.ENV_PATH: str(self.prod / "workarea.json"),
            trace2d.ENV_CONFIG: str(self.prod / "trace.json"),
            pengrip.ENV_PATH: str(self.prod / "pen.json"),
            arm_poses.ENV_PATH: str(self.prod / "arm_poses.json"),
            arm_record.ENV_PATH: str(self.prod / "arm_actions.json"),
            hanzi.ENV_DIR: str(self.prod / "hanzi"),
        }
        self.patchers = [
            mock.patch.dict(os.environ, self.env, clear=False),
            mock.patch.object(scene, "_SETTINGS_PATH", self.prod / "scene.json"),
            mock.patch.object(tablescan, "_CFG_PATH", self.prod / "scan.json"),
            # No CAN, camera, or microphone hardware may be opened by any
            # path below. The scoped allow-list must keep these unreachable.
            mock.patch.object(hardware.ZlgCan, "open",
                              side_effect=AssertionError("CAN hardware denied in simulator isolation test")),
            mock.patch.object(camera_mod.Camera, "open",
                              side_effect=AssertionError("camera hardware denied in simulator isolation test")),
            mock.patch.object(audio_mod.MicRecorder, "start",
                              side_effect=AssertionError("microphone hardware denied in simulator isolation test")),
            mock.patch.object(audio_mod.MicRecorder, "test",
                              side_effect=AssertionError("microphone hardware denied in simulator isolation test")),
        ]
        self.production_before = self._production_bytes()
        for patcher in self.patchers:
            patcher.start()

        self.root = self.tmp / "main"
        self.hand = bus.open_sim()
        self.main = service.App(self.hand, root=self.root, workdir=self.root)
        self.sentinel = _SentinelFeed()
        self.main.arm_feed = self.sentinel
        self.main.arm_ip = "192.168.5.1"

        # Safety net: even if a regression routes a scoped action into the
        # main App, it must not construct a control client or attach hardware.
        original_robot = service.App._robot
        original_attach_arm = service.App.attach_arm

        def guarded_robot(app):
            if app is self.main:
                raise AssertionError("main App control client created by simulator request")
            return original_robot(app)

        def guarded_attach_arm(app, *args, **kwargs):
            if app is self.main:
                raise AssertionError("main App attach_arm called by simulator request")
            return original_attach_arm(app, *args, **kwargs)

        self.patchers += [
            mock.patch.object(service.App, "_robot", guarded_robot),
            mock.patch.object(service.App, "attach_arm", guarded_attach_arm),
            mock.patch.object(service.App, "attach_hand",
                              side_effect=AssertionError("hand/CAN attach reached from simulator API")),
        ]
        for patcher in self.patchers[-3:]:
            patcher.start()

        self.httpd = service.make_server(self.main, "127.0.0.1", 0)
        self.base = "http://127.0.0.1:%d" % self.httpd.server_address[1]
        self.server_thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)
        self.server_thread.start()

    def tearDown(self):
        self.httpd.shutdown()
        self.httpd.server_close()
        self.main.close_arm()
        self.main.bus.close()
        for patcher in reversed(self.patchers):
            patcher.stop()
        shutil.rmtree(self.tmp, ignore_errors=True)

    # ------------------------------------------------------------- helpers
    def _request(self, method, path, body=None, epoch=None):
        data = None if body is None else json.dumps(body).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if epoch is not None:
            headers[EPOCH_HEADER] = epoch
        req = urllib.request.Request(self.base + path, data=data, method=method,
                                     headers=headers)
        try:
            with urllib.request.urlopen(req, timeout=10) as resp:
                return resp.status, json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read().decode("utf-8"))

    def _get(self, path, epoch=None):
        return self._request("GET", path, epoch=epoch)

    def _post(self, path, body=None, epoch=None):
        return self._request("POST", path, body={} if body is None else body, epoch=epoch)

    def _enter(self):
        code, body = self._post("/sim/enter", {})
        self.assertEqual(code, 200, body)
        self.assertTrue(body.get("ok"), body)
        self.assertEqual(body.get("api_base"), "/sim/api", body)
        epoch = body.get("epoch")
        self.assertIsInstance(epoch, str, body)
        self.assertTrue(epoch, body)
        return epoch, body

    def _main_state(self):
        code, body = self._get("/arm/state")
        self.assertEqual(code, 200, body)
        return body

    def _production_bytes(self):
        return {
            str(path.relative_to(self.prod)): path.read_bytes()
            for path in sorted(self.prod.rglob("*")) if path.is_file()
        }

    def _assert_main_untouched(self, before_state, before_bus):
        self.assertIs(self.main.arm_feed, self.sentinel)
        self.assertFalse(self.sentinel.closed, "main 30004 feed was closed by /sim/*")
        self.assertIsNone(self.main.arm_sim)
        self.assertIsNone(self.main.resident_sim)
        self.assertEqual(self.main.arm_ip, "192.168.5.1")
        self.assertFalse(self.main.sim_only)
        after_state = self._main_state()
        self.assertEqual(after_state, before_state)
        self.assertFalse(after_state["sim"])
        self.assertTrue(after_state["online"])
        self.assertEqual(after_state["pose_source"], "robot")
        after_bus = self.main.bus.snapshot()
        # snapshot() carries a wall-clock "t"; SimBus's idle load model also
        # moves current/velocity on its own thread. Compare the commanded
        # targets and positions, which only change if the main hand is written.
        def command_state(snapshot):
            return {
                mid: (state["angle"], state["target"])
                for mid, state in snapshot["motors"].items()
            }

        self.assertEqual(after_bus["bus"], before_bus["bus"])
        self.assertEqual(command_state(after_bus), command_state(before_bus))
        self.assertEqual(self._production_bytes(), self.production_before)

    # --------------------------------------------------------------- tests
    def test_page_routes_serve_without_starting_or_accessing_devices(self):
        before = self._production_bytes()
        paths = ("/demo", "/arm3d", "/trace", "/camera", "/vision", "/sim",
                 "/sim/debug?panel=trace", "/plan")
        with mock.patch.object(self.main, "isolated_sim", wraps=self.main.isolated_sim) as sim:
            for path in paths:
                with self.subTest(path=path), urllib.request.urlopen(self.base + path, timeout=5) as response:
                    self.assertEqual(response.status, 200)
                    self.assertEqual(response.headers.get_content_type(), "text/html")
                    self.assertIn("<html", response.read().decode("utf-8").lower())
            sim.assert_not_called()
        self.assertEqual(before, self._production_bytes())
        self.assertIsNone(self.main.resident_sim)
        self.assertIs(self.main.arm_feed, self.sentinel)
        self.assertFalse(self.sentinel.closed)

    def test_enter_isolates_sim_and_scoped_state(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        epoch, entered = self._enter()
        self.assertTrue(entered["attached"])
        self.assertTrue(entered["resident"])

        child = self.main.isolated_sim()
        self.assertIsNotNone(child)
        self.assertIsNot(child, self.main)
        self.assertTrue(child.sim_only)
        self.assertIsNot(child.bus, self.main.bus)
        self.assertIsNotNone(child.arm_sim)
        self.assertIs(self.main.arm_sim, None)

        code, state = self._get("/sim/state")
        self.assertEqual(code, 200, state)
        self.assertEqual(state.get("api_base"), "/sim/api")
        self.assertEqual(state.get("epoch"), epoch)
        self.assertTrue(state.get("attached"))
        self.assertTrue(state.get("feedback_fresh"))
        with mock.patch.object(child.arm_feed, "age", return_value=2.0):
            code, stale = self._get("/sim/state")
            self.assertEqual(code, 200, stale)
            self.assertTrue(stale["attached"])
            self.assertFalse(stale["feedback_fresh"])

        code, body = self._get("/sim/api/arm/state", epoch)
        self.assertEqual(code, 200, body)
        self.assertTrue(body["sim"])
        self.assertTrue(body["online"])
        self.assertIsNot(self.main.arm_feed, child.arm_feed)

        self._assert_main_untouched(before_state, before_bus)

    def test_inflight_socket_ack_does_not_hold_stop_fence(self):
        epoch, _ = self._enter()
        code, enabled = self._post("/sim/api/arm/enable", {"on": True}, epoch)
        self.assertEqual(code, 200, enabled)
        child = self.main.isolated_sim()
        virtual = child.arm_sim
        accepted, release = threading.Event(), threading.Event()
        motion = []
        original = virtual._handle_with_latency

        def intercept(line):
            result = original(line)
            if line.startswith(("MovJ(", "MovL(")):
                motion.append(line)
                if len(motion) == 1:
                    accepted.set()
                    release.wait(5)
            return result

        outcome = []

        def run(points, cfg, apply, seed, closed, speed, force, strokes, hand_pose, sim, *, job):
            robot = child._robot()
            robot._dispatch_gate = lambda: child._trace_gate(job)
            try:
                robot.move_joints([0.0] * 6, wait=False)
                robot.move_joints([0.0] * 6, wait=False)
                return {"ok": True}
            except service.arm_mod.ArmError as exc:
                return {"ok": False, "error": str(exc)}
            finally:
                robot.close()

        worker = threading.Thread(target=lambda: outcome.append(child.arm_trace(apply=True)))
        with mock.patch.object(virtual, "_handle_with_latency", side_effect=intercept), \
                mock.patch.object(child, "_arm_trace", side_effect=run):
            worker.start()
            try:
                self.assertTrue(accepted.wait(3), outcome)
                for path in ("/arm/enable", "/arm/home", "/pen/grasp", "/arm/trace/config",
                             "/teach/height", "/pen/calibrate", "/teach/forget"):
                    code, busy = self._post("/sim/api" + path, {"apply": True}, epoch)
                    self.assertEqual(code, 409, busy)
                    self.assertEqual(busy["code"], "arm_busy")
                code, stopped = self._post("/sim/api/arm/stop", {}, epoch)
                self.assertEqual(code, 200, stopped)
                self.assertTrue(stopped["fence_accepted"], stopped)
                self.assertTrue(stopped["stop_ack"], stopped)
                self.assertFalse(release.is_set())
            finally:
                release.set()
                worker.join(6)
        self.assertFalse(worker.is_alive())
        self.assertEqual(len(motion), 1, motion)
        self.assertTrue(outcome[0]["cancelled"], outcome)
        self.assertEqual(outcome[0]["job_id"], stopped["job_id"])

    def test_teach_corner_records_pose_and_joints_from_one_fresh_frame(self):
        epoch, _ = self._enter()
        feed = self.main.isolated_sim().arm_feed
        frame = {"ToolVectorActual": [23, 45, 80, 90, 90, 0], "QActual": [1, 2, 3, 4, 5, 6]}
        old = {**frame, "ToolVectorActual": [23, 45, 80, 180, 0, 0]}
        with mock.patch.object(feed, "snapshot", return_value=old):
            for route in ("corner", "height"):
                code, result = self._post("/sim/api/teach/" + route, {}, epoch)
                self.assertEqual(code, 422, result)
                self.assertEqual(result["stage"], "upright")
                self.assertEqual(result["tilt_deg"], 90)
        with mock.patch.object(feed, "age", return_value=4):
            code, stale = self._post("/sim/api/teach/corner", {}, epoch)
            self.assertEqual(code, 409, stale)
        child = self.main.isolated_sim()
        child._sim_corner_target = (feed, "tl", frame["QActual"])
        with mock.patch.object(feed, "snapshot", return_value={**frame, "QActual": [10] * 6}):
            code, rejected = self._post("/sim/api/teach/corner", {}, epoch)
            self.assertEqual(code, 409, rejected)
        with mock.patch.object(feed, "snapshot", return_value=frame) as sample:
            code, recorded = self._post("/sim/api/teach/corner", {}, epoch)
            self.assertEqual(code, 200, recorded)
            sample.assert_called_once()
        self.assertEqual(recorded["poses"], [frame["ToolVectorActual"]])
        self.assertEqual(recorded["joints"], [frame["QActual"]])
        self.assertEqual(recorded["source"], "robot")
        with mock.patch.object(feed, "snapshot", return_value=frame) as sample:
            code, height = self._post("/sim/api/teach/height", {}, epoch)
            self.assertEqual(code, 200, height)
            sample.assert_called_once()
        self.assertEqual(height["flange_z"], 80)
        self.assertFalse(height["applied"])

    def test_arm_apply_and_force_require_json_booleans(self):
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        with mock.patch.object(child, "arm_home") as home:
            for body in ({"apply": "false"}, {"apply": True, "force": "false"}, {"apply": 1}):
                code, result = self._post("/sim/api/arm/home", body, epoch)
                self.assertEqual(code, 400, result)
        home.assert_not_called()

    def test_pen_inspection_uses_scoped_arm_model(self):
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        with mock.patch.object(child, "_arm_now", return_value=[0.0] * 6) as arm:
            code, state = self._post("/sim/api/pen/state", {}, epoch)
            self.assertEqual(code, 200, state)
            self.assertEqual(len(state["current_pose"]), 6)
            code, check = self._post("/sim/api/pen/verify", {}, epoch)
            self.assertEqual(code, 200, check)
            self.assertEqual(arm.call_count, 2)

    def test_pen_tune_does_not_probe_on_preview_or_string_false(self):
        epoch, _ = self._enter()
        with mock.patch.object(service.pengrip, "tune_grasp") as probe:
            for body in ({}, {"apply": False}, {"apply": "false"}):
                code, result = self._post("/sim/api/pen/tune", body, epoch)
                self.assertEqual(code, 400, result)
                self.assertFalse(result.get("applied", False))
        probe.assert_not_called()

    def test_cancelled_non_trace_route_cannot_report_success(self):
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        pending, finish = threading.Event(), threading.Event()
        outcome = []

        def hold_enable(*args, **kwargs):
            pending.set()
            finish.wait(4)
            return {"ok": True}

        worker = threading.Thread(target=lambda: outcome.append(
            self._post("/sim/api/arm/enable", {"on": True}, epoch)))
        with mock.patch.object(child, "arm_enable", side_effect=hold_enable):
            worker.start()
            try:
                self.assertTrue(pending.wait(2))
                _, stop = self._post("/sim/api/arm/stop", {}, epoch)
                self.assertTrue(stop["fence_accepted"], stop)
            finally:
                finish.set()
                worker.join(5)
        self.assertFalse(worker.is_alive())
        code, result = outcome[0]
        self.assertEqual(code, 409, result)
        self.assertFalse(result["ok"])
        self.assertTrue(result["cancelled"])
        self.assertEqual(result["job_id"], stop["job_id"])

    def test_sim_corner_is_scoped_and_moves_without_recording(self):
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        with mock.patch.object(child, "arm_move", return_value={"ok": True, "moved": True}) as move:
            code, main = self._post("/teach/sim-corner", {"corner": "tl"})
            self.assertEqual(code, 404, main)
            code, result = self._post("/sim/api/teach/sim-corner", {"corner": "tl"}, epoch)
            self.assertEqual(code, 200, result)
            self.assertEqual(result["corner"], "tl")
            move.assert_called_once()
        self.assertFalse(child._teach["poses"])

    def test_virtual_controller_can_reach_and_record_both_paper_corners(self):
        epoch, _ = self._enter()
        code, enabled = self._post("/sim/api/arm/enable", {"on": True}, epoch)
        self.assertEqual(code, 200, enabled)
        for index, corner in enumerate(("tl", "br"), start=1):
            code, moved = self._post("/sim/api/teach/sim-corner", {"corner": corner}, epoch)
            self.assertEqual(code, 200, moved)
            self.assertTrue(moved["moved"], moved)
            code, live = self._get("/sim/api/teach/state", epoch)
            self.assertEqual(live["tilt_axis"], "+X")
            self.assertLess(live["tilt_now_deg"], 1.0)
            self.assertAlmostEqual(live["flange_tilt_deg"], 90.0, delta=1.0)
            code, recorded = self._post("/sim/api/teach/corner", {}, epoch)
            self.assertEqual(code, 200, recorded)
            self.assertEqual(recorded["done"], index)
        with mock.patch.object(service.trace2d, "save_config", side_effect=OSError("fixture")):
            code, partial = self._post("/sim/api/teach/solve", {"save": True}, epoch)
        self.assertEqual(code, 200, partial)
        self.assertFalse(partial["applied"])
        self.assertEqual(len(self.main.isolated_sim()._teach["poses"]), 2)
        code, solved = self._post("/sim/api/teach/solve", {"save": True}, epoch)
        self.assertEqual(code, 200, solved)
        self.assertTrue(solved["applied"], solved)
        self.assertFalse(solved.get("problems"), solved)
        strokes = [[[0.45, 0.48], [0.50, 0.48]], [[0.52, 0.52], [0.57, 0.52]]]
        code, before_height = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": False}, epoch)
        self.assertEqual(code, 200, before_height.get("error"))
        self.assertEqual(before_height["grip_model"], teach.SIM_FIST)
        self.assertAlmostEqual(before_height["z_write"], solved["flange_z"] - 108, delta=.02)
        for step, tip in zip(before_height["steps"], before_height["tip_path"], strict=True):
            expected = pengrip.tip_world(service.kin.fk(step["joints"]), [108, -23, 102])
            for a, b in zip(tip, expected):
                self.assertAlmostEqual(a, b, delta=.002)
        code, height = self._post("/sim/api/teach/height", {}, epoch)
        self.assertEqual(code, 200, height)
        self.assertTrue(height["applied"], height)
        code, restored = self._post("/sim/api/teach/apply", {}, epoch)
        self.assertEqual(code, 200, restored)
        self.assertTrue(restored["ok"], restored)
        code, state = self._get("/sim/api/teach/state", epoch)
        self.assertEqual(code, 200, state)
        self.assertTrue(state["area"]["ready"], state)
        child = self.main.isolated_sim()
        with mock.patch.object(child.arm_sim, "_handle_with_latency",
                               wraps=child.arm_sim._handle_with_latency) as commands:
            code, stale = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": True,
                                     "preview_token": before_height["preview_token"]}, epoch)
            self.assertEqual(code, 422, stale)
            self.assertTrue(stale.get("error"))
            code, preview = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": False}, epoch)
        commands.assert_not_called()
        self.assertEqual(code, 200, preview)
        self.assertTrue(preview["ok"], preview)
        self.assertFalse(preview["moved"])
        self.assertEqual(preview["report"]["n_strokes"], 2)
        self.assertEqual(preview["report"]["failed"], 0)
        with mock.patch.object(child.arm_sim, "_handle_with_latency",
                               wraps=child.arm_sim._handle_with_latency) as commands:
            code, _ = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": True}, epoch)
            self.assertEqual(code, 400)
            altered = [[[0.45, 0.48], [0.51, 0.48]], strokes[1]]
            code, rejected = self._post("/sim/api/arm/trace", {"strokes": altered, "apply": True,
                                        "preview_token": preview["preview_token"]}, epoch)
            self.assertEqual(code, 422, rejected)
            self.assertIn("重新预览", rejected["error"])
            for change in ({"speed": 30}, {"force": True}):
                code, rejected = self._post("/sim/api/arm/trace", {
                    "strokes": strokes, "apply": True, "preview_token": preview["preview_token"], **change}, epoch)
                self.assertEqual(code, 422, rejected)
        commands.assert_not_called()
        code, executed = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": True, "preview_token": preview["preview_token"]}, epoch)
        self.assertEqual(code, 200, {k: executed.get(k) for k in ("error", "reason", "steps_done")})
        self.assertTrue(executed["moved"])
        self.assertTrue(executed["complete"])
        self.assertEqual(executed["steps_done"], len(preview["steps"]))
        self.assertEqual(executed["final_feedback"]["source"], "sim")
        self.assertLessEqual(executed["final_feedback"]["position_error_mm"], 2.0)
        code, sample = self._post("/sim/api/arm/text", {"text": "十", "em_mm": 30, "apply": False}, epoch)
        self.assertEqual(code, 200, sample)
        self.assertEqual(sample["report"]["n_strokes"], 2)
        code, sample_written = self._post("/sim/api/arm/text", {"text": "十", "em_mm": 30, "apply": True,
                                              "preview_token": sample["preview_token"]}, epoch)
        self.assertEqual(code, 200, {k: sample_written.get(k) for k in ("error", "reason")})
        self.assertTrue(sample_written["moved"])
        self.assertLessEqual(sample_written["final_feedback"]["position_error_mm"], 2.0)
        # Repeat each operator flow against the same live virtual controller,
        # starting each run from the position left by the preceding run.
        for attempt in (2, 3):
            for path, inputs in (("/arm/trace", {"strokes": strokes}),
                                 ("/arm/text", {"text": "十", "em_mm": 30})):
                with self.subTest(attempt=attempt, path=path):
                    code, plan = self._post("/sim/api" + path, {**inputs, "apply": False}, epoch)
                    self.assertEqual(code, 200, plan.get("reason") or plan.get("error"))
                    code, result = self._post("/sim/api" + path, {
                        **inputs, "apply": True, "preview_token": plan["preview_token"]}, epoch)
                    self.assertEqual(code, 200, result.get("reason") or result.get("error"))
                    self.assertTrue(result["complete"])
                    self.assertEqual(result["steps_done"], len(plan["steps"]))
                    self.assertLessEqual(result["final_feedback"]["position_error_mm"], 2.0)
        # Synthetic ordered strokes exercise the text API without a network or
        # a dependency on an operator's character cache; not a glyph fidelity test.
        child = self.main.isolated_sim()
        cache = child.workdir / "config" / "hanzi"
        cache.mkdir(parents=True, exist_ok=True)
        (cache / "永.json").write_text(json.dumps({"medians": [
            [[400, 520], [480, 520]], [[510, 480], [590, 480]],
        ]}), encoding="utf-8")
        with mock.patch.object(child.arm_sim, "_handle_with_latency",
                               wraps=child.arm_sim._handle_with_latency) as commands:
            code, text = self._post("/sim/api/arm/text", {"text": "永", "em_mm": 30, "apply": False}, epoch)
        commands.assert_not_called()
        self.assertEqual(code, 200, {k: text.get(k) for k in ("error", "reason")})
        self.assertEqual(text["report"]["n_strokes"], 2)
        self.assertFalse(text["moved"])
        code, written = self._post("/sim/api/arm/text", {"text": "永", "em_mm": 30, "apply": True, "preview_token": text["preview_token"]}, epoch)
        self.assertEqual(code, 200, {k: written.get(k) for k in ("error", "reason", "steps_done")})
        self.assertTrue(written["moved"])
        self.assertEqual(written["steps_done"], len(text["steps"]))
        self.assertEqual(written["final_feedback"]["source"], "sim")
        self.assertLessEqual(written["final_feedback"]["position_error_mm"], 2.0)

        # Exercise the real writing producer, not a substitute two-command task.
        code, plan = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": False}, epoch)
        self.assertEqual(code, 200, plan.get("reason"))
        first_linear, release = threading.Event(), threading.Event()
        wire = []
        original = child.arm_sim._handle_with_latency

        def hold_first_linear(line):
            wire.append(line)
            answer = original(line)
            if line.startswith("MovL(") and not first_linear.is_set():
                first_linear.set()
                release.wait(5)
            return answer

        outcome = []
        worker = threading.Thread(target=lambda: outcome.append(self._post(
            "/sim/api/arm/trace", {"strokes": strokes, "apply": True,
                                   "preview_token": plan["preview_token"]}, epoch)))
        with mock.patch.object(child.arm_sim, "_handle_with_latency", side_effect=hold_first_linear):
            worker.start()
            try:
                self.assertTrue(first_linear.wait(4), outcome)
                code, stopped = self._post("/sim/api/arm/stop", {}, epoch)
                self.assertEqual(code, 200, stopped)
                self.assertTrue(stopped["fence_accepted"], stopped)
                self.assertTrue(stopped["stopped_confirmed"], stopped)
            finally:
                release.set()
                worker.join(6)
        self.assertFalse(worker.is_alive())
        code, interrupted = outcome[0]
        self.assertEqual(code, 409, interrupted.get("error"))
        self.assertTrue(interrupted["cancelled"])
        self.assertFalse(interrupted["complete"])
        self.assertEqual(interrupted["job_id"], stopped["job_id"])
        self.assertEqual(sum(line.startswith("MovL(") for line in wire), 1)
        stop_index = next(i for i, line in enumerate(wire) if line.startswith("Stop("))
        self.assertFalse(any(line.startswith(("MovJ(", "MovL(")) for line in wire[stop_index + 1:]))

        # The interrupted plan may not restart. A new explicit preview can recover.
        with mock.patch.object(child.arm_sim, "_handle_with_latency",
                               wraps=child.arm_sim._handle_with_latency) as commands:
            code, stale = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": True,
                                     "preview_token": plan["preview_token"]}, epoch)
            self.assertEqual(code, 422, stale)
        commands.assert_not_called()
        code, new_plan = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": False}, epoch)
        self.assertEqual(code, 200, new_plan.get("error"))
        code, recovered = self._post("/sim/api/arm/trace", {"strokes": strokes, "apply": True,
                                         "preview_token": new_plan["preview_token"]}, epoch)
        self.assertEqual(code, 200, recovered.get("error") or recovered.get("reason"))
        self.assertTrue(recovered["complete"])
        self.assertNotEqual(recovered["job_id"], interrupted["job_id"])

    def test_stopped_pending_preview_does_not_receive_new_signature(self):
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        plan = service.trace2d.trace_strokes_to_joints([[[0.45, 0.48], [0.50, 0.48]]], service.trace2d.DEFAULT)
        self.assertTrue(plan["ok"], plan.get("error"))

        def interrupted(*args, **kwargs):
            _, stopped = self._post("/sim/api/arm/stop", {}, epoch)
            self.assertTrue(stopped["stop_ack"], stopped)
            return plan

        with mock.patch.object(service.trace2d, "trace_strokes_to_joints", side_effect=interrupted):
            status, result = self._post("/sim/api/arm/trace", {
                "strokes": [[[0.45, 0.48], [0.50, 0.48]]], "apply": False}, epoch)
        self.assertEqual(status, 422, result)
        self.assertNotIn("preview_token", result)
        self.assertIn("重新预览", result["error"])

    def test_stop_during_text_planning_never_dispatches(self):
        epoch, _ = self._enter()
        pending, release = threading.Event(), threading.Event()
        child = self.main.isolated_sim()
        outcome = []

        def plan(*args, **kwargs):
            pending.set()
            release.wait(4)
            return {"ok": True, "_strokes": [[[0.2, 0.2], [0.3, 0.3]]]}

        worker = threading.Thread(target=lambda: outcome.append(self._post(
            "/sim/api/arm/text", {"text": "永", "apply": True, "preview_token": "placeholder"}, epoch)))
        with mock.patch.object(service.hanzi, "plan", side_effect=plan), \
                mock.patch.object(child, "_arm_trace") as dispatch:
            worker.start()
            try:
                self.assertTrue(pending.wait(2))
                _, stopped = self._post("/sim/api/arm/stop", {}, epoch)
                self.assertTrue(stopped["fence_accepted"], stopped)
            finally:
                release.set()
                worker.join(5)
            dispatch.assert_not_called()
        code, result = outcome[0]
        self.assertEqual(code, 409, result)
        self.assertTrue(result["cancelled"])
        self.assertEqual(result["job_id"], stopped["job_id"])

    def test_unsupported_physics_request_cannot_dispatch(self):
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        with mock.patch.object(service.hanzi, "plan") as plan, \
                mock.patch.object(child, "arm_move") as move:
            for path in ("/arm/text", "/arm/joints", "/arm/home", "/arm/record/play"):
                for mode in ("physics", " Physics ", "physcis"):
                    code, result = self._post("/sim/api" + path, {"sim": mode, "apply": True}, epoch)
                    self.assertEqual(code, 400, result)
            code, result = self._post("/sim/api/arm/trace", {"sim": "physcis", "apply": True}, epoch)
            self.assertEqual(code, 400, result)
            plan.assert_not_called()
            move.assert_not_called()

    def test_scoped_stop_ack_and_fresh_idle_confirmation(self):
        epoch, _ = self._enter()
        code, enabled = self._post("/sim/api/arm/enable", {"on": True}, epoch)
        self.assertEqual(code, 200, enabled)
        code, stopped = self._post("/sim/api/arm/stop", {}, epoch)
        self.assertEqual(code, 200, stopped)
        self.assertTrue(stopped["stop_ack"], stopped)
        self.assertTrue(stopped["stopped_confirmed"], stopped)

    def test_scoped_get_and_post_require_current_epoch(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        epoch, _ = self._enter()

        for method, path, body in (
            ("GET", "/sim/api/arm/state", None),
            ("POST", "/sim/api/arm/enable", {"on": True}),
            ("GET", "/sim/api/arm/trace/config", None),
        ):
            code, missing = self._request(method, path, body=body, epoch=None)
            self.assertEqual(code, 409, (method, path, missing))
            self.assertEqual(missing.get("code"), "sim_epoch_mismatch", missing)
            code, stale = self._request(method, path, body=body, epoch="stale-epoch")
            self.assertEqual(code, 409, (method, path, stale))
            self.assertEqual(stale.get("code"), "sim_epoch_mismatch", stale)

        # The correct epoch unlocks both GET and POST, but only on the child.
        code, body = self._get("/sim/api/arm/state", epoch)
        self.assertEqual(code, 200, body)
        code, enabled = self._post("/sim/api/arm/enable", {"on": True}, epoch)
        self.assertEqual(code, 200, enabled)
        self.assertTrue(enabled.get("ok"), enabled)
        child = self.main.isolated_sim()
        self.assertTrue(child.arm_sim.state()["enabled"])

        self._assert_main_untouched(before_state, before_bus)

    def test_every_allowed_scoped_route_requires_the_epoch(self):
        self._enter()
        # The epoch gate applies to the whole allow-list, not just the few
        # endpoints exercised by the focused tests below.
        for method, paths in (("GET", service.Handler._SIM_GET),
                              ("POST", service.Handler._SIM_POST)):
            for path in sorted(paths):
                code, body = self._request(
                    method, "/sim/api" + path,
                    body={} if method == "POST" else None)
                self.assertEqual(code, 409, (method, path, body))
                self.assertEqual(body.get("code"), "sim_epoch_mismatch", (method, path, body))

    def test_disallowed_routes_are_404_even_with_current_epoch(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        epoch, _ = self._enter()

        for method, path in (
            ("POST", "/sim/api/arm/attach"),
            ("POST", "/sim/api/hand/attach"),
            ("POST", "/sim/api/camera/open"),
            ("GET", "/sim/api/camera/state"),
            ("GET", "/sim/api/hand/status"),
            ("GET", "/sim/api/vision/state"),
            ("POST", "/sim/api/vision/calibrate"),
        ):
            code, body = self._request(method, path, body={} if method == "POST" else None,
                                       epoch=epoch)
            self.assertEqual(code, 404, (method, path, body))
            self.assertFalse(body.get("ok"), body)
            # The allow-list check comes before the epoch check: no epoch must
            # still be 404, not 409.
            code_no_epoch, body_no_epoch = self._request(
                method, path, body={} if method == "POST" else None)
            self.assertEqual(code_no_epoch, 404, (method, path, body_no_epoch))

        child = self.main.isolated_sim()
        self.assertIsNotNone(child)
        self.assertTrue(child.sim_only)
        self._assert_main_untouched(before_state, before_bus)

    def test_exit_invalidates_epoch_and_requires_current_when_supplied(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        epoch1, _ = self._enter()
        child = self.main.isolated_sim()
        child._teach = service.teach_mod.add_corner_two(child._teach, [1, 2, 3, 180, 0, 0])
        child._sim_corner_target = (child.arm_feed, "br", [0.0] * 6)
        old_signer = child._trace_signing_key

        # A supplied stale epoch must not exit the active session.
        code, stale = self._post("/sim/exit", {}, epoch="stale-epoch")
        self.assertEqual(code, 409, stale)
        self.assertEqual(stale.get("code"), "sim_epoch_mismatch", stale)
        self.assertTrue(self.main.isolated_sim().arm_sim is not None)

        code, exited = self._post("/sim/exit", {}, epoch=epoch1)
        self.assertEqual(code, 200, exited)
        self.assertTrue(exited.get("was_sim"), exited)
        self.assertFalse(exited.get("attached"), exited)
        self.assertIsNone(exited.get("epoch"), exited)
        self.assertFalse(child._teach["poses"])
        self.assertIsNone(child._sim_corner_target)

        # Old epoch is dead: scoped calls and exit both reject it.
        code, old_state = self._get("/sim/api/arm/state", epoch1)
        self.assertEqual(code, 409, old_state)
        self.assertEqual(old_state.get("code"), "sim_epoch_mismatch", old_state)
        code, old_exit = self._post("/sim/exit", {}, epoch=epoch1)
        self.assertEqual(code, 409, old_exit)
        self.assertEqual(old_exit.get("code"), "sim_epoch_mismatch", old_exit)

        # A new enter issues a fresh epoch and a fresh attached simulator.
        epoch2, _ = self._enter()
        self.assertNotEqual(epoch1, epoch2)
        self.assertNotEqual(old_signer, child._trace_signing_key)
        code, stale_get = self._get("/sim/api/arm/state", epoch1)
        self.assertEqual(code, 409, stale_get)
        self.assertEqual(stale_get.get("code"), "sim_epoch_mismatch", stale_get)
        code, fresh = self._get("/sim/api/arm/state", epoch2)
        self.assertEqual(code, 200, fresh)
        self.assertTrue(fresh["sim"])
        self.assertTrue(fresh["online"])

        # The supplied epoch is optional on exit.
        code, no_header_exit = self._post("/sim/exit", {})
        self.assertEqual(code, 200, no_header_exit)
        self.assertTrue(no_header_exit.get("was_sim"), no_header_exit)

        self._assert_main_untouched(before_state, before_bus)

    def test_ten_sim_sessions_close_each_feedback_reader(self):
        virtual = None
        epochs = set()
        for attempt in range(10):
            with self.subTest(attempt=attempt):
                epoch, _ = self._enter()
                self.assertNotIn(epoch, epochs)
                epochs.add(epoch)
                child = self.main.isolated_sim()
                if virtual is None:
                    virtual = child.resident_sim
                self.assertIs(child.resident_sim, virtual)
                feed = child.arm_feed
                reader = feed._thread
                self.assertTrue(reader.is_alive())
                code, exited = self._post("/sim/exit", {}, epoch)
                self.assertEqual(code, 200, exited)
                self.assertIsNone(child.arm_feed)
                self.assertFalse(reader.is_alive())
                self.assertTrue(exited["resident"])
        self.assertFalse(self.sentinel.closed)

    def test_reenter_replaces_stale_feedback_and_epoch(self):
        first, _ = self._enter()
        child = self.main.isolated_sim()
        feed, virtual = child.arm_feed, child.resident_sim
        with mock.patch.object(feed, "age", return_value=2.0), \
                mock.patch.object(feed, "close", wraps=feed.close) as close:
            second, state = self._enter()
            close.assert_called_once()
        self.assertNotEqual(first, second)
        self.assertTrue(state["feedback_fresh"])
        self.assertIs(child.resident_sim, virtual)
        self.assertIsNot(child.arm_feed, feed)
        code, _ = self._get("/sim/api/arm/state", first)
        self.assertEqual(code, 409)

    def test_exit_is_busy_while_a_scoped_request_is_active(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        started = threading.Event()
        release = threading.Event()
        result = {}
        snapshot = child.arm_snapshot

        def blocked_snapshot():
            started.set()
            if not release.wait(10.0):
                raise AssertionError("test did not release the in-flight request")
            return snapshot()

        def run_get():
            result["value"] = self._get("/sim/api/arm/state", epoch)

        self.addCleanup(release.set)
        with mock.patch.object(child, "arm_snapshot", side_effect=blocked_snapshot):
            thread = threading.Thread(target=run_get, daemon=True)
            thread.start()
            self.assertTrue(started.wait(5.0), "scoped request did not start")
            code, busy = self._post("/sim/exit", {}, epoch=epoch)
            self.assertEqual(code, 409, busy)
            self.assertEqual(busy.get("code"), "sim_busy", busy)
            self.assertTrue(self.main.isolated_sim().arm_sim is not None)
            release.set()
            thread.join(10.0)
            self.assertFalse(thread.is_alive(), "scoped request did not finish")
        self.assertEqual(result["value"][0], 200, result["value"][1])
        code, exited = self._post("/sim/exit", {}, epoch=epoch)
        self.assertEqual(code, 200, exited)
        self.assertTrue(exited.get("was_sim"), exited)

        self._assert_main_untouched(before_state, before_bus)

    def test_selfcheck_owns_a_separate_transient_instance(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        seen = []

        def spy(app_self):
            seen.append(app_self)
            return {"ok": True, "steps": []}

        with mock.patch.object(service.App, "sim_selfcheck", spy):
            code, body = self._post("/sim/selfcheck", {}, epoch=epoch)
        self.assertEqual(code, 200, body)
        self.assertTrue(body.get("ok"), body)
        self.assertEqual(len(seen), 1)
        transient = seen[0]
        self.assertIsNot(transient, child)
        self.assertIsNot(transient, self.main)
        self.assertTrue(transient.sim_only)
        self.assertIsNot(transient.bus, child.bus)
        self.assertIs(transient.resident_sim, None)
        # The transient workbench and its private directory were closed before
        # the response returned.
        self.assertIsNone(transient.bus._thread)
        self.assertFalse(transient.workdir.exists(), transient.workdir)
        self.assertIs(self.main.isolated_sim(), child)
        self.assertIsNotNone(child.arm_sim)
        self.assertIsNotNone(child.arm_feed)

        # A stale epoch must not create/run a selfcheck instance.
        seen.clear()
        with mock.patch.object(service.App, "sim_selfcheck", spy):
            code, stale = self._post("/sim/selfcheck", {}, epoch="stale-epoch")
        self.assertEqual(code, 409, stale)
        self.assertEqual(stale.get("code"), "sim_epoch_mismatch", stale)
        self.assertEqual(seen, [])
        self._assert_main_untouched(before_state, before_bus)

    def test_scoped_config_writes_stay_under_the_simulator_root(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        epoch, _ = self._enter()
        child = self.main.isolated_sim()
        production_before = self._production_bytes()

        code, trace_cfg = self._post("/sim/api/arm/trace/config",
                                     {"paper_z": 123.0}, epoch)
        self.assertEqual(code, 200, trace_cfg)
        trace_path = Path(trace_cfg["config_path"]).resolve()
        self.assertTrue(trace_path.is_relative_to(Path(child.workdir).resolve()),
                        trace_path)
        self.assertNotEqual(trace_path, (self.prod / "trace.json").resolve())

        code, saved = self._post("/sim/api/arm/poses", {
            "name": "sim-isolation-pose",
            "joints": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }, epoch)
        self.assertEqual(code, 200, saved)
        self.assertTrue(saved.get("ok"), saved)

        code, listed = self._get("/sim/api/arm/poses", epoch)
        self.assertEqual(code, 200, listed)
        pose_path = Path(listed["path"]).resolve()
        self.assertTrue(pose_path.is_relative_to(Path(child.workdir).resolve()),
                        pose_path)
        self.assertIn("sim-isolation-pose",
                      [entry["name"] for entry in listed.get("poses", [])])

        # Main App still points at the protected store and sees none of it.
        code, main_poses = self._get("/arm/poses")
        self.assertEqual(code, 200, main_poses)
        self.assertEqual(Path(main_poses["path"]).resolve(),
                         (self.prod / "arm_poses.json").resolve())
        self.assertNotIn("sim-isolation-pose",
                         [entry["name"] for entry in main_poses.get("poses", [])])

        self.assertEqual(self._production_bytes(), production_before)
        self.assertEqual({key: os.environ[key] for key in self.env}, self.env)
        self._assert_main_untouched(before_state, before_bus)

    def test_enter_attach_failure_returns_503_without_claiming_an_epoch(self):
        before_state = self._main_state()
        before_bus = self.main.bus.snapshot()
        original = service.App.attach_sim_arm

        def fail_child_attach(app_self, **kwargs):
            if app_self.sim_only:
                return False
            return original(app_self, **kwargs)

        with mock.patch.object(service.App, "attach_sim_arm", fail_child_attach):
            code, body = self._post("/sim/enter", {})
        self.assertEqual(code, 503, body)
        self.assertFalse(body.get("ok"), body)
        self.assertIsNone(self.main._sim_epoch)
        child = self.main.isolated_sim()
        self.assertTrue(child is None or child.arm_sim is None)
        code, state = self._get("/sim/state")
        self.assertEqual(code, 200, state)
        self.assertFalse(state.get("attached"))
        self.assertFalse(state.get("epoch"))
        self._assert_main_untouched(before_state, before_bus)


if __name__ == "__main__":
    unittest.main()
