"""Offline checks for application-level hand cancellation."""
import unittest
from unittest import mock

from handlink import bus, poses, service


class TestHandStop(unittest.TestCase):
    def test_stop_blocks_manual_and_glove_until_resume(self):
        hand = bus.SimBus()
        app = service.App(hand)
        with mock.patch.object(hand, "apply", wraps=hand.apply) as send:
            result = app.stop()
            self.assertFalse(result["stopped_confirmed"])
            send.reset_mock()
            self.assertFalse(app.apply(poses.pose_of("open"))["ok"])
            self.assertFalse(app.apply_glove({102: 10}, 60, 0.3)["ok"])
            send.assert_not_called()
            self.assertTrue(app.resume_hand()["ok"])
            self.assertTrue(app.apply(poses.pose_of("open"))["ok"])
            send.assert_called_once()

    def test_old_background_request_cannot_start_after_resume(self):
        app = service.App(bus.SimBus())
        old = app._hand_generation
        app.stop()
        app.resume_hand()
        run = mock.Mock()
        denied = app._start_hand_player(run, "old-action", old)
        self.assertFalse(denied["ok"])
        self.assertIsNone(app.player_thread)
        run.assert_not_called()

    def test_old_pen_workflow_never_reuses_hand_after_resume(self):
        hand = bus.SimBus()
        app = service.App(hand)
        old = app.guarded_hand()
        app.stop()
        app.resume_hand()
        with mock.patch.object(hand, "apply", wraps=hand.apply) as write:
            with self.assertRaisesRegex(RuntimeError, "已停止"):
                old.apply(poses.pose_of("open"))
            write.assert_not_called()

    def test_stop_then_resume_during_ai_plan_invalidates_old_request(self):
        app = service.App(bus.SimBus())
        actual_plan = app.ai_plan

        def interrupted(*args, **kwargs):
            app.stop()
            app.resume_hand()
            return actual_plan(*args, **kwargs)

        with mock.patch.object(app, "ai_plan", side_effect=interrupted), \
                mock.patch.object(service.ai_mod, "Executor") as executor:
            result = app.ai_run("张开")
            self.assertFalse(result["ok"])
            executor.assert_not_called()
