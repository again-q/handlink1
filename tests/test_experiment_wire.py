"""实验记录器的传输边界，只使用内存 socket 替身。"""
import struct
import threading
import unittest
from unittest.mock import Mock, patch

from handlink.arm import ArmCommandRejected, ArmDispatchUnknown, DobotArm
from handlink.arm_feed import Feed, FeedbackError, FRAME_SIZE, TEST_VALUE


def packet(n, magic=TEST_VALUE):
    raw = bytearray(FRAME_SIZE)
    struct.pack_into("<H", raw, 0, FRAME_SIZE)
    struct.pack_into("<Q", raw, 32, n)
    struct.pack_into("<Q", raw, 48, magic)
    raw[-1] = n  # 未解析的保留位也必须原样保留。
    return bytes(raw)


class TestExperimentWire(unittest.TestCase):
    def setUp(self):
        dial = patch("socket.create_connection")
        self.dial = dial.start()
        self.addCleanup(dial.stop)
        self.observer = Mock()

    def events(self):
        return [call.args[0] for call in self.observer.event.call_args_list]

    def test_valid_frames_exactly_once_outside_lock_even_after_failure(self):
        a, b = packet(1), packet(2)
        feed = Feed()
        feed.observer = self.observer
        feed._sock = Mock()
        feed._sock.recv.side_effect = [b"junk" + a[:80], a[80:] + packet(3, 0) + b, b""]
        seen = []

        def collect(raw):
            seen.append((type(raw), raw, feed._lock.locked()))
            raise OSError("recorder unavailable")

        self.observer.frame.side_effect = collect
        self.observer.event.side_effect = RuntimeError
        feed._loop()
        self.assertEqual(seen, [(bytes, a, False), (bytes, b, False)])
        self.assertEqual(feed.frames, 2)
        self.assertEqual(feed.snapshot()["TimeStamp"], 2)
        self.assertEqual(feed.last_error, "对端关闭")
        self.assertEqual(self.events(), ["feed.disconnected"])

    def test_feed_reopen_does_not_add_automatic_retries(self):
        feed = Feed()
        feed.observer = self.observer
        first, second = Mock(), Mock()
        first.recv.side_effect = ConnectionResetError("reset")
        second.recv.return_value = b""
        self.dial.side_effect = [OSError("offline"), first, second]
        with self.assertRaises(FeedbackError):
            feed.open()
        for _ in range(2):
            with feed:
                feed._thread.join(1)
                self.assertFalse(feed._thread.is_alive())
        self.assertEqual(self.events(), ["feed.connect_error", "feed.connected", "feed.disconnected",
                                         "feed.reconnected", "feed.disconnected"])
        self.assertEqual(self.dial.call_count, 3)

    def test_read_retry_has_distinct_attempts_and_one_command_id(self):
        first, second = Mock(), Mock()
        first.recv.return_value = b""
        second.recv.return_value = b"0,{5},RobotMode();"
        self.dial.side_effect = [first, second]
        arm = DobotArm()
        arm.observer = self.observer
        with patch.object(arm, "_retry_delay"):
            self.assertTrue(arm.enabled())
        self.assertEqual(self.events(), ["command.send", "command.error", "command.send", "command.reply"])
        data = [c.kwargs for c in self.observer.event.call_args_list]
        self.assertEqual({e["text"] for e in data}, {"RobotMode()"})
        self.assertEqual(len({e["command_id"] for e in data}), 1)
        self.assertEqual([e["attempt"] for e in data], [1, 1, 2, 2])
        self.assertEqual(data[0]["attempt_id"], data[1]["attempt_id"])
        self.assertNotEqual(data[0]["attempt_id"], data[2]["attempt_id"])
        self.assertEqual(data[2]["attempt_id"], data[3]["attempt_id"])
        self.assertEqual(data[1]["stage"], "ack")
        self.assertEqual(data[3]["code"], 0)
        self.assertEqual(data[3]["reply"], "0,{5},RobotMode();")

    def test_callbacks_outside_gate_and_rejection_preserved(self):
        gate = threading.Lock()
        arm = DobotArm(dispatch_gate=lambda: gate)
        arm.observer = self.observer
        busy = []

        def broken(*args, **kwargs):
            busy.append(gate.locked())
            raise RuntimeError("recorder failure")

        self.observer.event.side_effect = broken
        self.dial.return_value.recv.return_value = b"-50001,{},EnableRobot();"
        with self.assertRaises(ArmCommandRejected) as caught:
            arm.enable()
        self.assertEqual(caught.exception.code, -50001)
        self.assertEqual(busy, [False, False])
        self.assertEqual(self.events(), ["command.send", "command.reply"])
        self.assertEqual(self.observer.event.call_args.kwargs["code"], -50001)
        arm._dispatch_gate = Mock(side_effect=RuntimeError("cancelled"))
        with self.assertRaisesRegex(RuntimeError, "cancelled"):
            arm.enable()
        self.dial.return_value.sendall.assert_called_once_with(b"EnableRobot()\n")
        self.assertEqual(self.events()[2:], ["command.error"])
        self.assertEqual(self.observer.event.call_args.kwargs["stage"], "gate")

    def test_send_failure_is_still_unknown_without_resend(self):
        arm = DobotArm()
        arm.observer = self.observer
        self.dial.return_value.sendall.side_effect = ConnectionResetError("reset")
        self.observer.event.side_effect = OSError("broken recorder")
        with self.assertRaises(ArmDispatchUnknown):
            arm.enable()
        self.dial.assert_called_once()
        self.dial.return_value.sendall.assert_called_once()
        self.assertEqual(self.events(), ["command.send", "command.error"])
        self.assertEqual(self.observer.event.call_args.kwargs["stage"], "send")
