"""Dobot 29999 投递边界：只用内存假 socket，不连接任何设备。"""
from contextlib import contextmanager
import socket
import threading
import unittest
from unittest.mock import patch

from handlink.arm import ArmCommandRejected, ArmDispatchUnknown, ArmError, DobotArm


POSE = [1, 2, 3, 4, 5, 6]
MOVL_R = b"MovL(pose={1,2,3,4,5,6},r=3)\n"


class Cancelled(Exception):
    pass


class FakeSocket:
    def __init__(self, *replies, send_error=None):
        self.replies = list(replies)
        self.sent = []
        self.closed = False
        self.send_error = send_error
        self.on_send = lambda: None
        self.on_recv = lambda: None

    def settimeout(self, *_):
        pass

    def setsockopt(self, *_):
        pass

    def close(self):
        self.closed = True

    def sendall(self, data):
        self.on_send()
        self.sent.append(data)
        if self.send_error is not None:
            raise self.send_error

    def recv(self, _):
        self.on_recv()
        if not self.replies:
            return b""
        reply = self.replies.pop(0)
        if isinstance(reply, Exception):
            raise reply
        return reply


class TestDispatchTransport(unittest.TestCase):
    def setUp(self):
        self.lock = threading.Lock()
        self.cancelled = False

    @contextmanager
    def gate(self):
        with self.lock:
            if self.cancelled:
                raise Cancelled()
            yield

    def test_controller_got_motion_but_ack_lost_does_not_resend(self):
        for gate in (self.gate, None):
            with self.subTest(bound=gate is not None):
                first = FakeSocket(socket.timeout())
                second = FakeSocket(b"0,{8},MovL(...);")
                with patch("handlink.arm.socket.create_connection",
                           side_effect=[first, second]) as dial:
                    robot = DobotArm(dispatch_gate=gate)
                    with self.assertRaises(ArmDispatchUnknown):
                        robot.movl_r(POSE, 3)
                    self.assertEqual(first.sent, [MOVL_R])
                    self.assertEqual(second.sent, [])
                    self.assertTrue(first.closed)
                    dial.assert_called_once()

    def test_connect_and_recv_outside_gate_but_send_inside(self):
        sock = FakeSocket(b"0,{5},MovL(...);")
        sock.on_send = lambda: self.assertTrue(self.lock.locked())

        def stop_enters_during_ack():
            self.assertTrue(self.lock.acquire(blocking=False))
            self.cancelled = True
            self.lock.release()

        sock.on_recv = stop_enters_during_ack

        def dial(*args, **kwargs):
            self.assertFalse(self.lock.locked())
            return sock

        with patch("handlink.arm.socket.create_connection", side_effect=dial):
            robot = DobotArm(dispatch_gate=self.gate)
            self.assertEqual(robot.movl_r(POSE, 3), 5)
            with self.assertRaises(Cancelled):
                robot.set_cp(0)
            with self.assertRaises(Cancelled):
                robot.pose()
        self.assertEqual(sock.sent, [MOVL_R])

    def test_stop_during_connect_is_rechecked_before_first_send(self):
        sock = FakeSocket()

        def stop_enters_during_connect(*args, **kwargs):
            self.assertTrue(self.lock.acquire(blocking=False))
            self.cancelled = True
            self.lock.release()
            return sock

        with patch("handlink.arm.socket.create_connection",
                   side_effect=stop_enters_during_connect) as dial:
            robot = DobotArm(dispatch_gate=self.gate)
            with self.assertRaises(Cancelled):
                robot.enable()
            robot.close()
            with self.assertRaises(Cancelled):
                robot.pose()
            dial.assert_called_once()
        self.assertEqual(sock.sent, [])
        self.assertTrue(sock.closed)

    def test_bound_read_disconnect_never_reconnects(self):
        sock = FakeSocket()
        with patch("handlink.arm.socket.create_connection", return_value=sock) as dial:
            robot = DobotArm(dispatch_gate=self.gate)
            with self.assertRaises(ArmError):
                robot.pose()
            with self.assertRaises(ArmError):
                robot.speed_factor(20)
            self.cancelled = True
            with self.assertRaises(Cancelled):
                robot.pose()
            dial.assert_called_once()
        self.assertEqual(sock.sent, [b"GetPose()\n"])

    def test_definite_rejection_has_code_and_does_not_poison_connection(self):
        sock = FakeSocket(b"-500", b"01,{},MovL(...);", b"\n", b"0,{9},MovL(...);")
        with patch("handlink.arm.socket.create_connection", return_value=sock) as dial:
            robot = DobotArm(dispatch_gate=self.gate)
            with self.assertRaises(ArmCommandRejected) as caught:
                robot.movl_r(POSE, 3)
            self.assertEqual(caught.exception.code, -50001)
            self.assertEqual(robot.movl_cp(POSE, 0), 9)
            dial.assert_called_once()
        self.assertEqual(sock.sent, [MOVL_R, b"MovL(pose={1,2,3,4,5,6},cp=0)\n"])

    def test_malformed_truncated_wrong_and_missing_id_acks_are_unknown(self):
        for reply in (b"-50001", b"-50001,{},MovL(...)", b"-50001,{},EnableRobot();",
                      b"garbled;", b"0,{},MovL(...);", b"0,{inf},MovL(...);"):
            with self.subTest(reply=reply):
                sock = FakeSocket(reply)
                with patch("handlink.arm.socket.create_connection", return_value=sock) as dial:
                    robot = DobotArm(dispatch_gate=self.gate)
                    with self.assertRaises(ArmDispatchUnknown):
                        robot.movl_r(POSE, 3)
                    with self.assertRaises(ArmError):
                        robot.set_cp(0)
                    dial.assert_called_once()
                self.assertTrue(sock.closed)
                self.assertEqual(sock.sent, [MOVL_R])

    def test_sendall_failure_is_unknown_even_if_controller_got_bytes(self):
        sock = FakeSocket(send_error=ConnectionResetError("after writing"))
        sock.on_recv = lambda: self.fail("send failed; should not wait for ACK")
        with patch("handlink.arm.socket.create_connection", return_value=sock) as dial:
            robot = DobotArm(dispatch_gate=self.gate)
            with self.assertRaises(ArmDispatchUnknown):
                robot.command("EnableRobot()")
            dial.assert_called_once()
        self.assertEqual(sock.sent, [b"EnableRobot()\n"])
        self.assertTrue(sock.closed)

    def test_unbound_read_retry_compatibility_and_no_multiline_bypass(self):
        first = FakeSocket()
        second = FakeSocket(b"0,{1,2,3,4,5,6},GetPose();")
        with patch("handlink.arm.socket.create_connection", side_effect=[first, second]) as dial, \
                patch.object(DobotArm, "_retry_delay"):
            robot = DobotArm()
            self.assertEqual(robot.pose(), POSE)
            with self.assertRaises(ArmError):
                robot._command("GetPose()\nEnableRobot()")
            self.assertEqual(dial.call_count, 2)
        self.assertEqual(first.sent, [b"GetPose()\n"])
        self.assertEqual(second.sent, [b"GetPose()\n"])
