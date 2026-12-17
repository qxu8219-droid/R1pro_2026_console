"""Exercise the real observer logic without creating ROS nodes or publishers."""
from collections import deque
import threading
import unittest
from unittest.mock import Mock, patch

from bridge.ros import Bridge
from bridge import guard


class InterlockTests(unittest.TestCase):
    def setUp(self):
        self.observer = Bridge.__new__(Bridge)
        b = self.observer
        b._check_graph = lambda: True
        b._epoch = 0
        b._epoch_reason = b._failure = ""
        b._blocked_until = 0
        b._lock = threading.Lock()
        b._samples, b._frames = {}, {}
        b._echoes = {"target_joint_state_arm_left": deque()}

    def test_unmatched_command_names_topic_without_claiming_a_source(self):
        b = self.observer
        with patch("bridge.ros.time.monotonic", return_value=1.16):
            # Echo no longer verifiable at 160 ms. Interlock must still engage.
            key = "target_joint_state_arm_left"
            b._echoes[key].append((1.15, "message"))
            b._observe(key, "message")
            s = b.snapshot()
            self.assertEqual(s["epoch"], 1)
            self.assertIn("/motion_target/" + key, s["reason"])
            self.assertIn("未匹配", s["reason"])

    def test_transient_fault_records_channel_even_after_recovery(self):
        b = self.observer
        b._receive("mode", int, 5)
        b._receive("mode", int, 2)
        b._receive("mode", int, 5)
        self.assertIn("遥控", b.snapshot()["epoch_reason"])
        b._receive("ee_right", float, "bad")
        b._receive("ee_right", float, 1.)
        self.assertIn("ee_right", b.snapshot()["epoch_reason"])

    def test_only_robot_entrypoint_shortens_interpreter_time_slice(self):
        # Normal imports must not change the test runner or other desktop tools.
        with (patch("sys.setswitchinterval") as change,
              patch("sys.getswitchinterval", return_value=.005),
              patch.object(guard, "Bridge", create=True) as bridge,
              patch.object(guard, "Guard"), patch.object(guard, "run"),
              patch.object(guard, "read_text", return_value=""),
              patch("signal.signal"), patch("os.set_blocking")):
            def start_observer():
                change.assert_called_once_with(.0005)
                return Mock()
            bridge.side_effect = start_observer
            guard.main()
            change.assert_called_once_with(.0005)
