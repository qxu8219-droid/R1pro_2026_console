"""Exercise the real observer logic without creating ROS nodes or publishers."""
from collections import deque
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from bridge.ros import Bridge, _ros_arm, _ros_chassis, _ros_pose, _ros_numbers
from bridge.step import PauseBrake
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
        b._history, b._source_ns = {}, {}
        b._motor_topics, b._motor_sources = {}, {}
        b._echoes = {"target_joint_state_arm_left": deque()}

    @patch("bridge.ros.time.monotonic")
    def test_braking_integrates_interleaved_chassis_samples_without_sending_history(self, clock):
        # 100 Hz alternate signs cancel over each 20 ms control interval.
        # Looking only at every second frame simulates a false 0.5 mm slide.
        b = self.observer
        for i in range(1101):
            clock.return_value = 100 + i * .01
            sec, ns = divmod(self.origin + i * 10**7, 10**9)
            twist = SimpleNamespace(linear=SimpleNamespace(x=.00005*(-1)**i, y=0.),
                                    angular=SimpleNamespace(z=0.))
            msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=ns)),
                                  twist=twist)
            b._receive("chassis", _ros_chassis, msg)
            if i % 2 == 0:
                sample = b.snapshot()
                if not i:
                    monitor = PauseBrake(sample, clock.return_value)
                else:
                    monitor.check_parked(sample, clock.return_value)
        self.assertTrue(monitor.parked)
        self.assertAlmostEqual(monitor.x, 0.)
        self.assertLess(len(sample["chassis_history"]), 100)
        self.assertNotIn("chassis_history", sample["data"])
        self.assertEqual(sample["data"]["feedback"]["chassis"]["vx"], .00005)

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
              # Windows packaging tests do not have the robot's POSIX signals.
              patch.object(guard, "signal"), patch("os.set_blocking", create=True)):
            def start_observer():
                change.assert_called_once_with(.0005)
                return Mock()
            bridge.side_effect = start_observer
            guard.main()
            change.assert_called_once_with(.0005)

    # Match hardware-scale seconds so tests catch float rounding at the 10 ms bound.
    origin = 1_800_000_000_000_000_000

    def receive(self, key, offset_ns=0, value=0., frame="base_link", stamp="auto"):
        if stamp == "auto":
            sec, nsec = divmod(self.origin + offset_ns, 1_000_000_000)
            stamp = SimpleNamespace(sec=sec, nanosec=nsec)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id=frame))
        if key.startswith("ee_"):
            msg.pose = SimpleNamespace(position=SimpleNamespace(x=value, y=0., z=0.))
            decode = _ros_pose
        else:
            msg.position = [value] * (4 if key == "torso" else 7)
            msg.velocity = [0.] * 7
            decode = _ros_arm if key != "torso" else lambda m: _ros_numbers(m.position, 4)
        self.observer._receive(key, decode, msg)

    def triple(self, offset_ns=0):
        for key in ("arm_left", "torso", "ee_left"):
            self.receive(key, offset_ns)

    def aligned(self, side="left"):
        return self.observer.snapshot()["aligned"][side]

    def test_nearest_joint_frames_and_raw_telemetry_remain_distinct(self):
        with patch("bridge.ros.time.monotonic", return_value=100.) as clock:
            self.receive("arm_left", -1_000_000, .1)
            self.receive("torso", 2_000_000, .2)
            self.receive("ee_left", 0, .3)
            clock.return_value += .007
            self.receive("arm_left", 8_000_000, .4)
            self.receive("torso", 7_000_000, .5)
            sample = self.observer.snapshot()
        pair = sample["aligned"]["left"]
        self.assertIsNone(sample["aligned"]["right"])
        self.assertEqual(pair["stamp"], self.origin / 1e9)
        self.assertEqual(pair["pos"], [.1] * 7)
        self.assertEqual(pair["torso"], [.2] * 4)
        self.assertEqual(pair["point"], [.3, 0., 0.])
        self.assertEqual(pair["skew_ms"], 3)
        self.assertLessEqual(.007 - 1e-9, pair["age"])
        self.assertEqual(sample["torso"], [.5] * 4)
        self.assertEqual(sample["data"]["feedback"]["arm_left"]["pos"], [.4] * 7)
        self.assertNotIn("aligned", sample["data"])
        self.assertEqual(set(sample["data"]["feedback"]["ee_left"]), {"frame", "pos"})

    def test_latest_point_waits_for_a_complete_group_without_overwriting_raw_point(self):
        self.triple()
        first = self.aligned()
        self.receive("ee_left", 15_000_000, .005)
        self.assertEqual(self.aligned()["stamp"], first["stamp"])
        self.assertEqual(self.observer.snapshot()["data"]["feedback"]["ee_left"]["pos"][0], .005)
        self.receive("arm_left", 14_000_000)
        self.receive("torso", 16_000_000)
        pair = self.aligned()
        self.assertGreater(pair["stamp"], first["stamp"])
        self.assertEqual(pair["skew_ms"], 2.)
        self.assertEqual(pair["point"][0], .005)

    def test_spread_is_bounded_across_all_three_stamps(self):
        self.receive("arm_left", -5_000_000)
        self.receive("ee_left")
        self.receive("torso", 5_000_000)
        self.assertEqual(self.aligned()["skew_ms"], 10.)
        self.receive("arm_right", -5_000_001)
        self.receive("ee_right")
        self.assertIsNone(self.aligned("right"))
        # The closest pair independently would be 10 ms + 1 ns apart.
        # A slightly later arm sample permits a tighter three-way match.
        self.receive("arm_right", 6_000_000, .3)
        self.assertEqual(self.aligned("right")["pos"], [.3] * 7)

    def test_stale_or_dropped_frames_cannot_revive_an_old_group(self):
        with patch("bridge.ros.time.monotonic", return_value=100.) as clock:
            self.triple()
            self.assertIsNotNone(self.aligned())
            clock.return_value += .101
            self.assertIsNone(self.aligned())
            self.receive("ee_left", 105_000_000)
            self.assertIsNone(self.aligned())
            self.receive("arm_left", 106_000_000)
            self.receive("torso", 106_000_000)
            self.assertIsNotNone(self.aligned())
            # Delayed packets may arrive in one burst, but are stale in source time.
            self.receive("ee_left", 210_000_000)
            self.assertIsNone(self.aligned())

    def test_invalid_stamp_cannot_refresh_arm_measurement_for_jog(self):
        self.triple()
        self.receive("arm_left", stamp=None)
        self.assertNotIn("arm_left", self.observer.snapshot()["data"]["feedback"])
        self.receive("arm_left", 5_000_000)
        self.assertIn("arm_left", self.observer.snapshot()["data"]["feedback"])
        self.receive("arm_left", 5_000_000)
        self.assertNotIn("arm_left", self.observer.snapshot()["data"]["feedback"])

    def test_missing_or_malformed_time_never_uses_receive_time(self):
        for i, stamp in enumerate((None, SimpleNamespace(), SimpleNamespace(sec=0, nanosec=0),
                                   SimpleNamespace(sec=-1, nanosec=0),
                                   SimpleNamespace(sec=100, nanosec=1_000_000_000),
                                   SimpleNamespace(sec=1., nanosec=0))):
            self.triple(i * 5_000_000)
            prior = self.observer.snapshot()["frames"]["ee_left"]
            self.receive("ee_left", stamp=stamp)
            self.assertIsNone(self.aligned())
            self.assertEqual(self.observer.snapshot()["frames"]["ee_left"], prior)

    def test_duplicate_or_regressed_source_never_counts_as_a_new_frame(self):
        for i, key in enumerate(("arm_left", "ee_left", "torso")):
            stamp = (i + 1) * 5_000_000
            self.triple(stamp)
            self.assertIsNotNone(self.aligned())
            frames = self.observer.snapshot()["frames"]
            for offset in (stamp, stamp - 2_000_000, stamp - 1_000_000, stamp):
                self.receive(key, offset)
                self.assertIsNone(self.aligned())
                self.assertEqual(self.observer.snapshot()["frames"], frames)

    def test_bad_geometry_and_frame_id_invalidate_preceding_group(self):
        self.triple()
        self.receive("ee_left", 5_000_000, frame="other")
        self.assertIsNone(self.aligned())
        self.receive("ee_left", 7_000_000)
        self.assertIsNotNone(self.aligned())
        self.receive("arm_left", 8_000_000, float("nan"))
        self.assertIsNone(self.aligned())
        self.assertIn("arm_left", self.observer.snapshot()["epoch_reason"])

    def motor(self, stamp, pos=None, mode=0, name="", side="left"):
        sec, ns = divmod(self.origin + stamp, 10**9)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=ns)),
                              p_des=[.1] * 7 if pos is None else pos, mode=mode, name=name)
        self.observer._receive_motor(side, msg)

    def series(self, clock, count=18, interval=5, start=0, mutate=None):
        self.observer._motor_sources["left"] = ("synthetic",)
        for i in range(count):
            ms = start + i * interval
            clock.return_value = 100 + ms / 1000
            stamp = ms * 10**6
            for key in ("torso", "arm_left", "ee_left"):
                value = mutate(key, i) if mutate else 0.
                self.receive(key, stamp, value)
            offset = mutate("motor_left", i) if mutate else 0.
            self.motor(stamp + 3_000_000, [.1 + offset] * 7)

    @patch("bridge.ros.time.monotonic")
    def test_motor_reference_is_private_and_requires_both_clocks(self, clock):
        b = self.observer
        self.series(clock, count=10)
        self.assertIsNone(b.snapshot()["arm_reference"]["left"])
        self.series(clock, count=8, start=50)
        sample = b.snapshot()
        pair = sample["arm_reference"]["left"]
        self.assertIsNone(sample["arm_reference"]["right"])
        self.assertEqual(pair["pos"], [.1] * 7)
        self.assertEqual(pair["skew_ms"], 3.)
        self.assertEqual(pair["stamp"], (self.origin + 88_000_000) / 1e9)
        self.assertLess(pair["age"], .05)
        self.assertNotIn("arm_reference", sample["data"])
        self.assertNotIn("motor_left", sample["data"]["feedback"])
        self.assertNotIn("motor_left", sample["data"]["ros"]["feedback_age_s"])
        self.assertEqual(sample["epoch"], 0)
        # No timestamp or measured-position substitution if the stream stops.
        clock.return_value += .051
        self.assertIsNone(b.snapshot()["arm_reference"]["left"])
        self.assertIsNotNone(self.aligned())

    @patch("bridge.ros.time.monotonic")
    def test_motor_reference_rejects_jitter_and_encoder_or_pose_drift(self, clock):
        for key, delta in (("motor_left", .00051), ("arm_left", .00151),
                           ("torso", .00151), ("ee_left", .00031)):
            with self.subTest(key=key):
                self.setUp()
                self.series(clock, mutate=lambda k, i: delta if k == key and i == 9 else 0.)
                self.assertIsNone(self.observer.snapshot()["arm_reference"]["left"])
                self.assertIsNotNone(self.aligned())
        self.setUp()
        self.series(clock, mutate=lambda _, i: .0001 * (i % 2))
        self.assertIsNotNone(self.observer.snapshot()["arm_reference"]["left"])

    @patch("bridge.ros.time.monotonic")
    def test_motor_input_faults_clear_history_without_global_epoch_or_fallback(self, clock):
        b = self.observer
        for i, kw in enumerate((dict(pos=[]), dict(pos=[.1] * 6), dict(pos=[float("nan")] * 7),
                                dict(pos=[True] * 7), dict(mode=True), dict(mode=1), dict(name="other"))):
            self.series(clock, start=i * 100)
            self.assertIsNotNone(b.snapshot()["arm_reference"]["left"])
            self.motor((i * 100 + 90) * 10**6, **kw)
            self.motor((i * 100 + 91) * 10**6)
            self.assertIsNone(b.snapshot()["arm_reference"]["left"])
        self.series(clock, start=800)
        b._receive_motor("left", SimpleNamespace(p_des=[0.] * 7, mode=0, name=""))
        self.assertIsNone(b.snapshot()["arm_reference"]["left"])
        self.assertIsNotNone(self.aligned())
        self.assertEqual(b._epoch, 0)

    @patch("bridge.ros.time.monotonic")
    def test_motor_reference_rejects_duplicate_rollback_gaps_and_unpaired_latest(self, clock):
        for ms in (88, 87, 96, 140):
            with self.subTest(ms=ms):
                self.setUp()
                self.series(clock)
                self.motor(ms * 10**6)
                self.assertIsNone(self.observer.snapshot()["arm_reference"]["left"])
                self.assertIsNotNone(self.aligned())
        self.setUp()
        self.series(clock, count=6, interval=20)
        self.assertIsNotNone(self.observer.snapshot()["arm_reference"]["left"])
        self.series(clock, count=3, interval=5, start=135)
        self.assertIsNone(self.observer.snapshot()["arm_reference"]["left"])

    @patch("bridge.ros.time.monotonic")
    def test_bursts_and_double_rate_interleaving_cannot_establish_stability(self, clock):
        self.series(clock)
        b = self.observer
        b._history.pop("motor_left")
        b._source_ns.pop("motor_left")
        for i in range(18):
            self.motor((5*i + 3) * 10**6)
        self.assertIsNone(b.snapshot()["arm_reference"]["left"])
        self.setUp()
        b = self.observer
        b._motor_sources["left"] = ("synthetic",)
        for i in range(40):
            clock.return_value = 100 + i*.0025
            if i % 2 == 0:
                self.triple(i * 2_500_000)
            self.motor(i * 2_500_000)
        self.assertIsNone(b.snapshot()["arm_reference"]["left"])

    def test_motor_publisher_whitelist_and_topology_changes(self):
        b = self.observer
        topic = "/motion_control/control_arm_left"
        b._node = Mock()
        b._motor_topics = {"left": topic}
        publisher = lambda name, gid: SimpleNamespace(node_name=name, endpoint_gid=[gid],
                                                      topic_type="hdas_msg/msg/MotorControl")
        moca = publisher("moca_adapter", 1)
        vr = publisher("vr_controller", 2)
        unknown = publisher("unrecognized", 3)
        wrong = publisher("moca_adapter", 4)
        wrong.topic_type = "other/msg/MotorControl"
        info = b._node.get_publishers_info_by_topic
        for endpoints, valid in (([moca], True), ([vr, moca], True), ([moca, unknown], False),
                                 ([moca, moca], False), ([moca, vr, vr], False),
                                 ([vr], False), ([wrong], False), ([], False)):
            info.return_value = endpoints
            b._refresh_motor_sources()
            self.assertEqual(bool(b._motor_sources.get("left")), valid)
            info.assert_called_with(topic)
        info.return_value = [moca]
        b._refresh_motor_sources()
        self.motor(0)
        self.assertIn("motor_left", b._history)
        info.return_value = [publisher("moca_adapter", 5)]
        b._refresh_motor_sources()
        self.assertNotIn("motor_left", b._history)
        info.side_effect = RuntimeError
        b._refresh_motor_sources()
        self.assertFalse(b._motor_sources.get("left"))
        self.assertEqual(b._epoch, 0)

    def test_optional_motor_type_only_adds_observers_and_never_publishers(self):
        b = self.observer
        b._node = Mock()
        with patch.dict(sys.modules, {"hdas_msg.msg": SimpleNamespace()}):
            b._subscribe_references("read")
        b._node.create_subscription.assert_not_called()
        with patch.dict(sys.modules, {"hdas_msg.msg": SimpleNamespace(MotorControl=object)}):
            b._node.create_subscription.side_effect = (OSError("no support"), Mock())
            b._subscribe_references("read")
        self.assertEqual(b._motor_topics, {"right": "/motion_control/control_arm_right"})
        b._motor_sources["right"] = ("synthetic",)
        callback = b._node.create_subscription.call_args.args[2]
        callback(SimpleNamespace(mode=0, name="", p_des=[.1] * 7,
                                 header=SimpleNamespace(stamp=SimpleNamespace(sec=42, nanosec=0))))
        self.assertIn("motor_right", b._history)
        self.assertNotIn("motor_left", b._history)
        b._node.create_publisher.assert_not_called()
        self.assertEqual(b._epoch, 0)

    @patch("bridge.ros.time.monotonic")
    def test_motor_reference_requires_latest_four_way_match_and_isolated_sides(self, clock):
        b = self.observer
        b._motor_sources["right"] = ("synthetic",)
        self.series(clock)
        for i in range(18):
            clock.return_value = 100 + .005 * i
            self.receive("arm_right", i * 5_000_000)
            self.receive("ee_right", i * 5_000_000)
            self.motor(i * 5_000_000 + 10_000_000, side="right")
        self.assertEqual(self.aligned("left")["skew_ms"], 0.)
        self.assertEqual(b.snapshot()["arm_reference"]["right"]["skew_ms"], 10.)
        self.motor(95_000_001, side="right")
        self.assertIsNone(b.snapshot()["arm_reference"]["right"])
        self.assertIsNotNone(b.snapshot()["arm_reference"]["left"])
        self.assertIsNotNone(self.aligned("right"))
        self.assertEqual(b._epoch, 0)
