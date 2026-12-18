"""No hardware, networking or ROS. All time and I/O are simulated."""
import io
import json
import math
import unittest
from concurrent.futures import Future
from unittest.mock import Mock, patch

from bridge import guard
from bridge.kinematics import IKPlanRejected


class InlinePlanner:
    """Complete planning within a deterministic fake tick."""
    def submit(self, function, *args):
        future = Future()
        try:
            future.set_result(function(*args))
        except Exception as exc:
            future.set_exception(exc)
        return future


class FakeROS:
    def __init__(self):
        self.sent = []
        self.opened = False
        self.now = 100.0
        self.fb = {
            "arm_left": {"pos": [0.0] * 7, "vel": [0.0] * 7},
            "arm_right": {"pos": [0.0] * 7, "vel": [0.0] * 7},
            "ee_left": {"pos": [0.0] * 3, "frame": "base_link"},
            "ee_right": {"pos": [0.0] * 3, "frame": "base_link"},
            "gripper_left": {"pos": 50.0}, "gripper_right": {"pos": 99.0},
            "chassis": {"vx": 0, "vy": 0, "wz": 0}, "faults": {"active": []}, "bms": {},
        }
        self.sample = dict(mode=5, hdas=0, torso=[0.0] * 4, captured_at=self.now,
                           data={"feedback": self.fb, "ros": {"online": True, "feedback_age_s": {}}})

    def advance(self, seconds):
        self.now += seconds

    def snapshot(self):
        return self.sample

    def open(self):
        assert not self.opened
        self.opened = True

    def close(self):
        assert self.opened
        self.opened = False

    def log(self, op, *args):
        assert self.opened
        self.sent.append((op, *args))

    def drive(self, *args):
        self.log("drive", *args)

    def brake(self, engaged):
        self.log("brake", engaged)

    def arm(self, side, pose, speed):
        self.log("arm", side, pose, speed)

    def grip(self, side, pos):
        self.log("grip", side, pos)


class FakePath:
    """A straight joint path with no solver."""
    def __init__(self, start, target):
        self.start, self.target = start, target

    def measured(self, s):
        return [a + (b - a) * s for a, b in zip(self.start, self.target)]

    def duration(self, speed, accel, jerk):
        return 1.


def make(ik=None):
    b, events = FakeROS(), []
    lock = Mock()
    g = guard.Guard(b, "2.4.0", events.append, lambda: b.now, b.advance, lock, InlinePlanner())
    g.ik = ik if ik is not None else Mock(reason="", limits={})
    return b, events, g, lock


def messages(events, kind):
    return [e for e in events if e["type"] == kind]


class GuardTests(unittest.TestCase):
    def test_busy_control_lock_keeps_the_session_read_only(self):
        b, events, g, lock = make()
        lock.side_effect = guard.Rejected("其他控制台已占用机器人")
        g.tick([dict(op="arm"), dict(op="pulse", dir="forward", speed=.03)])
        self.assertFalse(g.enabled)
        self.assertFalse(b.opened)
        self.assertEqual(b.sent, [])
        self.assertIn("占用", messages(events, "event")[0]["message"])
        lock.side_effect = None
        g.tick([dict(op="arm")])
        self.assertTrue(g.enabled)
        self.assertEqual(g.velocity, guard.ZERO)
        g.tick([dict(op="stop")])
        lock.return_value.close.assert_called_once()

    def test_arm_pulse_and_operator_stop(self):
        b, events, g, lock = make()
        g.tick([dict(op="pulse", dir="forward", speed=.03)])
        self.assertEqual(b.sent, [])
        g.tick([dict(op="arm")])
        self.assertTrue(g.enabled)
        g.tick([dict(op="pulse", dir="forward", speed=.06)])
        for _ in range(5):
            b.advance(.02)
            g.tick()
        self.assertEqual(g.velocity, (.06, 0., 0.))
        self.assertIn(("drive", .06, 0., 0.), b.sent)
        self.assertIn(("brake", False), b.sent)
        g.tick([dict(op="stop")])
        self.assertFalse(g.enabled)
        self.assertEqual(b.sent.count(("brake", True)), 10)
        self.assertEqual([m for m in b.sent if m[0] == "drive"][-10:], [("drive", 0., 0., 0.)] * 10)
        self.assertFalse(b.opened)
        lock.return_value.close.assert_called_once()
        self.assertEqual(messages(events, "event")[-1]["message"], "已退出控制")

    def test_stale_or_missing_feedback_does_not_gate_or_revoke_control(self):
        b, events, g, _ = make()
        b.fb["chassis"].update(vx=.08, vy=-.02, wz=.3)
        b.fb["faults"]["active"] = [{"name": "fault"}]
        b.sample.update(mode=None, hdas=2, torso=None)
        b.sample["data"]["ros"]["feedback_age_s"] = dict.fromkeys(b.fb, 9.5)
        g.tick([dict(op="arm"), dict(op="pulse", dir="turn_left", speed=.03), dict(op="step", dir="left", mm=50, speed=.03)])
        for _ in range(60):
            b.advance(.02)
            g.tick()
        self.assertTrue(g.enabled)
        self.assertEqual([e["level"] for e in messages(events, "event") if e["level"] != "info"], [])
        status = messages(events, "status")[-1]
        self.assertEqual(status["data"]["step"]["dir"], "left")
        self.assertEqual(status["data"]["feedback"]["faults"], b.fb["faults"])

    def test_commands_without_any_feedback_are_forwarded(self):
        b, events, g, _ = make()
        b.sample["data"]["feedback"] = {}
        g.tick([dict(op="arm"), dict(op="pulse", dir="back", speed=.1)])
        self.assertEqual(g.velocity, (-.1, 0., 0.))
        g.tick([dict(op="step", dir="back", mm=20, speed=.1)])
        self.assertTrue(g.enabled)
        self.assertIsNotNone(g.step)
        self.assertEqual([e["level"] for e in messages(events, "event")], ["info"])

    def test_a_rejected_command_is_reported_and_control_stays_enabled(self):
        b, events, g, _ = make()
        g.ik.limits = {"left": [(-.05, .05)] + [(-1., 1.)] * 6}
        g.tick([dict(op="arm")])
        b.advance(.02)
        g.tick([dict(op="jog", arm="left", joint=1, delta=5)])
        rejected = messages(events, "event")[-1]
        self.assertEqual(rejected["level"], "warn")
        self.assertIn("限位", rejected["message"])
        self.assertTrue(g.enabled)
        g.tick([dict(op="grip", arm="right", delta=-10)])
        b.advance(guard.PERIOD)
        g.tick()
        self.assertEqual([m for m in b.sent if m[0] == "grip"], [("grip", "right", 89.0)])

    def test_rejection_does_not_discard_operator_stop_in_same_read(self):
        b, events, g, lock = make()
        g.tick([dict(op="arm"), dict(op="pulse", dir="forward", speed=.03)])
        del b.fb["arm_left"]
        g.tick([dict(op="jog", arm="left", joint=1, delta=1), dict(op="stop")])
        self.assertTrue(any(e["level"] == "warn" for e in messages(events, "event")))
        self.assertFalse(g.enabled)
        self.assertEqual(b.sent.count(("drive", 0., 0., 0.)), 10)
        self.assertEqual(b.sent.count(("brake", True)), 10)
        lock.return_value.close.assert_called_once()

    def test_joint_step_rejects_out_of_range_first_target_even_when_moving_inward(self):
        for start, delta in ((.06, -1), (-.06, 1)):
            with self.subTest(start=start):
                b, events, g, _ = make()
                g.ik.limits = {"left": [(-.05, .05)] + [(-1., 1.)] * 6}
                b.fb["arm_left"]["pos"][0] = start
                g.tick([dict(op="arm"), dict(op="jog", arm="left", joint=1, delta=delta)])
                self.assertFalse(any(m[0] == "arm" for m in b.sent))
                self.assertIsNone(g.jog)
                self.assertIn("限位", messages(events, "event")[-1]["message"])
                self.assertTrue(g.enabled)

    def test_joint_step_ramps_to_the_target_within_speed_and_acceleration_bounds(self):
        b, events, g, _ = make()
        g.tick([dict(op="arm"), dict(op="jog", arm="left", joint=3, delta=-5)])
        job = g.jog
        poses = []
        for _ in range(100):
            b.advance(.02)
            g.tick()
            if g.jog is not job:
                break
        poses = [m[2][2] for m in b.sent if m[0] == "arm"]
        self.assertIsNone(g.jog)
        self.assertAlmostEqual(poses[-1], -math.radians(5))
        self.assertEqual(poses[0], 0.0)
        for order, bound in enumerate((guard.JOG_SPEED, guard.JOG_ACCEL), 1):
            differences = poses
            for _ in range(order):
                differences = [b - a for a, b in zip(differences, differences[1:])]
            self.assertLessEqual(max(map(abs, differences)) / .02**order, bound + 1e-9)
        self.assertEqual(g.completed["arm_jog"]["status"], "done")
        self.assertTrue(g.enabled)

    def test_end_effector_plan_runs_off_the_control_thread(self):
        ik = Mock(reason="", limits={"left": [(-1., 1.)] * 7})
        target = [.03, -.01, .04, .01, .02, -.05, .01]
        ik.plan.return_value = FakePath([0.0] * 7, target)
        b, events, g, _ = make(ik)
        g.tick([dict(op="arm")])
        g.tick([dict(op="ee", arm="left", axis="x", mm=20, speed_mm_s=7.5)])
        self.assertTrue(messages(events, "status")[-1]["data"]["ee_step"]["active"])
        g.tick()
        self.assertIsNotNone(g.jog)
        self.assertEqual(g.jog.target, target)
        self.assertGreaterEqual(g.jog.duration, 2.1875 * 20 / 7.5)
        ik.plan.assert_called_once()
        self.assertEqual(ik.plan.call_args.args[1:4], ([0.0] * 7, "x", 20))

    def test_late_end_effector_plan_cannot_replace_a_newer_joint_command(self):
        b, _, g, _ = make()
        flight = Future()
        flight.set_running_or_notify_cancel()
        g.executor = Mock()
        g.executor.submit.return_value = flight
        g.tick([dict(op="arm"), dict(op="ee", arm="left", axis="x", mm=5, speed_mm_s=15)])
        b.advance(.02)
        g.tick([dict(op="jog", arm="right", joint=2, delta=-1)])
        flight.set_result(FakePath([0.] * 7, [.01] * 7))
        b.advance(.04)
        g.tick()
        self.assertEqual([m[1] for m in b.sent if m[0] == "arm"], ["right", "right"])
        self.assertIsNone(g.pending_ee)

    def test_end_effector_displacement_only_uses_base_link_measurements(self):
        for origin in (None, "other", "base_link"):
            with self.subTest(origin=origin):
                b, _, g, _ = make()
                g.ik.plan.return_value = FakePath([0.] * 7, [.01] * 7)
                if origin is None:
                    del b.fb["ee_left"]
                else:
                    b.fb["ee_left"]["frame"] = origin
                g.tick([dict(op="arm"), dict(op="ee", arm="left", axis="x", mm=5, speed_mm_s=15)])
                b.fb["ee_left"] = dict(pos=[.002, .003, 0.], frame="base_link")
                b.advance(.02)
                g.tick()
                self.assertTrue(g.enabled)
                self.assertGreater(g.jog.progress, 0.)
                fields = g.jog.fields
                if origin == "base_link":
                    self.assertEqual(fields["displacement_mm"], 2.)
                    self.assertEqual(fields["lateral_mm"], 3.)
                    b.fb["ee_left"]["frame"] = "other"
                    b.advance(.02)
                    g.tick()
                self.assertNotIn("displacement_mm", fields)
                self.assertNotIn("lateral_mm", fields)

    def test_unsolvable_end_effector_request_is_reported_without_revoking_control(self):
        ik = Mock(reason="", limits={"left": [(-1., 1.)] * 7})
        ik.plan.side_effect = IKPlanRejected("末端目标不可达或求解未收敛")
        b, events, g, _ = make(ik)
        g.tick([dict(op="arm")])
        g.tick([dict(op="ee", arm="left", axis="x", mm=20, speed_mm_s=7.5)])
        g.tick()
        self.assertTrue(g.enabled)
        self.assertIsNone(g.jog)
        self.assertIn("末端请求未执行", messages(events, "event")[-1]["message"])
        g.ik = Mock(reason="机械臂模型缺失或关节链无效", limits={})
        g.tick([dict(op="ee", arm="right", axis="y", mm=5, speed_mm_s=30)])
        self.assertIn("模型缺失", messages(events, "event")[-1]["message"])

    def test_a_new_direction_replaces_a_running_distance_step(self):
        b, events, g, _ = make()
        g.tick([dict(op="arm"), dict(op="step", dir="forward", mm=100, speed=.06)])
        self.assertIsNotNone(g.step)
        g.tick([dict(op="pulse", dir="stop", speed=.06)])
        self.assertIsNotNone(g.step)
        g.tick([dict(op="pulse", dir="right", speed=.03)])
        self.assertIsNone(g.step)
        self.assertEqual(g.velocity, (0., -.03, 0.))

    def test_invalid_commands_are_reported(self):
        b, events, g, _ = make()
        g.tick([dict(op="bogus")])
        g.tick(["text"])
        g.tick([dict(op="arm")])
        for cmd in (dict(op="pulse", dir="up", speed=.03), dict(op="pulse", dir="stop", speed=.5),
                    dict(op="step", dir="forward", mm=5, speed=.03), dict(op="grip", arm="left", delta=3)):
            g.tick([cmd])
        self.assertEqual([e["level"] for e in messages(events, "event")], ["warn"] * 6)
        self.assertTrue(g.enabled)

    def test_buffered_pulses_do_not_swallow_a_manual_stop(self):
        b, _, g, lock = make()
        g.tick([dict(op="arm"), dict(op="pulse", dir="forward", speed=.1)])
        pulse = b'{"op":"pulse","dir":"forward","speed":0.1}\n'
        batch = pulse * 16 + b'{"op":"stop"}\n'
        with patch("bridge.guard.select.select", return_value=(1, 0, 0)), \
                patch("bridge.guard.os.read", side_effect=[batch, b""]):
            guard.run(g)
        self.assertFalse(g.enabled)
        self.assertEqual(b.sent.count(("drive", 0., 0., 0.)), 10)
        self.assertEqual(b.sent.count(("brake", True)), 10)
        lock.return_value.close.assert_called_once()

    def test_failed_stop_publication_is_reported_and_other_requests_continue(self):
        b, events, g, lock = make()
        g.tick([dict(op="arm")])
        b.brake = Mock(side_effect=RuntimeError("publish failed"))
        g.tick([dict(op="stop")])
        self.assertEqual(b.brake.call_count, 10)
        self.assertEqual(b.sent[-10:], [("drive", 0., 0., 0.)] * 10)
        notice = messages(events, "event")[-1]
        self.assertEqual(notice["level"], "error")
        self.assertIn("停控指令发送不完整", notice["message"])
        self.assertFalse(g.enabled)
        lock.return_value.close.assert_called_once()

    def test_closing_the_channel_issues_no_command(self):
        b, events, g, _ = make()
        g.tick([dict(op="arm"), dict(op="pulse", dir="forward", speed=.03)])
        with patch("bridge.guard.select.select", return_value=(1, 0, 0)) as select, \
                patch("bridge.guard.os.read", return_value=b"") as read:
            guard.run(g)
        self.assertEqual(g.velocity, (.03, 0., 0.))
        self.assertNotIn(("brake", True), b.sent)
        self.assertTrue(b.opened)

    def test_commands_are_read_from_the_channel_until_it_closes(self):
        b, events, g, _ = make()
        stream = io.BytesIO(b'{"op":"arm"}\n{"op":"pulse","dir":"forward","speed":0.03}\n')
        with patch("bridge.guard.select.select", return_value=(1, 0, 0)), \
                patch("bridge.guard.os.read", side_effect=lambda *a: stream.read(9)):
            guard.run(g)
        self.assertTrue(g.enabled)
        self.assertEqual(g.velocity, (.03, 0., 0.))


if __name__ == "__main__":
    unittest.main()
