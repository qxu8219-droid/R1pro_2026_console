"""No hardware, networking or ROS. All time and I/O are simulated."""
import json
import math
import unittest
from unittest.mock import Mock, patch

from bridge import guard


class FakeROS:
    def __init__(self):
        self.sent = []
        self.opened = False
        self.matched = True
        self.fail = None
        self.now = 100.0
        self.fb = {
            "arm_left": {"pos": [0.0] * 7, "vel": [0.0] * 7},
            "arm_right": {"pos": [0.0] * 7, "vel": [0.0] * 7},
            "gripper_left": {"pos": 50.0}, "gripper_right": {"pos": 99.0},
            "chassis": {"vx": 0, "vy": 0, "wz": 0}, "faults": {"active": []}, "bms": {},
        }
        self.ros = {"online": True, "control_ready": True, "feedback_age_s": dict.fromkeys(self.fb, 0.02)}
        self.sample = dict(mode=5, hdas=0, torso=[0.0] * 4, epoch=0, reason="",
                           data={"ros": self.ros, "feedback": self.fb})

    def advance(self, seconds):
        self.now += seconds

    def snapshot(self):
        return self.sample

    def open(self):
        assert not self.opened
        self.opened = True

    def ready(self):
        return self.opened and self.matched

    def close(self):
        assert self.opened
        self.opened = False

    def log(self, op, *args):
        assert self.opened
        self.sent.append((op, *args))
        if op == self.fail:
            raise RuntimeError

    def drive(self, *args):
        self.log("drive", *args)

    def brake(self, engaged):
        self.log("brake", engaged)

    def arm(self, side, pose, speed):
        self.log("arm", side, pose, speed)

    def grip(self, side, pos):
        self.log("grip", side, pos)


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.b = FakeROS()
        self.lock = Mock()
        self.out = []
        self.guard = self.create_guard("R1PRO", "2.4.0")
        self.guard.tick()

    def create_guard(self, model, sdk):
        return guard.Guard(self.b, model, sdk, self.out.append, lambda: self.b.now,
                           self.b.advance, self.lock)

    def command(self, op, **fields):
        stamp = next(m["stamp"] for m in reversed(self.out) if m["type"] == "status")
        self.guard.tick([{"op": op, "stamp": stamp, **fields}])

    def arm(self):
        self.command("arm")
        self.assertTrue(self.guard.enabled)
        self.assertTrue(self.out[-1]["enabled"])
        self.assertEqual(self.b.sent, [("drive", 0, 0, 0), ("brake", False)])

    def pulse(self, direction="stop", speed=0.03):
        self.b.advance(0.021)
        self.command("pulse", dir=direction, speed=speed)

    def assert_released(self):
        self.assertFalse(self.guard.enabled)
        self.assertFalse(self.b.opened)
        self.assertEqual(self.b.sent.count(("brake", True)), 10)
        self.assertEqual([m for m in self.b.sent if m[0] == "drive"][-10:], [("drive", 0, 0, 0)] * 10)
        self.lock.return_value.close.assert_called_once()

    def test_read_only_even_on_stop(self):
        self.assertEqual(self.out[-1]["reason"], "")
        self.assertEqual(self.out[-1]["data"]["state"]["brake_engaged"], None)
        self.command("pulse", dir="forward", speed=0.1)
        self.command("stop")
        self.guard.stop()
        self.assertEqual(self.b.sent, [])
        self.lock.assert_not_called()

    def test_sdk_and_model(self):
        self.assertEqual(guard.sdk_version("package_name:'galaxea-sdk-v2.4.0-20260717130058-arm64.run'"), "2.4.0")
        self.assertEqual(guard.sdk_version("unknown"), "")
        for model, sdk in [("", "2.4.0"), ("R1", "2.4.0"), ("R1PRO", "2.5.0")]:
            item = self.create_guard(model, sdk)
            item.tick()
            self.assertTrue(self.out[-1]["reason"])
            item.tick([{"op": "arm", "stamp": self.out[-1]["stamp"]}])
        self.assertEqual(self.b.sent, [])
        self.lock.assert_not_called()

    def test_busy_lock_never_opens_publishers(self):
        self.lock.side_effect = guard.Rejected("busy")
        self.command("arm")
        self.assertFalse(self.b.opened)
        self.assertEqual(self.b.sent, [])

    def test_failed_preflight_cannot_take_control(self):
        for target, key, value in [
            (self.b.sample, "mode", 4), (self.b.sample, "torso", None),
            (self.b.sample, "hdas", 1), (self.b.sample, "epoch", 1),
            (self.b.sample, "reason", "foreign publisher"),
            (self.b.fb["faults"], "active", ["fault"]),
            (self.b.fb["chassis"], "vx", 0.02),
            (self.b.fb["arm_left"], "pos", [0.0] * 6),
            (self.b.ros["feedback_age_s"], "chassis", 0.6),
            (self.b.ros["feedback_age_s"], "faults", None),
            (self.b.ros, "control_ready", False),
        ]:
            old, target[key] = target[key], value
            self.command("arm")
            target[key] = old
            self.guard.tick()
        self.lock.assert_not_called()
        self.assertEqual(self.b.sent, [])

    def test_delayed_discovery_is_interruptible_and_never_moves(self):
        self.b.matched = False
        self.command("arm")
        self.assertFalse(self.out[-1]["enabled"])
        self.assertEqual(self.out[-1]["data"]["state"]["mode"], "arming")
        self.assertTrue(self.b.opened)
        self.command("stop")
        self.assertFalse(self.b.opened)
        self.assertEqual(self.b.sent, [])

    def test_no_late_release_of_brake_after_slow_discovery(self):
        self.b.matched = False
        self.command("arm")
        self.b.advance(0.5)
        self.b.matched = True
        self.guard.tick()
        self.assertFalse(self.b.opened)
        self.assertEqual(self.b.sent, [])

    def test_arm_does_not_accept_commands_until_new_status(self):
        self.b.matched = False
        self.command("arm")
        self.pulse("forward")
        self.assertFalse(self.b.opened)
        self.assertEqual(self.b.sent, [])

    def test_replay_old_session_stamp(self):
        initial = self.out[-1]["stamp"]
        self.arm()
        self.command("stop")
        self.command("arm", stamp=initial)
        self.assert_released()
        self.assertEqual(self.b.sent.count(("brake", False)), 1)

    def test_old_unissued_and_noninteger_stamps(self):
        old = self.out[-1]["stamp"]
        for stamp in (old + 1, old - 1, float(old), None, True):
            self.command("arm", stamp=stamp)
        self.b.advance(0.46)
        self.command("arm", stamp=old)
        self.assertEqual(self.b.sent, [])

    def test_loss_of_subscribers_stops_immediately(self):
        self.arm()
        self.b.matched = False
        self.guard.tick()
        self.assert_released()

    def test_epoch_catches_transient_faults(self):
        self.arm()
        self.b.sample["epoch"] += 1
        self.guard.tick()
        self.assert_released()

    def test_heartbeat_watchdog_independent_of_status_reporting(self):
        self.arm()
        for _ in range(17):
            self.b.advance(0.02)
            self.guard.tick()
        self.assertTrue(self.guard.enabled)
        self.b.advance(0.02)
        self.guard.tick()
        self.assert_released()

    def test_frozen_control_loop_must_not_resume(self):
        self.arm()
        self.b.advance(0.15)
        self.pulse("forward")
        self.assert_released()
        self.assertNotIn(("drive", 0.03, 0, 0), self.b.sent)

    def test_bad_speed_disarms_even_if_direction_is_valid(self):
        self.arm()
        self.pulse("forward", 0.11)
        self.assert_released()

    def test_movement_axes_speeds_and_interlock(self):
        self.arm()
        for direction, speed, expected in [
            ("forward", 0.03, (0.03, 0, 0)), ("back", 0.06, (-0.06, 0, 0)),
            ("left", 0.1, (0, 0.1, 0)), ("right", 0.03, (0, -0.03, 0)),
            ("stop", 0.1, (0, 0, 0)), ("turn_left", 0.03, (0, 0, 0.1)),
            ("turn_right", 0.06, (0, 0, -0.2)), ("turn_left", 0.1, (0, 0, 0.3)),
        ]:
            self.pulse(direction, speed)
            self.assertEqual([m for m in self.b.sent if m[0] == "drive"][-1], ("drive", *expected))
        self.command("jog", arm="left", joint=1, delta=-1)
        self.assert_released()

    def test_pulses_are_not_direct_publish_triggers(self):
        self.arm()
        for _ in range(8):
            self.command("pulse", dir="left", speed=0.1)
        self.assertEqual(len(self.b.sent), 2)
        for _ in range(4):
            self.b.advance(0.021)
            self.guard.tick()
        self.assertEqual(self.b.sent.count(("drive", 0, 0.1, 0)), 4)

    def test_single_joint_quintic_motion(self):
        self.arm()
        self.command("jog", arm="right", joint=7, delta=-5)
        prev = [0.0] * 7
        for _ in range(70):
            self.pulse()
            pose = [m for m in self.b.sent if m[0] == "arm"][-1]
            self.assertEqual(pose[1], "right")
            self.assertEqual(pose[2][:6], [0.0] * 6)
            self.assertLessEqual(abs(pose[2][6] - prev[6]), guard.JOG_SPEED * 0.021)
            self.assertLessEqual(pose[2][6], prev[6])
            prev = self.b.fb["arm_right"]["pos"] = pose[2]
            if self.guard.jog is None:
                break
        self.assertIsNone(self.guard.jog)
        self.assertAlmostEqual(prev[6], math.radians(-5))
        self.assertTrue(self.guard.enabled)

    def test_moving_arm_blocks_enable(self):
        self.b.fb["arm_right"]["vel"][0] = 0.5
        self.command("arm")
        self.assertFalse(self.guard.enabled)
        self.assertFalse(self.b.sent)

    def test_jog_respects_precise_urdf_limit(self):
        self.arm()
        self.b.fb["arm_left"]["pos"][0] = 1.2918 - math.radians(1)
        self.command("jog", arm="left", joint=1, delta=1)
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_mirrored_joint_limit(self):
        self.arm()
        self.b.fb["arm_right"]["pos"][1] = 0.15
        self.command("jog", arm="right", joint=2, delta=1)
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_jog_stall_aborts_and_holds_measured_pose(self):
        self.arm()
        self.command("jog", arm="left", joint=1, delta=1)
        for _ in range(60):
            self.pulse()
            if not self.guard.enabled:
                break
        self.assert_released()
        self.assertEqual(self.b.sent[-1], ("arm", "left", [0.0] * 7, 0.08))

    def test_jog_interruption_rejects_implausible_hold_target(self):
        self.arm()
        self.command("jog", arm="left", joint=1, delta=1)
        self.pulse()
        self.b.fb["arm_left"]["pos"][0] = 0.8
        self.pulse("forward")
        self.assert_released()
        self.assertEqual(sum(m[0] == "arm" for m in self.b.sent), 1)
        self.assertTrue(any(m.get("level") == "warn" for m in self.out))

    def test_chassis_motion_aborts_grip(self):
        self.arm()
        self.command("grip", arm="right", delta=-2)
        self.b.fb["chassis"]["vx"] = 0.03
        self.pulse()
        self.assert_released()

    def test_arm_feedback_latency_aborts_jog(self):
        self.arm()
        self.command("jog", arm="right", joint=1, delta=-2)
        self.b.ros["feedback_age_s"]["arm_right"] = 0.20
        self.pulse()
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_stale_status_cannot_extend_motion(self):
        self.arm()
        old = self.out[-1]["stamp"]
        for _ in range(21):
            self.b.advance(0.02)
            self.command("pulse", stamp=old, dir="forward", speed=0.03)
        self.assertTrue(self.guard.enabled)
        for _ in range(2):
            self.b.advance(0.02)
            self.guard.tick()
        self.assert_released()

    def test_gripper_increment_and_mutual_exclusion(self):
        self.arm()
        self.b.fb["gripper_left"]["pos"] = 48.1
        self.command("grip", arm="left", delta=-10)
        self.pulse()
        self.assertIn(("grip", "left", 38.1), self.b.sent)
        self.pulse("back")
        self.assert_released()

    def test_gripper_saturates_and_expires(self):
        self.arm()
        self.command("grip", arm="right", delta=10)
        for _ in range(80):
            self.pulse()
        self.assertIsNone(self.guard.grip)
        self.assertTrue(self.guard.enabled)
        self.assertLessEqual(self.b.sent.count(("grip", "right", 100)), 15)
        self.assertGreater(self.b.sent.count(("grip", "right", 100)), 10)

    def test_eof_stops_and_releases(self):
        self.arm()
        with (patch("bridge.guard.select.select", return_value=([0], [], [])),
              patch("bridge.guard.os.read", return_value=b"")):
            guard.run(self.guard)
        self.assert_released()

    def test_batched_stop_supersedes_other_commands(self):
        self.arm()
        request = {"op": "pulse", "stamp": self.out[-1]["stamp"], "dir": "forward", "speed": 0.1}
        batch = json.dumps(request).encode() + b'\n{"op":"stop"}\n'
        with (patch("bridge.guard.select.select", return_value=([0], [], [])),
              patch("bridge.guard.os.read", side_effect=[batch, b""])):
            guard.run(self.guard)
        self.assert_released()
        self.assertNotIn(("drive", 0.1, 0, 0), self.b.sent)

    def test_publication_failure_still_attempts_braking(self):
        self.arm()
        self.b.fail = "drive"
        with self.assertRaises(RuntimeError):
            self.pulse()
        self.assert_released()
        self.assertEqual(self.out[-1]["level"], "warn")


if __name__ == "__main__":
    unittest.main()
