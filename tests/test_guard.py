"""No hardware, networking or ROS. All time and I/O are simulated."""
import json
import math
import unittest
from concurrent.futures import Future, ThreadPoolExecutor
from threading import Event
from unittest.mock import Mock, patch

from bridge import guard
from bridge.step import DistanceStep
from bridge.kinematics import IKPlanRejected, CartesianPath


class InlinePlanner:
    """Complete planning within a deterministic fake tick unless a test overrides it."""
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
        self.matched = True
        self.fail = None
        self.now = 100.0
        self.chassis_clock = True
        self.fb = {
            "arm_left": {"pos": [0.0] * 7, "vel": [0.0] * 7},
            "arm_right": {"pos": [0.0] * 7, "vel": [0.0] * 7},
            "ee_left": {"pos": [0.0] * 3, "frame": "base_link"}, "ee_right": {"pos": [0.0] * 3, "frame": "base_link"},
            "gripper_left": {"pos": 50.0}, "gripper_right": {"pos": 99.0},
            "chassis": {"vx": 0, "vy": 0, "wz": 0, "stamp_s": self.now-.02}, "faults": {"active": []}, "bms": {},
        }
        self.ros = {"online": True, "control_ready": True,
                    "feedback_age_s": dict.fromkeys([*self.fb, "torso"], 0.02)}
        self.frames = dict.fromkeys(["arm_left", "arm_right", "ee_left", "ee_right"], 1)
        self.frozen = set()
        self.sample = dict(mode=5, hdas=0, torso=[0.0] * 4, epoch=0, reason="",
                           frames=self.frames, data={"ros": self.ros, "feedback": self.fb})

    def advance(self, seconds):
        self.now += seconds
        if self.chassis_clock:
            self.fb["chassis"]["stamp_s"] = self.now - .02
        for key in self.frames:
            if key == "chassis":
                continue
            if key in self.frozen:
                self.ros["feedback_age_s"][key] += seconds
            else:
                self.frames[key] += 1

    def snapshot(self):
        self.sample["captured_at"] = self.now
        chassis = self.fb["chassis"]
        history = self.sample.get("chassis_history", ())
        frame = (chassis.get("stamp_s"), tuple(chassis[k] for k in ("vx", "vy", "wz")),
                 self.now - self.ros["feedback_age_s"]["chassis"])
        if not history or history[-1][1:] != frame:
            self.frames["chassis"] = self.frames.get("chassis", 0) + 1
            self.sample["chassis_history"] = (*history[-31:], (self.frames["chassis"], *frame))
        if not getattr(self, "fixed_reference", False):
            self.sample["arm_reference"] = {
                side: dict(pos=self.fb["arm_"+side]["pos"].copy(), stamp=self.now, skew_ms=2., age=.005)
                for side in ("left", "right")}
        if not getattr(self, "fixed_alignment", False):
            self.sample["aligned"] = {
                side: {"pos": self.fb["arm_" + side]["pos"].copy(),
                       "point": self.fb["ee_" + side]["pos"].copy(),
                       "torso": (self.sample["torso"] or []).copy(), "stamp": self.now,
                       "skew_ms": 0.1, "age": .005} for side in ("left", "right")
            }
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
        self.ik = Mock(reason="", limits={})
        self.ik.solve.return_value = [0.03, -0.01, 0.04, 0.01, 0.02, -0.05, 0.01]
        def straight_path(side, q, axis, mm, torso, ref, limits):
            end = self.ik.solve(side, q, axis, mm, torso)
            if not guard.vector(end, 7):
                raise ValueError("invalid synthetic IK answer")
            knots = [q, *[[x+(v-x)*t for x,v in zip(q,end)] for t in (1/3, 2/3)], end]
            path = CartesianPath(knots, ref, limits)
            path.reference_delta_mm = [0., 0., 0.]
            return path
        self.ik.plan.side_effect = straight_path
        # Synthetic FK for guard tests. Drive agreement independently by
        # overriding this return path in the mismatch regressions.
        self.ik.tip_position.side_effect = lambda side, q, torso: self.b.fb["ee_" + side]["pos"].copy()
        self.step = Mock(dir="left", mm=40, progress=0.0, traveled_mm=0.0, done=False,
                         warning="", stopping=False, braking_since=None)
        self.step.update.return_value = (0.0, 0.025, 0.0)
        for name, obj in [("ArmKinematics", self.ik), ("DistanceStep", self.step)]:
            factory = patch.object(guard, name, return_value=obj)
            factory.start()
            self.addCleanup(factory.stop)
        self.b = FakeROS()
        self.lock = Mock()
        self.out = []
        self.guard = self.create_guard("R1PRO", "2.4.0")
        self.guard.tick()

    def create_guard(self, model, sdk):
        return guard.Guard(self.b, model, sdk, self.out.append, lambda: self.b.now,
                           self.b.advance, self.lock, executor=InlinePlanner())

    def command(self, op, **fields):
        if op == "ee":
            fields.setdefault("speed_mm_s", 7.5)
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

    def test_late_pulses_cannot_hide_original_disarm_reason(self):
        self.arm()
        old = self.out[-1]["stamp"]
        self.b.sample["reason"] = "遥控器信号过期"
        self.guard.tick()
        self.b.sample["reason"] = ""
        self.assert_released()
        last_status = next(m for m in reversed(self.out) if m["type"] == "status")
        self.assertFalse(last_status["enabled"])
        for _ in range(3):
            self.guard.tick([dict(op="pulse", stamp=old, dir="stop", speed=.03)])
        errors = [m["message"] for m in self.out if m.get("level") == "error"]
        self.assertEqual(errors, ["遥控器信号过期"])
        self.assertFalse(self.guard.enabled)
        self.assertEqual(len(self.b.sent), 22)

    def test_control_loop_timeout_distinguishes_scheduling_from_discovery(self):
        self.arm()
        self.b.advance(.171)
        self.guard.tick()
        self.assert_released()
        self.assertIn("151 ms", self.out[-1]["message"])
        self.assertNotIn("失联", self.out[-1]["message"])

    def test_expired_stamp_does_not_rearm_and_reports_age(self):
        self.arm()
        old = self.out[-1]["stamp"]
        for _ in range(24):
            self.pulse()
        elapsed = self.b.now*1000-old
        self.command("ee", arm="right", axis="z", mm=3, stamp=old)
        self.assert_released()
        self.assertIn(f"{elapsed:.0f} ms", self.out[-1]["message"])
        self.assertFalse(self.ik.solve.called)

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

    def assert_paused(self):
        self.assertTrue(self.guard.enabled)
        self.assertTrue(self.b.opened)
        self.assertIsNotNone(self.guard.lock)
        state = next(m for m in reversed(self.out) if m["type"]=="status")
        self.assertTrue(state["enabled"])
        self.assertTrue(state["data"]["state"]["control_paused"])
        self.assertTrue(state["data"]["state"]["brake_requested"])
        self.assertEqual([m for m in self.b.sent if m[0]=="drive"][-1], ("drive",0.,0.,0.))
        self.assertEqual([m for m in self.b.sent if m[0]=="brake"][-1], ("brake", True))
        self.lock.return_value.close.assert_not_called()
        return state["stamp"]

    def test_heartbeat_expiry_requests_zero_and_braking_but_keeps_session(self):
        self.arm()
        for _ in range(17):
            self.b.advance(0.02)
            self.guard.tick()
        self.assertTrue(self.guard.enabled)
        self.b.advance(0.02)
        self.guard.tick()
        self.assert_paused()

    def test_175_ms_gap_is_classified_as_expired_status_without_disarming(self):
        self.arm()
        old = self.guard.serial
        for _ in range(11):
            self.b.advance(.025)
            self.command("pulse", stamp=old, dir="stop",speed=.03)
        for _ in range(7):
            self.b.advance(.02501)
            self.guard.tick()
        paused = self.assert_paused()
        alert = [m for m in self.out if m.get("level")=="warn"]
        self.assertEqual(len(alert),1)
        self.assertIn("175 ms",alert[0]["message"])
        self.assertIn("450 ms",alert[0]["message"])
        first = len(self.b.sent)
        for _ in range(14):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertFalse(self.out[-1]["data"]["state"]["control_paused"])
        self.assertNotIn(("brake",False),self.b.sent[first:])
        self.command("pulse", stamp=paused, dir="forward", speed=.06)
        self.command("jog", stamp=paused, arm="left", joint=4, delta=1)
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.jog)
        self.assertNotIn(("drive",.06,0,0),self.b.sent[first:])
        self.pulse("left")
        self.assertIn(("drive",0,.03,0),self.b.sent[first:])
        self.assertIn(("brake",False),self.b.sent[first:])

    def test_pause_requires_new_neutral_pulse_and_does_not_replay_press(self):
        self.arm()
        self.pulse("forward")
        self.command("pause")
        self.assert_paused()
        first = len(self.b.sent)
        for i in range(100):
            self.b.advance(.021)
            self.command("park_ack")
            if i%5==0:
                self.command("pulse", dir="forward",speed=.03)
        self.assert_paused()
        stamp=self.guard.serial
        self.b.advance(.021)
        self.guard.tick([dict(op="pulse", stamp=stamp,dir="stop",speed=.03),
                         dict(op="pulse", stamp=stamp,dir="forward",speed=.03)])
        self.assertTrue(self.guard.enabled)
        self.assertNotIn(("drive",.03,0,0),self.b.sent[first:])
        self.assertNotIn(("brake",False),self.b.sent[first:])
        self.command("stop")
        self.assertFalse(self.guard.enabled)
        self.assertFalse(self.b.opened)

    def test_integrated_pause_drift_keeps_braking_until_confirmed_zero_and_new_input(self):
        self.arm()
        self.command("pause")
        for _ in range(15):
            self.pulse()
        self.assertIsNone(self.guard.paused)
        self.b.fb["chassis"]["vx"] = .00005
        first = len(self.b.sent)
        for _ in range(500):
            self.pulse()
        self.assert_paused()
        old = self.guard.serial
        for _ in range(40):
            self.pulse("forward")
        self.assert_paused()
        self.assertEqual(sum("漂移" in m.get("message", "") for m in self.out), 1)
        self.b.fb["chassis"]["vx"] = 0.
        for _ in range(15):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.paused)
        self.command("pulse", dir="forward", speed=.03, stamp=old)
        self.assertNotIn(("brake", False), self.b.sent[first:])
        self.assertTrue(all(m in (("drive",0.,0.,0.),("brake",True)) for m in self.b.sent[first:]))
        self.pulse("left")
        self.assertIn(("drive",0.,.03,0.), self.b.sent[first:])

    def test_drift_while_paused_never_releases_brake_or_masks_motion_fault(self):
        self.arm()
        self.command("pause")
        start = len(self.b.sent)
        for _ in range(18):
            self.b.advance(.021)
            self.command("park_ack")
        self.b.fb["chassis"]["vy"] = -.002
        for _ in range(21):
            self.b.advance(.021)
            self.command("park_ack")
        self.assert_paused()
        self.assertTrue(any("漂移" in m.get("message", "") for m in self.out))
        self.b.fb["chassis"]["vy"] = -.007
        self.pulse()
        self.assertFalse(self.guard.enabled)
        self.assertFalse(self.b.opened)
        self.assertIn("底盘再次移动", self.out[-1]["message"])
        self.assertEqual(self.b.sent[-20:], [("drive",0.,0.,0.),("brake",True)]*10)
        self.assertNotIn(("brake", False), self.b.sent[start:])

    def test_broken_return_path_does_not_leave_orphaned_control_lock(self):
        self.arm()
        self.command("pause")
        self.assert_paused()
        for _ in range(85):
            self.b.advance(.021)
            self.guard.tick()
            if not self.guard.enabled:
                break
        self.assertFalse(self.b.opened)
        self.assertFalse(self.guard.enabled)
        self.lock.return_value.close.assert_called_once()

    def test_pause_latches_arm_hold_and_does_not_resume_the_job(self):
        self.arm()
        self.command("jog",arm="right",joint=1,delta=1)
        for _ in range(9):
            self.pulse()
        n=len(self.b.sent)
        self.command("pause")
        self.assert_paused()
        for _ in range(24):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.jog)
        holds=[m for m in self.b.sent[n:] if m[0]=="arm"]
        self.assertGreaterEqual(len(holds),10)
        self.assertTrue(all(m[3]==.08 and m[2]==holds[0][2] for m in holds))
        self.assertNotIn("arm_jog",self.guard.completed)

    def test_pause_does_not_mask_real_failure_or_manual_stop(self):
        self.arm()
        self.command("pause")
        self.assert_paused()
        self.b.sample["epoch"]+=1
        self.pulse()
        self.assertFalse(self.guard.enabled)
        self.assertFalse(self.b.opened)
        self.assertEqual(self.out[-1]["level"],"error")

    def test_pause_while_chassis_is_coasting_keeps_brake_and_control(self):
        self.arm()
        self.b.fb["chassis"]["vx"] = .06
        self.command("pause")
        self.assert_paused()
        first = len(self.b.sent)
        for i in range(40):
            self.b.advance(.021)
            self.command("park_ack")
            if i%5 == 0:
                self.command("pulse", dir="stop",speed=.03)
        self.assert_paused()
        self.assertTrue(all(m in (("drive",0.,0.,0.),("brake",True)) for m in self.b.sent[first:]))
        self.assertFalse(any(m.get("level") == "error" for m in self.out))
        self.b.fb["chassis"]["vx"] = 0.
        for _ in range(20):
            self.b.advance(.021)
            self.command("park_ack")
            self.command("pulse", dir="stop",speed=.03)
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.paused)

    def test_pause_while_coasting_still_releases_on_stale_chassis_feedback(self):
        self.arm()
        self.b.fb["chassis"]["vx"] = .06
        self.command("pause")
        self.assert_paused()
        self.b.ros["feedback_age_s"]["chassis"] = .1
        self.pulse()
        self.assertFalse(self.guard.enabled)
        self.assertIn("底盘速度反馈过期",self.out[-1]["message"])

    def test_pause_while_arm_is_moving_keeps_control_until_rest(self):
        self.arm()
        self.b.fb["arm_left"]["vel"][0] = .08
        self.command("pause")
        self.assert_paused()
        for _ in range(40):
            self.b.advance(.021)
            self.command("park_ack")
            self.command("pulse", dir="stop",speed=.03)
        self.assert_paused()
        self.assertFalse(any(m.get("level") == "error" for m in self.out))
        self.b.fb["arm_left"]["vel"][0] = 0.
        for _ in range(20):
            self.b.advance(.021)
            self.command("park_ack")
            self.command("pulse", dir="stop",speed=.03)
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.paused)

    def test_pause_releases_if_arm_moves_again_after_rest(self):
        self.arm()
        self.b.fb["arm_left"]["vel"][0] = .08
        self.command("pause")
        self.b.fb["arm_left"]["vel"][0] = 0.
        for _ in range(12):
            self.b.advance(.021)
            self.command("park_ack")
        self.assertTrue(self.guard.paused.still)
        self.b.fb["arm_left"]["vel"][0] = .08
        self.b.advance(.021)
        self.command("park_ack")
        self.assertFalse(self.guard.enabled)
        self.assertEqual(self.out[-1]["message"],"暂停后上肢仍在运动，请现场确认")

    def test_historical_idle_pulse_cannot_shorten_a_fresh_heartbeat(self):
        self.arm()
        old = self.guard.serial
        for _ in range(13):
            self.pulse()
        deadline = self.guard.pulse_deadline
        self.command("pulse", stamp=old, dir="stop",speed=.03)
        self.assertEqual(self.guard.pulse_deadline,deadline)
        for _ in range(10):
            self.b.advance(.02)
            self.guard.tick()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.paused)

    def test_expired_in_flight_pulse_disables_motion_but_preserves_ownership(self):
        self.arm()
        old = self.guard.serial
        for _ in range(24):
            self.pulse()
        self.command("pulse", stamp=old,dir="forward",speed=.06)
        self.assert_paused()
        self.assertNotIn(("drive",.06,0,0),self.b.sent)

    def test_pause_discards_gripper_and_suppresses_motion_from_old_stamp(self):
        self.arm()
        self.command("grip",arm="left",delta=2)
        self.pulse()
        old=self.guard.serial
        self.command("pause")
        self.assert_paused()
        checkpoint=len(self.b.sent)
        for _ in range(13):
            self.pulse()
        self.command("grip",stamp=old,arm="left",delta=2)
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertFalse(any(m[0]=="grip" for m in self.b.sent[checkpoint:]))
        self.assertNotIn(("brake",False),self.b.sent[checkpoint:])

    def test_pause_during_last_ee_check_does_not_publish_next_target(self):
        self.arm()
        self.command("ee",arm="left",axis="x",mm=5)
        self.pulse()
        for _ in range(17):
            self.b.advance(.02)
            self.guard.tick()
        count=len(self.b.sent)
        def slow_fk(*args):
            self.b.advance(.002)
            self.ik.tip_position.side_effect = None
            self.ik.tip_position.return_value = [0.]*3
            return [0.]*3
        self.ik.tip_position.side_effect = slow_fk
        self.b.advance(.009)
        self.guard.next_output = self.b.now
        self.guard.tick()
        self.assert_paused()
        self.assertFalse(any(m[0]=="arm" and m[3]==guard.JOG_SPEED for m in self.b.sent[count:]))

    def test_pause_cancelled_ik_cannot_resume_even_after_new_pulses(self):
        future = self.delayed_request()
        self.command("pause")
        self.assert_paused()
        operation,*args=self.guard.executor.submit.call_args.args
        future.set_result(operation(*args))
        for _ in range(20):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.pending_ee)
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_pause_same_batch_as_stop_always_releases(self):
        self.arm()
        self.guard.tick([dict(op="pause"),dict(op="stop")])
        self.assert_released()

    def test_stop_during_park_never_reissues_completed_hold(self):
        self.arm()
        self.command("jog",arm="left",joint=4,delta=1)
        self.pulse()
        self.command("pause")
        for _ in range(25):
            self.b.advance(.021)
            self.command("park_ack")
        self.assert_paused()
        self.command("stop")
        self.assertFalse(self.guard.enabled)
        self.assertEqual(sum(m[0]=="arm" and m[3]==.08 for m in self.b.sent), 10)

    def test_failed_first_park_hold_never_relocks_from_a_later_sample(self):
        self.arm()
        self.command("jog",arm="left",joint=4,delta=1)
        self.pulse()
        original = self.b.snapshot
        calls = 0
        def faulty():
            nonlocal calls
            calls += 1
            self.b.ros["feedback_age_s"]["arm_left"] = .13 if calls==2 else .02
            return original()
        with patch.object(self.b,"snapshot",faulty):
            self.command("pause")
        self.assertFalse(self.guard.enabled)
        self.assertTrue(any(e.get("code")=="stop_unconfirmed" for e in self.out))
        self.assertFalse(any(m[0]=="arm" and m[3]==.08 for m in self.b.sent))

    def test_stale_gripper_cannot_unlock_park(self):
        self.arm()
        self.command("grip",arm="left",delta=2)
        self.pulse()
        self.command("pause")
        for _ in range(11):
            self.b.ros["feedback_age_s"]["gripper_left"] += .021
            self.pulse()
            if not self.guard.enabled:
                break
        self.assertFalse(self.guard.enabled)

    def test_pause_keeps_watching_for_slow_ee_overshoot(self):
        job = self.approaching_ee_goal()
        self.b.fb["arm_right"]["pos"] = job.last.copy()
        self.b.fb["ee_right"]["pos"][2] = -.00554
        self.command("pause")
        self.assert_paused()
        for i in range(1, 13):
            self.b.fb["arm_right"]["pos"][3] += .00003
            self.b.fb["arm_right"]["vel"][3] = .00003/.021
            self.b.fb["ee_right"]["pos"][2] = -(5.54 + .02*i)/1000
            self.pulse()
            if not self.guard.enabled:
                break
            self.assertIsNotNone(self.guard.paused)
        self.assertFalse(self.guard.enabled)
        self.assertIn("越程",self.out[-1]["message"])

    def test_pause_cancels_motion_even_if_a_fresh_press_arrives_in_same_batch(self):
        self.arm()
        self.guard.tick([dict(op="pulse",stamp=self.guard.serial,dir="forward",speed=.06),
                         dict(op="pause")])
        self.assert_paused()
        self.assertFalse(any(m[0]=="drive" and any(m[1:]) for m in self.b.sent))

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

    def test_single_joint_smooth_motion(self):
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

    def assert_plan_refused(self, op):
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.jog)
        self.assertNotIn(("brake", True), self.b.sent)
        self.assertEqual(self.out[-1].get("code"), "plan_rejected")
        self.assertEqual(self.out[-1]["level"], "warn")
        self.assertEqual(self.out[-1]["op"], op)
        self.assertLess(self.out[-1]["stamp"], self.guard.serial)
        self.lock.return_value.close.assert_not_called()

    def test_refusal_does_not_discard_valid_idle_heartbeat_or_replay_batched_motion(self):
        self.arm()
        self.ik.solve.side_effect = IKPlanRejected("目标不可达")
        for _ in range(10):
            self.b.advance(.021)
            self.guard.tick()
        stamp = self.guard.serial
        self.guard.tick([dict(op="ee", stamp=stamp, arm="left", axis="x", mm=5, speed_mm_s=7.5),
                         dict(op="pulse", stamp=stamp, dir="stop", speed=.03),
                         dict(op="jog", stamp=stamp, arm="left", joint=1, delta=1)])
        self.assert_plan_refused("ee")
        self.assertEqual(self.out[-1]["stamp"], stamp)
        for _ in range(8):
            self.b.advance(.021)
            self.guard.tick()
        self.assertTrue(self.guard.enabled)
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_jog_refusal_cannot_mask_actual_joint_limit_violation(self):
        self.arm()
        self.b.fb["arm_right"]["pos"][1] = .15
        self.b.fb["arm_left"]["pos"][3] = .35
        self.command("jog", arm="right", joint=2, delta=1)
        self.assert_released()
        self.assertFalse(any(m.get("code") == "plan_rejected" for m in self.out))

    def test_jog_respects_precise_urdf_limit(self):
        self.arm()
        self.b.fb["arm_left"]["pos"][0] = 1.2918 - math.radians(1)
        self.command("jog", arm="left", joint=1, delta=1)
        self.assert_plan_refused("jog")
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_mirrored_joint_limit(self):
        self.arm()
        self.b.fb["arm_right"]["pos"][1] = 0.15
        self.command("jog", arm="right", joint=2, delta=1)
        self.assert_plan_refused("jog")
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_jog_timeout_stops_advancing_until_still_without_disarming(self):
        self.arm()
        self.command("jog", arm="left", joint=1, delta=1)
        for _ in range(120):
            self.pulse()
            self.assertTrue(self.guard.enabled)
            if self.guard.jog.hold_pose is not None:
                break
        self.assertEqual(self.out[-1]["data"]["arm_jog"]["status"], "holding")
        self.assertEqual(self.b.sent[-1], ("arm", "left", [0.0] * 7, 0.08))
        self.b.fb["arm_left"]["pos"][0] = .0001
        for _ in range(25):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        result = self.guard.completed["arm_jog"]
        self.assertEqual(result["status"], "incomplete")
        self.assertAlmostEqual(result["traveled_deg"], math.degrees(.0001))
        self.assertLess(result["progress"], 1.)
        self.assertEqual(sum(m.get("level") == "warn" for m in self.out), 1)
        self.assertTrue(all(m[2] == [0.]*7 for m in self.b.sent if m[0]=="arm" and m[3]==.08))
        self.command("jog", arm="left", joint=1, delta=-1)
        self.assertIsNotNone(self.guard.jog)
        self.assertNotIn(("brake", True), self.b.sent)

    def test_jog_timeout_with_continued_motion_keeps_holding_without_unlock(self):
        self.arm()
        self.command("jog", arm="right", joint=1, delta=-1)
        self.b.fb["arm_right"]["vel"][0] = -.08
        for _ in range(160):
            self.pulse()
            self.assertNotIn("arm_jog", self.guard.completed)
        self.assertTrue(self.guard.enabled)
        self.assertIsNotNone(self.guard.jog)
        self.assertEqual(next(m for m in reversed(self.out) if m["type"] == "status")
                         ["data"]["arm_jog"]["status"], "holding")
        self.assertFalse(any(m.get("level") == "error" for m in self.out))
        self.b.fb["arm_right"]["vel"][0] = 0.
        for _ in range(25):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertEqual(self.guard.completed["arm_jog"]["status"], "incomplete")

    def test_slow_motion_toward_joint_limit_does_not_unlock_hold(self):
        fb = self.b.fb["arm_left"]
        fb["pos"][1] = guard.LIMITS["left"][1][0] + .00225
        self.arm()
        self.command("jog", arm="left", joint=2, delta=1)
        for _ in range(100):
            self.pulse()
            if self.guard.jog.hold_pose is not None:
                break
        fb["vel"][1] = -.006
        for _ in range(18):
            fb["pos"][1] -= .000126
            self.pulse()
            self.assertNotIn("arm_jog",self.guard.completed)
        self.assert_released()
        self.assertIn("限位",self.out[-1]["message"])

    def test_actual_limit_violation_is_detected_even_while_idle(self):
        self.arm()
        self.b.fb["arm_right"]["pos"][1] = guard.LIMITS["right"][1][1] + .001
        self.pulse()
        self.assert_released()
        self.assertIn("限位",self.out[-1]["message"])

    def test_jog_interruption_rejects_implausible_hold_target(self):
        self.arm()
        self.command("jog", arm="left", joint=1, delta=1)
        self.pulse()
        self.b.fb["arm_left"]["pos"][0] = 0.8
        self.pulse("forward")
        self.assert_released()
        self.assertEqual(sum(m[0] == "arm" for m in self.b.sent), 1)
        self.assertTrue(any(m.get("level") == "warn" for m in self.out))

    def test_stop_repeats_one_measured_snapshot_even_if_the_arm_drifts(self):
        self.arm()
        self.command("jog", arm="right", joint=4, delta=1)
        self.pulse()
        self.b.fb["arm_right"]["pos"][3] = .001
        def drift(dt):
            self.b.advance(dt)
            self.b.fb["arm_right"]["pos"][3] += .00025
        self.guard.sleep = drift
        self.command("stop")
        self.assert_released()
        holds = [m[2] for m in self.b.sent if m[0] == "arm" and m[3] == .08]
        self.assertEqual(len(holds), 10)
        self.assertTrue(all(q[3] == .001 for q in holds))

    def test_stop_never_anchors_from_a_later_frame_after_bad_feedback(self):
        for cycle in (0, 3):
            with self.subTest(cycle=cycle):
                self.b = FakeROS()
                self.lock.reset_mock()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.command("jog", arm="right", joint=4, delta=1)
                self.pulse()
                ages = self.b.ros["feedback_age_s"]
                calls = 0
                def update(dt):
                    nonlocal calls
                    calls += 1
                    ages["arm_right"] = .125 if calls == cycle else .01
                    self.b.advance(dt)
                ages["arm_right"] = .125 if cycle == 0 else .01
                self.guard.sleep = update
                self.command("stop")
                self.assert_released()
                holds = [m for m in self.b.sent if m[0] == "arm" and m[3] == .08]
                self.assertEqual(len(holds), cycle)
                self.assertTrue(any(m.get("code")=="stop_unconfirmed" for m in self.out))

    def test_overshoot_reuses_last_sent_pose_not_beyond_goal_measurement(self):
        self.arm()
        self.command("ee", arm="right", axis="z", mm=-5)
        self.pulse()
        last = self.guard.jog.last.copy()
        def sink(dt):
            self.b.advance(dt)
            self.b.fb["arm_right"]["pos"][3] += .00045
        self.guard.sleep = sink
        self.b.fb["arm_right"]["pos"][3] += .002
        self.b.fb["ee_right"]["pos"] = [0., 0., -.00578]
        self.pulse()
        self.assert_released()
        self.assertIn("越程", self.out[-1]["message"])
        holds = [m[2] for m in self.b.sent if m[0] == "arm" and m[3] == .08]
        self.assertEqual(holds, [last] * 10)

    def test_manual_stop_during_shortfall_keeps_existing_anchor(self):
        job = self.run_short_step(until_hold=True)
        hold = job.hold_pose.copy()
        self.b.fb["arm_left"]["pos"][3] += .001
        self.command("stop")
        self.assert_released()
        self.assertTrue(all(m[2] == hold for m in self.b.sent if m[0]=="arm" and m[3]==.08))

    def test_stop_before_path_check_does_not_capture_overshooting_pose(self):
        self.arm()
        self.command("ee", arm="right", axis="z", mm=-5)
        self.pulse()
        anchor = self.guard.jog.last.copy()
        self.b.fb["arm_right"]["pos"][3] += .002
        self.b.fb["ee_right"]["pos"][2] = -.0058
        self.command("stop")
        self.assert_released()
        self.assertEqual([m[2] for m in self.b.sent if m[0] == "arm" and m[3] == .08], [anchor] * 10)

    def test_stop_rechecks_limits_even_when_already_holding(self):
        upper = guard.LIMITS["left"][3][1]
        self.b.fb["arm_left"]["pos"][3] = upper - .001
        self.arm()
        self.command("jog", arm="left", joint=4, delta=-1)
        self.pulse()
        def drift(dt):
            self.b.advance(dt)
            self.b.fb["arm_left"]["pos"][3] = upper + .001
        self.guard.sleep = drift
        self.command("stop")
        self.assert_released()
        self.assertEqual(sum(m[0] == "arm" and m[3] == .08 for m in self.b.sent), 1)
        self.assertTrue(any(m.get("code") == "stop_unconfirmed" for m in self.out))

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
        self.assert_paused()

    def test_gripper_increment_and_mutual_exclusion(self):
        self.arm()
        self.b.fb["gripper_left"]["pos"] = 48.1
        self.command("grip", arm="left", delta=-10)
        self.assertTrue(self.out[-1]["data"]["grip"]["active"])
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

    def test_stop_supersedes_refusal_even_when_called_without_transport(self):
        self.arm()
        self.ik.solve.side_effect = IKPlanRejected("目标不可达")
        self.guard.tick([dict(op="ee", stamp=self.guard.serial, arm="left", axis="x", mm=5, speed_mm_s=7.5),
                         dict(op="stop")])
        self.assert_released()
        self.ik.solve.assert_not_called()

    def test_publication_failure_still_attempts_braking(self):
        self.arm()
        self.b.fail = "drive"
        with self.assertRaises(RuntimeError):
            self.pulse()
        self.assert_released()
        self.assertEqual(self.out[-1]["level"], "warn")
        self.assertEqual(self.out[-1].get("code"), "stop_unconfirmed")

    def test_septic_trajectory_bounds_and_common_progress(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=-10)
        self.assertTrue(self.out[-1]["data"]["ee_step"]["active"])
        self.ik.solve.assert_called_once_with("left", [0.0] * 7, "x", -10, [0.0] * 4)
        target = self.ik.solve.return_value
        positions = [0.0] * 4
        while self.guard.jog and len(positions) < 240:
            self.b.advance(0.02)
            self.command("pulse", dir="stop", speed=0.03)
            pose = [m for m in self.b.sent if m[0] == "arm"][-1][2]
            self.b.fb["arm_left"]["pos"] = pose
            self.b.fb["ee_left"]["pos"][0] = -0.01 * pose[5] / target[5]
            positions.append(pose[5])
            for q, goal in zip(pose, target):
                self.assertAlmostEqual(q / goal, pose[5] / target[5])
        self.assertAlmostEqual(positions[-1], target[5])
        self.assertTrue(self.guard.enabled)
        self.assertFalse(self.out[-1]["data"]["ee_step"]["active"])
        self.assertEqual(self.out[-1]["data"]["ee_step"]["progress"], 1)
        self.assertAlmostEqual(self.out[-1]["data"]["ee_step"]["displacement_mm"], -10.)
        values = positions + [positions[-1]] * 4
        for limit in (0.15, 0.5, 2.5):
            values = [(b - a) / 0.02 for a, b in zip(values, values[1:])]
            self.assertLessEqual(max(map(abs, values)), limit + 1e-9)

    def test_delayed_frame_cannot_jump_to_catch_up(self):
        self.arm()
        self.command("jog", arm="right", joint=7, delta=5)
        for _ in range(29):
            self.pulse()
            self.b.fb["arm_right"]["pos"] = self.guard.jog.last
        previous = self.guard.jog.last[6]
        self.b.advance(0.065)
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertLessEqual(self.guard.jog.last[6] - previous, 0.15 * 0.02)

    def test_one_terminal_frame_cannot_confirm_standstill(self):
        for stream in ("arm_left", "ee_left"):
            with self.subTest(stream=stream):
                self.b = FakeROS()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                if stream == "arm_left":
                    self.command("jog", arm="left", joint=1, delta=1)
                else:
                    self.command("ee", arm="left", axis="x", mm=10)
                job = self.guard.jog
                for _ in range(200):
                    self.b.fb["arm_left"]["pos"] = job.last.copy()
                    if stream == "ee_left":
                        self.b.fb[stream]["pos"][0] = .01 * job.last[5] / job.target[5]
                    self.pulse()
                    if job.settled == 1:
                        break
                self.assertEqual(job.settled, 1)
                self.b.frozen.add(stream)
                self.pulse()
                self.pulse()
                self.assertIs(self.guard.jog, job)
                self.assertEqual(job.settled, 1)
                self.pulse()
                self.pulse()
                self.assertFalse(self.guard.enabled)

    def test_ee_reverse_and_overshoot_stop_before_target(self):
        for observed in ([.003, 0., 0.], [-.013, 0., 0.]):
            with self.subTest(observed=observed):
                self.b = FakeROS()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.command("ee", arm="left", axis="x", mm=-10)
                self.pulse()
                self.b.fb["ee_left"]["pos"] = observed
                self.pulse()
                self.assertFalse(self.guard.enabled)
                self.assertIn("末端", self.out[-1]["message"])
                self.assertEqual(sum(m[0] == "arm" and m[3] == guard.JOG_SPEED for m in self.b.sent), 1)

    def test_all_directions_start_from_current_motor_reference_without_z_jump(self):
        for axis in "xyz":
            for mm in (-5, 5):
                with self.subTest(axis=axis, mm=mm):
                    self.b = FakeROS()
                    self.guard = self.create_guard("R1PRO", "2.4.0")
                    self.guard.tick()
                    self.arm()
                    self.b.fixed_reference = True
                    ref = self.b.sample["arm_reference"]["left"]["pos"]
                    ref[3] = .0026
                    self.command("ee",arm="left",axis=axis,mm=mm)
                    job = self.guard.jog
                    self.pulse()
                    first = [m for m in self.b.sent if m[0]=="arm"]
                    self.assertEqual(len(first), 1)
                    self.assertEqual(first[0][2], ref)
                    self.assertEqual(job.start, [0.]*7)
                    self.assertEqual(job.command_fraction, 0.)
                    for _ in range(130):
                        actual = job.last.copy()
                        actual[3] -= .0026
                        self.b.fb["arm_left"]["pos"] = actual
                        self.b.fb["ee_left"]["pos"]["xyz".index(axis)] = mm * job.command_fraction / 1000
                        self.pulse()
                        if not self.guard.jog:
                            break
                    self.assertTrue(self.guard.enabled)
                    self.assertEqual(self.guard.completed["ee_step"]["status"], "done")
                    self.assertAlmostEqual(job.last[3], job.target[3]+.0026)

    def test_missing_or_uncertain_reference_does_not_start_or_retry(self):
        for values in (None, {"age":.1}, {"stamp":0}, {"skew_ms":11}, {"pos":[0.]*6},
                       {"pos":[math.nan]*7}, {"pos":[.01]+[0.]*6}):
            with self.subTest(values=values):
                self.b = FakeROS()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.b.fixed_reference = True
                refs = self.b.sample["arm_reference"]
                refs["left"] = None if values is None else {**refs["left"], **values}
                self.command("ee",arm="left",axis="z",mm=5)
                self.assert_plan_refused("ee")
                self.b.fixed_reference = False
                self.pulse()
                self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_changed_reference_between_planning_and_first_output_never_moves(self):
        self.arm()
        self.b.fixed_reference = True
        self.command("ee",arm="right",axis="z",mm=5)
        self.b.sample["arm_reference"]["right"]["pos"][3] = .002
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.jog)
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))
        self.assertTrue(any(e.get("code")=="plan_rejected" for e in self.out))

    def test_motor_reference_availability_is_per_arm_and_does_not_leak_targets(self):
        self.b.fixed_reference = True
        self.b.sample["arm_reference"]["left"] = None
        self.arm()
        info = self.out[-1]["data"]["ee_step"]
        self.assertEqual(info["reference_ready"], {"left":False, "right":True})
        self.assertNotIn("arm_reference",json.dumps(self.out[-1]))
        self.command("jog", arm="left", joint=1, delta=1)
        self.pulse()
        self.assertTrue(any(m[0]=="arm" for m in self.b.sent))

    def test_reference_refusal_on_first_frame_cannot_mask_unexpected_arm_motion(self):
        self.arm()
        self.b.fixed_reference = True
        self.command("ee",arm="right",axis="z",mm=5)
        self.b.sample["arm_reference"]["right"] = None
        self.b.fb["arm_left"]["vel"][1] = .12
        self.pulse()
        self.assert_released()
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_moving_pose_between_plan_and_first_output_never_becomes_the_origin(self):
        self.arm()
        self.command("ee", arm="right", axis="y", mm=-5)
        self.b.fb["ee_right"]["pos"] = [.00122, -.00016, 0.]
        self.pulse()
        self.assert_released()
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_motor_offset_cannot_conceal_tracking_error_on_other_joint(self):
        self.arm()
        self.b.fixed_reference = True
        self.b.sample["arm_reference"]["left"]["pos"][3] = .0026
        self.command("ee", arm="left", axis="z", mm=5)
        self.pulse()
        self.b.fb["arm_left"]["pos"][3] = .036
        self.pulse()
        self.assert_released()
        self.assertIn("跟踪异常",self.out[-1]["message"])

    def test_measured_hold_error_cannot_hide_behind_offset(self):
        self.arm()
        self.b.fixed_reference = True
        self.b.sample["arm_reference"]["right"]["pos"][3] = .0026
        self.command("ee", arm="right", axis="z", mm=5)
        job = self.guard.jog
        for _ in range(160):
            self.b.fb["arm_right"]["pos"] = job.path.measured(job.command_fraction)
            self.pulse()
            if job.hold_pose is not None:
                break
        pos = self.b.fb["arm_right"]["pos"]
        self.assertAlmostEqual(job.hold_pose[3], pos[3]+.0026)
        pos[3] += .006
        for _ in range(12):
            self.pulse()
            if not self.guard.enabled:
                break
        self.assert_released()
        self.assertIn("保持后", self.out[-1]["message"])

    def test_reverse_on_lift_never_commands_the_sunken_measurement(self):
        for preempt in (False,True):
            with self.subTest(preempt=preempt):
                self.b = FakeROS()
                self.lock.reset_mock()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.command("ee",arm="right",axis="z",mm=5)
                self.pulse()
                last = self.guard.jog.last.copy()
                self.b.fb["arm_right"]["pos"][3] -= .002
                self.b.fb["ee_right"]["pos"][2] = -.001
                if preempt:
                    self.command("stop")
                else:
                    self.pulse()
                    self.assertIn("反向", self.out[-1]["message"])
                self.assert_released()
                self.assertEqual([m[2] for m in self.b.sent if m[0]=="arm" and m[3]==.08], [last]*10)

    def test_ee_measures_translation_in_cartesian_space_not_joint_projection(self):
        self.arm()
        # Different joint response rates can leave a large joint projection
        # error even if feedback, FK and commanded tip motion all agree.
        self.ik.solve.return_value = [.004, 0., 0., .009, 0., -.009, 0.]
        self.ik.tip_position.side_effect = lambda side, q, torso: [q[0]*1.25, 0., 0.]
        self.command("ee", arm="left", axis="x", mm=5)
        job = self.guard.jog
        self.assertIsNotNone(job)
        for _ in range(200):
            before = job.last.copy()
            ratio = before[0]/.004
            before[3] -= .0075*math.sin(math.pi*ratio)
            before[5] += .0075*math.sin(math.pi*ratio)
            self.b.fb["arm_left"]["pos"] = before
            self.b.fb["ee_left"]["pos"] = [.005*ratio, 0., 0.]
            self.pulse()
            self.assertTrue(self.guard.enabled, self.out[-1])
            if self.guard.jog is None:
                break
            self.assertAlmostEqual(job.progress, min(.99, ratio), delta=.01)
        self.assertIsNone(self.guard.jog)
        self.assertEqual(self.out[-1]["data"]["ee_step"]["status"], "done")

    def approaching_ee_goal(self, side="right", axis="z", mm=-5):
        self.arm()
        # Synthetic, in-range target. Advance at the reference until about
        # two thirds of the translation, then simulate a leading actuator.
        self.ik.solve.return_value = [.0001, .002, .001, .02, .001, -.018, .005]
        self.command("ee", arm=side, axis=axis, mm=mm)
        job = self.guard.jog
        index = "xyz".index(axis)
        for _ in range(70):
            self.b.fb["arm_" + side]["pos"] = job.last.copy()
            self.b.fb["ee_" + side]["pos"][index] = mm * job.command_fraction / 1000
            self.pulse()
            self.assertTrue(self.guard.enabled)
            if job.command_fraction >= .65:
                return job
        self.fail("synthetic motion never reached the test starting position")

    def test_leading_tip_freezes_last_sent_target_before_advancing_again(self):
        job = self.approaching_ee_goal()
        anchor = job.last.copy()
        before = len(self.b.sent)
        for i in range(32):
            self.b.fb["arm_right"]["pos"] = [a + .35 * (b-a) for a, b in zip(anchor, job.target)]
            self.b.fb["ee_right"]["pos"][2] = -.0043 if not i else -.00485
            self.pulse()
            self.assertTrue(self.guard.enabled)
            if i < 16:
                self.assertIs(self.guard.jog, job)
                self.assertNotIn("ee_step", self.guard.completed)
            if not self.guard.jog:
                break
        holds = [m for m in self.b.sent[before:] if m[0] == "arm"]
        self.assertGreaterEqual(len(holds), 9)
        self.assertTrue(all(m[2] == anchor and m[3] == .08 for m in holds))
        self.assertEqual(self.guard.completed["ee_step"]["status"], "done")
        self.assertNotIn(("brake", True), self.b.sent)

    def test_early_hold_observes_delayed_overshoot_and_never_chases_it(self):
        job = self.approaching_ee_goal()
        anchor, before = job.last.copy(), len(self.b.sent)
        for along in [4.30, 4.61, 4.96, 5.24, 5.57, 5.78]:
            self.b.fb["arm_right"]["pos"][3] += .0004
            self.b.fb["ee_right"]["pos"][2] = -along/1000
            self.pulse()
        self.assert_released()
        self.assertIn("越程", self.out[-1]["message"])
        self.assertNotIn("ee_step", self.guard.completed)
        holds = [m for m in self.b.sent[before:] if m[0] == "arm"]
        self.assertGreaterEqual(len(holds), 10)
        self.assertTrue(all(m[2] == anchor and m[3] == .08 for m in holds))

    def test_stop_preempts_early_arrival_without_advancing_the_anchor(self):
        job = self.approaching_ee_goal()
        anchor = job.last.copy()
        self.b.fb["arm_right"]["pos"][3] += .002
        self.b.fb["ee_right"]["pos"][2] = -.0043
        self.command("stop")
        self.assert_released()
        self.assertEqual([m[2] for m in self.b.sent if m[0] == "arm" and m[3] == .08], [anchor] * 10)

    def test_slow_drift_toward_overshoot_does_not_unlock_early_hold(self):
        job = self.approaching_ee_goal()
        anchor = job.last.copy()
        for i in range(19):
            self.b.fb["arm_right"]["pos"] = [a + .35 * (b-a) for a, b in zip(anchor, job.target)]
            self.b.fb["arm_right"]["pos"][3] += .0001 * i
            self.b.fb["arm_right"]["vel"][3] = .00476
            self.b.fb["ee_right"]["pos"][2] = -.0043 if not i else -(4.89 + .05*i)/1000
            self.pulse()
            self.assertNotIn("ee_step", self.guard.completed)
        self.assert_released()
        self.assertIn("越程", self.out[-1]["message"])

    def test_early_hold_requires_agreement_with_paired_feedback_to_finish_at_goal(self):
        job = self.approaching_ee_goal()
        self.b.fb["arm_right"]["pos"] = [a + .35 * (b-a) for a, b in zip(job.last, job.target)]
        self.b.fb["ee_right"]["pos"][2] = -.0043
        self.b.fixed_alignment = True
        pair = self.b.sample["aligned"]["right"]
        for _ in range(30):
            pair.update(pos=self.b.fb["arm_right"]["pos"].copy(), stamp=self.b.now, point=[0., 0., -.0042])
            self.pulse()
            if not self.guard.jog:
                break
        self.assert_incomplete()

    def test_early_hold_watches_drift_smaller_than_window_but_larger_than_margin(self):
        job = self.approaching_ee_goal()
        anchor = job.last.copy()
        for i in range(19):
            along = 4.3 + .1575*i if i <= 8 else 5.56 + .02*(i-8)
            self.b.fb["arm_right"]["pos"] = [a + .35 * (b-a) for a, b in zip(anchor, job.target)]
            self.b.fb["arm_right"]["pos"][3] += (along-4.3) * .0015
            self.b.fb["arm_right"]["vel"][3] = .01125 if i <= 8 else .00143
            self.b.fb["ee_right"]["pos"][2] = -along/1000
            self.pulse()
            self.assertNotIn("ee_step", self.guard.completed)
        self.assert_released()
        self.assertIn("越程", self.out[-1]["message"])

    def test_full_ramp_still_monitors_motion_past_three_in_band_frames(self):
        job = self.approaching_ee_goal("left", "x", 5)
        for _ in range(55):
            self.b.fb["arm_left"]["pos"] = job.last.copy()
            self.b.fb["ee_left"]["pos"][0] = .005 * job.command_fraction
            self.pulse()
            if job.command_fraction == 1:
                break
        self.assertEqual(job.command_fraction, 1.)
        for i, along in enumerate((5.19, 5.38, 5.57, 5.76), 1):
            self.b.fb["arm_left"]["pos"] = job.target.copy()
            self.b.fb["arm_left"]["pos"][3] += i * .000285
            self.b.fb["arm_left"]["vel"][3] = .01357
            self.b.fb["ee_left"]["pos"][0] = along/1000
            self.pulse()
            self.assertNotIn("ee_step", self.guard.completed)
        self.assert_released()
        self.assertIn("越程", self.out[-1]["message"])

    def test_near_boundary_but_stationary_feedback_does_not_shrink_tolerance(self):
        job = self.approaching_ee_goal()
        self.b.fb["arm_right"]["pos"] = [a + .35 * (b-a) for a, b in zip(job.last, job.target)]
        for i in range(40):
            self.b.fb["ee_right"]["pos"][2] = -.0043 if not i else -.00574
            self.pulse()
            if self.guard.jog is None:
                break
        self.assertTrue(self.guard.enabled)
        self.assertEqual(self.guard.completed["ee_step"]["status"], "done")

    def test_leading_positive_axis_does_not_restart_after_settling_short(self):
        job = self.approaching_ee_goal("left", "x", 5)
        anchor, before = job.last.copy(), len(self.b.sent)
        for i in range(125):
            self.b.fb["arm_left"]["pos"] = anchor.copy()
            self.b.fb["ee_left"]["pos"][0] = .00445 if not i else .0037
            self.pulse()
            if not self.guard.jog:
                break
        self.assert_incomplete()
        self.assertTrue(all(m[2] == anchor for m in self.b.sent[before:] if m[0] == "arm"))
        self.assertEqual(self.ik.solve.call_count, 1)

    def test_on_reference_movement_does_not_latch_on_first_in_tolerance_frame(self):
        job = self.approaching_ee_goal()
        for _ in range(55):
            self.b.fb["arm_right"]["pos"] = job.last.copy()
            self.b.fb["ee_right"]["pos"][2] = -.005 * job.command_fraction
            self.pulse()
            if not self.guard.jog:
                break
        self.assertAlmostEqual(job.command_fraction, 1.)
        self.assertIsNone(job.hold_pose)
        self.assertEqual(self.guard.completed["ee_step"]["status"], "done")

    def test_ee_throttles_reference_for_millimetre_steps(self):
        self.arm()
        self.command("ee", arm="left", axis="z", mm=-5)
        self.assertGreaterEqual(self.guard.jog.duration, 2.1875*5/7.5)
        self.assertEqual(self.out[-1]["data"]["ee_step"]["speed_mm_s"], 7.5)

    def test_ee_invalid_speed_never_reaches_the_arm(self):
        for speed in (0, .03, -15, 12, 30.1, "30", None, True, math.nan, math.inf):
            with self.subTest(speed=speed):
                self.command("arm")
                self.assertTrue(self.guard.enabled)
                self.command("ee", arm="right", axis="y", mm=100, speed_mm_s=speed)
                self.assertFalse(self.guard.enabled)
                self.assertFalse(any(m[0]=="arm" for m in self.b.sent))
                self.guard.tick()
        self.ik.plan.assert_not_called()

    def test_legacy_ee_without_a_speed_cannot_start_motion(self):
        self.arm()
        self.guard.tick([dict(op="ee", stamp=self.guard.serial, arm="left", axis="x", mm=5)])
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))
        self.ik.plan.assert_not_called()

    def test_ee_wrong_model_or_missing_pair_fails_before_first_command(self):
        for problem in ("absolute", "missing", "age", "skew", "bad_pos", "empty_stamp"):
            with self.subTest(problem=problem):
                self.b = FakeROS()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.b.fixed_alignment = True
                if problem == "absolute":
                    self.ik.tip_position.side_effect = lambda *args: [.075, 0., 0.]
                else:
                    self.ik.tip_position.side_effect = lambda *args: [0., 0., 0.]
                    if problem == "missing":
                        self.b.sample["aligned"]["left"] = None
                    elif problem == "age":
                        self.b.sample["aligned"]["left"]["age"] = .11
                    elif problem == "bad_pos":
                        self.b.sample["aligned"]["left"]["pos"] = [math.nan] * 7
                    elif problem == "empty_stamp":
                        self.b.sample["aligned"]["left"]["stamp"] = 0
                    else:
                        self.b.sample["aligned"]["left"]["skew_ms"] = 16.
                self.command("ee", arm="left", axis="x", mm=5)
                self.assertFalse(self.guard.enabled)
                self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_ee_newest_position_still_trips_axial_guards_even_with_older_good_pair(self):
        for point, label in [([-.001,0.,0.],"反向"),([.006,0.,0.],"越程")]:
            with self.subTest(label=label):
                self.b = FakeROS()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.command("ee",arm="left",axis="x",mm=5)
                self.pulse()
                self.b.fixed_alignment = True
                self.ik.tip_position.side_effect = lambda *_: [0., 0., 0.]  # previously aligned point
                self.b.fb["ee_left"]["pos"] = point
                self.pulse()
                self.assertFalse(self.guard.enabled)
                self.assertIn(label, self.out[-1]["message"])
                self.assertIn("mm",self.out[-1]["message"])
                self.assertIn("X",self.out[-1]["message"])

    def start_x_step(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=5)
        self.pulse()  # The first target is published from the verified rest pose.
        return self.guard.jog

    def lateral_warnings(self):
        return [e for e in self.out if e.get("level") == "warn" and "侧偏" in e["message"]]

    def test_transient_lateral_warning_continues_without_retry_or_disarm(self):
        job = self.start_x_step()
        for lateral in (.001, .00122, .00124, .0009, .00122):
            self.b.fb["arm_left"]["pos"] = job.last.copy()
            self.b.fb["ee_left"]["pos"] = [.00016, 0., lateral]
            self.pulse()
            self.assertTrue(self.guard.enabled)
            self.assertIs(self.guard.jog, job)
        warnings = self.lateral_warnings()
        self.assertEqual(len(warnings), 1)
        for text in ("左臂", "X+5", "1.22 mm", "1.00 mm", "0.16 mm"):
            self.assertIn(text, warnings[0]["message"])
        self.assertNotIn("code", warnings[0])
        for _ in range(100):
            self.b.fb["arm_left"]["pos"] = job.last.copy()
            self.b.fb["ee_left"]["pos"] = [.005*job.command_fraction, 0., 0.]
            self.pulse()
            if not self.guard.jog:
                break
        self.assertTrue(self.guard.enabled)
        self.assertIn("ee_step", self.guard.completed)
        self.assertEqual(self.ik.solve.call_count, 1)
        self.assertNotIn(("brake", True), self.b.sent)
        self.assertFalse(any(e.get("level") == "error" for e in self.out))

    def test_near_boundary_measurement_is_not_disguised_by_display_rounding(self):
        self.start_x_step()
        self.b.fb["ee_left"]["pos"] = [.00016, .0010001, 0.]
        self.pulse()
        self.assertNotIn("1.00 mm > 1.00 mm", self.lateral_warnings()[0]["message"])

    def test_increasing_lateral_error_does_not_revoke_control(self):
        job = self.start_x_step()
        for lateral in (.00122, .00151, .003, .005):
            self.b.fb["arm_left"]["pos"] = job.last.copy()
            self.b.fb["ee_left"]["pos"] = [.00016, lateral, 0.]
            self.pulse()
            self.assertTrue(self.guard.enabled)
            self.assertIs(self.guard.jog, job)
        self.assertEqual(len(self.lateral_warnings()), 1)
        self.assertNotIn(("brake", True), self.b.sent)
        self.command("stop")
        self.assert_released()

    def test_long_step_warning_scales_and_does_not_disable_stop(self):
        self.arm()
        self.command("ee", arm="right", axis="y", mm=-20)
        self.pulse()
        self.b.fb["ee_right"]["pos"] = [.002, -.0001, 0.]
        self.pulse()
        self.assertFalse(self.lateral_warnings())
        self.b.fb["ee_right"]["pos"] = [.0025, -.0001, 0.]
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertEqual(len(self.lateral_warnings()), 1)
        self.assertIn("右臂 Y-20 mm", self.lateral_warnings()[0]["message"])
        self.command("stop")
        self.assert_released()

    def run_short_step(self, along=.00016, lateral=.00122, until_hold=False):
        job = self.start_x_step()
        for _ in range(155):
            self.b.fb["arm_left"]["pos"] = job.last.copy()
            self.b.fb["ee_left"]["pos"] = [along * job.command_fraction, lateral, 0.]
            self.pulse()
            if self.guard.jog is None:
                break
            if until_hold and self.out[-1].get("data", {}).get("ee_step", {}).get("status") == "holding":
                break
        return job

    def assert_incomplete(self):
        self.assertTrue(self.guard.enabled)
        self.assertTrue(self.b.opened)
        self.lock.return_value.close.assert_not_called()
        self.assertNotIn(("brake", True), self.b.sent)
        self.assertIsNone(self.guard.jog)
        result = self.out[-1]["data"]["ee_step"]
        self.assertEqual(result["status"], "incomplete")
        self.assertFalse(result["active"])
        self.assertEqual(result["reason"], "")
        self.assertLess(result["progress"], 1)
        self.assertFalse(any(e.get("level") == "error" or "轴向到位" in e.get("message", "")
                             for e in self.out))
        return result

    def test_progress_warning_and_timeout_preserve_session_for_next_request(self):
        job = self.run_short_step()
        result = self.assert_incomplete()
        self.assertAlmostEqual(result["displacement_mm"], .16)
        self.assertAlmostEqual(result["lateral_mm"], 1.22)
        self.assertAlmostEqual(result["progress"], .032)
        warnings = [e["message"] for e in self.out if e.get("level") == "warn"]
        for name in ("进度偏差", "侧偏提醒", "未到位"):
            self.assertEqual(sum(name in notice for notice in warnings), 1)
        self.assertEqual(self.ik.solve.call_count, 1)
        previous = sum(m[0] == "arm" for m in self.b.sent)
        for _ in range(20):
            self.pulse()
        self.assertEqual(sum(m[0] == "arm" for m in self.b.sent), previous)
        self.assertTrue(self.guard.enabled)
        new_pose = self.b.fb["arm_left"]["pos"].copy()
        new_pose[0] += .002
        self.b.fb["arm_left"]["pos"] = new_pose
        self.ik.solve.return_value = [v + .005 for v in new_pose]
        self.command("ee", arm="left", axis="z", mm=1)
        self.assertIsNot(self.guard.jog, job)
        self.assertEqual(self.ik.solve.call_args.args[1], new_pose)
        self.assertTrue(self.guard.jog)
        self.assertNotIn("ee_step", self.guard.completed)

    def test_same_frame_progress_and_lateral_warnings_are_not_fatal(self):
        job = self.start_x_step()
        self.b.fb["ee_left"]["pos"] = [.002, .00122, 0.]
        self.pulse()
        self.assertTrue(self.guard.enabled)
        warnings = " ".join(e["message"] for e in self.out if e.get("level") == "warn")
        self.assertIn("进度偏差", warnings)
        self.assertIn("侧偏提醒", warnings)
        for _ in range(120):
            self.b.fb["arm_left"]["pos"] = job.last.copy()
            self.b.fb["ee_left"]["pos"] = [.005*job.command_fraction, 0., 0.]
            self.pulse()
            if not self.guard.jog:
                break
        self.assertEqual(self.guard.completed["ee_step"]["status"], "done")
        self.assertTrue(self.guard.enabled)

    def test_residual_lateral_offset_does_not_trigger_settling_timeout(self):
        for offset_mm in (.9, 1.22, 1.51, 5.):
            with self.subTest(offset_mm=offset_mm):
                self.b = FakeROS()
                self.out.clear()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                job = self.start_x_step()
                for _ in range(120):
                    self.b.fb["arm_left"]["pos"] = job.last.copy()
                    self.b.fb["ee_left"]["pos"] = [.005*job.command_fraction, offset_mm/1000, 0.]
                    self.pulse()
                    if self.guard.jog is None:
                        break
                self.assertTrue(self.guard.enabled, self.out[-1])
                self.assertEqual(len(self.lateral_warnings()), int(offset_mm > 1.))
                self.assertEqual(job.settled, 3)
                result = self.guard.completed["ee_step"]
                self.assertAlmostEqual(result["displacement_mm"], 5.)
                self.assertAlmostEqual(result["lateral_mm"], offset_mm)
                self.assertNotIn(("brake", True), self.b.sent)
                self.assertTrue(any("轴向到位" in e.get("message","") for e in self.out))

    def test_negative_axis_uses_norm_of_both_transverse_components(self):
        self.arm()
        self.command("ee",arm="right",axis="y",mm=-5)
        self.pulse()
        job = self.guard.jog
        for _ in range(120):
            self.b.fb["arm_right"]["pos"] = job.last.copy()
            self.b.fb["ee_right"]["pos"] = [.003, -.005*job.command_fraction, -.004]
            self.pulse()
            if self.guard.jog is None:
                break
        self.assertTrue(self.guard.enabled)
        self.assertEqual(len(self.lateral_warnings()),1)
        result = self.guard.completed["ee_step"]
        self.assertAlmostEqual(result["displacement_mm"], -5.)
        self.assertAlmostEqual(result["lateral_mm"], 5.)

    def test_shortfall_without_large_progress_deviation_is_incomplete(self):
        self.run_short_step(along=.004, lateral=.002)
        result = self.assert_incomplete()
        self.assertAlmostEqual(result["progress"], .8)
        self.assertTrue(any("未到位" in e.get("message","") for e in self.out))

    def test_timeout_uses_one_fixed_hold_and_requires_fresh_stationary_feedback(self):
        job = self.run_short_step(until_hold=True)
        self.assertTrue(self.guard.enabled)
        self.assertEqual(self.out[-1]["data"]["ee_step"]["status"], "holding")
        hold = self.b.sent[-1]
        self.assertEqual(hold[0], "arm")
        self.assertEqual(hold[3], .08)
        self.b.fb["arm_left"]["vel"][0] = .06
        for i in range(16):
            self.b.fb["arm_left"]["pos"][0] = hold[2][0] + i*.0001
            self.pulse()
        self.assertIs(self.guard.jog, job)
        self.assertTrue(self.guard.enabled)
        self.assertTrue(all(m == hold for m in self.b.sent if m[0]=="arm" and m[3]==.08))
        self.b.fb["arm_left"]["vel"][0] = 0.
        for _ in range(12):
            self.pulse()
            if not self.guard.jog:
                break
        self.assert_incomplete()

    def test_drift_after_hold_is_not_a_healthy_shortfall(self):
        job = self.run_short_step(until_hold=True)
        first = list(job.last)
        for i in range(36):
            self.b.fb["arm_left"]["pos"][0] = first[0]+i*.0007
            self.b.fb["arm_left"]["vel"][0] = .06
            self.pulse()
            if not self.guard.enabled:
                break
        self.assert_released()
        self.assertIn("保持", self.out[-1]["message"])

    def test_active_motion_during_hold_never_unlocks_next_command(self):
        self.run_short_step(until_hold=True)
        for i in range(75):
            self.b.fb["arm_left"]["vel"][0] = .075 if i%2 else -.075
            self.pulse()
            self.assertNotIn("ee_step",self.guard.completed)
        self.assertTrue(self.guard.enabled)
        self.assertIsNotNone(self.guard.jog)
        self.assertFalse(any(m.get("level") == "error" for m in self.out))

    def test_late_lateral_warning_still_appears_while_waiting_for_rest(self):
        self.run_short_step(along=.004, lateral=0., until_hold=True)
        self.b.fb["ee_left"]["pos"] = [.003, .002, 0.]
        self.pulse()
        self.assertEqual(len(self.lateral_warnings()),1)
        self.assertTrue(self.guard.enabled)
        self.assertFalse(any("进度偏差" in x.get("message","") for x in self.out))

    def test_real_hold_follows_measurement_and_not_timed_out_target(self):
        self.arm()
        self.ik.solve.return_value = [.018, 0., 0., 0., 0., 0., 0.]
        self.command("ee",arm="right",axis="y",mm=-5)
        self.pulse()  # The tracking error starts after the first stationary frame.
        for _ in range(140):
            self.b.fb["ee_right"]["pos"]=[.00122,-.00016,0.]
            self.pulse()
            if self.guard.jog is None:
                break
        result=self.assert_incomplete()
        self.assertAlmostEqual(result["displacement_mm"],-.16)
        sent = [m for m in self.b.sent if m[0]=="arm"]
        first_hold = next(i for i,m in enumerate(sent) if m[3] == .08)
        self.assertTrue(all(m[2]==[0.]*7 and m[3]==.08 for m in sent[first_hold:]))

    def test_slow_oscillation_after_hold_is_not_a_settled_pose(self):
        job = self.run_short_step(until_hold=True)
        for i in range(90):
            # Low velocity alone is not enough to claim a stationary endpoint.
            self.b.fb["arm_left"]["pos"][0] = job.last[0] + (-1)**i*.001
            self.b.fb["arm_left"]["vel"][0] = (-1)**i*.04
            self.pulse()
            self.assertNotIn("ee_step", self.guard.completed)
        self.assertTrue(self.guard.enabled)
        self.assertIsNotNone(self.guard.jog)
        self.assertFalse(any(m.get("level") == "error" for m in self.out))

    def test_failed_hold_cannot_release_busy_as_a_normal_shortfall(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=5)
        job = self.guard.jog
        publish = self.b.arm

        def fail_hold(side, pose, speed):
            if speed == .08:
                raise RuntimeError("hold failed")
            return publish(side, pose, speed)

        self.b.arm = fail_hold
        with self.assertRaisesRegex(RuntimeError, "hold failed"):
            for _ in range(120):
                self.b.fb["arm_left"]["pos"] = job.last.copy()
                self.pulse()
        self.assert_released()
        self.assertNotIn("ee_step", self.guard.completed)
        self.assertEqual(self.out[-1]["code"], "stop_unconfirmed")

    def test_timeout_does_not_hide_feedback_failure_or_operator_stop(self):
        for fault in ("stop", "stale", "heartbeat"):
            with self.subTest(fault=fault):
                self.b = FakeROS()
                self.out.clear()
                self.lock.reset_mock()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.run_short_step(until_hold=True)
                self.assertTrue(self.guard.enabled)
                if fault == "stop":
                    self.command("stop")
                elif fault == "stale":
                    self.b.ros["feedback_age_s"]["ee_left"] = .12
                    self.pulse()
                else:
                    self.b.advance(.36)
                    self.guard.tick()
                self.assert_released()

    def test_ee_inconsistent_fk_feedback_aborts(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=5)
        self.pulse()
        self.ik.tip_position.side_effect = lambda *args: [.003, 0., 0.]
        self.pulse()
        self.assert_released()
        self.assertIn("正解",self.out[-1]["message"])

    def test_stale_pair_cannot_allow_motion_to_continue(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=5)
        self.b.fixed_alignment = True
        for _ in range(6):
            self.pulse()
        self.assert_released()

    def test_no_ee_motion_on_inconsistent_anchor_or_changed_alignment(self):
        for case in ("older_pair", "lost_while_solving", "lost_on_refusal"):
            with self.subTest(case=case):
                self.b = FakeROS()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.b.fixed_alignment = True
                self.ik.tip_position.side_effect = lambda *_: [0., 0., 0.]
                def lose(*args):
                    self.b.sample["aligned"]["left"] = None
                    if case == "lost_on_refusal":
                        raise IKPlanRejected("无解")
                    return [.01] * 7
                self.ik.solve.side_effect = None
                if case == "older_pair":
                    self.b.fb["ee_left"]["pos"][0] = .005
                else:
                    self.ik.solve.side_effect = lose
                self.command("ee", arm="left", axis="x", mm=5)
                self.assertFalse(self.guard.enabled)
                self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_slow_fk_cannot_outlive_feedback_or_watchdog(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=5)
        self.ik.tip_position.side_effect = lambda *_: self.b.advance(.41) or [0.,0.,0.]
        self.pulse()
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" and m[3] == guard.JOG_SPEED for m in self.b.sent))

    def test_jog_requires_source_frame_before_first_command(self):
        self.arm()
        self.b.frames.pop("arm_left")
        self.command("jog", arm="left", joint=3, delta=1)
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_three_fresh_but_not_yet_settled_pairs_never_confirm_done(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=5)
        job = self.guard.jog
        for _ in range(120):
            self.b.fb["arm_left"]["pos"] = job.last.copy()
            self.b.fb["ee_left"]["pos"][0] = .005 * job.last[5] / job.target[5]
            self.pulse()
            if job.elapsed >= job.duration:
                break
        self.b.fixed_alignment = True
        pair = self.b.sample["aligned"]["left"]
        pair.update(age=.08, point=[.001, 0., 0.], pos=job.start)
        self.b.fb["arm_left"]["pos"] = list(job.target)
        self.b.fb["ee_left"]["pos"] = [.005, 0., 0.]
        self.ik.tip_position.side_effect = lambda *args: [.001, 0., 0.]
        for _ in range(3):
            pair["stamp"] += .02
            self.pulse()
        self.assertNotIn("ee_step", self.guard.completed)
        self.assertEqual(job.settled,0)

    def test_feedback_frame_numbers_are_not_in_status(self):
        self.assertNotIn("frames", json.dumps(self.out[-1]))

    def test_jog_and_grip_status_update_without_poll_wait(self):
        self.arm()
        self.command("jog", arm="right", joint=7, delta=1)
        self.assertTrue(self.out[-1]["data"]["arm_jog"]["active"])
        self.assertFalse(self.out[-1]["data"]["grip"]["active"])
        self.assertEqual(self.out[-2]["level"], "info")
        self.command("grip", arm="left", delta=2)
        self.assert_released()

    def test_sdk_limits_can_only_restrict_joint_target(self):
        self.ik.limits = {"left": list(guard.LIMITS["left"])}
        self.ik.limits["left"][3] = (-1, 0.01)
        self.arm()
        self.assertEqual(self.out[-1]["data"]["joint_limits"]["left"][3], (-1, 0.01))
        self.command("jog", arm="left", joint=4, delta=1)
        self.assert_plan_refused("jog")
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_ik_missing_only_disables_cartesian_controls(self):
        self.ik.reason = "缺少 URDF"
        self.arm()
        self.assertEqual(self.out[-1]["data"]["ee_step"]["reason"], self.ik.reason)
        self.command("jog", arm="right", joint=7, delta=1)
        self.pulse()
        self.assertTrue(any(m[0] == "arm" for m in self.b.sent))

    def test_missing_ik_does_not_attempt_solve_or_publish(self):
        self.ik.reason = "缺少 URDF"
        self.arm()
        self.command("ee", arm="left", axis="x", mm=10)
        self.ik.solve.assert_not_called()
        self.assert_plan_refused("ee")
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_ik_failures_cannot_publish(self):
        self.arm()
        self.ik.solve.side_effect = ValueError("无可行解")
        self.command("ee", arm="left", axis="z", mm=5)
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_recoverable_ik_refusal_does_not_revoke_a_healthy_idle_session(self):
        self.arm()
        deadline = self.guard.pulse_deadline

        def timed_out(*args):
            raise IKPlanRejected("末端求解超时（实测 101 ms）")

        self.ik.solve.side_effect = timed_out
        self.command("ee", arm="left", axis="x", mm=5)
        self.assertTrue(self.guard.enabled)
        self.assertTrue(self.b.opened)
        self.assertEqual(self.guard.pulse_deadline, deadline)
        self.assertEqual(self.out[-1].get("code"), "plan_rejected")
        self.assertEqual(self.out[-1]["level"], "warn")
        self.assertIn("101 ms", self.out[-1]["message"])
        self.assertFalse(any(m[0] == "arm" or m == ("brake", True) for m in self.b.sent))
        self.pulse()
        self.assertIsNone(self.guard.jog)
        self.assertEqual(self.ik.solve.call_count, 1)  # Never auto-retry.
        self.ik.solve.side_effect = None
        self.command("ee", arm="left", axis="z", mm=2)
        self.assertTrue(self.out[-1]["data"]["ee_step"]["active"])

    def test_plan_refusal_does_not_extend_the_watchdog_or_skip_control(self):
        self.arm()
        self.ik.solve.side_effect = IKPlanRejected("机械臂接近奇异位形")
        for _ in range(16):
            self.b.advance(.02)
            self.command("ee", arm="right", axis="y", mm=2)
            self.assertTrue(self.guard.enabled)
        self.assertGreater(len([m for m in self.b.sent if m[0] == "drive"]), 10)
        self.b.advance(.04)
        self.guard.tick()
        self.assert_paused()
        self.assertTrue(any("心跳" in m.get("message","") for m in self.out))

    def test_protective_stops_override_plan_refusal(self):
        for fault in ("epoch", "motion", "stale", "subscriber", "overrun", "late_goal"):
            with self.subTest(fault=fault):
                self.arm()

                def changed(*args):
                    if fault == "epoch":
                        self.b.sample["epoch"] += 1
                    elif fault == "motion":
                        self.b.fb["chassis"]["vx"] = .08
                    elif fault == "stale":
                        self.b.ros["feedback_age_s"]["ee_left"] = .11
                    elif fault == "subscriber":
                        self.b.matched = False
                    elif fault == "late_goal":
                        self.b.fb["arm_left"]["pos"][3] += .003
                    else:
                        self.b.advance(.12)
                    raise IKPlanRejected("目标不可达")

                self.ik.solve.side_effect = changed
                self.command("ee", arm="left", axis="y", mm=5)
                self.assert_released()
                self.assertEqual(self.out[-1]["level"], "error")
                self.assertFalse(any(m[0] == "arm" for m in self.b.sent))
                self.assertFalse(any(m.get("code") == "plan_rejected" for m in self.out))
                self.b = FakeROS()
                self.out.clear()
                self.lock.reset_mock()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()

    def test_planning_refusal_is_fatal_if_measured_joint_outside_console_limit(self):
        self.arm()
        self.b.fb["arm_left"]["pos"][1] = -.2
        self.ik.solve.side_effect = IKPlanRejected("机械臂接近奇异位形")
        self.command("ee", arm="left", axis="x", mm=5)
        self.assert_released()
        self.ik.solve.assert_not_called()

    def test_last_snapshot_must_still_be_safe_when_reporting_refusal(self):
        self.arm()
        self.ik.solve.side_effect = IKPlanRejected("末端求解超时")
        calls = 0

        def snapshot():
            nonlocal calls
            calls += 1
            if calls == 3:
                self.b.fb["chassis"]["vx"] = .08
            return self.b.sample

        with patch.object(self.b, "snapshot", snapshot):
            self.command("ee", arm="left", axis="x", mm=1)
        self.assert_released()
        self.assertFalse(any(m.get("code") == "plan_rejected" for m in self.out))

    def test_plan_refusal_requires_other_arm_and_torso_in_limits(self):
        for key in ("torso", "other_arm"):
            with self.subTest(key=key):
                self.ik.limits = {"torso": [[-1., 1.]] * 4}
                self.b.sample["torso"][0] = .9995
                self.arm()

                def solver(*args):
                    if key == "torso":
                        self.b.sample["torso"][0] = 1.0005
                    else:
                        self.b.fb["arm_right"]["pos"][1] = .5
                    raise IKPlanRejected("未收敛")

                self.ik.solve.side_effect = solver
                self.command("ee", arm="left", axis="x", mm=1)
                self.assert_released()
                self.b = FakeROS()
                self.lock.reset_mock()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()

    def test_unsafe_ik_targets_are_refused(self):
        for goal in [[math.nan] * 7, [0.0] * 7, [0.0] * 6, [math.inf] * 7]:
            with self.subTest(goal=goal):
                self.ik.solve.return_value = goal
                self.command("arm")
                self.assertTrue(self.guard.enabled)
                self.command("ee", arm="right", axis="z", mm=-3)
                self.assertFalse(self.guard.enabled)
                self.assertFalse(any(m[0] == "arm" for m in self.b.sent))
                self.guard.tick()

    def test_manual_jog_still_rejects_unsupported_angles(self):
        self.arm()
        self.command("jog", arm="left", joint=4, delta=6)
        self.assert_released()
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_ik_must_recheck_fresh_feedback_before_publication(self):
        self.arm()

        def unexpected_motion(*args):
            self.b.fb["arm_left"]["pos"][3] = 0.01
            return [0.02] * 7

        self.ik.solve.side_effect = unexpected_motion
        self.command("ee", arm="left", axis="x", mm=10)
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_observed_request_times_do_not_trigger_stop(self):
        for delay in (.01258, .02030, .030):
            with self.subTest(delay=delay):
                self.b = FakeROS()
                self.guard = self.create_guard("R1PRO", "2.4.0")
                self.guard.tick()
                self.arm()
                self.ik.solve.side_effect = lambda *_: self.b.advance(delay) or [0.02] * 7
                self.command("ee", arm="left", axis="z", mm=5)
                self.pulse()
                self.assertTrue(self.guard.enabled)
                self.assertTrue(self.guard.jog.commanded)
                self.assertNotIn(("brake", True),self.b.sent)

    def delayed_request(self):
        self.arm()
        result = Future()
        result.set_running_or_notify_cancel()
        self.guard.executor = Mock()
        self.guard.executor.submit.return_value = result
        self.command("ee", arm="right", axis="y", mm=5)
        self.assertEqual(self.out[-1]["data"]["ee_step"]["status"], "planning")
        self.assertTrue(self.out[-1]["data"]["ee_step"]["active"])
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))
        return result

    def test_request_deadline_includes_review_and_never_replays_a_late_result(self):
        future = self.delayed_request()
        for _ in range(9):
            self.b.advance(.02)
            self.command("pulse", dir="stop",speed=.03)
        self.b.advance(.0201)
        deadline = self.guard.pulse_deadline
        self.guard.tick()
        self.assert_plan_refused("ee")
        self.assertIn("200 ms",self.out[-1]["message"])
        self.assertEqual(self.guard.pulse_deadline,deadline)
        self.command("ee",arm="right",axis="y",mm=5)
        self.assert_plan_refused("ee")
        self.guard.executor.submit.assert_called_once()
        future.set_result(Mock())
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_valid_worker_result_within_prepare_budget_starts_once(self):
        future = self.delayed_request()
        for _ in range(4):
            self.pulse()
        operation, *args = self.guard.executor.submit.call_args.args
        future.set_result(operation(*args))
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.pending_ee)
        self.assertTrue(self.guard.jog.commanded)
        self.assertEqual([m[2] for m in self.b.sent if m[0]=="arm"], [[0.]*7])
        self.assertEqual(sum("开始末端位移" in m.get("message","") for m in self.out),1)
        self.assertEqual(self.ik.solve.call_count,1)
        for _ in range(7):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertGreater(self.guard.jog.command_fraction,0.)

    def test_prepare_timeout_on_first_frame_cannot_start_late(self):
        future = self.delayed_request()
        for _ in range(9):
            self.b.advance(.02)
            self.command("pulse",dir="stop",speed=.03)
        operation, *args = self.guard.executor.submit.call_args.args
        future.set_result(operation(*args))
        self.b.advance(.015)
        self.guard.tick()  # result ready at 195 ms, first publication is not due yet
        self.b.advance(.006)
        self.guard.tick()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.jog)
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))
        self.assertTrue(any(m.get("code")=="plan_rejected" and "200 ms" in m["message"] for m in self.out))
        self.assertFalse(any("开始末端位移" in m.get("message","") for m in self.out))

    def test_pending_plan_does_not_suspend_heartbeat_or_refresh_itself(self):
        self.arm()
        for _ in range(15):
            self.b.advance(.02)
            self.guard.tick()
        pending = Future()
        self.guard.executor = Mock()
        self.guard.executor.submit.return_value = pending
        self.command("ee",arm="left",axis="z",mm=5)
        for _ in range(3):
            self.b.advance(.02)
            self.guard.tick()
        self.assert_paused()
        self.assertTrue(any("心跳" in m.get("message","") for m in self.out))
        self.assertTrue(pending.cancelled())
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_wait_for_zero_output_and_fresh_stationary_feedback_before_ik(self):
        self.arm()
        self.pulse("forward")
        self.b.advance(.021)
        stamp = self.guard.serial
        self.guard.tick([dict(op="pulse",stamp=stamp,dir="stop",speed=.03),
                         dict(op="ee",stamp=stamp,arm="left",axis="z",mm=5,speed_mm_s=7.5)])
        self.assert_plan_refused("ee")
        self.ik.solve.assert_not_called()
        self.assertEqual([m for m in self.b.sent if m[0]=="drive"][-1],("drive",0.,0.,0.))
        self.pulse()
        self.command("ee",arm="left",axis="z",mm=5)
        self.assertIsNotNone(self.guard.jog)

    def test_delayed_graph_check_is_included_in_first_frame_freshness(self):
        self.arm()
        self.b.fixed_reference = True
        self.b.sample["arm_reference"]["right"]["age"] = .040
        self.command("ee",arm="right",axis="y",mm=5)
        self.b.ready = lambda: self.b.advance(.018) or True
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.jog)
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))
        self.assertTrue(any(m.get("code")=="plan_rejected" for m in self.out))

    def test_final_check_delay_counts_against_request_budget(self):
        future = self.delayed_request()
        for _ in range(8):
            self.pulse()
        operation, *args = self.guard.executor.submit.call_args.args
        future.set_result(operation(*args))
        self.b.advance(.029)
        read = guard.holding_reference
        def delayed(*args):
            ref = read(*args)
            if self.guard.jog:
                self.b.advance(.006)
            return ref
        with patch.object(guard, "holding_reference", delayed):
            self.guard.tick()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.jog)
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_repeated_chassis_source_after_stop_cannot_start_planning(self):
        self.b.chassis_clock = False
        self.b.fb["chassis"]["stamp_s"] = 10.
        self.arm()
        self.pulse("forward")
        self.pulse()
        self.pulse()
        self.command("ee",arm="left",axis="z",mm=5)
        self.assert_plan_refused("ee")
        self.ik.solve.assert_not_called()
        self.b.fb["chassis"]["stamp_s"] += .04
        self.command("ee",arm="left",axis="z",mm=5)
        self.assertIsNotNone(self.guard.jog)

    def test_late_plan_cannot_hide_pose_or_feedback_faults(self):
        self.delayed_request()
        for _ in range(9):
            self.pulse()
        self.b.fb["arm_right"]["pos"][0] = .003
        self.pulse()
        self.assert_released()
        self.assertFalse(any(m.get("code")=="plan_rejected" for m in self.out))

    def test_transient_arm_motion_invalidates_the_pending_plan(self):
        future = self.delayed_request()
        self.b.fb["arm_right"]["pos"][0] += .006
        self.pulse()
        self.b.fb["arm_right"]["pos"][0] -= .006
        self.assert_released()
        future.set_result(Mock())
        self.guard.tick()
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_stale_chassis_is_checked_before_requesting_ik(self):
        self.arm()
        self.b.ros["feedback_age_s"]["chassis"] = .31
        self.command("ee",arm="right",axis="z",mm=5)
        self.ik.plan.assert_not_called()
        self.assert_released()

    def test_known_solver_fault_cannot_be_hidden_by_prepare_timeout(self):
        future = self.delayed_request()
        for _ in range(9):
            self.pulse()
        future.set_exception(ValueError("末端求解数值异常"))
        self.pulse()
        self.assert_released()
        self.assertIn("数值异常",self.out[-1]["message"])

    def test_result_at_total_budget_is_discarded_without_releasing_session(self):
        future = self.delayed_request()
        requested = self.b.now
        for _ in range(9):
            self.pulse()
        operation, *args = self.guard.executor.submit.call_args.args
        future.set_result(operation(*args))
        self.b.advance(requested+.2-self.b.now)
        self.guard.tick()
        self.assert_plan_refused("ee")
        self.assertIn("200 ms",self.out[-1]["message"])
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_actual_worker_keeps_zero_output_and_stop_immediate(self):
        self.arm()
        started, resume = Event(), Event()
        def paused(*args):
            started.set()
            if not resume.wait(2):
                raise RuntimeError("control loop blocked")
            return [.02]*7
        self.ik.solve.side_effect = paused
        with ThreadPoolExecutor(max_workers=1) as worker:
            self.guard.executor = worker
            try:
                self.command("ee", arm="right", axis="y", mm=20)
                self.assertTrue(started.wait(1.))
                for _ in range(5):
                    self.pulse()
                self.assertGreaterEqual(self.b.sent.count(("drive",0.,0.,0.)),6)
                self.assertFalse(any(m[0]=="arm" for m in self.b.sent))
                self.command("stop")
                self.assert_released()
            finally:
                resume.set()
        self.guard.tick()
        self.assertFalse(any(m[0]=="arm" for m in self.b.sent))

    def test_motion_in_progress_still_has_a_twenty_ms_frame_budget(self):
        self.arm()
        self.command("ee",arm="right",axis="z",mm=5)
        self.pulse()
        self.ik.tip_position.side_effect = lambda *_: self.b.advance(.021) or [0.]*3
        self.pulse()
        self.assert_released()
        self.assertIn("末端复核超时",self.out[-1]["message"])

    def test_new_heartbeat_must_not_extend_pending_request_stamp(self):
        self.arm()
        original = self.guard.serial
        for _ in range(22):
            self.b.advance(.02)
            self.command("pulse",dir="stop",speed=.03)
        self.command("ee",arm="right",axis="y",mm=5,stamp=original)
        self.pulse()
        self.assert_released()
        self.assertFalse(any(m[0] == "arm" for m in self.b.sent))

    def test_torso_motion_interrupts_ee(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=10)
        self.pulse()
        self.b.sample["torso"][2] += 0.02
        self.pulse()
        self.assert_released()

    def test_progress_warning_does_not_mask_joint_tracking_failure(self):
        self.arm()
        self.command("ee", arm="left", axis="x", mm=10)
        for _ in range(100):
            self.pulse()
            self.b.fb["arm_left"]["pos"] = self.guard.jog.last.copy()
        self.assertTrue(self.guard.enabled)
        self.assertTrue(any("进度偏差" in m.get("message", "") for m in self.out))
        self.b.fb["arm_left"]["pos"][0] += .04
        self.pulse()
        self.assert_released()
        self.assertIn("关节跟踪异常", self.out[-1]["message"])

    def test_ee_rejects_unconfirmed_frame(self):
        self.arm()
        self.b.fb["ee_left"]["frame"] = "torso_link4"
        self.command("ee", arm="left", axis="x", mm=2)
        self.assert_released()
        self.ik.solve.assert_not_called()

    def test_ee_argument_boundaries(self):
        for axis, mm in [("x", 0), ("z", -201), ("x", 201), ("x", True), ("y", 1.2), ("pitch", 1)]:
            self.command("arm")
            self.command("ee", arm="left", axis=axis, mm=mm)
            self.assertFalse(self.guard.enabled)
            self.guard.tick()
        self.ik.solve.assert_not_called()

    def test_step_preserves_heartbeat_and_signals_completion(self):
        self.arm()
        self.command("step", dir="left", mm=40, speed=0.03)
        guard.DistanceStep.assert_called_once_with("left", 40, 0.03, self.b.sample, self.b.now)
        self.assertTrue(self.out[-1]["data"]["step"]["active"])
        self.assertEqual(self.out[-2]["level"], "info")
        self.step.progress, self.step.traveled_mm = 0.5, 20.0
        for _ in range(9):
            self.pulse()
        self.assertIn(("drive", 0, 0.025, 0), self.b.sent)
        self.assertEqual(self.out[-1]["data"]["step"]["progress"], 0.5)
        self.step.progress, self.step.traveled_mm = 1.0, 40.0
        self.step.done, self.step.update.return_value = True, (0, 0, 0)
        self.pulse()
        self.assertFalse(self.out[-1]["data"]["step"]["active"])
        self.assertEqual(self.out[-1]["data"]["step"]["traveled_mm"], 40)
        self.assertEqual(self.out[-2]["level"], "info")
        self.assertTrue(self.guard.enabled)
        self.pulse("forward")
        self.assertIn(("drive", 0.03, 0, 0), self.b.sent)

    def test_real_planner_uses_simulated_chassis_feedback_to_finish_step(self):
        self.arm()
        with patch.object(guard, "DistanceStep", DistanceStep):
            self.command("step", dir="back", mm=40, speed=0.06)
            for _ in range(180):
                self.pulse()
                drive = [m for m in self.b.sent if m[0] == "drive"][-1]
                self.assertLessEqual(-0.06, drive[1])
                self.assertLessEqual(drive[1], 0)
                self.assertEqual(drive[2:], (0, 0))
                self.b.fb["chassis"]["vx"] = drive[1]
                if self.guard.step is None:
                    break
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.step)
        self.assertEqual(self.b.fb["chassis"]["vx"], 0.0)
        self.assertAlmostEqual(self.out[-1]["data"]["step"]["traveled_mm"], 40, delta=3)

    def test_lost_step_heartbeat_stops_all_motion(self):
        self.arm()
        self.command("step", dir="left", mm=40, speed=0.03)
        for _ in range(18):
            self.b.advance(0.02)
            self.guard.tick()
        self.assert_paused()
        self.assertIsNone(self.guard.step)

    def test_in_range_deadline_brakes_quietly_and_accepts_only_new_input_after_rest(self):
        self.arm()
        with patch.object(guard, "DistanceStep", DistanceStep):
            self.command("step", dir="back", mm=100, speed=.06)
        step = self.guard.step
        step.traveled_mm = step.marker = 98.
        step.deadline = self.b.now+.01
        self.b.fb["chassis"]["vx"] = -.006
        first = len(self.b.sent)
        for _ in range(12):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIs(self.guard.step,step)
        self.assertIn(("brake",True),self.b.sent[first:])
        self.b.fb["chassis"]["vx"] = 0.
        for _ in range(16):
            self.pulse()
        self.assertEqual(self.guard.completed["step"]["status"],"done")
        self.assertNotIn(("brake",False),self.b.sent[first:])
        self.assertFalse(any(m.get("level") in ("warn","error") for m in self.out))
        self.pulse("forward")
        self.assertIn(("brake",False),self.b.sent[first:])
        self.assertTrue(self.guard.enabled)

    def test_back_step_near_target_keeps_session_without_stall_warning(self):
        self.arm()
        with patch.object(guard, "DistanceStep", DistanceStep):
            for mm in (98., 98.7):
                self.command("step", dir="back", mm=100, speed=.06)
                self.assertIsNotNone(self.guard.step)
                # Trapezoidal integration of a rectangular speed trace
                # with one zero sample at either end.
                self.b.fb["chassis"]["vx"] = -mm/(156*21)
                for _ in range(156):
                    self.pulse()
                self.b.fb["chassis"]["vx"] = 0.
                self.pulse()
                self.assertTrue(self.guard.step.stopping)
                start = len(self.b.sent)
                for _ in range(13):
                    self.pulse()
                self.assertTrue(self.guard.enabled)
                self.assertIsNone(self.guard.step)
                self.assertTrue(all(not any(m[1:]) for m in self.b.sent[start:] if m[0]=="drive"))
                result = self.guard.completed["step"]
                self.assertEqual(result["status"], "done")
                self.assertAlmostEqual(result["traveled_mm"], mm)
        self.lock.return_value.close.assert_not_called()
        self.assertFalse(any(m.get("level") in ("warn","error") for m in self.out))
        self.pulse("left")
        self.assertIn(("drive", 0, .03, 0), self.b.sent)

    def coasting_step(self):
        self.arm()
        with patch.object(guard, "DistanceStep", DistanceStep):
            self.command("step", dir="forward", mm=50, speed=.06)
        self.b.fb["chassis"]["vx"] = .06
        for _ in range(44):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertTrue(self.guard.step.stopping)
        self.assertNotIn("step", self.guard.completed)
        self.assertIn(("brake", True), self.b.sent)
        self.assertEqual([m for m in self.b.sent if m[0]=="drive"][-1], ("drive", 0, 0, 0))

    def test_medium_overrun_brakes_until_fresh_stop_then_keeps_session(self):
        self.coasting_step()
        first_brake = self.b.sent.index(("brake", True))
        self.assertEqual(self.out[-1]["data"]["step"]["status"], "holding")
        self.assertTrue(self.out[-1]["data"]["state"]["brake_requested"])
        self.b.fb["chassis"]["vx"] = 0.
        for i in range(20):
            self.pulse()
            if i < 7:
                self.assertIsNotNone(self.guard.step)
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.step)
        self.lock.return_value.close.assert_not_called()
        result = self.guard.completed["step"]
        self.assertEqual(result["status"], "incomplete")
        self.assertLess(result["progress"], 1.)
        self.assertAlmostEqual(result["traveled_mm"], 55.44)
        self.assertTrue(all(m in (("drive", 0, 0, 0), ("brake", True))
                            for m in self.b.sent[first_brake:]))
        warnings = [m["message"] for m in self.out if m.get("level") == "warn"]
        self.assertEqual(len(warnings), 1)
        self.assertIn("范围", warnings[0])
        self.assertFalse(any("底盘步进完成" in m.get("message","") for m in self.out))
        self.pulse("left")
        self.assertIn(("drive", 0, .03, 0), self.b.sent)
        self.assertIn(("brake", False), self.b.sent[first_brake:])

    def test_repeated_motion_after_brake_keeps_braking_and_session(self):
        self.coasting_step()
        first = len(self.b.sent)
        for _ in range(40):
            self.pulse()
            self.assertTrue(self.guard.enabled)
        self.assertTrue(self.guard.step.stopping)
        self.assertNotIn("step", self.guard.completed)
        self.assertTrue(all(m in (("drive", 0, 0, 0), ("brake", True)) for m in self.b.sent[first:]))
        self.assertFalse(any(m.get("level") == "error" for m in self.out))
        self.b.fb["chassis"]["vx"] = 0.
        for _ in range(20):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.step)
        self.assertEqual(self.guard.completed["step"]["status"], "incomplete")

    def test_feedback_loss_while_step_is_settling_releases_control(self):
        self.coasting_step()
        self.b.ros["feedback_age_s"]["chassis"] = .1
        self.pulse()
        self.assertFalse(self.guard.enabled)
        self.assertFalse(self.b.opened)
        self.assertIn("底盘速度反馈过期",self.out[-1]["message"])

    def parked_after_step(self):
        self.coasting_step()
        self.b.fb["chassis"]["vx"] = 0.
        for _ in range(12):
            self.pulse()
        self.assertIsNone(self.guard.step)
        self.assertTrue(self.guard.enabled)
        return len(self.b.sent)

    def test_cancelled_press_before_control_tick_does_not_release_brake(self):
        n = self.parked_after_step()
        self.command("pulse", dir="forward", speed=.03)
        for _ in range(6):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertNotIn(("brake", False), self.b.sent[n:])
        self.assertNotIn(("drive", .03, 0, 0), self.b.sent[n:])
        self.command("grip", arm="right", delta=2)
        for _ in range(6):
            self.pulse()
        self.assertNotIn(("brake", False), self.b.sent[n:])

    def test_braked_step_checks_every_frame_before_a_new_drive(self):
        n = self.parked_after_step()
        self.b.advance(.010)
        self.b.fb["chassis"]["vx"] = .006
        self.b.snapshot()
        self.b.advance(.011)
        self.b.fb["chassis"]["vx"] = 0.
        self.command("pulse", dir="forward", speed=.03)
        self.assertFalse(self.guard.enabled)
        self.assertIn("底盘再次移动", self.out[-1]["message"])
        self.assertNotIn(("brake", False), self.b.sent[n:])
        self.assertNotIn(("drive", .03, 0, 0), self.b.sent[n:])

    def test_resume_requires_a_fresh_final_stationary_sample(self):
        n = self.parked_after_step()
        self.command("pulse", dir="forward", speed=.03)
        self.b.fb["chassis"]["vx"] = .009
        self.b.advance(.021)
        self.guard.tick()
        self.assertFalse(self.guard.enabled)
        self.assertNotIn(("brake", False), self.b.sent[n:])
        self.assertNotIn(("drive", .03, 0, 0), self.b.sent[n:])

    def test_frozen_source_clock_while_braked_does_not_allow_resume(self):
        n = self.parked_after_step()
        self.b.chassis_clock = False
        self.b.fb["chassis"]["stamp_s"] = self.b.now - .02
        for _ in range(7):
            self.pulse()
            if not self.guard.enabled:
                break
        self.assertFalse(self.guard.enabled)
        self.assertNotIn(("brake", False), self.b.sent[n:])

    def test_reused_sample_at_resume_keeps_brake_and_release_cancels_press(self):
        n = self.parked_after_step()
        self.b.chassis_clock = False
        self.b.fb["chassis"]["stamp_s"] = self.guard.brake_monitor.stamp
        self.b.ros["feedback_age_s"]["chassis"] += .021
        self.pulse("left")
        self.assertTrue(self.guard.enabled)
        self.assertNotIn(("drive", 0, .03, 0), self.b.sent[n:])
        self.b.ros["feedback_age_s"]["chassis"] = .02
        self.b.chassis_clock = True
        self.pulse()
        self.assertNotIn(("brake", False), self.b.sent[n:])

    def test_old_commands_in_batch_cannot_override_fresh_post_brake_press(self):
        n = self.parked_after_step()
        self.b.advance(.021)
        self.guard.tick([dict(op="pulse", stamp=self.guard.serial, dir="forward", speed=.03),
                         dict(op="pulse", stamp=self.guard.braked_stamp, dir="right", speed=.03)])
        self.assertNotIn(("drive", 0, -.03, 0), self.b.sent[n:])
        self.assertNotIn(("brake", False), self.b.sent[n:])

    def test_older_post_brake_stamp_cannot_override_newer_direction(self):
        n = self.parked_after_step()
        previous = self.guard.serial
        for _ in range(6):
            self.pulse()
        self.assertGreater(self.guard.serial,previous)
        self.b.advance(.021)
        self.guard.tick([dict(op="pulse", stamp=self.guard.serial, dir="forward", speed=.03),
                         dict(op="pulse", stamp=previous, dir="right", speed=.03)])
        self.assertNotIn(("drive", 0, -.03, 0), self.b.sent[n:])
        self.assertNotIn(("brake", False), self.b.sent[n:])

    def test_parked_chassis_can_start_a_distinct_new_distance_step(self):
        n = self.parked_after_step()
        with patch.object(guard, "DistanceStep", DistanceStep):
            self.command("step", dir="left", mm=50, speed=.06)
        self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIn(("brake", False), self.b.sent[n:])
        self.assertGreater([m[2] for m in self.b.sent[n:] if m[0]=="drive"][-1], 0.)

    def test_continued_slow_drift_after_braking_does_not_count_as_rest(self):
        n = self.parked_after_step()
        self.b.fb["chassis"]["vx"] = .0024
        for _ in range(30):
            self.pulse()
        self.assert_paused()
        self.assertTrue(any("漂移" in m.get("message", "") for m in self.out))
        self.b.fb["chassis"]["vx"] = 0.
        for _ in range(15):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.paused)
        self.assertNotIn(("brake", False), self.b.sent[n:])
        self.assertFalse(any(m[0]=="drive" and any(m[1:]) for m in self.b.sent[n:]))

    def test_slow_drift_during_a_jog_holds_once_and_never_continues_the_old_jog(self):
        self.arm()
        self.command("pause")
        for _ in range(14):
            self.pulse()
        self.command("jog",arm="left",joint=1,delta=5)
        self.b.fb["chassis"]["vy"] = .0024
        for _ in range(13):
            self.pulse()
        self.assert_paused()
        n = len(self.b.sent)
        self.b.fb["chassis"]["vy"] = 0.
        for _ in range(25):
            self.pulse()
        self.assertTrue(self.guard.enabled)
        self.assertIsNone(self.guard.paused)
        self.assertIsNone(self.guard.jog)
        holds = [msg for msg in self.b.sent[n:] if msg[0]=="arm"]
        self.assertTrue(holds)
        self.assertTrue(all(msg[3]==.08 and msg[2]==holds[0][2] for msg in holds))
        self.assertNotIn(("brake",False), self.b.sent[n:])

    def test_step_clock_drift_disarms_and_brakes(self):
        self.b.chassis_clock = False
        self.b.fb["chassis"]["stamp_s"] = 600.
        self.arm()
        with patch.object(guard, "DistanceStep", DistanceStep):
            self.command("step", dir="forward", mm=300, speed=.1)
            for i in range(1, 16):
                self.b.fb["chassis"]["stamp_s"] += .016
                self.pulse()
                if not self.guard.enabled:
                    break
        self.assert_released()
        self.assertIn("时钟", self.out[-1]["message"])

    def test_step_rejects_bad_input(self):
        for direction, mm, speed in [
            ("left", 9, 0.03), ("back", 301, 0.03), ("right", 30.5, 0.03),
            ("forward", 300, 0.2), ("turn_right", 20, 0.06),
        ]:
            self.command("arm")
            self.command("step", dir=direction, mm=mm, speed=speed)
            self.assertFalse(self.guard.enabled)
            self.guard.tick()
        guard.DistanceStep.assert_not_called()

    def test_step_is_exclusive_with_manual_drive(self):
        self.arm()
        self.command("step", dir="left", mm=40, speed=0.03)
        self.pulse("forward")
        self.assert_released()
        self.assertIsNone(self.guard.step)
        self.assertNotIn(("drive", 0.03, 0, 0), self.b.sent)

    def test_step_is_exclusive_with_ee(self):
        self.arm()
        self.command("step", dir="left", mm=40, speed=0.03)
        self.command("ee", arm="left", axis="x", mm=3)
        self.assert_released()
        self.ik.solve.assert_not_called()

    def test_step_validates_command_even_after_planner(self):
        for v in [(0, 0.04, 0), (0, -0.02, 0), (0.01, 0.02, 0), (0, 0, 0.01), (0, math.nan, 0)]:
            self.step.update.return_value = v
            self.command("arm")
            self.command("step", dir="left", mm=40, speed=0.03)
            self.pulse()
            self.assertFalse(self.guard.enabled)
            self.assertNotIn(("drive", *v), self.b.sent)
            self.guard.tick()

    def test_step_planner_failure_safely_disarms(self):
        self.arm()
        self.command("step", dir="left", mm=40, speed=0.03)
        self.step.update.side_effect = ValueError("反馈失效")
        self.pulse()
        self.assert_released()
        self.assertEqual(self.out[-1]["message"], "反馈失效")

    def test_step_requires_fresh_chassis(self):
        self.arm()
        self.command("step", dir="left", mm=40, speed=0.03)
        self.b.ros["feedback_age_s"]["chassis"] = 0.18
        self.pulse()
        self.assert_released()
        self.step.update.assert_not_called()


if __name__ == "__main__":
    unittest.main()
