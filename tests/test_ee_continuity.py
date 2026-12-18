"""Offline end-to-end tests with a synthetic URDF and a fixed servo offset."""
import math
import unittest
from unittest.mock import Mock, patch

from bridge import guard
from test_guard import FakeROS, InlinePlanner
from test_kinematics import START, fixture, load, np


@unittest.skipIf(np is None, "IK requires NumPy")
class ContinuityTests(unittest.TestCase):
    def test_large_joint_travel_is_time_scaled_and_can_settle_after_jitter(self):
        ik = load(fixture())
        for q, axis, mm, period, speed in [
            (START[:3]+[-.20]+START[4:], "x", -5, .020, 7.5),
            ([.395,1.425,.03,.153,-.379,.497,-.164], "z", -20, .022, 7.5),
            ([.395,1.425,.03,.153,-.379,.497,-.164], "z", -20, .022, 30),
            (START, "x", 200, .020, 7.5),
            (START, "x", 200, .020, 15),
            (START, "x", 200, .020, 30),
            (START, "z", -100, .020, 15),
            (START, "y", -200, .020, 7.5),
            (START, "y", -200, .020, 15),
            (START, "y", -200, .020, 30),
        ]:
            with self.subTest(axis=axis, mm=mm, period=period, speed=speed):
                b, events = FakeROS(), []
                with patch.object(guard, "ArmKinematics", return_value=ik):
                    g = guard.Guard(b, "R1PRO", "2.4.0", events.append, lambda:b.now, b.advance, Mock(),
                                    executor=InlinePlanner())
                b.fb["arm_left"]["pos"] = q.copy()
                origin = ik.tip_position("left", q, b.sample["torso"])
                b.fb["ee_left"]["pos"] = origin.copy()
                g.tick()
                g.tick([dict(op="arm", stamp=g.serial)])
                g.tick([dict(op="ee", arm="left", axis=axis, mm=mm, speed_mm_s=speed, stamp=g.serial)])
                job = g.jog
                self.assertIsNotNone(job, events[-1].get("message"))
                self.assertGreater(guard.separation(q,job.target),math.radians(5))
                self.assertGreaterEqual(job.duration, 2.1875 * abs(mm) / speed)
                if abs(mm) == 200:
                    self.assertAlmostEqual(job.duration, {7.5:58.333, 15:29.167, 30:14.583}[speed], places=3)
                # The long reverse move follows the command four ticks (80 ms) later.
                lag = [q] * (3 if mm == -200 else 0)
                for _ in range(math.ceil(job.duration / guard.PERIOD) + 40):
                    b.advance(period)
                    lag.append(job.last.copy())
                    measured = lag.pop(0)
                    b.fb["arm_left"]["pos"] = measured
                    b.fb["ee_left"]["pos"] = ik.tip_position("left",measured,b.sample["torso"])
                    g.tick([dict(op="pulse", stamp=g.serial, dir="stop", speed=.03)])
                    if g.jog is None:
                        break
                self.assertTrue(g.enabled)
                self.assertEqual(g.completed["ee_step"]["status"], "done")
                self.assertEqual(g.completed["ee_step"]["speed_mm_s"], speed)
                self.assertAlmostEqual(g.completed["ee_step"]["displacement_mm"],mm,delta=.05)
                history = [q]*4 + [m[2] for m in b.sent if m[0]=="arm"]
                self.assertEqual(history[4], q)
                for order, limit in enumerate((guard.JOG_SPEED, guard.JOG_ACCEL, guard.JOG_JERK), 1):
                    self.assertLessEqual(np.max(abs(np.diff(history,n=order,axis=0)))/period**order,limit+1e-8)

    def test_repeated_xyz_steps_start_at_servo_reference_without_accumulating_offset(self):
        ik = load(fixture())
        for side in ("left", "right"):
            b, events = FakeROS(), []
            with patch.object(guard, "ArmKinematics", return_value=ik):
                g = guard.Guard(b, "R1PRO", "2.4.0", events.append, lambda: b.now, b.advance, Mock(),
                                executor=InlinePlanner())
            b.fixed_reference = True
            b.sample["torso"] = [.12, .27, -.38, .51]
            q = START.copy()
            if side == "right":
                q[1] = -.12
            ref = q.copy()
            ref[3] += .002
            bias = np.subtract(ref, q)

            def update():
                b.sample["arm_reference"] = {side: dict(pos=ref.copy(), stamp=b.now, age=.005, skew_ms=2.)}
                b.fb["arm_"+side]["pos"] = q.copy()
                b.fb["ee_"+side]["pos"] = ik.tip_position(side, q, b.sample["torso"])

            def send(op, **fields):
                g.tick([dict(op=op, stamp=g.serial, **fields)])
                self.assertTrue(g.enabled, events[-1].get("message"))

            update()
            g.tick()
            send("arm")
            for axis in "zxy":
                for mm in (5, -5):
                    start = b.fb["ee_"+side]["pos"].copy()
                    previous = ref.copy()
                    send("ee", arm=side, axis=axis, mm=mm, speed_mm_s=7.5)
                    job = g.jog
                    self.assertIsNotNone(job, events[-1].get("message"))
                    history = [previous] * 4
                    for i in range(180):
                        b.advance(.0201)
                        update()
                        send("pulse", dir="stop", speed=.03)
                        ref = job.last.copy()
                        history.append(ref)
                        if i == 0:
                            self.assertEqual(ref, previous)
                        # This idealized drive has constant static error, not
                        # a model of gravity, backlash or varying payloads.
                        q = np.subtract(ref, bias).tolist()
                        if g.jog is None:
                            break
                    self.assertEqual(g.completed["ee_step"]["status"], "done")
                    update()
                    actual = np.subtract(b.fb["ee_"+side]["pos"], start)
                    desired = np.eye(3)["xyz".index(axis)] * (mm/1000.)
                    self.assertLess(math.dist(actual, desired), .00005)
                    for order, limit in enumerate((guard.JOG_SPEED, guard.JOG_ACCEL, guard.JOG_JERK), 1):
                        peak = np.max(abs(np.diff(history, n=order, axis=0))) / .02**order
                        self.assertLessEqual(peak, limit + 1e-8)
                    count = sum(m[0]=="arm" for m in b.sent)
                    for _ in range(8):
                        b.advance(.0201)
                        update()
                        send("pulse", dir="stop", speed=.03)
                    self.assertEqual(sum(m[0]=="arm" for m in b.sent), count)
            self.assertNotIn(("brake", True), b.sent)
