"""Offline end-to-end tests with a synthetic URDF and a fixed servo offset."""
import math
import unittest
from unittest.mock import Mock, patch

from bridge import guard
from test_guard import FakeROS
from test_kinematics import START, fixture, load, np


@unittest.skipIf(np is None, "IK requires NumPy")
class ContinuityTests(unittest.TestCase):
    def test_repeated_xyz_steps_start_at_servo_reference_without_accumulating_offset(self):
        ik = load(fixture())
        for side in ("left", "right"):
            b, events = FakeROS(), []
            with patch.object(guard, "ArmKinematics", return_value=ik):
                g = guard.Guard(b, "R1PRO", "2.4.0", events.append, lambda: b.now, b.advance, Mock())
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
                    send("ee", arm=side, axis=axis, mm=mm)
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
