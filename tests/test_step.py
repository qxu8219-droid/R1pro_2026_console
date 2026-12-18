"""Open-loop distance steps. All time is simulated."""
import unittest

from bridge.step import DistanceStep


def sample(vx=0.):
    return {"data": {"feedback": {"chassis": {"vx": vx, "vy": 0., "wz": 0.}}}}


def run(step, intervals=(), velocity=(0., 0., 0.)):
    issued = 0.
    intervals = iter(intervals)
    now = step.last_tick
    for _ in range(5000):
        period = next(intervals, .02)
        # The previous output was held throughout this interval.
        issued += abs(velocity[0] + velocity[1]) * period
        now += period
        velocity = step.update(sample(), now)
        if step.done:
            return issued, now - step.started
    raise AssertionError("step never finished")


class DistanceStepTests(unittest.TestCase):
    def test_short_first_tick_does_not_end_the_step_during_acceleration(self):
        step = DistanceStep("forward", 100, .06, 0.)
        first = step.update(sample(), .001)
        self.assertFalse(step.done)
        self.assertGreater(first[0], 0.)
        issued, _ = run(step, velocity=first)
        self.assertLess(abs(issued * 1000 - step.mm), 1.)

    def test_integrates_last_output_over_irregular_intervals(self):
        for intervals in ([.1] * 7, [.02] * 40 + [.4]):
            with self.subTest(intervals=intervals):
                step = DistanceStep("forward", 100, .1, 0.)
                issued, _ = run(step, intervals)
                self.assertLess(abs(issued * 1000 - step.mm), 1.)
                self.assertAlmostEqual(step.traveled, issued)

    def test_delay_past_target_ends_step_without_more_motion(self):
        step = DistanceStep("forward", 100, .1, 0.)
        intervals = [.02] * 40 + [1.2]
        issued, elapsed = run(step, intervals)
        self.assertGreater(issued * 1000, step.mm)
        self.assertAlmostEqual(elapsed, sum(intervals))
        self.assertAlmostEqual(step.traveled, issued)
        self.assertEqual(step.command, 0.)

    def test_issued_distance_matches_the_request(self):
        for direction, expected in (("forward", (0, 1)), ("back", (0, -1)), ("left", (1, 1)), ("right", (1, -1))):
            for mm in (10, 100, 300):
                with self.subTest(direction=direction, mm=mm):
                    step = DistanceStep(direction, mm, .03, 0.)
                    issued, elapsed = run(step)
                    self.assertLess(abs(issued * 1000 - mm), 1.)
                    axis, sign = expected
                    self.assertGreater(elapsed, mm / 30.)

    def test_speed_never_exceeds_the_selected_level_and_ramps(self):
        for speed in (.03, .06, .1):
            with self.subTest(speed=speed):
                step = DistanceStep("forward", 300, speed, 0.)
                peaks, previous, first = [], 0., None
                now = step.started
                for _ in range(2000):
                    now += .02
                    velocity = step.update(sample(), now)[0]
                    if first is None:
                        first = velocity
                    self.assertLessEqual(velocity, speed + 1e-12)
                    self.assertLessEqual(abs(velocity - previous), .18 * .02 + 1e-12)
                    previous = velocity
                    peaks.append(velocity)
                    if step.done:
                        break
                self.assertLess(first, speed / 10)
                self.assertAlmostEqual(max(peaks), speed, places=6)

    def test_feedback_only_changes_the_displayed_estimate(self):
        commanded = DistanceStep("forward", 100, .06, 0.)
        measured = DistanceStep("forward", 100, .06, 0.)
        now = 0.
        while not commanded.done:
            now += .02
            expected = commanded.update(sample(), now)
            actual = measured.update(sample(vx=-.2), now)
            self.assertEqual(actual, expected)
        self.assertLess(abs(commanded.traveled_mm), .01)
        self.assertLess(measured.traveled_mm, -200.)

    def test_invalid_request(self):
        for direction, mm, speed in (("up", 10, .03), ("forward", 0, .03), ("forward", 301, .03),
                                    ("forward", 10., .03), ("forward", 10, .05)):
            with self.subTest(direction=direction, mm=mm, speed=speed), self.assertRaises(ValueError):
                DistanceStep(direction, mm, speed, 0.)


if __name__ == "__main__":
    unittest.main()
