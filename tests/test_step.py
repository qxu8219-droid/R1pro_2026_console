"""Exercise distance control against simulated measured speeds, never a robot."""
import unittest
from bridge.step import DistanceStep


def sample(vx=0., vy=0., wz=0., age=0., stamp=None):
    chassis = dict(vx=vx, vy=vy, wz=wz)
    if stamp is not None:
        chassis["stamp_s"] = stamp
    return dict(data=dict(ros=dict(feedback_age_s={"chassis": age}), feedback=dict(chassis=chassis)))


class DistanceTests(unittest.TestCase):
    def test_all_directions_and_distances_have_bounded_acceleration_and_stop(self):
        for direction, axis, sign in [('forward',0,1), ('back',0,-1), ('left',1,1), ('right',1,-1)]:
            for mm, speed in [(10,.03),(10,.1),(50,.06),(300,.1),(300,.03)]:
                with self.subTest(direction=direction, mm=mm,speed=speed):
                    step = DistanceStep(direction, mm, speed, sample(), 1.)
                    actual = [0.,0.,0.]
                    distance = command = 0.
                    for i in range(1, 901):
                        out = step.update(sample(*actual), 1.+i*.02)
                        self.assertEqual(out[2], 0.)
                        self.assertEqual(out[1-axis], 0.)
                        self.assertGreaterEqual(out[axis]*sign, 0)
                        self.assertLessEqual(abs(out[axis]), speed)
                        self.assertLessEqual(abs(out[axis] - command), .0041)
                        command = out[axis]
                        # Model sensor/drive lag, not perfect command tracking.
                        actual[axis] += (command-actual[axis])*.35
                        distance += sign*actual[axis]*20
                        if step.done:
                            break
                    self.assertTrue(step.done)
                    self.assertAlmostEqual(distance, mm, delta=2)
                    self.assertAlmostEqual(step.traveled_mm, distance, delta=.2)
                    self.assertEqual(step.progress,1.)
                    self.assertEqual(out,(0.,0.,0.))

    def test_limits_and_stale_feedback(self):
        for args in [('turn_left',50,.06), ('left',0,.06),('back',9,.06),
                     ('back',301,.06),('left',10.5,.06),('left',10,.2)]:
            with self.assertRaises(ValueError):
                DistanceStep(*args,sample(),1.)
        for bad in [sample(vx=.03),sample(age=.11),sample(age=float('nan')),sample(stamp=0.)]:
            with self.assertRaises(ValueError):
                DistanceStep('left',50,.06,bad,1.)
        s=DistanceStep('left',50,.06,sample(),1.)
        with self.assertRaises(ValueError):
            s.update(sample(age=.18),1.02)

    def test_stall_brakes_without_completing_or_retrying_the_distance(self):
        step=DistanceStep('forward',50,.06,sample(),1.)
        for i in range(1,100):
            command = step.update(sample(),1+i*.02)
            if i >= 63:
                self.assertEqual(command, (0., 0., 0.))
        self.assertTrue(step.done)
        self.assertIn('无进展',step.warning)
        self.assertEqual(step.progress,0.)
        self.assertEqual(step.traveled_mm,0.)

    def test_frozen_stamps_are_not_stationary_evidence(self):
        step=DistanceStep('forward',50,.06,sample(stamp=10.),1.)
        with self.assertRaises(ValueError):
            for i in range(1,10):
                step.update(sample(vx=.03,stamp=10.),1+i*.02)
        self.assertEqual(step.traveled_mm,0.)

    def test_distance_error_while_coasting_or_already_stopped_is_incomplete(self):
        for direction, axis, sign in [('forward',0,1), ('back',0,-1), ('left',1,1), ('right',1,-1)]:
            for extra in (3.5, 4.5):
                with self.subTest(direction=direction, extra=extra):
                    step = DistanceStep(direction, 50, .06, sample(), 1.)
                    # Integral of the measured speed, including deceleration.
                    n = int((50+extra) / .02 / 60) + 1
                    v = [0., 0., 0.]
                    v[axis] = sign*(50+extra)/(n*20)
                    for i in range(1, n+21):
                        cmd = step.update(sample(*v) if i <= n else sample(), 1.+i*.02)
                        if step.stopping:
                            self.assertEqual(cmd,(0.,0.,0.))
                        if step.done:
                            break
                    self.assertTrue(step.done)
                    self.assertIn("范围",step.warning)
                    self.assertLess(step.progress,1.)
                    self.assertAlmostEqual(step.traveled_mm,50+extra)

    def test_timed_out_slow_progress_ends_once_stationary(self):
        step = DistanceStep("forward", 50, .06, sample(), 1.)
        for i in range(1,230):
            now = 1.+i*.02
            command = step.update(sample(vx=.004 if now < step.deadline else 0.), now)
            if now >= step.deadline:
                self.assertEqual(command, (0.,0.,0.))
        self.assertTrue(step.done)
        self.assertIn("超时",step.warning)
        self.assertLess(step.progress, .5)

    def test_medium_speed_decelerates_before_lagging_drive_can_coast_past_goal(self):
        for mm in (10, 50, 100, 300):
            for lag in (7, 9, 12):
                with self.subTest(mm=mm, lag=lag):
                    step = DistanceStep("forward", mm, .06, sample(), 1.)
                    pending = [0.] * lag
                    v = 0.
                    for i in range(1, 601):
                        command = step.update(sample(vx=v), 1.+i*.02)
                        pending.append(command[0])
                        v += (pending.pop(0)-v) / 3
                        if step.done:
                            break
                    self.assertTrue(step.done)
                    self.assertFalse(step.warning)
                    self.assertAlmostEqual(step.traveled_mm, mm, delta=3.)

    def test_cumulative_cross_track_deviation_commands_only_zero_until_rest(self):
        step = DistanceStep("forward", 100, .06, sample(), 1.)
        for i in range(1, 19):
            step.update(sample(vx=.03, vy=.02), 1.+i*.02)
            if step.warning:
                break
        self.assertIn("偏离路径", step.warning)
        for j in range(1, 18):
            self.assertEqual(step.update(sample(), 1.+(i+j)*.02), (0.,0.,0.))
        self.assertTrue(step.done)
        self.assertLess(step.progress, 1.)

    def test_device_clock_rate_must_track_elapsed_receipt_time(self):
        for rate in (.8, 1.2):
            with self.subTest(rate=rate):
                step = DistanceStep('forward', 300, .1, sample(stamp=600.), 1.)
                with self.assertRaisesRegex(ValueError, '时钟'):
                    for i in range(1, 16):
                        step.update(sample(vx=.03, stamp=600. + rate*i*.02), 1. + i*.02)
                self.assertFalse(step.done)

    def test_timestamp_jitter_and_repeated_snapshots_use_sample_receipt_time(self):
        step = DistanceStep('forward', 300, .1, sample(stamp=600.), 1.)
        for i in range(1, 26):
            # The control loop sometimes reads a 60 ms old sample twice.
            received = i*.08
            frame = 600. + received + (.003 if i % 2 else 0.)
            step.update(sample(vx=.03, stamp=frame), 1. + received)
            step.update(sample(vx=.03, stamp=frame, age=.06), 1. + received + .06)
        self.assertAlmostEqual(step.traveled_mm, 59., delta=.3)

    def test_faults_stop_instead_of_reversing(self):
        for velocity in [(-.04,0,0),(0,.05,0),(0,0,.14),(.4,0,0),(float('nan'),0,0)]:
            s=DistanceStep('forward',50,.06,sample(),1.)
            with self.assertRaises(ValueError):
                for i in range(1,15):
                    s.update(sample(*velocity),1+i*.02)
        s=DistanceStep('forward',10,.06,sample(),1.)
        with self.assertRaisesRegex(ValueError,'超'):
            for i in range(1,25):
                s.update(sample(vx=.05),1+i*.02)
        s=DistanceStep('forward',100,.06,sample(),1.)
        with self.assertRaises(ValueError):
            s.update(sample(vx=.03),1.15)
