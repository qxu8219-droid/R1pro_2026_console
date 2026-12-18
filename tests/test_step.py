"""Exercise distance control against simulated measured speeds, never a robot."""
import unittest
from bridge.step import DistanceStep, ParkedDrift, PauseBrake


def sample(vx=0., vy=0., wz=0., age=0., stamp=None):
    chassis = dict(vx=vx, vy=vy, wz=wz)
    if stamp is not None:
        chassis["stamp_s"] = stamp
    return dict(data=dict(ros=dict(feedback_age_s={"chassis": age}), feedback=dict(chassis=chassis)))


class PauseBrakeTests(unittest.TestCase):
    """The monitor only observes telemetry. All device and receipt times are simulated."""

    def frame(self, t, vx=0., vy=0., wz=0., age=0., *, local=None):
        self.seq = getattr(self, "seq", 0) + 1
        msg = sample(vx, vy, wz, age=age, stamp=600. + t)
        received = 1. + (t if local is None else local) - age
        msg["frames"] = {"chassis": self.seq}
        msg["chassis_history"] = ((self.seq, 600. + t, (vx, vy, wz), received),)
        return msg

    def parked(self):
        monitor = PauseBrake(self.frame(0.), 1.)
        for i in range(1, 13):
            t = i * .02
            fresh_stop = monitor.check_parked(self.frame(t), 1. + t)
            if t < .18:
                self.assertFalse(fresh_stop)
        self.assertTrue(fresh_stop)
        self.assertTrue(monitor.parked)
        return monitor

    def test_coasting_translation_and_rotation_need_new_still_samples(self):
        for velocity in ((.10, 0., 0.), (-.1, 0., 0.), (0., .06, 0.), (0., -.10, 0.),
                         (0., 0., .30), (0., 0., -.30), (0., 0., 0.)):
            with self.subTest(velocity=velocity):
                initial = self.frame(0., *velocity)
                monitor = PauseBrake(initial, 1.)
                self.assertFalse(monitor.check_parked(initial, 1.))
                for i in range(1, 20):
                    t = i * .02
                    measured = [v * max(0., 1 - i/5) for v in velocity]
                    confirmed = monitor.check_parked(self.frame(t, *measured), 1.+t)
                    if any(velocity) and i < 13:
                        self.assertFalse(confirmed)
                self.assertTrue(confirmed)
                self.assertTrue(monitor.parked)

    def test_no_missing_or_invalid_sensor_clock_or_velocity(self):
        for bad in (sample(), sample(stamp=0.), sample(stamp=-1.), sample(stamp=float("inf")),
                    sample(vx=float("nan"), stamp=1.), sample(wz=True, stamp=1.),
                    sample(age=.1, stamp=1.), sample(age=-.01, stamp=1.),
                    sample(vx=.5, stamp=1.), sample(wz=1., stamp=1.)):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                PauseBrake(bad, 1.)

    def test_snapshot_delay_counts_against_freshness(self):
        monitor = self.parked()
        stale = self.frame(.26, age=.085, local=.24)
        stale["captured_at"] = 1.24
        with self.assertRaises(ValueError):
            monitor.check_parked(stale, 1.26)

    def test_duplicate_frame_cannot_release_or_count_as_new_rest(self):
        monitor = self.parked()
        self.assertFalse(monitor.check_parked(self.frame(.24, age=.02, local=.26), 1.26))
        self.assertTrue(monitor.check_parked(self.frame(.28), 1.28))
        with self.assertRaises(ValueError):
            monitor.check_parked(self.frame(.28, vx=.001, age=.02, local=.30), 1.30)

    def test_new_device_stamp_cannot_reuse_an_older_receipt(self):
        monitor = self.parked()
        with self.assertRaises(ValueError):
            monitor.check_parked(self.frame(.26, age=.02), 1.26)
        self.assertFalse(monitor.parked)
        with self.assertRaises(ValueError):
            monitor.check_parked(self.frame(.28), 1.28)

    def test_source_and_receive_windows_both_have_to_cover_standstill(self):
        for delayed in ("source", "receipt"):
            monitor = PauseBrake(self.frame(0.), 1.)
            # At 200 ms one frame history still covers just 157.5 ms.
            for i in range(1, 11):
                now = i * .02
                delay = .025 * i / 10
                msg = (self.frame(now-delay, local=now) if delayed == "source"
                       else self.frame(now, age=delay))
                self.assertFalse(monitor.check_parked(msg, 1.+now))

    def test_frozen_rollback_scheduling_gap_and_clock_skew_fail_closed(self):
        for readings in (
            [(.24, .26), (.24, .28), (.24, .30)],
            [(.23, .26)], [(.36, .36)], [(.33, .26)],
            [(.24 + i*.016, .24 + i*.02) for i in range(1, 14)],
        ):
            monitor = self.parked()
            with self.subTest(readings=readings), self.assertRaises(ValueError):
                for stamp, now in readings:
                    monitor.check_parked(self.frame(stamp, local=now), 1.+now)
            self.assertFalse(monitor.parked)

    def test_initial_motion_waits_for_rest_without_tripping(self):
        for axis in range(3):
            v = [0., 0., 0.]
            v[axis] = -.01
            monitor = PauseBrake(self.frame(0., *v), 1.)
            for i in range(1, 61):
                self.assertFalse(monitor.check_parked(self.frame(i*.02, *v), 1.+i*.02))
            self.assertFalse(monitor.parked)
            for i in range(61, 76):
                confirmed = monitor.check_parked(self.frame(i*.02), 1.+i*.02)
            self.assertTrue(confirmed)
            self.assertTrue(monitor.parked)

    def test_unconfirmed_creep_never_counts_as_rest_or_trips(self):
        monitor = PauseBrake(self.frame(0., vx=.0045), 1.)
        for i in range(1, 60):
            t = i*.02
            self.assertFalse(monitor.check_parked(self.frame(t, vx=.0045), 1.+t))
        self.assertFalse(monitor.parked)

    def test_parked_monitor_remains_live_and_rejects_resumed_motion(self):
        for velocity in ((.005, 0., 0.), (0., -.006, 0.), (0., 0., .007)):
            monitor = self.parked()
            for i in range(13, 61):
                self.assertTrue(monitor.check_parked(self.frame(i*.02), 1.+i*.02))
            with self.assertRaises(ValueError):
                monitor.check_parked(self.frame(1.22, *velocity), 2.22)
            self.assertFalse(monitor.parked)

    def test_parked_creep_on_either_axis_and_slow_rotation_are_detected(self):
        for velocity in ((.0024, 0., 0.), (0., -.0024, 0.), (0., 0., .004)):
            monitor = self.parked()
            with self.subTest(velocity=velocity), self.assertRaisesRegex(ValueError, "移动|漂移"):
                for i in range(13, 101):
                    monitor.check_parked(self.frame(i*.02, *velocity), 1.+i*.02)

    def test_parked_drift_reports_integrated_distance_rotation_and_time(self):
        for velocity in ((.00005, 0., 0.), (0., 0., -.0005)):
            monitor = self.parked()
            with self.subTest(velocity=velocity), self.assertRaisesRegex(
                    ParkedDrift, r"制动后底盘发生漂移.*mm.*rad.*s"):
                for i in range(13, 600):
                    monitor.check_parked(self.frame(i*.02, *velocity), 1.+i*.02)
            self.assertTrue(monitor.failed)
            self.assertFalse(monitor.parked)

    def history_frame(self, i, *rows):
        stamp, v = rows[-1]
        msg = sample(*v, stamp=600.+stamp)
        msg["frames"] = {"chassis": i}
        msg["chassis_history"] = tuple((j, 600.+t, v, 1.+t) for j, (t, v) in
                                       enumerate(rows, i-len(rows)+1))
        return msg

    def parked_history(self):
        zero = (0., 0., 0.)
        monitor = PauseBrake(self.history_frame(0, (0., zero)), 1.)
        for i in range(1, 13):
            monitor.check_parked(self.history_frame(i, (i*.02, zero)), 1.+i*.02)
        self.assertTrue(monitor.parked)
        return monitor

    def test_parked_history_rejects_missing_samples_and_intermediate_faults(self):
        zero = (0., 0., 0.)
        for bad in (self.history_frame(14, (.26, zero)),
                    self.history_frame(14, (.23, zero), (.26, zero)),
                    self.history_frame(14, (.25, (.005, 0., 0.)), (.26, zero))):
            monitor = self.parked_history()
            with self.subTest(bad=bad), self.assertRaises(ValueError) as error:
                monitor.check_parked(bad, 1.26)
            self.assertIs(type(error.exception), ValueError)
            self.assertTrue(monitor.failed)

    def test_monitor_requires_history_and_matching_latest_frame_from_start(self):
        for key in ("frames", "chassis_history"):
            msg = self.frame(0.)
            del msg[key]
            with self.subTest(key=key), self.assertRaises(ValueError):
                PauseBrake(msg, 1.)
        msg = self.frame(0.)
        msg["frames"]["chassis"] += 1
        with self.assertRaises(ValueError):
            PauseBrake(msg, 1.)

    def stopped_step(self, direction, velocity, skew=0.):
        step = DistanceStep(direction, 50, .06, self.frame(0.), 1.)
        step.deadline = 1.01
        step.yaw = .3
        for i in range(1, 20):
            t = i*.02
            msg = self.frame(t+skew, *velocity, local=t)
            step.update(msg, 1.+t)
            if step.done:
                return PauseBrake.from_step(step, msg, 1.+t), t
        self.fail("step must finish under brake")

    def test_step_transfer_preserves_rest_displacement_and_rotated_direction(self):
        velocity = (.002, -.001, 0.)
        for direction in ("forward", "back", "left", "right"):
            with self.subTest(direction=direction):
                monitor, t = self.stopped_step(direction, velocity)
                self.assertAlmostEqual(monitor.x, velocity[0]*(t-.02))
                self.assertAlmostEqual(monitor.y, velocity[1]*(t-.02))
                self.assertAlmostEqual(monitor.yaw, 0.)
                with self.assertRaises(ParkedDrift):
                    for j in (1, 2):
                        monitor.check_parked(self.frame(t+j*.02, *velocity), 1.+t+j*.02)

    def test_step_transfer_keeps_source_clock_and_checks_every_braked_sample(self):
        zero = (0., 0., 0.)
        monitor, t = self.stopped_step("left", zero, .025)
        with self.assertRaisesRegex(ValueError, "时钟"):
            monitor.check_parked(self.frame(t+.02+.035, local=t+.02), 1.+t+.02)
        monitor, t = self.stopped_step("back", zero)
        batch = self.history_frame(monitor.frame+2, (t+.01, (.007, 0., 0.)), (t+.02, zero))
        with self.assertRaisesRegex(ValueError, "再次移动"):
            monitor.check_parked(batch, 1.+t+.02)

    def test_repeated_source_stamp_cannot_release_brake_or_extend_watchdog(self):
        monitor = self.parked_history()
        zero = (0., 0., 0.)
        repeated = self.history_frame(13, (.24, zero))
        repeated["chassis_history"] = ((13, 600.24, zero, 1.26),)
        for i in range(4):
            repeated["data"]["ros"]["feedback_age_s"]["chassis"] = .02*i
            self.assertFalse(monitor.check_parked(repeated, 1.26+.02*i))
        with self.assertRaises(ValueError):
            monitor.check_parked(self.history_frame(14, (.35, zero)), 1.35)

    def test_intermediate_drift_cannot_mask_a_later_motion_fault(self):
        creep = (.0024, 0., 0.)
        for last in (creep, (.006, 0., 0.)):
            monitor = self.parked_history()
            for i in range(13, 23):
                monitor.check_parked(self.history_frame(i, (i*.02, creep)), 1.+i*.02)
            with self.subTest(last=last), self.assertRaises(ValueError) as error:
                monitor.check_parked(self.history_frame(24, (.46, creep), (.48, last)), 1.48)
            self.assertIs(type(error.exception), ParkedDrift if last == creep else ValueError)
            self.assertTrue(monitor.failed)

    def test_recheck_requires_continuous_zero_across_all_received_samples(self):
        zero, creep = (0., 0., 0.), (.00001, 0., 0.)
        monitor = PauseBrake(self.history_frame(0, (0., creep)), 1., recheck=True)
        for i in range(2, 62, 2):
            batch = self.history_frame(i, ((i-1)*.01, creep), (i*.01, zero))
            self.assertFalse(monitor.check_parked(batch, 1.+i*.01))
        for i in range(61, 81):
            confirmed = monitor.check_parked(self.history_frame(i, (i*.01, zero)), 1.+i*.01)
        self.assertTrue(confirmed)
        monitor.recheck = False
        with self.assertRaises(ParkedDrift):
            for i in range(81, 120):
                monitor.check_parked(self.history_frame(i, (i*.01, (.0024, 0., 0.))), 1.+i*.01)

    def test_recheck_revokes_stillness_on_late_creep_before_guard_resumes(self):
        zero = (0., 0., 0.)
        monitor = PauseBrake(self.history_frame(0, (0., zero)), 1., recheck=True)
        for i in range(1, 10):
            self.assertFalse(monitor.check_parked(self.history_frame(i, (i*.02, zero)), 1.+i*.02))
        # The first frame of this batch can complete the full zero interval.
        batch = self.history_frame(11, (.20, zero), (.21, (.002, 0., 0.)))
        self.assertFalse(monitor.check_parked(batch, 1.21))
        self.assertFalse(monitor.parked)
        self.assertFalse(monitor.check_parked(self.history_frame(12, (.22, zero)), 1.22))

    def test_recheck_refuses_movement_even_before_standstill(self):
        for key in range(3):
            v = [0.] * 3
            v[key] = -.005
            with self.subTest(key=key), self.assertRaises(ValueError):
                PauseBrake(self.frame(0., *v), 1., recheck=True)
            monitor = PauseBrake(self.frame(0.), 1., recheck=True)
            with self.subTest(key=key), self.assertRaises(ValueError):
                monitor.check_parked(self.frame(.02, *v), 1.02)


class DistanceTests(unittest.TestCase):
    def test_all_directions_and_distances_have_bounded_acceleration_and_stop(self):
        for direction, axis, sign in [('forward',0,1), ('back',0,-1), ('left',1,1), ('right',1,-1)]:
            for mm, speed in [(10,.03),(10,.1),(50,.06),(300,.1),(300,.03)]:
                with self.subTest(direction=direction, mm=mm,speed=speed):
                    step = DistanceStep(direction, mm, speed, sample(stamp=1.), 1.)
                    actual = [0.,0.,0.]
                    distance = command = 0.
                    for i in range(1, 901):
                        out = step.update(sample(*actual, stamp=1.+i*.02), 1.+i*.02)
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
                DistanceStep(*args,sample(stamp=1.),1.)
        for bad in [sample(),sample(vx=.03,stamp=1.),sample(age=.11,stamp=1.),sample(age=float('nan'),stamp=1.),sample(stamp=0.)]:
            with self.assertRaises(ValueError):
                DistanceStep('left',50,.06,bad,1.)
        s=DistanceStep('left',50,.06,sample(stamp=1.),1.)
        with self.assertRaises(ValueError):
            s.update(sample(age=.18,stamp=1.02),1.02)

    def test_stall_brakes_without_completing_or_retrying_the_distance(self):
        step=DistanceStep('forward',50,.06,sample(stamp=1.),1.)
        for i in range(1,100):
            command = step.update(sample(stamp=1+i*.02),1+i*.02)
            if i >= 63:
                self.assertEqual(command, (0., 0., 0.))
        self.assertTrue(step.done)
        self.assertIn('无进展',step.warning)
        self.assertEqual(step.progress,0.)
        self.assertEqual(step.traveled_mm,0.)

    def test_settling_inside_distance_tolerance_takes_priority_over_stall_and_timeout(self):
        for direction,axis,sign in (("back",0,-1), ("forward",0,1), ("left",1,1), ("right",1,-1)):
            for speed in (.03,.06,.1):
                step = DistanceStep(direction,100,speed,sample(stamp=1.),1.)
                step.traveled_mm = step.marker = 98.
                step.last_advance = -.3
                step.deadline = 1.06
                for i in range(1,21):
                    v = [0.,0.,0.]
                    v[axis] = sign*.006 if i <= 6 else 0.
                    self.assertEqual(step.update(sample(*v, stamp=1.+.02*i),1.+.02*i),(0.,0.,0.))
                    if i < 14:
                        self.assertFalse(step.done)
                self.assertTrue(step.done)
                self.assertFalse(step.warning)
                self.assertAlmostEqual(step.traveled_mm,98.72)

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
                    step = DistanceStep(direction, 50, .06, sample(stamp=1.), 1.)
                    # Integral of the measured speed, including deceleration.
                    n = int((50+extra) / .02 / 60) + 1
                    v = [0., 0., 0.]
                    v[axis] = sign*(50+extra)/(n*20)
                    for i in range(1, n+21):
                        cmd = step.update(sample(*(v if i <= n else ()), stamp=1.+i*.02), 1.+i*.02)
                        if step.stopping:
                            self.assertEqual(cmd,(0.,0.,0.))
                        if step.done:
                            break
                    self.assertTrue(step.done)
                    self.assertIn("范围",step.warning)
                    self.assertLess(step.progress,1.)
                    self.assertAlmostEqual(step.traveled_mm,50+extra)

    def test_timed_out_slow_progress_ends_once_stationary(self):
        step = DistanceStep("forward", 50, .06, sample(stamp=1.), 1.)
        for i in range(1,230):
            now = 1.+i*.02
            command = step.update(sample(vx=.004 if now < step.deadline else 0., stamp=now), now)
            if now >= step.deadline:
                self.assertEqual(command, (0.,0.,0.))
        self.assertTrue(step.done)
        self.assertIn("超时",step.warning)
        self.assertLess(step.progress, .5)

    def test_medium_speed_decelerates_before_lagging_drive_can_coast_past_goal(self):
        for mm in (10, 50, 100, 300):
            for lag in (7, 9, 12):
                with self.subTest(mm=mm, lag=lag):
                    step = DistanceStep("forward", mm, .06, sample(stamp=1.), 1.)
                    pending = [0.] * lag
                    v = 0.
                    for i in range(1, 601):
                        command = step.update(sample(vx=v, stamp=1.+i*.02), 1.+i*.02)
                        pending.append(command[0])
                        v += (pending.pop(0)-v) / 3
                        if step.done:
                            break
                    self.assertTrue(step.done)
                    self.assertFalse(step.warning)
                    self.assertAlmostEqual(step.traveled_mm, mm, delta=3.)

    def test_cumulative_cross_track_deviation_commands_only_zero_until_rest(self):
        step = DistanceStep("forward", 100, .06, sample(stamp=1.), 1.)
        for i in range(1, 19):
            step.update(sample(vx=.03, vy=.02, stamp=1.+i*.02), 1.+i*.02)
            if step.warning:
                break
        self.assertIn("偏离路径", step.warning)
        for j in range(1, 18):
            self.assertEqual(step.update(sample(stamp=1.+(i+j)*.02), 1.+(i+j)*.02), (0.,0.,0.))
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

    def test_coasting_after_brake_waits_for_rest_without_raising(self):
        step = DistanceStep("forward", 50, .06, sample(stamp=1.), 1.)
        for i in range(1, 100):
            step.update(sample(vx=.06, stamp=1.+i*.02), 1.+i*.02)
            if step.warning:
                break
        self.assertIn("范围", step.warning)
        for j in range(i, i+60):
            self.assertEqual(step.update(sample(vx=.06, stamp=1.+j*.02), 1.+j*.02), (0., 0., 0.))
        self.assertTrue(step.stopping)
        self.assertFalse(step.done)
        for j in range(i+60, i+90):
            command = step.update(sample(stamp=1.+j*.02), 1.+j*.02)
            if step.done:
                break
        self.assertEqual(command, (0., 0., 0.))
        self.assertTrue(step.done)
        self.assertLess(step.progress, 1.)

    def test_faults_stop_instead_of_reversing(self):
        for velocity in [(-.04,0,0),(0,.05,0),(0,0,.14),(.4,0,0),(float('nan'),0,0)]:
            s=DistanceStep('forward',50,.06,sample(stamp=1.),1.)
            with self.assertRaises(ValueError):
                for i in range(1,15):
                    s.update(sample(*velocity, stamp=1+i*.02),1+i*.02)
        s=DistanceStep('forward',10,.06,sample(stamp=1.),1.)
        for i in range(1,25):
            command=s.update(sample(vx=.05, stamp=1+i*.02),1+i*.02)
            if s.warning:
                self.assertEqual(command,(0.,0.,0.))
        self.assertIn('超',s.warning)
        self.assertFalse(s.done)
        s=DistanceStep('forward',100,.06,sample(stamp=1.),1.)
        with self.assertRaises(ValueError):
            s.update(sample(vx=.03, stamp=1.15),1.15)
