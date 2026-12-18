"""Synthetic frames and feedback only. No ROS discovery or robot access."""
import unittest
from fractions import Fraction
from types import SimpleNamespace as Msg
from unittest.mock import patch

try:
    import numpy as np
    import cv2
except ImportError:
    cv2 = None
try:
    import av
except ImportError:
    av = None

from bridge import capture

MS = 1_000_000
NOW = 8_000_000_000
SIZE = [64, 48]
SIZES = dict(head_left=SIZE, head_right=SIZE, wrist_left=SIZE, wrist_right=SIZE)


def message(offset, **fields):
    sec, ns = divmod(NOW + offset*MS, 1_000_000_000)
    return Msg(header=Msg(stamp=Msg(sec=sec, nanosec=ns)), **fields)


def jpeg(offset, color):
    image = np.full((48, 64, 3), color, np.uint8)
    return message(offset, format='jpeg', data=cv2.imencode('.jpg', image)[1].tobytes())


@unittest.skipUnless(cv2, "OpenCV unavailable")
class CaptureTests(unittest.TestCase):
    def window(self, skew=4, gap=(), moved='', speed=0., bad='', velocity=(), omitted='', sizes=SIZES):
        buf = capture._CaptureWindow(sizes)
        for t in range(-160, 1, 5):
            if t in gap:
                continue
            for key, n in [('left', 7), ('right', 7), ('torso', 4)]:
                # Distinguish the measured pose from the latest feedback.
                x = (.3 if key == 'left' else -.2) + (t+80)*.00001
                if key == moved and t == -65:
                    x += .002
                if key == bad and t == -65:
                    x = float('nan')
                buf.receive(key, message(t, position=[x]*n, velocity=velocity if key == 'left' else []), NOW)
            body = Msg(linear=Msg(x=speed, y=0.), angular=Msg(z=0.))
            buf.receive('chassis', message(t, twist=body), NOW)
        for key, stamp, color in [('head_left', -82, (12, 70, 175)), ('head_right', -82+skew, 44),
                                  ('wrist_left', -85, 66), ('wrist_right', -75, 88)]:
            if key != omitted:
                buf.receive(key, jpeg(stamp, color), NOW)
        return buf

    def test_four_views_and_pose_at_exposure_not_at_poll_time(self):
        views, joints, captured_at, skew_ms = self.window().views(NOW)
        self.assertEqual(captured_at, 7920)
        self.assertEqual(skew_ms, 10)
        self.assertEqual(set(views), set(SIZES))
        for image in views.values():
            self.assertEqual(image.shape, (48, 64, 3))
            self.assertEqual(image.dtype, np.uint8)
        self.assertGreater(views['head_left'][0, 0, 2], 165)
        for key, value in [('head_right', 44), ('wrist_left', 66), ('wrist_right', 88)]:
            self.assertAlmostEqual(views[key].mean(), value)
        self.assertEqual(joints, dict(left=[.3]*7, right=[-.2]*7, torso=[-.2]*4,
                                      gripLeft=None, gripRight=None))

    def test_optional_grips_use_closest_measurements_at_exposure(self):
        buf = self.window()
        for t, opening in [(-85, 20.), (-81, 25.), (-64, 42.)]:
            buf.receive('gripLeft', message(t, position=[opening]), NOW)
        buf.receive('gripRight', message(-50, position=[55.]), NOW)
        _, joints, _, _ = buf.views(NOW)
        self.assertEqual(joints['gripLeft'], 25.)
        self.assertIsNone(joints['gripRight'])

    def test_unsafe_or_missing_grip_samples_never_block_arm_geometry(self):
        for invalid in [[], [1., 2.], [float('nan')], [-.3], [104.]]:
            with self.subTest(position=invalid):
                buf = self.window()
                buf.receive('gripLeft', message(-80, position=invalid), NOW)
                buf.receive('gripRight', message(-80, position=[34.]), NOW)
                with patch.object(capture.time, 'time_ns', return_value=NOW):
                    for unavailable in (0, 2):
                        node = Msg(count_publishers=lambda name: unavailable if 'gripper' in name else 1)
                        _, joints, _, _ = capture._wait_for_capture(node, buf, lambda *a, **kw: None)
                        self.assertIsNone(joints['gripLeft'])
                        self.assertIsNone(joints['gripRight'])
                self.assertEqual(buf.views(NOW)[1]['gripRight'], 34.)
                self.assertIsNone(buf.views(NOW)[1]['gripLeft'])

    def test_submillisecond_skew_is_not_rounded_at_the_capture_gate(self):
        def with_offset(ns):
            buf = self.window(omitted='wrist_right')
            frame = jpeg(-75, 88)
            frame.header.stamp.nanosec += ns
            buf.receive('wrist_right', frame, NOW)
            return buf.views(NOW)
        self.assertEqual(with_offset(-250_000)[2:], (7919, 9.75))
        self.assertIsNone(with_offset(1))

    def test_missing_camera_total_skew_or_stale_capture_is_rejected(self):
        self.assertIsNone(self.window(skew=8).views(NOW))  # 8 ms from left, 11 ms from wrist
        self.assertIsNone(self.window().views(NOW+500*MS))
        for key in SIZES:
            with self.subTest(key=key):
                self.assertIsNone(self.window(omitted=key).views(NOW))

    def test_slow_camera_can_still_match_an_earlier_group(self):
        buf = self.window()
        for key in ('head_left', 'head_right', 'wrist_left'):
            buf.receive(key, jpeg(-49, 165), NOW)
        self.assertAlmostEqual(buf.views(NOW)[0]['head_right'].mean(), 44)
        self.assertEqual(buf.views(NOW)[2:], (7920, 10))
        buf.receive('wrist_right', jpeg(-45, 203), NOW)
        self.assertAlmostEqual(buf.views(NOW)[0]['head_right'].mean(), 165)
        self.assertEqual(buf.views(NOW)[2:], (7953, 4))

    def test_replay_missing_or_future_stamp_invalidates_cached_image(self):
        for t in (-82, -83, 30, -8000):
            with self.subTest(offset=t):
                buf = self.window()
                buf.receive('head_left', jpeg(t, 123), NOW)
                self.assertIsNone(buf.views(NOW))

    def test_require_stillness_and_joint_coverage_around_the_pair(self):
        for k in ('left', 'right', 'torso'):
            self.assertIsNone(self.window(moved=k).views(NOW))
            self.assertIsNone(self.window(bad=k).views(NOW))
        self.assertIsNone(self.window(speed=.02).views(NOW))
        self.assertIsNone(self.window(gap=range(-100, -60)).views(NOW))
        self.assertIsNone(self.window(gap=range(-55, 1)).views(NOW))
        self.assertIsNone(self.window(gap=range(-160, -100)).views(NOW))

    def test_velocity_feedback_cannot_contradict_a_static_pose(self):
        self.assertIsNotNone(self.window(velocity=[.001]*7).views(NOW))
        for v in ([.15]*7, [0]*5, [float('nan')]*7):
            self.assertIsNone(self.window(velocity=v).views(NOW))

    def test_nearest_pose_sample_within_ten_ms_is_required(self):
        self.assertIsNone(self.window(gap=range(-90, -65)).views(NOW))

    def test_each_camera_requires_its_original_resolution(self):
        with self.assertRaisesRegex(ValueError, '分辨率'):
            self.window(sizes={**SIZES, 'wrist_right': [32, 24]}).views(NOW)
        with self.assertRaises(ValueError):
            capture._CaptureWindow(dict(head_left=SIZE, head_right=SIZE))

    def test_decode_work_is_bounded_on_a_stalled_camera_and_cancelled_on_replay(self):
        from concurrent.futures import Future
        queued = []
        def stalled(*args):
            queued.append(Future())
            return queued[-1]
        buf = capture._CaptureWindow(SIZES, {'wrist_right': Msg(submit=stalled)})
        for stamp in range(-240, 0, 30):
            buf.receive('wrist_right', jpeg(stamp, 77), NOW)
        self.assertEqual(len(queued), 4)
        buf.receive('wrist_right', jpeg(-90, 99), NOW)
        self.assertTrue(all(job.cancelled() for job in queued))
        self.assertIsNone(buf.views(NOW))

    def test_timeout_identifies_missing_view_skew_or_missing_stable_pose(self):
        for window, label in ((self.window(omitted='wrist_left'), '左腕'),
                              (self.window(skew=15), '10 ms'),
                              (self.window(moved='torso'), '稳定')):
            with self.subTest(reason=label), patch.object(
                    capture.time, 'monotonic', side_effect=[0., 1., 9.]), patch.object(
                    capture.time, 'time_ns', return_value=NOW):
                with self.assertRaisesRegex(ValueError, label):
                    capture._wait_for_capture(None, window, lambda *args, **kwargs: None)

    def test_timeout_and_ambiguous_source_cannot_produce_measurement(self):
        node = Msg(count_publishers=lambda _: 1)
        with patch.object(capture.time, 'monotonic', side_effect=[0., 9.]):
            with self.assertRaisesRegex(ValueError, '超时'):
                capture._wait_for_capture(node, self.window(), lambda *a, **kw: None)
        node.count_publishers = lambda _: 2
        with patch.object(capture.time, 'time_ns', return_value=NOW):
            with self.assertRaisesRegex(ValueError, '来源'):
                capture._wait_for_capture(node, self.window(), lambda *a, **kw: None)

    def test_close_before_snapshot_aborts_capture_immediately(self):
        with self.assertRaisesRegex(ValueError, '取消'):
            capture._wait_for_capture(None, self.window(), self.fail, cancelled=lambda: True)

    def test_missing_pyav_only_disables_h264(self):
        with patch.dict('sys.modules', {'av': None}):
            buf = self.window()
            self.assertIsNotNone(buf.views(NOW))
            with self.assertRaisesRegex(ValueError, 'PyAV'):
                buf.receive('head_left', message(-30, format='h264', data=b'\0\0\1\x65abc'), NOW)

    @unittest.skipUnless(av, "PyAV unavailable")
    def test_lost_h264_reference_waits_for_next_keyframe(self):
        codec = av.CodecContext.create('libx264', 'w')
        codec.width, codec.height = SIZE
        codec.time_base = Fraction(1, 30)
        codec.pix_fmt = 'yuv420p'
        codec.options = {'tune': 'zerolatency', 'x264-params': 'keyint=4:scenecut=0'}
        decoder = capture._CaptureDecoder()
        accepted = []
        for i in range(5):
            frame = av.VideoFrame.from_ndarray(np.full((48, 64, 3), 40*i, np.uint8), format='bgr24')
            frame.pts = i
            packet, = codec.encode(frame)
            if i == 1:
                continue  # A dependent picture can look valid after packet loss.
            result = decoder.decode(message(0, format='h264', data=bytes(packet)), NOW+i*33*MS)
            if result:
                accepted.append(i)
        self.assertEqual(accepted, [0, 4])

    @unittest.skipUnless(av, "PyAV unavailable")
    def test_h264_reordered_frames_keep_their_own_packet_timestamp(self):
        codec = av.CodecContext.create('libx264', 'w')
        codec.width, codec.height = SIZE
        codec.time_base = Fraction(1, 30)
        codec.pix_fmt = 'yuv420p'
        codec.options = {'x264-params': 'bframes=2:b-adapt=0:scenecut=0'}
        packets = []
        for i in range(10):
            frame = av.VideoFrame.from_ndarray(np.full((48, 64, 3), 20*i, np.uint8), format='bgr24')
            frame.pts = i
            packets.extend(codec.encode(frame))
        packets.extend(codec.encode(None))
        self.assertNotEqual([p.pts for p in packets], sorted(p.pts for p in packets))
        decoder = capture._CaptureDecoder()
        seen = []
        for i, packet in enumerate(packets):
            stamp = NOW+i*33*MS
            result = decoder.decode(message(0, format='h264', data=bytes(packet)), stamp)
            if result:
                pts, image = result
                source = (pts-NOW)//(33*MS)
                self.assertAlmostEqual(image.to_ndarray(format="bgr24").mean(), 20*packets[source].pts, delta=5)
                seen.append(pts)
        self.assertGreater(len(seen), 3)
        self.assertEqual(len(seen), len(set(seen)))
