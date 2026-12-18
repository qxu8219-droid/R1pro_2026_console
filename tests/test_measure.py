"""Offline snapshot, kinematics and click protocol using only synthetic scenes."""
import base64
import io
import json
import math
import unittest
from unittest.mock import patch

from test_kinematics import fixture, load, rotate, forward, START
try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None

if cv2 is not None:
    from bridge.measure import serve
    from test_stereo import calibration


@unittest.skipIf(cv2 is None, "OpenCV and NumPy needed for stereo measurements")
class MeasurementTest(unittest.TestCase):
    def setUp(self):
        self.model = load(fixture())
        self.joints = {'left': [0.]*7, 'right': [0.]*7, 'torso': [.2, -.1, .15, 0.]}
        self.left = np.random.default_rng(30).integers(0, 256, (480, 640), dtype=np.uint8)

    def run_snapshot(self, clicks, capture=None):
        config = calibration()
        def views(sizes, cancelled):
            self.assertEqual(set(sizes), {'head_left', 'head_right', 'wrist_left', 'wrist_right'})
            self.assertEqual(sizes['head_left'], [640, 480])
            left = cv2.cvtColor(self.left, cv2.COLOR_GRAY2BGR)
            return {'head_left': left, 'head_right': np.roll(left, -40, axis=1),
                    'wrist_left': left*0, 'wrist_right': left*0}, self.joints
        lines = [json.dumps(msg)+'\n' for msg in [config, *clicks]]
        out = io.StringIO()
        with patch('bridge.measure.capture_views', capture or views), patch(
                'bridge.measure.ArmKinematics', return_value=self.model):
            serve(io.StringIO(''.join(lines)), out)
        return [json.loads(line) for line in out.getvalue().splitlines()]

    def test_same_exposure_two_clicks_in_base_frame_and_signed_arm_origins(self):
        sample, first, second = self.run_snapshot([['head_left', 340, 230], ['head_right', 230, 215]])
        self.assertEqual(sample['joints'], self.joints)
        image = cv2.imdecode(np.frombuffer(base64.b64decode(sample['jpeg']['head_left']), np.uint8), 1)
        self.assertEqual(image.shape, (480, 640, 3))
        self.assertLess(np.mean(cv2.absdiff(image[:, :, 0], self.left)), 7)
        origin, r = np.zeros(3), np.eye(3)
        for q in self.joints['torso']:
            origin += r[:, 2]*.11
            r = r @ rotate('z', .3) @ rotate('y', .1) @ rotate('z', q)
        for side, sign in [('left', 1), ('right', -1)]:
            shoulder = rotate('z', sign*.35) @ rotate('y', -.15) @ rotate('x', .07)
            tip = np.array([.1, sign*.15, .12]) - shoulder[:, 2]*.79
            np.testing.assert_allclose(sample[side], origin + r @ tip, atol=1e-8)
        np.testing.assert_allclose(first['target'], origin + r @ [1.25, 0, .48], atol=.004)
        np.testing.assert_allclose(second['target'], origin + r @ [1.25, .21, .525], atol=.004)

    def test_both_wrist_transforms_include_arm_and_torso_rotations(self):
        self.joints['right'] = START
        self.joints['left'] = [v/2 for v in START]
        parents = self.model.camera_parents(self.joints)
        origin, r = np.zeros(3), np.eye(3)
        for q in self.joints['torso']:
            origin += r[:, 2]*.11
            r = r @ rotate('z', .3) @ rotate('y', .1) @ rotate('z', q)
        np.testing.assert_allclose(parents['torso_link4'][:3, :3], r, atol=1e-8)
        for side in ['left', 'right']:
            tip, rotation = forward(side, self.joints[side])
            matrix = parents[side+'_gripper_link']
            np.testing.assert_allclose(matrix[:3, 3], origin + r @ tip, atol=1e-8)
            np.testing.assert_allclose(matrix[:3, :3], r @ rotation, atol=1e-8)

    def test_transfer_yields_between_image_chunks_but_not_for_point_replies(self):
        from bridge.measure import write_reply
        output = io.StringIO()
        with patch('bridge.measure.time.sleep') as pause:
            write_reply(output, {'target': [0.,1.,2.]})
            pause.assert_not_called()
            payload = {'jpeg': {'head_left': 'a' * 131072}}
            write_reply(output, payload)
            self.assertGreaterEqual(pause.call_count, 2)
        self.assertEqual([json.loads(s) for s in output.getvalue().splitlines()],
                         [{'target': [0.,1.,2.]}, payload])

    def test_invalid_click_does_not_reuse_a_target_or_poison_retries(self):
        sample, rejected, retry = self.run_snapshot([['head_left', -20, 240], ['head_right', 280, 240]])
        self.assertIn('jpeg', sample)
        self.assertEqual(list(rejected), ['error'])
        self.assertEqual(list(retry), ['target'])

    def test_incomplete_or_invalid_kinematics_and_capture_fail_closed(self):
        def missing(size, cancelled):
            raise ValueError('没有同步图像')
        self.assertEqual(self.run_snapshot([[1, 2]], missing), [{'error': '没有同步图像'}])
        self.joints['left'][2] = math.inf
        failed, = self.run_snapshot([[300, 100]])
        self.assertEqual(list(failed), ['error'])
