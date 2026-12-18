"""One-shot, read-only exposure bundle tests. No device data or transport."""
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
    from bridge.measure import serve, write_reply


def calibration():
    """Independent synthetic camera mounts relative to torso and grippers."""
    stereo, head, wrist = np.eye(4), np.eye(4), np.eye(4)
    stereo[0, 3] = .12
    head[:3, :3] = rotate("y", .9)
    head[:3, 3] = [.02, .06, .3]
    wrist[:3, :3] = rotate("x", -.6)
    wrist[:3, 3] = [.05, 0., -.03]
    data = {"head_stereo": {"T_head_left_head_right": stereo.tolist(), "baseline_m": .12},
            "intrinsics": {}, "head_extrinsics": {}, "wrist_handeye": {}}
    for side, pose in (("left", head), ("right", head @ stereo)):
        data["head_extrinsics"]["head_"+side] = {"T_torso4_camera": pose.tolist()}
        data["wrist_handeye"]["wrist_"+side] = {"T_gripper_camera": wrist.tolist()}
        for name, model, count in (("head_", "opencv_pinhole_rational_8d", 8),
                                   ("wrist_", "opencv_fisheye_equidistant_4d", 4)):
            data["intrinsics"][name+side] = {
                "model": model, "image_size": [640, 480], "D": [0.]*count,
                "K": [[400, 0, 320], [0, 400, 240], [0, 0, 1]]}
    return data


@unittest.skipIf(cv2 is None, "OpenCV and NumPy needed for snapshot capture")
class MeasurementTest(unittest.TestCase):
    def setUp(self):
        self.model = load(fixture())
        self.joints = {"left": [v/2 for v in START], "right": START, "torso": [.2, -.1, .15, 0.],
                       "gripLeft": 35., "gripRight": None}
        self.config = calibration()
        self.images = {k: np.full((480, 640, 3), i*64, dtype=np.uint8)
                       for i, k in enumerate(self.config["intrinsics"])}

    def run_snapshot(self, capture=None):
        def views(sizes, cancelled):
            self.assertEqual(set(sizes), set(self.images))
            self.assertEqual(sizes["head_left"], [640, 480])
            return self.images, self.joints, 1730000000123, 6.125

        source = io.StringIO(json.dumps(self.config)+'\n')
        out = io.StringIO()
        # The worker must return at the end of a single capture, even if
        # the client keeps stdin open indefinitely.
        with patch("bridge.measure.capture_views", capture or views), patch(
                "bridge.measure.ArmKinematics", return_value=self.model), patch.object(
                source, "readline", side_effect=[source.getvalue(), AssertionError("second read")]):
            serve(source, out)
        self.assertEqual(out.getvalue().count("\n"), 1)
        return json.loads(out.getvalue())

    def test_complete_bundle_ends_without_a_second_request(self):
        sample = self.run_snapshot()
        self.assertEqual(sample["joints"], self.joints)
        self.assertEqual(sample["capturedAt"], 1730000000123)
        self.assertEqual(sample["skewMs"], 6.125)
        self.assertEqual(set(sample["jpeg"]), set(self.images))
        self.assertEqual(set(sample["cameras"]), set(self.images))
        for key, expected in self.images.items():
            data = np.frombuffer(base64.b64decode(sample["jpeg"][key]), np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR)
            self.assertEqual(image.shape, expected.shape)
            self.assertLess(np.mean(cv2.absdiff(image, expected)), 1.)

    def test_cameras_and_both_origins_use_the_pose_at_capture(self):
        sample = self.run_snapshot()
        torso = np.eye(4)
        for q in self.joints["torso"]:
            torso[:3, 3] += torso[:3, 2]*.11
            torso[:3, :3] = torso[:3, :3] @ rotate("z", .3) @ rotate("y", .1) @ rotate("z", q)
        for side in ("left", "right"):
            tip = np.eye(4)
            tip[:3, 3], tip[:3, :3] = forward(side, self.joints[side])
            grip = torso @ tip
            np.testing.assert_allclose(sample[side], grip[:3, 3], atol=1e-8)
            head = self.config["head_extrinsics"]["head_"+side]["T_torso4_camera"]
            wrist = self.config["wrist_handeye"]["wrist_"+side]["T_gripper_camera"]
            np.testing.assert_allclose(sample["cameras"]["head_"+side], torso @ head, atol=1e-8)
            np.testing.assert_allclose(sample["cameras"]["wrist_"+side], grip @ wrist, atol=1e-8)

    def test_nonrigid_mount_bad_baseline_or_inconsistent_head_transform_rejected(self):
        for path, bad in (
            (("head_stereo", "baseline_m"), .11),
            (("head_stereo", "baseline_m"), math.nan),
            (("head_extrinsics", "head_right", "T_torso4_camera", 0, 3), .8),
            (("wrist_handeye", "wrist_left", "T_gripper_camera", 0, 0), -1),
            (("wrist_handeye", "wrist_left", "T_gripper_camera", 1, 2), "0.1"),
            (("wrist_handeye", "wrist_right", "T_gripper_camera", 1, 3), math.inf),
            (("wrist_handeye", "wrist_right", "T_gripper_camera", 3, 3), 2),
            (("wrist_handeye", "wrist_right", "T_gripper_camera"), [[0], [1]]),
        ):
            self.config = calibration()
            value = self.config
            for part in path[:-1]:
                value = value[part]
            value[path[-1]] = bad
            with self.subTest(path=path):
                self.assertEqual(list(self.run_snapshot()), ["error"])

    def test_transfer_yields_between_image_chunks(self):
        output = io.StringIO()
        with patch("bridge.measure.time.sleep") as pause:
            write_reply(output, {"error": "采集失败"})
            pause.assert_not_called()
            payload = {"jpeg": {"head_left": "a" * 131072}}
            write_reply(output, payload)
            self.assertGreaterEqual(pause.call_count, 2)
        self.assertEqual([json.loads(s) for s in output.getvalue().splitlines()],
                         [{"error": "采集失败"}, payload])

    def test_incomplete_or_invalid_kinematics_and_capture_fail_closed(self):
        def missing(sizes, cancelled):
            raise ValueError("没有同步图像")
        self.assertEqual(self.run_snapshot(missing), {"error": "没有同步图像"})
        self.joints["left"][2] = math.inf
        self.assertEqual(list(self.run_snapshot()), ["error"])

    def test_cancel_during_encoding_never_emits_a_partial_bundle(self):
        source = io.StringIO(json.dumps(self.config)+'\n')
        output = io.StringIO()
        frames = self.images, self.joints, 1730000000123, 6.125
        checks = iter([False, True])
        with patch("bridge.measure.capture_views", return_value=frames), patch(
                "bridge.measure.ArmKinematics", return_value=self.model):
            serve(source, output, lambda: next(checks))
        self.assertEqual(output.getvalue(), "")

    def test_wrong_image_dimensions_never_emit_a_partial_capture(self):
        self.images["wrist_right"] = self.images["wrist_right"][:-1]
        self.assertEqual(list(self.run_snapshot()), ["error"])
