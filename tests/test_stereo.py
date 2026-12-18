"""Synthetic, static pairs. No camera frames or device calibration in fixtures."""
import math
import unittest

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None

if cv2 is not None:
    from bridge.stereo import PointMatcher


def calibration(yaw=0, radial=0, baseline=.12):
    c, s = math.cos(yaw), math.sin(yaw)
    left = np.array([[0, 0, 1, .05], [-1, 0, 0, .06], [0, -1, 0, .45], [0, 0, 0, 1]])
    stereo = np.array([[c, 0, s, baseline], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]])
    config = {
        "intrinsics": {side: {
            "model": "opencv_pinhole_rational_8d", "image_size": [640, 480],
            "K": [[400, 0, 320], [0, 400, 240], [0, 0, 1]], "D": [radial] + [0]*7
        } for side in ("head_left", "head_right")},
        "head_extrinsics": {
            "head_left": {"T_torso4_camera": left.tolist()},
            "head_right": {"T_torso4_camera": (left @ stereo).tolist()},
        },
        "head_stereo": {"T_head_left_head_right": stereo.tolist(), "baseline_m": abs(baseline)}
    }
    config["wrist_handeye"] = {}
    for key, focal, shift in [("wrist_left", 260, -.13), ("wrist_right", 300, .18)]:
        config["intrinsics"][key] = {
            "model": "opencv_fisheye_equidistant_4d", "image_size": [640, 480],
            "K": [[focal, 0, 320], [0, focal, 240], [0, 0, 1]], "D": [.1, -.02, .005, 0.]
        }
        wrist = left.copy()
        wrist[:3, 3] += [.16, -shift, -.06]
        config["wrist_handeye"][key] = {"T_gripper_camera": wrist.tolist()}
    return config


def parents():
    return {name: np.eye(4) for name in ("torso_link4", "left_gripper_link", "right_gripper_link")}


def head_only(config, left, right):
    blank = np.zeros((480, 640), np.uint8)
    return PointMatcher(config, {"head_left": left, "head_right": right,
                                 "wrist_left": blank, "wrist_right": blank}, parents())


@unittest.skipIf(cv2 is None, "OpenCV and NumPy needed for stereo measurements")
class StereoTests(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(42)
        self.left = cv2.GaussianBlur(rng.integers(0, 256, (480, 640), dtype=np.uint8), (3, 3), .8)
        self.right = np.roll(self.left, -40, axis=1)

    def test_metric_point_uses_left_pixel_and_torso_axes(self):
        pair = head_only(calibration(), self.left, self.right)
        np.testing.assert_allclose(pair.point("head_right", 300, 230), [1.25, 0, .48], atol=.002)
        # 40 px disparity at f=400, baseline 120 mm gives 1.2 m.
        np.testing.assert_allclose(pair.point("head_left", 340, 230), [1.25, 0, .48], atol=.002)
        np.testing.assert_allclose(pair.point("head_left", 270.5, 215), [1.25, .2085, .525], atol=.002)

    def test_angled_camera_and_distorted_off_centre_point(self):
        # Render a plane 1.2 m in front of the left camera from each raw view.
        config = calibration(yaw=.03, radial=.08)
        yy, xx = np.indices(self.left.shape, dtype=np.float32)
        pixels = np.dstack((xx, yy)).reshape(-1, 1, 2)

        def render(side, angle, origin):
            lens = config["intrinsics"][side]
            rays = cv2.undistortPoints(pixels, np.array(lens["K"], float), np.array(lens["D"]))
            x, y = rays.reshape(480, 640, 2).transpose(2, 0, 1)
            c, s = math.cos(angle), math.sin(angle)
            X = origin + (c*x+s)*1.2/(c-s*x)
            Y = y*1.2/(c-s*x)
            return cv2.remap(self.left, 320+400*X/1.2, 240+400*Y/1.2, cv2.INTER_LINEAR)

        pair = head_only(config, render("head_left", 0, 0), render("head_right", .03, .12))
        scale = 1+.08*(.30**2+.16**2)
        np.testing.assert_allclose(pair.point("head_left", 320+120*scale, 240+64*scale),
                                   [1.25, -.30, .258], atol=.007)

    def test_each_camera_can_use_other_lenses_and_moving_mounts(self):
        # Render a known textured plane independently through all four lenses.
        # Different focal lengths, finite camera rotations and a different
        # wrist depth require real reprojection rather than integer shifts.
        config = calibration(yaw=.03, radial=.05)
        poses = parents()
        poses["torso_link4"][:3, 3] = [0., .05, .02]
        poses["left_gripper_link"][:3, 3] = [.12, 0., -.03]
        poses["right_gripper_link"][:3, :3] = [[.96, -.28, 0], [.28, .96, 0], [0, 0, 1]]
        target = np.array([1.25, -.06, .46])
        yy, xx = np.indices(self.left.shape, dtype=np.float64)
        pixels = np.dstack((xx, yy)).reshape(-1, 1, 2)
        images, clicks = {}, {}
        for name, lens in config["intrinsics"].items():
            K, D = np.array(lens["K"], float), np.array(lens["D"])
            if name.startswith("head"):
                transform = poses["torso_link4"] @ config["head_extrinsics"][name]["T_torso4_camera"]
                lenslib = cv2
            else:
                transform = poses[name[6:]+"_gripper_link"] @ config["wrist_handeye"][name]["T_gripper_camera"]
                lenslib = cv2.fisheye
            rot, origin = transform[:3, :3], transform[:3, 3]
            rays = lenslib.undistortPoints(pixels, K, D).reshape(480, 640, 2)
            directions = np.dstack((rays, np.ones_like(xx))) @ rot.T
            xyz = origin + directions * ((target[0]-origin[0])/directions[:, :, :1])
            uv = np.array([320, 240]) - 300*xyz[:, :, 1:]
            uv[:, :, 1] += 300*target[2]
            images[name] = cv2.remap(self.left, uv.astype(np.float32), None, cv2.INTER_LINEAR)
            position = (rot.T @ (target-origin)).reshape(1, 1, 3)
            clicks[name] = lenslib.projectPoints(position, np.zeros(3), np.zeros(3), K, D)[0].ravel().tolist()

        for first, second in (("head_left", "wrist_right"), ("head_right", "wrist_left"),
                              ("wrist_left", "wrist_right")):
            subset = {name: image if name in (first, second) else np.zeros_like(image)
                      for name, image in images.items()}
            matcher = PointMatcher(config, subset, poses)
            for name in (first, second):
                with self.subTest(source=name, available=second if name == first else first):
                    np.testing.assert_allclose(matcher.point(name, *clicks[name]), target, atol=.009)
        for name in images:
            with self.subTest(source=name, available="all"):
                point = PointMatcher(config, images, poses).point(name, *clicks[name])
                np.testing.assert_allclose(point, target, atol=.009)
        images["head_left"][:] = images["head_right"][:] = images["wrist_left"][:] = 0
        with self.assertRaises(ValueError):
            PointMatcher(config, images, poses).point("wrist_right", *clicks["wrist_right"])

    def test_disagreeing_views_are_not_averaged_to_hide_a_bad_pair(self):
        config = calibration()
        y, x = np.indices(self.left.shape, dtype=float)
        pixels = np.dstack((x, y)).reshape(-1, 1, 2)
        images = dict(head_left=self.left, head_right=self.right)
        # Reconstructions of 1200, 1185 and 1215 mm would each agree with the
        # first estimate to within 20 mm but span 30 mm across the three pairs.
        for name, shift, depth in [("wrist_left", -.13, 1.185), ("wrist_right", .18, 1.215)]:
            lens = config["intrinsics"][name]
            rays = cv2.fisheye.undistortPoints(pixels, np.array(lens["K"], float),
                                               np.array(lens["D"])).reshape(480, 640, 2)
            xy = [shift, .06] + (depth-.16)*rays
            uv = [320, 240] + (400/depth)*xy
            images[name] = cv2.remap(self.left, uv.astype(np.float32), None, cv2.INTER_LINEAR)
        for name in ("wrist_left", "wrist_right"):
            subset = {k: v if k in ("head_left", name) else np.zeros_like(v) for k, v in images.items()}
            estimate = PointMatcher(config, subset, parents()).point("head_left", 320, 240)
            expected = 1.235 if name == "wrist_left" else 1.265
            np.testing.assert_allclose(estimate, [expected, .06, .45], atol=.005)
        with self.assertRaisesRegex(ValueError, "不一致"):
            PointMatcher(config, images, parents()).point("head_left", 320, 240)

    def test_does_not_guess_depth_without_unique_texture(self):
        flat = np.full_like(self.left, 70)
        repeat = np.tile(self.left[:, :20], (1, 32))
        occluded = self.right.copy()
        occluded[230:251, 270:291] = 0
        for label, left, right in (
            ("uniform", flat, flat), ("repetition", repeat, repeat),
            ("occlusion", self.left, occluded), ("infinite depth", self.left, self.left),
            ("too far", self.left, np.roll(self.left, -5, axis=1)),
            ("below range", self.left, np.roll(self.left, -280, axis=1)),
            ("wrong side", self.left, np.roll(self.left, 40, axis=1)),
            ("vertical mismatch", self.left, np.roll(self.right, 5, axis=0)),
        ):
            with self.subTest(label=label), self.assertRaises(ValueError):
                head_only(calibration(), left, right).point("head_left", 320, 240)

    def test_does_not_apply_background_depth_to_a_hidden_centre(self):
        # Most of the correlation window is still a perfect match.
        self.right[238:243, 278:283] = 60
        with self.assertRaises(ValueError):
            head_only(calibration(), self.left, self.right).point("head_left", 320, 240)

    def test_reject_rational_projection_past_a_denominator_pole(self):
        config = calibration()
        for lens in (config["intrinsics"][side] for side in ("head_left", "head_right")):
            # Almost cancelling numerator/denominator make a tempting match
            # on the outside of the pole at radius ~0.577.
            lens["D"][0] = lens["D"][5] = -3.
        with self.assertRaises(ValueError):
            head_only(config, self.left, self.right).point("head_left", 570, 240)

    def test_reject_isolated_lookalike_without_surrounding_support(self):
        # An unrelated detail can exactly match both ways within a small patch.
        other = np.random.default_rng(56).integers(0, 256, self.left.shape, dtype=np.uint8)
        other[229:252, 269:292] = self.left[229:252, 309:332]
        with self.assertRaises(ValueError):
            head_only(calibration(), self.left, other).point("head_left", 320, 240)

    def test_reject_ambiguous_reverse_match(self):
        # A patch duplicated on the left appears only once on the right.
        self.left[220:261, 360:401] = self.left[220:261, 300:341]
        with self.assertRaises(ValueError):
            head_only(calibration(), self.left, self.right).point("head_left", 320, 240)

    def test_invalid_pixel_or_insufficient_overlap(self):
        pair = head_only(calibration(), self.left, self.right)
        for camera in ["wrist", ["head_left"], None]:
            with self.assertRaises(ValueError):
                pair.point(camera, 320, 240)
        for uv in [(320, 0), (20, 240), (-1, 210), (640, 220), (50, 480),
                   (float("nan"), 120), (300, float("inf")), ("320", 230), (True, 200)]:
            with self.subTest(uv=uv), self.assertRaises(ValueError):
                pair.point("head_left", *uv)

    def test_reject_calibration_inconsistent_with_images_or_geometry(self):
        for path, bad in (
            (("intrinsics", "head_left", "image_size"), [320, 240]),
            (("intrinsics", "head_right", "model"), "opencv_fisheye"),
            (("intrinsics", "head_left", "D"), [0]*4),
            (("intrinsics", "head_left", "D", 0), float("inf")),
            (("intrinsics", "head_left", "K", 0, 0), 0),
            (("intrinsics", "head_left", "K", 0, 0), "400"),
            (("intrinsics", "wrist_left", "model"), "opencv_pinhole_rational_8d"),
            (("intrinsics", "wrist_right", "D"), [0]*8),
            (("wrist_handeye", "wrist_left", "T_gripper_camera", 0, 1), .5),
            (("head_stereo", "baseline_m"), .11),
            (("head_extrinsics", "head_right", "T_torso4_camera", 2, 3), .8),
            (("head_extrinsics", "head_left", "T_torso4_camera", 0, 2), -1),
            (("head_stereo", "T_head_left_head_right", 3, 2), 1),
        ):
            config = calibration()
            d = config
            for k in path[:-1]:
                d = d[k]
            d[path[-1]] = bad
            with self.subTest(path=path), self.assertRaises(ValueError):
                head_only(config, self.left, self.right)
        for config in [None, {}, calibration(baseline=-.12), calibration(baseline=.001)]:
            with self.assertRaises(ValueError):
                head_only(config, self.left, self.right)
        for image in [None, self.right[:, :-1], self.right[:, :, None], self.right.astype(float)]:
            with self.assertRaises(ValueError):
                head_only(calibration(), self.left, image)
