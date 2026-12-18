"""Read-only multi-view point queries on one frozen set of images."""
import math

import cv2
import numpy as np


def _stereo_array(values, shape):
    data = np.asarray(values, dtype=object)
    if data.shape != shape or any(type(v) not in (float, int) for v in data.flat):
        raise ValueError
    data = data.astype(np.float64)
    if not np.all(np.isfinite(data)):
        raise ValueError
    return data


def _stereo_transform(values):
    t = _stereo_array(values, (4, 4))
    r = t[:3, :3]
    if (not np.array_equal(t[3], [0, 0, 0, 1]) or np.linalg.norm(t[:3, 3]) > 3
            or not np.allclose(r.T @ r, np.eye(3), rtol=0, atol=1e-6)
            or np.linalg.det(r) < 0):
        raise ValueError
    return t


class _StereoView:
    def __init__(self, config, name, image, parents):
        self.wrist = name.startswith("wrist")
        if self.wrist:
            parent = name[6:] + "_gripper_link"
            mount = config["wrist_handeye"][name]["T_gripper_camera"]
            model = "opencv_fisheye_equidistant_4d"
        else:
            parent = "torso_link4"
            mount = config["head_extrinsics"][name]["T_torso4_camera"]
            model = "opencv_pinhole_rational_8d"
        self.pose = _stereo_transform(parents[parent]) @ _stereo_transform(mount)
        self.origin = self.pose[:3, 3]
        self.rotation = self.pose[:3, :3]
        lens = config["intrinsics"][name]
        w, h = lens["image_size"]
        self.k = k = _stereo_array(lens["K"], (3, 3))
        self.d = _stereo_array(lens["D"], (4 if self.wrist else 8,))
        if (lens["model"] != model or type(w) is not int or type(h) is not int
                or not 64 <= min(w, h) <= max(w, h) <= 4096
                or not isinstance(image, np.ndarray) or image.dtype != np.uint8 or image.shape != (h, w)
                or not (w/8 < k[0, 0] < w*2 and h/8 < k[1, 1] < h*2)
                or not (0 < k[0, 2] < w and 0 < k[1, 2] < h)
                or k[1, 0] or k[0, 1] or not np.array_equal(k[2], [0, 0, 1])
                or np.max(np.abs(self.d)) > 20):
            raise ValueError
        self.image = image
        self.near = .07 if self.wrist else .18

    def project(self, xyz):
        """Vectorised projection without allocating a large calibration Jacobian."""
        x, y, z = np.moveaxis((xyz-self.origin) @ self.rotation, -1, 0)
        valid = z > .01
        x = x / np.maximum(z, .01)
        y = y / np.maximum(z, .01)
        r2 = x*x + y*y
        if self.wrist:
            r = np.sqrt(r2)
            theta = np.arctan(r)
            valid &= theta < math.radians(85)
            t = theta*theta
            a, b, c, d = self.d
            scale = theta*(1+t*(a+t*(b+t*(c+t*d)))) / np.maximum(r, 1e-12)
            u, v = x*scale, y*scale
        else:
            a, b, p, q, c, d, e, f = self.d
            denominator = 1+r2*(d+r2*(e+r2*f))
            # Avoid the pole of the rational model near the lens boundary.
            valid &= denominator > .1
            scale = (1+r2*(a+r2*(b+r2*c))) / np.maximum(denominator, .1)
            u = x*scale + 2*p*x*y + q*(r2+2*x*x)
            v = y*scale + 2*q*x*y + p*(r2+2*y*y)
        u = self.k[0, 0]*u + self.k[0, 2]
        v = self.k[1, 1]*v + self.k[1, 2]
        h, w = self.image.shape
        valid &= (u >= 0) & (v >= 0) & (u < w-1) & (v < h-1)
        return np.stack((u, v), axis=-1), valid

    def patch(self, uv, radius, step=1):
        """A grid of rays from this camera in the common base_link frame."""
        y, x = np.mgrid[-radius:radius+1:step, -radius:radius+1:step]
        pixels = (np.stack((x, y), axis=-1) + uv).reshape(-1, 1, 2)
        if self.wrist:
            xy = cv2.fisheye.undistortPoints(pixels, self.k, self.d)
        else:
            xy = cv2.undistortPointsIter(pixels, self.k, self.d, None, None,
                                         (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-9))
        rays = np.column_stack((xy.reshape(-1, 2), np.ones(len(xy)))) @ self.rotation.T
        check, valid = self.project(self.origin+rays)
        if not valid.all() or not np.max(np.abs(check-pixels[:, 0])) < .1:
            raise ValueError("选点靠近边缘或无法校正，请换一个点")
        patch = cv2.remap(self.image, pixels.astype(np.float32), None, cv2.INTER_LINEAR)
        return patch.ravel(), rays


def _correlate(template, data):
    a, b = template.astype(float), data.astype(float)
    a -= a.mean()
    b -= b.mean(axis=1)[:, None]
    scores = np.sum(a*b, axis=1)
    return scores / np.maximum(1., np.linalg.norm(a)*np.linalg.norm(b, axis=1))


def _sweep(source, other, pixel, normal):
    """Search a calibrated epipolar curve, including changes in projected scale."""
    template, rays = source.patch(pixel, 10, 2)
    if template.std() < 6:
        raise ValueError("选点缺少纹理，请选择清晰细节")
    ray = rays[len(rays)//2]
    ray = ray / np.linalg.norm(ray)
    baseline = other.origin-source.origin
    along = baseline @ ray
    perp = np.linalg.norm(baseline-along*ray)
    if perp < .02:
        raise ValueError("视角过于接近")
    # Uniform angle steps in the second view sample both near and far
    # objects. The law of sines gives range on the clicked ray at each step.
    lo = max(.015, math.atan2(perp, 3.-along))
    hi = min(2., math.atan2(perp, source.near-along))
    count = min(4096, math.ceil((hi-lo)*max(other.k[0, 0], other.k[1, 1])*1.6))
    if count < 8:
        raise ValueError("共视范围不足")
    angles, step = np.linspace(lo, hi, count+1, retstep=True)
    ranges = along+perp/np.tan(angles)
    # Test small planes at those depths. Rays are reprojected through the
    # other camera's own lens, not compared at equal raw pixel offsets.
    if np.min(rays @ normal) < .1:
        raise ValueError("视角差过大")
    rays *= ((ray @ normal)/(rays @ normal))[:, None]
    scores = np.full(len(ranges), -1.)
    for start in range(0, len(ranges), 256):
        end = min(start+256, len(ranges))
        world = source.origin + rays*ranges[start:end, None, None]
        grid, mask = other.project(world)
        samples = cv2.remap(other.image, grid.astype(np.float32), None, cv2.INTER_LINEAR)
        scores[start:end] = np.where(mask.all(axis=1), _correlate(template, samples), -1.)
    best = scores.argmax()
    peak = scores[best]
    if best in (0, count) or peak < .78:
        raise ValueError("无可靠共视细节")
    if np.any(scores[np.abs(np.arange(len(scores))-best) > 6] > peak-.08):
        raise ValueError("相似纹理过多")
    a, b = scores[best-1], scores[best+1]
    if min(a, b) <= -1 or 2*peak-a-b < .005:
        raise ValueError("匹配峰值不明确")
    theta = angles[best] + step*.5*(b-a)/(2*peak-a-b)
    point = source.origin + ray*(along+perp/math.tan(theta))
    return point


def _triangulate(source, other, pixel):
    # Use the head plane for head-to-wrist pairs and the bisector for peers.
    if source.wrist != other.wrist:
        normal = (other if source.wrist else source).rotation[:, 2]
    else:
        normal = source.rotation[:, 2]+other.rotation[:, 2]
        normal = normal/max(np.linalg.norm(normal), .001)
    point = _sweep(source, other, pixel, normal)
    match, valid = other.project(point)
    if not valid:
        raise ValueError("特征点超出另一相机画面")
    reverse = _sweep(other, source, match, normal)
    back, valid = source.project(reverse)
    if not valid or np.linalg.norm(back-pixel) > .9 or np.linalg.norm(point-reverse) > .02:
        raise ValueError("双向匹配不一致")

    # Check the centre against occlusion and the surrounding context
    # against repeated objects which look alike in one small patch.
    template, rays = source.patch(pixel, 20)
    if np.min(rays @ normal) < .1:
        raise ValueError("周围纹理无法校正")
    world = source.origin + rays*(((point-source.origin) @ normal)/(rays @ normal))[:, None]
    grid, valid = other.project(world)
    if not valid.all():
        raise ValueError("视图边缘")
    samples = cv2.remap(other.image, grid.astype(np.float32)[:, None], None, cv2.INTER_LINEAR)
    centre = np.arange(41*41).reshape(41, 41)[17:24, 17:24].ravel()
    if (template[centre].std() < 4 or _correlate(template[centre], samples[centre].T)[0] < .70
            or _correlate(template, samples.T)[0] < .70):
        raise ValueError("周围纹理不一致")
    return point


class PointMatcher:
    """Map native pixel centres to base_link, using only co-visible features."""
    def __init__(self, config, images, parents):
        try:
            names = ("head_left", "head_right", "wrist_left", "wrist_right")
            self.views = {name: _StereoView(config, name, images[name], parents) for name in names}
            stereo = config["head_stereo"]
            relative = _stereo_transform(stereo["T_head_left_head_right"])
            baseline = stereo["baseline_m"]
            left, right = self.views["head_left"], self.views["head_right"]
            if (type(baseline) not in (float, int) or not .08 <= baseline <= .16
                    or relative[0, 3] < .95*baseline or relative[2, 2] < .95
                    or abs(np.linalg.norm(relative[:3, 3])-baseline) > 1e-6
                    or not np.allclose(left.pose @ relative, right.pose, rtol=0, atol=1e-6)):
                raise ValueError
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError("四路相机标定无效或与图像尺寸不符") from exc

    def point(self, camera, u, v):
        if not isinstance(camera, str) or camera not in self.views:
            raise ValueError("请选择有效相机")
        source = self.views[camera]
        h, w = source.image.shape
        if (type(u) not in (int, float) or type(v) not in (int, float)
                or not 0 <= u < w or not 0 <= v < h):
            raise ValueError("选点必须位于相机画面内")
        pixel = np.array([u, v], float)
        points = []
        for other in self.views.values():
            if other is source:
                continue
            try:
                points.append(_triangulate(source, other, pixel))
            except ValueError:
                continue
        if not points:
            raise ValueError("无法可靠匹配，请选择至少两个镜头可见的清晰细节")
        # Every accepted pair lies along the clicked ray. Check the whole
        # range of depths rather than privileging whichever pair came first.
        if np.ptp(np.linalg.norm(np.array(points)-source.origin, axis=1)) > .02:
            raise ValueError("多视角测量不一致，请重新选点")
        return np.median(points, axis=0)
