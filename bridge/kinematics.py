"""Local R1 Pro arm kinematics. No ROS, SDK commands or mesh access."""
import math
import time
import xml.etree.ElementTree as _ik_xml

if __package__:
    from .sdk_model import read_sdk_model, SDKModelError


_IK_LEVER = .30  # metres per radian, for both Jacobian and residual
_IK_MARGIN = math.radians(.5)
_IK_SOFT_LIMIT = math.radians(15)
IK_TIMEOUT_S = .100


class IKPlanRejected(ValueError):
    """A valid incremental target could not be planned. Feedback errors stay fatal."""


def valid_ee_step(mm):
    return type(mm) is int and 1 <= abs(mm) <= 200


def _ik_check_time(started):
    now = time.monotonic()
    if now >= started + IK_TIMEOUT_S:
        raise IKPlanRejected(f"末端求解超时（实测 {(now - started) * 1000:.2f} ms，限时 {IK_TIMEOUT_S*1000:.0f} ms）")


def _ik_vector(text):
    v = tuple(float(part) for part in text.split())
    if len(v) != 3 or any(not math.isfinite(x) or abs(x) > 10 for x in v):
        raise ValueError
    return v


def _ik_read():
    _, xml = read_sdk_model()
    root = _ik_xml.fromstring(xml)
    links = {link.attrib["name"] for link in root.findall("link")}
    if root.tag != "robot" or len(links) != len(root.findall("link")) or len(links) > 128:
        raise ValueError
    parents, joint_names = {}, set()
    for joint in root.findall("joint"):
        name = joint.attrib["name"]
        child_node, = joint.findall("child")
        parent_node, = joint.findall("parent")
        child = child_node.attrib["link"]
        parent = parent_node.attrib["link"]
        if child in parents or name in joint_names or child not in links or parent not in links:
            raise ValueError
        joint_names.add(name)
        parents[child] = parent, joint

    def chain(start, end, prefix, count):
        path = []
        while end != start:
            if len(path) >= len(links):
                raise ValueError
            end, joint = parents[end]
            path.append(joint)
        segments, bounds = [], []
        for joint in reversed(path):
            origins = joint.findall("origin")
            if len(origins) > 1:
                raise ValueError
            attrs = origins[0].attrib if origins else {}
            xyz = _ik_vector(attrs.get("xyz", "0 0 0"))
            rpy = _ik_vector(attrs.get("rpy", "0 0 0"))
            kind = joint.attrib["type"]
            axis = None
            if kind != "fixed":
                # HDAS reports J1..Jn in this order, regardless of XML element order.
                if (kind != "revolute" or joint.get("name") != prefix + str(len(bounds) + 1)
                        or joint.find("mimic") is not None):
                    raise ValueError
                axis_node, = joint.findall("axis")
                axis = _ik_vector(axis_node.attrib["xyz"])
                length = math.hypot(*axis)
                if length < 1e-8:
                    raise ValueError
                axis = tuple(x / length for x in axis)
                limit, = joint.findall("limit")
                lo, hi = float(limit.attrib["lower"]), float(limit.attrib["upper"])
                if not -math.tau <= lo < hi <= math.tau:
                    raise ValueError
                bounds.append([lo, hi])
            segments.append((xyz, rpy, axis))
        if len(bounds) != count:
            raise ValueError
        return segments, bounds

    chains, limits = {}, {}
    chains["torso"], limits["torso"] = chain("base_link", "torso_link4", "torso_joint", 4)
    for side in ("left", "right"):
        chains[side], limits[side] = chain("torso_link4", side + "_gripper_link", side + "_arm_joint", 7)
    return chains, limits


class _IKChain:
    """Fold fixed links into each joint origin and precompute Rodrigues terms."""
    def __init__(self, np, segments):
        self.np = np
        joints = []
        p, r = np.zeros(3), np.eye(3)
        for xyz, rpy, axis in segments:
            p += r @ np.array(xyz)
            cr, cp, cy = map(math.cos, rpy)
            sr, sp, sy = map(math.sin, rpy)
            # URDF's fixed-axis roll, pitch, yaw in the parent frame.
            r = r @ np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                              [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                              [-sp, cp*sr, cp*cr]])
            if axis is not None:
                x, y, z = axis
                k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                joints.append((p, r, r @ np.array(axis), r @ k, r @ k @ k))
                p, r = np.zeros(3), np.eye(3)
        offsets, bases, axes, sin_terms, cos_terms = zip(*joints)
        self.offsets = np.array((*offsets, p))[:, :, None]
        self.axes = np.array(axes)[:, :, None]
        self.bases = np.array(bases)
        self.sin_terms = np.array(sin_terms)
        self.cos_terms = np.array(cos_terms)
        self.tip_r = r
        self.identity = np.eye(3)

    def _rotations(self, q):
        np = self.np
        angles = np.asarray(q)[:, None, None]
        return self.bases + np.sin(angles) * self.sin_terms + (1 - np.cos(angles)) * self.cos_terms

    def _frames(self, q):
        # Batch the independent 3x3 operations, leaving only the rotation
        # prefix products in joint order. Scratch space belongs to this call.
        frames = self.np.empty((len(q) + 1, 3, 3))
        frames[0] = self.identity
        for i, rotation in enumerate(self._rotations(q)):
            frames[i + 1] = frames[i] @ rotation
        return frames

    def position(self, q, point=None):
        # Transform a single point from the tip towards the root. This avoids
        # building the full frame history and Jacobian on feedback checks.
        p = self.offsets[-1, :, 0]
        if point is not None:
            p = p + self.tip_r @ point
        local = self._rotations(q)
        for i in range(len(q) - 1, -1, -1):
            p = self.offsets[i, :, 0] + local[i] @ p
        return p

    def rotation(self, q):
        return self._frames(q)[-1] @ self.tip_r

    def forward(self, q):
        frames = self._frames(q)
        origins = (frames @ self.offsets)[:, :, 0].cumsum(axis=0)
        tip = origins[-1]
        axes = (frames[:-1] @ self.axes)[:, :, 0].T
        # Each linear column is axis × (tip - origin). Avoid general-purpose
        # moveaxis and stacking for seven fixed-size cross products.
        x, y, z = axes
        dx, dy, dz = (tip - origins[:-1]).T
        jacobian = self.np.empty((6, len(q)))
        jacobian[0] = y * dz - z * dy
        jacobian[1] = z * dx - x * dz
        jacobian[2] = x * dy - y * dx
        jacobian[3:] = _IK_LEVER * axes
        return tip, frames[-1] @ self.tip_r, jacobian


def _ik_spline(knots):
    """Interpolate equally spaced IK samples with C2 cubic Bezier segments."""
    n = len(knots) - 1
    segments = [[a, [], [], b] for a, b in zip(knots, knots[1:])]
    for q in zip(*knots):
        # Estimate the two endpoint tangents from the nearest four samples.
        # Each tangent is per local interval. Matching interior curvatures gives
        # d[i-1] + 4*d[i] + d[i+1] = 3*(q[i+1] - q[i-1]).
        d = [0.] * (n+1)
        d[0] = (-11*q[0] + 18*q[1] - 9*q[2] + 2*q[3]) / 6
        d[n] = (11*q[n] - 18*q[n-1] + 9*q[n-2] - 2*q[n-3]) / 6
        upper = [0.] * (n+1)
        for i in range(1, n):
            upper[i] = 1 / (4 - upper[i-1])
            d[i] = (3*(q[i+1]-q[i-1]) - d[i-1]) * upper[i]
        for i in range(n-1, 0, -1):
            d[i] -= upper[i] * d[i+1]
        for i, segment in enumerate(segments):
            segment[1].append(q[i] + d[i]/3)
            segment[2].append(q[i+1] - d[i+1]/3)
    return segments


class CartesianPath:
    """One global cubic or a refined spline, both driven by one time law."""
    def __init__(self, knots, reference, limits):
        if len(knots) < 4 or any(len(row) != 7 or not all(map(math.isfinite, row))
                                 for row in (*knots, reference)):
            raise ValueError("末端轨迹数据无效")
        self.start, self.target = knots[0], knots[-1]
        self.reference = reference.copy()
        self.bias = [r-q for r, q in zip(reference, self.start)]
        if max(map(abs, self.bias)) > math.radians(.3):
            raise IKPlanRejected("保持目标与关节实测差超过 0.3°，请检查负载与运控")
        if len(knots) == 4:
            # Keep the existing interpolant for all successful first fits.
            controls = [self.start, [], [], self.target]
            for q0, q1, q2, q3 in zip(*knots):
                x, y = 27*q1-8*q0-q3, 27*q2-q0-8*q3
                controls[1].append((2*x-y)/18)
                controls[2].append((2*y-x)/18)
            self.segments = [controls]
        else:
            self.segments = _ik_spline(knots)
        # A Bezier curve and each derivative stay in their control hull.
        # Check the full interval for both the measured and command domains.
        for segment in self.segments:
            for row in segment:
                for q, bias, (lo, hi) in zip(row, self.bias, limits):
                    if not all(lo + _IK_MARGIN <= v <= hi - _IK_MARGIN for v in (q, q+bias)):
                        raise IKPlanRejected("末端轨迹或保持参考接近关节限位")

    def measured(self, s):
        if not 0 <= s <= 1:
            raise ValueError("轨迹进度无效")
        s *= len(self.segments)
        index = min(int(s), len(self.segments)-1)
        s -= index
        t = 1-s
        weights = (t**3, 3*t*t*s, 3*t*s*s, s**3)
        return [sum(w*v for w, v in zip(weights, column)) for column in zip(*self.segments[index])]

    def command(self, s):
        if s == 0:
            return self.reference.copy()
        return [q+d for q, d in zip(self.measured(s), self.bias)]

    def duration(self, speed, accel, jerk):
        derivatives = [0., 0., 0.]
        for rows in self.segments:
            # Convert each derivative from local to global progress.
            for order, degree in enumerate((3, 2, 1)):
                factor = degree * len(self.segments)
                rows = [[factor*(y-x) for x, y in zip(a, b)] for a, b in zip(rows, rows[1:])]
                derivatives[order] = max(derivatives[order], max(abs(v) for row in rows for v in row))
        q1, q2, q3 = derivatives
        # Chain rule for q(s(t)), with the existing septic time law.
        v, a, j = 2.1875, 7.514, 52.5
        return max(q1*v/speed, math.sqrt((q2*v*v + q1*a)/accel),
                   ((q3*v**3 + 3*q2*v*a + q1*j)/jerk)**(1/3))


class ArmKinematics:
    """Read once before enabling control. Keep limit reporting independent of NumPy."""
    def __init__(self):
        self.limits = {}
        self.reason = "机械臂模型缺失或关节链无效"
        try:
            chains, self.limits = _ik_read()
        except SDKModelError as exc:
            self.reason = str(exc)
            return
        except (OSError, RuntimeError, ValueError, KeyError, _ik_xml.ParseError):
            return
        try:
            import numpy as np
        except (ImportError, OSError, RuntimeError):
            self.reason = "末端步进需要机器人端 NumPy"
            return
        self._np = np
        self._chains = {key: _IKChain(np, segments) for key, segments in chains.items()}
        self._bounds = {key: np.array(bounds).T for key, bounds in self.limits.items()}
        self._identity = np.eye(3)
        try:
            # Pay first-call LAPACK costs before the heartbeat loop starts.
            _, _, jac = self._chains["left"].forward([0.] * 7)
            np.linalg.svd(jac, full_matrices=False)
        except (np.linalg.LinAlgError, FloatingPointError):
            self.reason = "末端步进计算库初始化失败"
            return
        self.reason = ""

    def _feedback(self, key, positions):
        limits = self.limits[key]
        if (not isinstance(positions, list) or len(positions) != len(limits)
                or any(type(v) not in (int, float) or not lo <= v <= hi
                       for v, (lo, hi) in zip(positions, limits))):
            raise ValueError("机械臂或躯干反馈缺失或超出关节限位")
        return self._np.array(positions, dtype=float)

    def tip_position(self, side, q, torso):
        """Gripper origin in base_link, metres, at the measured arm and torso angles."""
        if self.reason:
            raise ValueError(self.reason)
        if type(side) is not str or side not in ("left", "right"):
            raise ValueError("机械臂选择无效")
        arm_q = self._feedback(side, q)
        torso_q = self._feedback("torso", torso)
        try:
            tip = self._chains[side].position(arm_q)
            position = self._chains["torso"].position(torso_q, tip).tolist()
        except FloatingPointError as exc:
            raise ValueError("末端位置计算异常") from exc
        if not all(map(math.isfinite, position)):
            raise ValueError("末端位置计算异常")
        return position

    def solve(self, side, current, axis, mm, torso=None):
        return self._waypoints(side, current, axis, mm, torso, time.monotonic())[-1]

    def plan(self, side, current, axis, mm, torso, reference, limits):
        """All IK and path validation share the original planning deadline."""
        started = time.monotonic()
        # Only a finite geometric fit error on a long move can trigger one
        # refinement. Limit, feedback and solver failures propagate immediately.
        for count in (3, 6):
            knots = self._waypoints(side, current, axis, mm, torso, started, count)
            path = CartesianPath(knots, reference, limits)
            if self._fits_path(path, side, axis, mm, torso, started):
                return path
            if abs(mm) <= 20:
                break
        raise IKPlanRejected("末端路径或朝向偏差过大，请减小步长")

    def _fits_path(self, path, side, axis, mm, torso, started):
        chain = self._chains[side]
        rotation = self._chains["torso"].rotation(torso)
        delta = rotation["xyz".index(axis)] * (mm / 1000.)
        np = self._np
        # Check the coupled path and the shifted motor reference independently.
        # Never change the measured origin or relax tool attitude to obtain IK.
        samples = 6 * len(path.segments)
        for actual, evaluate in ((True, path.measured), (False, path.command)):
            p0, r0, _ = chain.forward(evaluate(0))
            if not np.isfinite(p0).all() or not np.isfinite(r0).all():
                raise ValueError("末端路径计算数值异常")
            if actual:
                origin = p0
            else:
                path.reference_delta_mm = (rotation @ (p0-origin) * 1000).tolist()
                if math.hypot(*path.reference_delta_mm) > 3.:
                    raise IKPlanRejected("保持参考与实测末端距离超过 3 mm，请检查运控")
            for i in range(1, samples+1):
                _ik_check_time(started)
                fraction = i / samples
                p, r, _ = chain.forward(evaluate(fraction))
                error = math.hypot(*(p-p0-delta*fraction))
                if not math.isfinite(error) or not np.isfinite(r).all():
                    raise ValueError("末端路径计算数值异常")
                if error > (.00005 if actual else .0004) or np.max(abs(r-r0)) > (.0002 if actual else .005):
                    return False
        _ik_check_time(started)
        return True

    def _waypoints(self, side, current, axis, mm, torso, started, count=3):
        if self.reason:
            raise ValueError(self.reason)
        if (type(side) is not str or side not in ("left", "right")
                or type(axis) is not str or axis not in ("x", "y", "z")
                or not valid_ee_step(mm)):
            raise ValueError("末端步进参数无效")
        np = self._np
        start = self._feedback(side, current)
        # Keep torso and orientation fixed. Map base_link vectors into torso_link4.
        rotation = (self._identity if torso is None
                    else self._chains["torso"].rotation(self._feedback("torso", torso)))
        delta = rotation["xyz".index(axis)] * (mm / 1000.)
        chain = self._chains[side]
        lo, hi = self._bounds[side]
        q = start.copy()
        error = np.empty(6)
        points = [start.tolist()]
        for segment in range(1, count+1):
            for iteration in range(8):
                _ik_check_time(started)
                clearance = np.minimum(q - lo, hi - q)
                if clearance.min() < _IK_MARGIN:
                    raise IKPlanRejected("机械臂关节过于接近限位")
                p, r, jac = chain.forward(q)
                if segment == 1 and not iteration:
                    origin, attitude = p, r
                target = origin + delta * (segment/count)
                # Minimise motion of joints near a limit using a weighted damped
                # pseudoinverse. The redundant axis is free to share the motion.
                weights = np.maximum(.1, np.minimum(1., clearance / _IK_SOFT_LIMIT))
                try:
                    u, s, vt = np.linalg.svd(jac * weights, full_matrices=False)
                except (np.linalg.LinAlgError, FloatingPointError) as exc:
                    raise ValueError("末端求解失败") from exc
                if not (np.isfinite(s).all() and np.isfinite(u).all() and np.isfinite(vt).all()):
                    raise ValueError("末端求解数值异常")
                _ik_check_time(started)
                if s[-1] < .006 or s[0] > 150 * s[-1]:
                    raise IKPlanRejected("机械臂接近奇异位形或关节限位")
                error[:3] = target - p
                diff = attitude @ r.T
                skew = (diff - diff.T) * .5
                error[3:] = skew[2, 1], skew[0, 2], skew[1, 0]
                if math.hypot(*error[:3]) <= 2e-5 and math.hypot(*error[3:]) <= 5e-5:
                    points.append(q.tolist())
                    break
                error[3:] *= _IK_LEVER
                step = weights * (vt.T @ ((s / (s*s + .002**2)) * (u.T @ error)))
                q += step / max(1., abs(step).max() / .045)
                if not np.isfinite(q).all():
                    raise ValueError("末端求解数值异常")
            else:
                raise IKPlanRejected("末端目标不可达或求解未收敛")
        _ik_check_time(started)
        return points
