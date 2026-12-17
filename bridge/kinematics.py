"""Local R1 Pro arm kinematics. No ROS, SDK commands or mesh access."""
import math
from pathlib import Path
import time
import xml.etree.ElementTree as _ik_xml


_IK_LEVER = .30  # metres per radian, for both Jacobian and residual


def _ik_vector(text):
    v = tuple(float(part) for part in text.split())
    if len(v) != 3 or any(not math.isfinite(x) or abs(x) > 10 for x in v):
        raise ValueError
    return v


def _ik_read():
    source = Path("~/galaxea/sdk/r1pro_urdf/share/r1pro_urdf/urdf/r1pro_2026.urdf").expanduser()
    with source.open("rb") as stream:
        raw = stream.read(262145)
    if len(raw) > 262144 or b"\0" in raw or b"<!DOCTYPE" in raw or b"<!ENTITY" in raw:
        raise ValueError
    root = _ik_xml.fromstring(raw.decode("utf-8"))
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
        self.joints = []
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
                self.joints.append((p, r, r @ np.array(axis), r @ k, r @ k @ k))
                p, r = np.zeros(3), np.eye(3)
        self.tip_p, self.tip_r = p, r

    def forward(self, q):
        np = self.np
        p, r = np.zeros(3), np.eye(3)
        origins = np.empty((len(q), 3))
        axes = np.empty_like(origins)
        for i, (t, base, axis, k, k2) in enumerate(self.joints):
            p += r @ t
            origins[i], axes[i] = p, r @ axis
            r = r @ (base + math.sin(q[i]) * k + (1 - math.cos(q[i])) * k2)
        tip = p + r @ self.tip_p
        # Geometric Jacobian expressed in this chain's parent frame.
        jacobian = np.vstack((np.cross(axes, tip - origins).T, _IK_LEVER * axes.T))
        return tip, r @ self.tip_r, jacobian


class ArmKinematics:
    """Read once before enabling control. Keep limit reporting independent of NumPy."""
    def __init__(self):
        self.limits = {}
        self.reason = "机械臂模型缺失或关节链无效"
        try:
            chains, self.limits = _ik_read()
        except (OSError, RuntimeError, ValueError, KeyError, _ik_xml.ParseError):
            return
        try:
            import numpy as np
        except (ImportError, OSError, RuntimeError):
            self.reason = "末端步进需要机器人端 NumPy"
            return
        self._np = np
        self._chains = {key: _IKChain(np, segments) for key, segments in chains.items()}
        try:
            # Pay first-call LAPACK costs before the heartbeat loop starts.
            _, _, jac = self._chains["left"].forward([0.] * 7)
            np.linalg.svd(jac, full_matrices=False)
        except np.linalg.LinAlgError:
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

    def solve(self, side, current, axis, mm, torso=None):
        if self.reason:
            raise ValueError(self.reason)
        if (type(side) is not str or side not in ("left", "right")
                or type(axis) is not str or axis not in ("x", "y", "z")
                or type(mm) is not int or not 1 <= abs(mm) <= 20):
            raise ValueError("末端步进参数无效")
        deadline = time.monotonic() + .012
        np = self._np
        start = self._feedback(side, current)
        delta = np.eye(3)["xyz".index(axis)] * (mm / 1000.)
        # Keep torso and orientation fixed. Map base_link vectors into torso_link4.
        if torso is not None:
            _, rotation, _ = self._chains["torso"].forward(self._feedback("torso", torso))
            delta = rotation.T @ delta
        chain = self._chains[side]
        lo, hi = np.array(self.limits[side]).T
        q = start.copy()
        for iteration in range(8):
            if time.monotonic() >= deadline:
                raise ValueError("末端求解超时")
            clearance = np.minimum(q - lo, hi - q)
            if clearance.min() < math.radians(.5):
                raise ValueError("机械臂关节过于接近限位")
            p, r, jac = chain.forward(q)
            if not iteration:
                target, attitude = p + delta, r
            # Minimise motion of joints near a limit using a weighted damped
            # pseudoinverse. The redundant axis is free to share the motion.
            weights = np.clip(clearance / math.radians(15), .1, 1.)
            try:
                u, s, vt = np.linalg.svd(jac * weights, full_matrices=False)
            except np.linalg.LinAlgError as exc:
                raise ValueError("末端求解失败") from exc
            if s[-1] < .006 or s[0] > 150 * s[-1]:
                raise ValueError("机械臂接近奇异位形或关节限位")
            dp = target - p
            diff = attitude @ r.T
            skew = (diff - diff.T) * .5
            dr = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
            if np.linalg.norm(dp) <= 2e-5 and np.linalg.norm(dr) <= 5e-5:
                if time.monotonic() >= deadline:
                    raise ValueError("末端求解超时")
                return q.tolist()
            error = np.concatenate((dp, _IK_LEVER * dr))
            step = weights * (vt.T @ ((s / (s*s + .002**2)) * (u.T @ error)))
            q += step / max(1., abs(step).max() / .045)
            if not np.isfinite(q).all() or abs(q - start).max() > math.radians(5):
                raise ValueError("末端步进所需关节变化超过 5°，请减小步长")
        raise ValueError("末端目标不可达或求解未收敛")
