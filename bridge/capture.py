"""Single read-only, source-stamped snapshot. Independent of the motion bridge."""
import math
import os
import time
from collections import deque
from contextlib import ExitStack
from concurrent.futures import ThreadPoolExecutor


_CAPTURE_TOPICS = {
    "head_left": "/hdas/camera_head/left_raw/image_raw_color/compressed",
    "head_right": "/hdas/camera_head/right_raw/image_raw_color/compressed",
    "wrist_left": "/hdas/camera_wrist_left/color/image_raw/compressed",
    "wrist_right": "/hdas/camera_wrist_right/color/image_raw/compressed",
    "left": "/hdas/feedback_arm_left",
    "right": "/hdas/feedback_arm_right",
    "torso": "/hdas/feedback_torso",
    "chassis": "/motion_control/chassis_speed",
    "gripLeft": "/hdas/feedback_gripper_left",
    "gripRight": "/hdas/feedback_gripper_right",
}
_VIEW_NAMES = ("head_left", "head_right", "wrist_left", "wrist_right")
_OPENINGS = ("gripLeft", "gripRight")
_CAPTURE_AGE = 250_000_000  # ns, including decoder latency
_CAPTURE_SKEW = 10_000_000


class _CaptureDecoder:
    """Each H.264 picture arrives as one access unit with its own ROS header."""
    def __init__(self):
        self.codec = None
        self.pending = deque(maxlen=12)
        self.last_stamp = 0
        self.ready = False

    def decode(self, message, stamp):
        if not 4 <= len(message.data) <= 2*1024*1024:
            return None
        data = bytes(message.data)
        if data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9"):
            self.codec = None
            self.ready = False
            self.pending.clear()
            return stamp, data
        if "264" not in message.format and not data.startswith((b"\0\0\1", b"\0\0\0\1")):
            raise ValueError("相机编码不支持测量")
        try:
            import av
        except (ImportError, OSError) as exc:
            raise ValueError("机器人缺少 PyAV，无法同步解码 H.264") from exc
        if self.codec is None:
            self.codec = av.CodecContext.create("h264", "r")
            self.codec.thread_count = 2
            self.codec.thread_type = "SLICE"
        # A dropped reference at 30 Hz may produce a plausible but wrong
        # picture without any decoder error. Resume only on a new keyframe.
        if stamp-self.last_stamp > 50_000_000:
            self.pending.clear()
            self.ready = False
        self.last_stamp = stamp
        packet = av.Packet(data)
        packet.pts = stamp
        self.pending.append(stamp)
        try:
            frames = self.codec.decode(packet)
        except (ValueError, OSError):
            self.ready = False
            return None
        if not frames:
            return None
        if len(frames) != 1 or frames[0].is_corrupt or frames[0].pts not in self.pending:
            self.ready = False
            return None
        frame = frames[0]
        self.pending.remove(frame.pts)
        self.ready |= frame.key_frame
        if not self.ready:
            return None
        # A delayed/reordered frame must never inherit the latest packet stamp.
        return frame.pts, frame


def _as_bgr(frame, size):
    # Defer expansion until exactly four frames have been matched. The short
    # history holds compressed JPEG bytes or PyAV's native YUV frames.
    if isinstance(frame, bytes):
        import cv2
        import numpy as np
        mode = cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION
        image = cv2.imdecode(np.frombuffer(frame, np.uint8), mode)
        if image is None:
            raise ValueError("相机图像解码失败")
    else:
        image = frame.to_ndarray(format="bgr24")
    if image.shape[1::-1] != size:
        raise ValueError("相机分辨率与标定不一致")
    return image


class _CaptureWindow:
    def __init__(self, sizes, workers=None):
        if set(sizes) != set(_VIEW_NAMES):
            raise ValueError("缺少四路相机标定")
        self.sizes = {k: tuple(sizes[k]) for k in _VIEW_NAMES}
        self.decoders = {k: _CaptureDecoder() for k in _VIEW_NAMES}
        self.history = {key: deque(maxlen=4 if key in self.decoders else 96)
                        for key in _CAPTURE_TOPICS}
        self.latest = {}
        self.decoded = set()
        self.saw_sync = False
        self.workers = workers
        self.jobs = {k: deque() for k in _VIEW_NAMES}

    def _collect(self):
        for key, jobs in self.jobs.items():
            while jobs and jobs[0].done():
                result = jobs.popleft().result()
                if result:
                    self.history[key].append(result)

    def receive(self, key, message, now):
        stamps = message.header.stamp
        stamp = stamps.sec*1_000_000_000 + stamps.nanosec
        history = self.history[key]
        if (not 0 <= stamps.nanosec < 1_000_000_000 or stamp <= self.latest.get(key, 0)
                or not 0 <= now-stamp <= _CAPTURE_AGE):
            history.clear()
            if key in self.decoders:
                self.decoders[key] = _CaptureDecoder()
                while self.jobs[key]:
                    self.jobs[key].popleft().cancel()
            return
        self.latest[key] = stamp
        if key in self.decoders:
            decode = self.decoders[key].decode
            if self.workers:
                # One serial worker per camera preserves codec state while ROS
                # keeps receiving the faster joint feedback. Never queue a
                # whole GOP. A dropped picture forces a keyframe on recovery.
                if len(self.jobs[key]) < 4:
                    self.jobs[key].append(self.workers[key].submit(decode, message, stamp))
            else:
                result = decode(message, stamp)
                if result:
                    history.append(result)
            return
        if key in _OPENINGS:
            # HDAS reports the total opening of the jaws in millimetres.
            values = list(message.position)
            valid = len(values) == 1 and 0 <= values[0] <= 100
        elif key == "chassis":
            v = message.twist
            values = [v.linear.x, v.linear.y, v.angular.z]
            valid = all(abs(x) < .01 for x in values)
        else:
            values = list(message.position)
            velocity = message.velocity
            valid = (len(values) == (4 if key == "torso" else 7) and all(map(math.isfinite, values))
                     and len(velocity) in (0, len(values)) and all(abs(v) < .05 for v in velocity))
        if not valid:
            history.clear()
        else:
            history.append((stamp, values))

    def _pose(self, start, end):
        # Require 40 ms of stillness either side of all exposures. Use the
        # actual sample nearest their midpoint, never extrapolate across gaps.
        middle = (start + end)//2
        pose = {}
        for key in ("left", "right", "torso", "chassis"):
            records = self.history[key]
            if not records or records[0][0] > start-40_000_000 or records[-1][0] < end+40_000_000:
                return None
            samples = []
            for stamp, value in records:
                if stamp <= start-40_000_000:
                    samples.clear()
                if samples and stamp-samples[-1][0] > 30_000_000:
                    return None
                samples.append((stamp, value))
                if stamp >= end+40_000_000:
                    break
            stamp, pos = min(samples, key=lambda item: abs(item[0]-middle))
            if abs(stamp-middle) > _CAPTURE_SKEW:
                return None
            if key != "chassis":
                if any(max(axis)-min(axis) > .0015 for axis in zip(*(v for _, v in samples))):
                    return None
                pose[key] = pos
        # Finger travel only affects rendering. The wrist mount and gripper
        # origin are fixed on the gripper link, independent of the jaw opening.
        for key in _OPENINGS:
            samples = self.history[key]
            pose[key] = None
            if samples:
                stamp, opening = min(samples, key=lambda item: abs(item[0]-middle))
                if abs(stamp-middle) <= _CAPTURE_SKEW:
                    pose[key] = opening[0]
        return pose

    def views(self, now):
        self._collect()
        frames = {key: self.history[key] for key in _VIEW_NAMES}
        self.decoded.update(k for k, entries in frames.items() if entries)
        if not all(frames.values()):
            return None
        # Each possible newest exposure defines one interval. Pick the newest
        # available frame in every other stream no later than that exposure.
        ends = sorted({t for entries in frames.values() for t, _ in entries
                       if 0 <= now-t <= _CAPTURE_AGE}, reverse=True)
        for end in ends:
            matched = {}
            start = end
            for key, entries in frames.items():
                item = max((v for v in entries if end-_CAPTURE_SKEW <= v[0] <= end),
                           key=lambda v: v[0], default=None)
                if item is None:
                    break
                start = min(start, item[0])
                matched[key] = item[1]
            else:
                if now-start > _CAPTURE_AGE:
                    continue
                self.saw_sync = True
                pose = self._pose(start, end)
                if pose:
                    images = {k: _as_bgr(frame, self.sizes[k]) for k, frame in matched.items()}
                    # Compute the exposure time from matched source stamps,
                    # independent of decoder, rendering and transfer latency.
                    return images, pose, (start+end)//2_000_000, (end-start)/1_000_000
        return None

    def timeout_reason(self):
        labels = {"head_left": "头部左目", "head_right": "头部右目",
                  "wrist_left": "左腕", "wrist_right": "右腕"}
        missing = [labels[key] for key in _VIEW_NAMES if key not in self.decoded]
        if missing:
            return "测量取帧超时，未取得有效图像：" + "、".join(missing)
        if not self.saw_sync:
            return "测量取帧超时，未找到时间差在 10 ms 内的四路图像"
        return "测量取帧超时，缺少拍摄时刻的稳定关节或底盘反馈"


def _wait_for_capture(node, window, spin_once, cancelled=None):
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        if cancelled and cancelled():
            raise ValueError("测量已取消")
        spin_once(node, timeout_sec=.02)
        result = window.views(time.time_ns())
        if result:
            for key, topic in _CAPTURE_TOPICS.items():
                if node.count_publishers(topic) != 1:
                    if key in _OPENINGS:
                        result[1][key] = None
                    else:
                        raise ValueError("测量数据来源不唯一，请检查 ROS 话题")
            return result
    raise ValueError(window.timeout_reason())


def capture_views(sizes, cancelled=None):
    """Return images, pose, source midpoint (ms) and span (ms) after unsubscribing."""
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import TwistStamped
    from sensor_msgs.msg import CompressedImage, JointState

    node = None
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node("console_measure_" + str(os.getpid()),
                                 enable_rosout=False, start_parameter_services=False)
        with ExitStack() as pool:
            workers = {k: pool.enter_context(ThreadPoolExecutor(max_workers=1)) for k in _VIEW_NAMES}
            window = _CaptureWindow(sizes, workers)
            for key, topic in _CAPTURE_TOPICS.items():
                cls = CompressedImage if key in window.decoders else (
                    TwistStamped if key == "chassis" else JointState)
                node.create_subscription(cls, topic,
                    lambda msg, k=key: window.receive(k, msg, time.time_ns()), qos_profile_sensor_data)
            return _wait_for_capture(node, window, rclpy.spin_once, cancelled)
    finally:
        if node:
            node.destroy_node()
        rclpy.try_shutdown()
