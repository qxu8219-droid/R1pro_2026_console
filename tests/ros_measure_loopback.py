"""Local Humble integration test. Only synthetic, randomly prefixed sensor traffic."""
import os
import secrets
import sys
import threading
from fractions import Fraction
from pathlib import Path
from unittest.mock import patch

for key in ("ROS_DISCOVERY_SERVER", "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)
os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="98", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.context import Context
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState

from bridge import capture


def compressed(texture, encoding):
    if encoding == "jpeg":
        return cv2.imencode(".jpg", texture)[1].tobytes()
    import av
    codec = av.CodecContext.create("libx264", "w")
    codec.height, codec.width = texture.shape
    codec.time_base = Fraction(1, 30)
    codec.pix_fmt = "yuv420p"
    codec.options = {"preset": "ultrafast", "tune": "zerolatency", "crf": "14"}
    packet, = codec.encode(av.VideoFrame.from_ndarray(texture, format="gray"))
    return bytes(packet)


def loopback(encoding):
    prefix = "/measure_test_" + secrets.token_hex(10)
    topics = {key: prefix + topic for key, topic in capture._CAPTURE_TOPICS.items()}
    context = Context()
    rclpy.init(args=[], context=context)
    sensor = Node("synthetic_sensor", context=context)
    messages = {"chassis": TwistStamped()}
    for side in ("left", "right", "torso"):
        messages[side] = JointState(position=[0.]*(4 if side == "torso" else 7))
    # Only one gripper is present; the other is optional.
    messages["gripLeft"] = JointState(position=[31.])
    size = (640, 480) if encoding == "jpeg" else (1920, 1536)
    # Larger patches avoid exceeding default DDS transport buffers with noise.
    pattern = np.random.default_rng(34).integers(0, 256, (96, 120), dtype=np.uint8)
    texture = cv2.resize(pattern, size, interpolation=cv2.INTER_NEAREST)
    shifts = dict(head_left=0, head_right=-40, wrist_left=10, wrist_right=-12)
    for name, offset in shifts.items():
        image = compressed(np.roll(texture, offset, axis=1), encoding)
        messages[name] = CompressedImage(format=encoding, data=image)
    sources = {key: sensor.create_publisher(type(msg), topics[key], qos_profile_sensor_data)
               for key, msg in messages.items()}
    stop = threading.Event()

    def publish():
        tick = 0
        while not stop.wait(.005):
            stamp = sensor.get_clock().now().to_msg()
            for key, msg in messages.items():
                if tick % 6 and key in shifts:
                    continue
                msg.header.stamp = stamp
                sources[key].publish(msg)
            tick += 1

    create_publisher = Node.create_publisher

    def metadata_only(node, cls, topic, *args, **kwargs):
        # Humble creates its own parameter-event writer at node construction.
        assert topic == "/parameter_events", topic
        return create_publisher(node, cls, topic, *args, **kwargs)

    worker = threading.Thread(target=publish)
    worker.start()
    try:
        with patch.object(capture, "_CAPTURE_TOPICS", topics), patch.object(
                Node, "create_publisher", metadata_only):
            views, joints, captured_at, skew_ms = capture.capture_views({k: list(size) for k in shifts})
        assert joints == {"left": [0.]*7, "right": [0.]*7, "torso": [0.]*4,
                          "gripLeft": 31., "gripRight": None}
        assert skew_ms == 0
        assert 0 <= sensor.get_clock().now().nanoseconds // 1_000_000 - captured_at < 5000
        for name, offset in shifts.items():
            expected = np.roll(texture, offset, axis=1)
            actual = cv2.cvtColor(views[name], cv2.COLOR_BGR2GRAY)
            assert cv2.absdiff(actual, expected).mean() < 3
    finally:
        stop.set()
        worker.join()
        sensor.destroy_node()
        context.try_shutdown()
    print("Read-only four-camera snapshot on isolated ROS 2 loopback passed", encoding)


if __name__ == "__main__":
    loopback("jpeg")
    try:
        import av
    except ImportError:
        print("Skipped H.264 (PyAV missing)")
    else:
        loopback("h264")
