"""R1 Pro 2026 ROS 2 Humble transport. No SDK startup or motion on connect.

Robot feedback is telemetry for the operator interface only. Nothing in this
module gates, pauses or revokes control.
"""
import json
import math
import os
import re
import socket
import threading
import time
from pathlib import Path

PERIOD = 0.02
STATUS_PERIOD = 0.10
TURN_SPEED = {0.03: 0.1, 0.06: 0.2, 0.1: 0.3}
EE_SPEEDS_MM_S = (7.5, 15, 30)
DIRECTIONS = {
    "stop": (0, 0, 0), "forward": (1, 0, 0), "back": (-1, 0, 0),
    "left": (0, 1, 0), "right": (0, -1, 0),
    "turn_left": (0, 0, 1), "turn_right": (0, 0, -1),
}
ZERO = (0.0, 0.0, 0.0)
# R1 Pro 2026 URDF limits, radians. Shoulder J2 is mirrored on the right.
LEFT_LIMITS = ((-4.4331467075, 1.2915467075), (-0.1570467075, 3.1241467075),
               (-2.3387427075, 2.3387427075), (-2.0769467075, 0.3316467075),
               (-2.3387427075, 2.3387427075), (-1.0297447075, 1.0297447075),
               (-1.5533467075, 1.5533467075))
LIMITS = {"left": LEFT_LIMITS, "right": (LEFT_LIMITS[0], (-3.1241467075, 0.1570467075), *LEFT_LIMITS[2:])}
JOG_SPEED = 0.15  # rad/s
JOG_ACCEL = 0.5   # rad/s²
JOG_JERK = 2.5    # rad/s³


class Rejected(Exception):
    """A command cannot be formed. The control session stays enabled."""


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def vector(values, length):
    return isinstance(values, list) and len(values) == length and all(map(number, values))


def read_text(path):
    try:
        return Path(path).expanduser().read_text(encoding="utf-8").strip()
    except (OSError, UnicodeError):
        return ""


def sdk_version(text):
    match = re.search(r"package_name['\"]?\s*:\s*['\"]?galaxea-sdk-v(\d+\.\d+\.\d+)-", text)
    return match.group(1) if match else ""


def emit(message):
    # A full output pipe must never stall the control loop.
    line = (json.dumps(message, ensure_ascii=False, allow_nan=False) + "\n").encode()
    if os.write(1, line) != len(line):
        raise BrokenPipeError


def event(level, message):
    return {"type": "event", "level": level, "message": message}


def acquire_lock():
    # Linux abstract sockets are released on process death, even after SIGKILL.
    lock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        lock.bind("\0galaxea_r1pro_ros_console")
    except OSError:
        lock.close()
        raise Rejected("其他控制台已占用机器人")
    return lock


def arm_limits(side, sdk_limits):
    # Fallback values may narrow, but never widen, the robot's URDF limits.
    found = sdk_limits.get(side, LIMITS[side])
    if (not isinstance(found, (tuple, list)) or len(found) != 7
            or any(not isinstance(pair, (tuple, list)) or not vector(list(pair), 2) for pair in found)):
        raise Rejected("机械臂关节限位无效")
    return [(max(lo, low), min(hi, high)) for (lo, hi), (low, high) in zip(LIMITS[side], found)]


def separation(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def _ros_numbers(values, count):
    if len(values) != count:
        raise ValueError("unexpected joint count")
    result = [float(value) for value in values]
    if not all(map(math.isfinite, result)):
        raise ValueError("non-finite robot data")
    return result


def _ros_level(value):
    return value[0] if isinstance(value, bytes) and len(value) == 1 else int(value)


def _ros_faults(message):
    errors = message.errors
    active = [
        {"name": str(e.name)[:80], "error_code": _ros_level(e.error_code),
         "error_description": str(e.error_description)[:160]}
        for e in errors if _ros_level(e.error_code) != 0
    ]
    return {"total": len(errors), "name_id": str(message.name_id)[:80], "active": active}


def _ros_arm(message):
    return {"pos": _ros_numbers(message.position, 7),
            "vel": _ros_numbers(message.velocity, 7) if len(message.velocity) else []}


def _ros_grip(message):
    return {"pos": _ros_numbers(message.position, 1)[0],
            "effort": _ros_numbers(message.effort, 1)[0] if len(message.effort) else None}


def _ros_pose(message):
    p = message.pose.position
    return {"pos": _ros_numbers([p.x, p.y, p.z], 3), "frame": message.header.frame_id}


def _ros_chassis(message):
    v = message.twist
    velocity = dict(zip(("vx", "vy", "wz"), _ros_numbers([v.linear.x, v.linear.y, v.angular.z], 3)))
    stamp = message.header.stamp
    velocity["stamp_s"] = stamp.sec + stamp.nanosec * 1e-9
    return velocity


def _ros_bms(message):
    values = _ros_numbers([message.capital, message.voltage, message.current], 3)
    return dict(zip(("soc", "voltage", "current"), values))


class Bridge:
    def __init__(self):
        # Import only when actually starting the on-robot process.
        import rclpy
        from rclpy.context import Context
        from rclpy.duration import Duration, Infinite
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from diagnostic_msgs.msg import DiagnosticStatus
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from hdas_msg.msg import Bms, ControllerSignalStamped, FeedbackStatus
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._samples = {}
        self._pubs = {}
        self._commands = {"target_speed_chassis": TwistStamped, "brake_mode": Bool}
        feedback = {
            "mode": ("/controller", ControllerSignalStamped, lambda m: int(m.data.mode)),
            "hdas": ("/fault_code/hdas", DiagnosticStatus, lambda m: _ros_level(m.level)),
            "torso": ("/hdas/feedback_torso", JointState, lambda m: _ros_numbers(m.position, 4)),
            "chassis": ("/motion_control/chassis_speed", TwistStamped, _ros_chassis),
            "faults": ("/hdas/feedback_status_chassis", FeedbackStatus, _ros_faults),
            "bms": ("/hdas/bms", Bms, _ros_bms),
        }
        for side in ("left", "right"):
            feedback["arm_" + side] = ("/hdas/feedback_arm_" + side, JointState, _ros_arm)
            feedback["gripper_" + side] = ("/hdas/feedback_gripper_" + side, JointState, _ros_grip)
            feedback["ee_" + side] = ("/motion_control/pose_ee_arm_" + side, PoseStamped, _ros_pose)
            self._commands["target_joint_state_arm_" + side] = JointState
            self._commands["target_position_gripper_" + side] = JointState
        self._write_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                     deadline=Infinite, liveliness_lease_duration=Infinite,
                                     lifespan=Duration(nanoseconds=150_000_000))
        read_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)
        self._context = Context()
        rclpy.init(args=[], context=self._context)
        self._node = Node("r1_console_" + str(os.getpid()), context=self._context,
                          enable_rosout=False, start_parameter_services=False, use_global_arguments=False)
        self._executor = SingleThreadedExecutor(context=self._context)
        try:
            for key, (topic, msg_type, decode) in feedback.items():
                self._node.create_subscription(msg_type, topic,
                    lambda msg, k=key, f=decode: self._receive(k, f, msg), read_qos)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, name="ros-feedback", daemon=True)
            self._thread.start()
        except Exception:
            self._executor.shutdown()
            self._node.destroy_node()
            self._context.try_shutdown()
            raise

    def _spin(self):
        while not self._stop.is_set():
            self._executor.spin_once(timeout_sec=0.05)

    def _receive(self, key, decode, message):
        # The latest decodable sample stays on display until a newer one arrives.
        try:
            value = decode(message)
        except (IndexError, ValueError, TypeError, AttributeError, OverflowError):
            return
        with self._lock:
            self._samples[key] = (time.monotonic(), value)

    def snapshot(self):
        with self._lock:
            now = time.monotonic()
            samples = self._samples.copy()
        ages = {key: now - stamp for key, (stamp, _) in samples.items()}
        feedback = {key: value for key, (_, value) in samples.items()}
        mode = feedback.pop("mode", None)
        hdas = feedback.pop("hdas", None)
        torso = feedback.pop("torso", None)
        data = {"feedback": feedback, "t": time.time(),
                "ros": {"online": bool(samples), "feedback_age_s": ages}}
        return {"mode": mode, "hdas": hdas, "torso": torso, "captured_at": now, "data": data}

    def open(self):
        from rclpy.qos_event import PublisherEventCallbacks
        if self._pubs:
            return
        if self._stop.is_set():
            raise RuntimeError("ROS 2 已关闭")
        try:
            for key, msg_type in self._commands.items():
                self._pubs[key] = self._node.create_publisher(
                    msg_type, "/motion_target/" + key, self._write_qos,
                    event_callbacks=PublisherEventCallbacks(use_default_callbacks=False))
        except Exception:
            self.close()
            raise

    def _publish(self, key, msg):
        publisher = self._pubs.get(key)
        if publisher is None:
            raise RuntimeError("尚未申请控制权")
        if hasattr(msg, "header"):
            msg.header.stamp = self._node.get_clock().now().to_msg()
        publisher.publish(msg)

    def drive(self, vx, vy, wz):
        key = "target_speed_chassis"
        msg = self._commands[key]()
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = _ros_numbers([vx, vy, wz], 3)
        self._publish(key, msg)

    def brake(self, engaged):
        if not isinstance(engaged, bool):
            raise ValueError("无效的制动模式")
        self._publish("brake_mode", self._commands["brake_mode"](data=engaged))

    def arm(self, side, positions, speed):
        if side not in ("left", "right") or not math.isfinite(speed) or speed <= 0:
            raise ValueError("无效的机械臂参数")
        key = "target_joint_state_arm_" + side
        msg = self._commands[key]()
        msg.position = _ros_numbers(positions, 7)
        msg.velocity = [float(speed)] * 7
        self._publish(key, msg)

    def grip(self, side, position):
        if side not in ("left", "right") or not 0 <= position <= 100:
            raise ValueError("无效的夹爪参数")
        key = "target_position_gripper_" + side
        msg = self._commands[key]()
        msg.position = [float(position)]
        self._publish(key, msg)

    def close(self):
        while self._pubs:
            _, publisher = self._pubs.popitem()
            self._node.destroy_publisher(publisher)

    def shutdown(self):
        if self._stop.is_set():
            return
        self._stop.set()
        self._thread.join()
        try:
            self.close()
        finally:
            self._executor.shutdown()
            self._node.destroy_node()
            self._context.try_shutdown()
