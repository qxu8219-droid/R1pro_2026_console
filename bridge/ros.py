"""R1 Pro 2026 ROS 2 Humble transport. No SDK startup or motion on connect."""

import math
import os
import threading
import time
from bisect import bisect_left
from collections import deque
from itertools import combinations
from numbers import Real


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


def _ros_source_ns(message):
    stamp = getattr(getattr(message, "header", None), "stamp", None)
    sec, nsec = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
    if (type(sec) is not int or type(nsec) is not int
            or not 0 <= sec < 2**31 or not 0 <= nsec < 1_000_000_000):
        return None
    return sec * 1_000_000_000 + nsec or None


def _ros_neighbors(history, stamp):
    # An optimum can only contain the immediately preceding or following
    # sample. Check both because independently nearest samples may be >10 ms apart.
    index = bisect_left(history, (stamp,))
    return history[max(0, index - 1):index + 1]


def _ros_align(history, side, now):
    arm = history.get("arm_" + side)
    torso = history.get("torso")
    points = history.get("ee_" + side)
    if not arm or not torso or not points:
        return None
    newest = max(arm[-1][0], torso[-1][0], points[-1][0])
    for stamp, received, point in reversed(points):
        if newest - stamp >= 100_000_000 or now - received >= .1:
            break
        best = result = None
        for a, arm_time, pos in _ros_neighbors(arm, stamp):
            for t, torso_time, joints in _ros_neighbors(torso, stamp):
                oldest = min(stamp, a, t)
                span = max(stamp, a, t) - oldest
                # Source and monotonic clocks need not share an epoch. Bound
                # both the source backlog and the oldest local receipt.
                age = max(now - min(received, arm_time, torso_time), (newest - oldest) / 1e9)
                score = abs(stamp - a) + abs(stamp - t), span
                if span > 10_000_000 or age >= .1 or (best is not None and score >= best):
                    continue
                best = score
                result = dict(pos=list(pos), torso=list(joints), point=list(point),
                              stamp=stamp / 1e9, skew_ms=span / 1e6, age=age)
        if result is not None:
            return result
        # Only fall back when a newer EE point arrived ahead of joint feedback.
        if stamp <= min(arm[-1][0], torso[-1][0]):
            break
    return None


def _ros_still(history, limit, point=False, motor=False):
    """Require a continuous, multi-frame window in both source and receive time."""
    end, received, _ = history[-1]
    previous, arrival = end, received
    values = []
    for stamp, local, pos in reversed(history):
        if previous - stamp > 30_000_000 or not 0 <= arrival - local <= .030:
            return False
        values.append(pos)
        previous, arrival = stamp, local
        if end - stamp >= 80_000_000:
            break
    if (len(values) < 4 or end - previous < 60_000_000 or received - arrival < .060 - 1e-9
            or abs((end - previous) / 1e9 - (received - arrival)) > .025):
        return False
    # Two interleaved 200 Hz publishers may have distinct, increasing stamps.
    # Reject apparent motor rates above 300 Hz even if the targets agree.
    if motor and (len(values) - 1) * 1_000_000_000 > 300 * (end - previous):
        return False
    if point:
        return all(math.dist(a, b) <= limit for a, b in combinations(values, 2))
    return all(max(axis) - min(axis) <= limit for axis in zip(*values))


def _ros_arm_reference(history, side, now):
    # Unlike path monitoring, never substitute an older, better-aligned group
    # for the latest command and feedback when choosing an initial reference.
    streams = [history.get(k) for k in ("motor_" + side, "arm_" + side, "torso", "ee_" + side)]
    if not all(streams):
        return None
    stamps = [s[-1][0] for s in streams]
    span = max(stamps) - min(stamps)
    age = now - min(s[-1][1] for s in streams)
    if span > 10_000_000 or not 0 <= age < .05:
        return None
    motor, arm, torso, tip = streams
    if (not _ros_still(motor, .0005, motor=True) or not _ros_still(arm, .0015)
            or not _ros_still(torso, .0015) or not _ros_still(tip, .0003, point=True)):
        return None
    return dict(pos=list(motor[-1][2]), stamp=stamps[0] / 1e9, skew_ms=span / 1e6, age=age)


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
    # Use local monotonic receive time for interlocks, independent of ROS /clock.
    _expiry = {"mode": 0.35, "torso": 0.35, "hdas": 2.5, "chassis": 0.35, "faults": 2.2}
    _missing = {"mode": "遥控器信号过期", "hdas": "HDAS 诊断过期", "torso": "躯干反馈过期",
                "chassis": "底盘速度反馈过期", "faults": "底盘诊断过期"}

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
        self._frames = {}
        self._history = {}
        self._source_ns = {}
        self._motor_topics = {}
        self._motor_sources = {}
        self._motor_checked = -math.inf
        self._epoch = 0
        self._epoch_reason = ""
        self._blocked_reason = ""
        self._blocked_until = 0.0
        self._failure = ""
        self._graph_checked = -math.inf
        self._moca = False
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
        watched = {**self._commands, "target_joint_state_torso": JointState,
                   "target_pose_arm_left": PoseStamped, "target_pose_arm_right": PoseStamped}
        self._echoes = {key: deque(maxlen=80) for key in watched}
        # Humble's graph reports default deadlines as Infinite, not zero.
        self._write_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                     deadline=Infinite, liveliness_lease_duration=Infinite,
                                     lifespan=Duration(nanoseconds=150_000_000))
        read_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)
        watch_qos = QoSProfile(depth=12, reliability=ReliabilityPolicy.BEST_EFFORT,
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
            for key, msg_type in watched.items():
                self._node.create_subscription(msg_type, "/motion_target/" + key,
                    lambda msg, k=key: self._observe(k, msg), watch_qos)
            self._subscribe_references(watch_qos)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, name="ros-feedback", daemon=True)
            self._thread.start()
        except Exception:
            self._executor.shutdown()
            self._node.destroy_node()
            self._context.try_shutdown()
            raise

    def _subscribe_references(self, qos):
        # Optional observation only. This message type is never added to
        # _commands, and there is no motor publisher in this bridge.
        try:
            from hdas_msg.msg import MotorControl
        except (ImportError, OSError, RuntimeError):
            return
        for side in ("left", "right"):
            topic = "/motion_control/control_arm_" + side
            try:
                self._node.create_subscription(MotorControl, topic,
                    lambda msg, s=side: self._receive_motor(s, msg), qos)
            except Exception:
                # An unavailable optional type support library must not take
                # down the independent feedback and emergency-stop paths.
                continue
            self._motor_topics[side] = topic

    def _refresh_motor_sources(self):
        # Humble passes only the message to Python callbacks. Graph GIDs let
        # us invalidate history on topology changes, not identify a sample.
        for side, topic in self._motor_topics.items():
            sources = ()
            try:
                endpoints = self._node.get_publishers_info_by_topic(topic)
                names = sorted(e.node_name for e in endpoints)
                if (names in (["moca_adapter"], ["moca_adapter", "vr_controller"])
                        and all(e.topic_type == "hdas_msg/msg/MotorControl" for e in endpoints)):
                    sources = tuple(sorted((e.node_name, tuple(e.endpoint_gid)) for e in endpoints))
            except Exception:
                sources = ()
            with self._lock:
                if self._motor_sources.get(side) != sources:
                    self._history.pop("motor_" + side, None)
                    self._motor_sources[side] = sources

    def _receive_motor(self, side, message):
        key = "motor_" + side
        try:
            stamp = _ros_source_ns(message)
            if (type(message.mode) is not int or message.mode != 0 or message.name != ""
                    or len(message.p_des) != 7
                    or not all(isinstance(q, Real) and not isinstance(q, bool) for q in message.p_des)):
                raise ValueError
            pos = tuple(_ros_numbers(message.p_des, 7))
        except (AttributeError, TypeError, OverflowError, ValueError):
            stamp = None
        with self._lock:
            if (not self._motor_sources.get(side) or stamp is None
                    or stamp <= self._source_ns.get(key, 0)):
                self._history.pop(key, None)
                return
            self._source_ns[key] = stamp
            if key not in self._history:
                self._history[key] = deque(maxlen=24)
            self._history[key].append((stamp, time.monotonic(), pos))

    def _spin(self):
        try:
            while not self._stop.is_set():
                self._executor.spin_once(timeout_sec=0.05)
        except Exception:
            with self._lock:
                self._failure = self._epoch_reason = "ROS 2 反馈线程已中断"
                self._epoch += 1

    def _receive(self, key, decode, message):
        try:
            value = decode(message)
        except (IndexError, ValueError, TypeError, AttributeError, OverflowError):
            value = None
        with self._lock:
            now = time.monotonic()
            previous = self._samples.get(key)
            if value is None:
                self._samples.pop(key, None)
                self._history.pop(key, None)
                self._epoch_reason = f"反馈数据无效 · {key}"
                self._epoch += 1
                return
            if previous:
                stamp, old = previous
                if now - stamp > self._expiry.get(key, math.inf):
                    self._epoch_reason = f"反馈间隔异常 · {key} · {(now-stamp)*1000:.0f} ms"
                    self._epoch += 1
                elif ((key in ("mode", "hdas") and value != old)
                      or (key == "faults" and value["active"] != old["active"])):
                    self._epoch_reason = {"mode": "遥控器模式发生切换", "hdas": "HDAS 诊断状态改变",
                                          "faults": "底盘故障状态改变"}[key]
                    self._epoch += 1
            self._samples[key] = (now, value)
            if key == "chassis":
                # The guard can run slower than the velocity callbacks. Retain
                # every received frame between checks, including the sign.
                if key not in self._history:
                    self._history[key] = deque(maxlen=32)
                self._frames[key] = self._frames.get(key, 0) + 1
                velocity = (value["vx"], value["vy"], value["wz"])
                self._history[key].append((self._frames[key], value["stamp_s"], velocity, now))
            if key == "torso" or key.startswith(("arm_", "ee_")):
                stamp = _ros_source_ns(message)
                # Keep the high-water mark on a clock reset. Replayed messages
                # cannot renew an alignment or count as new settling frames.
                if stamp is None or stamp <= self._source_ns.get(key, 0):
                    self._samples.pop(key, None)
                    self._history.pop(key, None)
                    return
                self._source_ns[key] = stamp
                if key.startswith("ee_") and value.get("frame") != "base_link":
                    self._history.pop(key, None)
                    return
                if key not in self._history:
                    self._history[key] = deque(maxlen=24)  # ~120 ms at 200 Hz
                pos = value if key == "torso" else value["pos"]
                self._history[key].append((stamp, now, tuple(pos)))
                if key != "torso":
                    self._frames[key] = self._frames.get(key, 0) + 1

    def _observe(self, key, message):
        # Humble's Python callback omits publisher_gid. Consume each local echo
        # once, matching the entire stamped payload (Bool has only its value).
        with self._lock:
            now = time.monotonic()
            pending = self._echoes[key]
            while pending and pending[0][0] < now:
                pending.popleft()
            for index, (_, sent) in enumerate(pending):
                if message == sent:
                    del pending[index]
                    return
            self._blocked_reason = f"控制回声未匹配，可能有其他控制源 · /motion_target/{key}"
            self._epoch_reason = self._blocked_reason
            self._blocked_until = now + 1.0
            self._epoch += 1

    def _check_graph(self):
        from rclpy.qos import QoSCompatibility, qos_check_compatible
        now = time.monotonic()
        if now - self._motor_checked >= .05:
            self._refresh_motor_sources()
            self._motor_checked = now
        if now - self._graph_checked >= 0.2:
            def matched(key, cls):
                topic = "/motion_target/" + key
                expected = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
                matches = [e for e in self._node.get_subscriptions_info_by_topic(topic)
                           if e.node_name == "moca_adapter"]
                return (len(matches) == 1 and matches[0].topic_type == expected
                        and qos_check_compatible(self._write_qos, matches[0].qos_profile)[0]
                        != QoSCompatibility.ERROR)
            # Ambiguous DDS discovery could otherwise command several robots.
            controllers = self._node.get_publishers_info_by_topic("/controller")
            self._moca = (len(controllers) == 1 and controllers[0].node_name == "HDAS"
                          and all(matched(k, cls) for k, cls in self._commands.items()))
            self._graph_checked = now
        return self._moca

    def snapshot(self):
        moca = self._check_graph()
        with self._lock:
            now = time.monotonic()
            samples = self._samples.copy()
            frames = self._frames.copy()
            history = {key: tuple(items) for key, items in self._history.items()}
            epoch, epoch_reason = self._epoch, self._epoch_reason
            reason = self._failure or (self._blocked_reason if now < self._blocked_until else "")
        ages = {key: now - stamp for key, (stamp, _) in samples.items()}
        for key, limit in self._expiry.items():
            if ages.get(key, math.inf) > limit:
                samples.pop(key, None)
                reason = reason or self._missing[key]
        feedback = {key: value for key, (_, value) in samples.items()}
        mode = feedback.pop("mode", None)
        hdas = feedback.pop("hdas", None)
        torso = feedback.pop("torso", None)
        if mode != 5:
            reason = reason or "遥控器未处于上位机控制模式"
        if hdas != 0:
            reason = reason or "HDAS 诊断异常"
        if feedback.get("faults", {}).get("active"):
            reason = reason or "底盘存在故障"
        if not moca:
            reason = reason or "未匹配唯一的 HDAS 和 moca_adapter，请检查 DDS 域"
        ros = {"online": bool(samples) and not self._failure, "control_ready": moca,
               "feedback_age_s": ages}
        data = {"feedback": feedback, "ros": ros, "ok": ros["online"], "t": time.time(),
                "limits": {"max_vx": 0.1, "max_vy": 0.1, "max_wz": 0.3}, "acc_limits": {}}
        # Pair only this snapshot's records, outside the ROS callback lock.
        # Neither history nor aligned poses enter the desktop telemetry payload.
        aligned = {side: _ros_align(history, side, now) for side in ("left", "right")}
        references = {side: _ros_arm_reference(history, side, now) for side in ("left", "right")}
        return {"mode": mode, "hdas": hdas, "torso": torso, "epoch": epoch, "epoch_reason": epoch_reason, "frames": frames,
                "chassis_history": history.get("chassis", ()),
                "aligned": aligned, "arm_reference": references, "captured_at": now, "reason": reason, "data": data}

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
            self._graph_checked = -math.inf
        except Exception:
            self.close()
            raise

    def ready(self):
        # Our own command watcher also subscribes to each command topic.
        return (len(self._pubs) == len(self._commands) and self._check_graph()
                and all(p.get_subscription_count() >= 2 for p in self._pubs.values()))

    def _publish(self, key, msg):
        publisher = self._pubs.get(key)
        if publisher is None:
            raise RuntimeError("尚未申请控制权")
        if hasattr(msg, "header"):
            msg.header.stamp = self._node.get_clock().now().to_msg()
        with self._lock:
            self._echoes[key].append((time.monotonic() + 0.15, msg))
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
