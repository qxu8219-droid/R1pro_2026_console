"""Optional integration test with local ROS 2 Humble, never the robot's graph.

Run from the project directory after sourcing Humble. Remap ALL our topics under
a per-process random prefix before creating any ROS object. No SSH or Galaxea SDK.
"""
import os
import secrets
import sys
import time
import types
from pathlib import Path
from unittest.mock import patch

for key in ("ROS_DISCOVERY_SERVER", "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
    os.environ.pop(key, None)
os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="97", RMW_IMPLEMENTATION="rmw_fastrtps_cpp")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from bridge.ros import Bridge
from bridge.guard import Guard

PREFIX = "/test_r1_" + secrets.token_hex(12)
# The custom messages are never transmitted. Sensor samples below are synthetic.
sys.modules["hdas_msg.msg"] = types.SimpleNamespace(
    Bms=Bool, ControllerSignalStamped=Bool, FeedbackStatus=Bool)


class TestNode(Node):
    def create_publisher(self, cls, topic, *a, **kw):
        return super().create_publisher(cls, PREFIX+topic, *a, **kw)

    def create_subscription(self, cls, topic, *a, **kw):
        return super().create_subscription(cls, PREFIX+topic, *a, **kw)

    def get_subscriptions_info_by_topic(self, topic, *a, **kw):
        return super().get_subscriptions_info_by_topic(PREFIX+topic, *a, **kw)

    def get_publishers_info_by_topic(self, topic, *a, **kw):
        return super().get_publishers_info_by_topic(PREFIX+topic, *a, **kw)


def main():
    events = []
    with patch("rclpy.node.Node", TestNode):
        b = Bridge()
    helper = TestNode("moca_adapter", context=b._context)
    sensor = TestNode("HDAS", context=b._context)
    sensor.create_publisher(Bool, "/controller", 1)
    for name, msg_type in b._commands.items():
        helper.create_subscription(msg_type, "/motion_target/"+name, lambda _: None, 1)
    g = Guard(b, "R1PRO", "2.4.0", events.append)
    fb = dict(mode=5, hdas=0, torso=[0.0]*4, faults={"active":[]}, bms={"soc":80},
              chassis=dict(vx=0.0,vy=0.0,wz=0.0))
    for side in ("left", "right"):
        fb["arm_"+side] = dict(pos=[0.0]*7,vel=[0.0]*7)
        fb["gripper_"+side] = dict(pos=50.0)
    def tick(*cmd):
        seconds, ns = divmod(time.monotonic_ns(), 10**9)
        fb["chassis"]["stamp_s"] = seconds + ns*1e-9
        msg = types.SimpleNamespace(header=types.SimpleNamespace(
            stamp=types.SimpleNamespace(sec=seconds, nanosec=ns)))
        for k, v in fb.items():
            b._receive(k, lambda _, value=v: value, msg)
        g.tick(cmd)
        time.sleep(0.005)
    def status():
        return next(e for e in reversed(events) if e["type"] == "status")
    try:
        for _ in range(200):
            tick()
            if not status()["reason"]:
                break
        assert not status()["reason"], status()["reason"]
        assert not b._pubs
        tick(dict(op="arm",stamp=status()["stamp"]))
        for _ in range(100):
            if g.enabled:
                break
            tick()
        assert g.enabled, events[-2:]
        for i in range(110):
            if i % 10 == 0:
                tick(dict(op="pulse", dir="forward" if i < 80 else "stop",speed=.03,stamp=status()["stamp"]))
            else:
                tick()
            assert g.enabled, events[-2:]
        # Loss of a motion heartbeat must brake, even if status subscription
        # and the controlling SSH session outlive the foreground UI.
        for _ in range(100):
            tick()
            if status()["data"]["state"]["control_paused"]:
                break
        assert g.enabled and g.lock and status()["data"]["state"]["control_paused"]
        assert status()["data"]["state"]["brake_requested"]
        for i in range(70):
            if i % 10 == 0:
                tick(dict(op="park_ack",stamp=status()["stamp"]))
            else:
                tick()
        assert g.enabled and status()["data"]["state"]["control_paused"]
        for _ in range(40):
            tick(dict(op="pulse",dir="stop",speed=.03,stamp=status()["stamp"]))
            if not status()["data"]["state"]["control_paused"]:
                break
        assert g.enabled and not status()["data"]["state"]["control_paused"]
        assert status()["data"]["state"]["brake_requested"] and not any(g.velocity)
        # An unrelated command source must revoke the session.
        conflict = helper.create_publisher(Bool, "/motion_target/brake_mode", 1)
        for _ in range(30):
            if not g.enabled:
                break
            conflict.publish(Bool(data=True))
            tick()
        assert not g.enabled and not b._pubs
        assert any("其他控制源" in e.get("message", "") for e in events), events[-2:]
        print("PASS · local DDS, enable, echoes, heartbeat pause, neutral recovery, conflict and release")
    finally:
        g.stop()
        helper.destroy_node()
        sensor.destroy_node()
        b.shutdown()


if __name__ == "__main__":
    main()
