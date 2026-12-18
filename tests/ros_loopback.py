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


def main():
    events = []
    received = []
    with patch("rclpy.node.Node", TestNode):
        b = Bridge()
    helper = TestNode("helper", context=b._context)
    for name, msg_type in b._commands.items():
        helper.create_subscription(msg_type, "/motion_target/"+name,
                                   lambda msg, name=name: received.append(name), 1)
    b._executor.add_node(helper)
    g = Guard(b, "2.4.0", events.append)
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
        for _ in range(10):
            tick()
        assert not b._pubs and status()["data"]["feedback"]["chassis"]["vx"] == 0.0
        tick(dict(op="arm"))
        for _ in range(100):
            if received:
                break
            tick()
        assert g.enabled and b._pubs and received, events[-2:]
        tick(dict(op="pulse", dir="forward", speed=.03))
        for _ in range(20):
            tick()
        assert g.velocity == (.03, 0., 0.) and "target_speed_chassis" in received
        tick(dict(op="stop"))
        assert not g.enabled and not b._pubs
        print("PASS · local DDS, feedback display, enable, drive and operator release")
    finally:
        g.stop()
        b._executor.remove_node(helper)
        helper.destroy_node()
        b.shutdown()


if __name__ == "__main__":
    main()
