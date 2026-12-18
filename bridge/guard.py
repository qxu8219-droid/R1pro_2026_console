"""ROS 2 controls. The SSH launcher prepends the transport and motion modules."""
import json
from concurrent.futures import ThreadPoolExecutor
from typing import NamedTuple
import math
import os
from pathlib import Path
import re
import select
import signal
import socket
import sys
import time

if __package__:
    from .kinematics import ArmKinematics, IKPlanRejected, valid_ee_step
    from .step import DistanceStep, ParkedDrift, PauseBrake


PERIOD = 0.02
EE_PREPARE_S = .200  # From a new idle request through its first stationary setpoint.
STATUS_PERIOD = 0.10
MAX_STAMP_AGE = 0.45
MAX_PULSE_AGE = 0.35
LINK_TIMEOUT = 1.5  # No acknowledged status on the SSH return path.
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
    """Fail closed on invalid input, stale telemetry, or conflicting control."""


class PauseRequired(Exception):
    """Revoke motion immediately, retaining only the stationary session."""


class PendingEE(NamedTuple):
    request: dict
    basis: tuple
    reference: dict
    limits: list
    fields: dict


def prepare_timeout(elapsed):
    return (f"末端规划超时（求解与复核 {elapsed*1000:.2f} ms，"
            f"限时 {EE_PREPARE_S*1000:.0f} ms）")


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
    # A full output pipe must end control, never stall the heartbeat watchdog.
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


def stationary(fb):
    return all(abs(fb["chassis"][key]) < 0.01 for key in ("vx", "vy", "wz"))


def readiness(sample, armed):
    if sample["reason"]:
        return sample["reason"]
    if sample["mode"] != 5:
        return "遥控器反馈已过期" if sample["mode"] is None else "遥控器未处于模式 5"
    if sample["hdas"] != 0:
        return "HDAS 诊断已过期" if sample["hdas"] is None else "HDAS 报告故障"
    if not vector(sample["torso"], 4):
        return "腰部关节反馈缺失或已过期"
    data = sample["data"]
    ros, fb = data["ros"], data["feedback"]
    if ros["online"] is not True or ros["control_ready"] is not True:
        return "ROS 控制反馈未就绪"
    if fb.get("faults", {}).get("active") != []:
        return "机器人报告故障，请检查诊断"
    for key in ("chassis", "arm_left", "arm_right", "gripper_left", "gripper_right", "bms", "faults"):
        age = ros["feedback_age_s"].get(key)
        if key not in fb or not number(age) or not 0 <= age <= (2.2 if key in ("bms", "faults") else 0.35):
            return "机器人反馈过期 · " + key
    for side in ("left", "right"):
        if not vector(fb["arm_" + side]["pos"], 7) or not number(fb["gripper_" + side]["pos"]):
            return "机械臂或夹爪反馈异常"
        velocity = fb["arm_" + side].get("vel")
        if not armed and (not vector(velocity, 7) or max(map(abs, velocity)) > 0.10):
            return "机械臂未静止或速度反馈缺失"
    if not all(number(fb["chassis"][k]) for k in ("vx", "vy", "wz")):
        return "底盘反馈异常"
    if not armed and not stationary(fb):
        return "底盘仍在运动"
    return ""


def arm_limits(side, sdk_limits):
    # Fallback values may narrow, but never widen, the robot's URDF limits.
    found = sdk_limits.get(side, LIMITS[side])
    if (not isinstance(found, (tuple, list)) or len(found) != 7
            or any(not isinstance(pair, (tuple, list)) or not vector(list(pair), 2) for pair in found)):
        raise Rejected("机械臂关节限位无效")
    return [(max(lo, low), min(hi, high)) for (lo, hi), (low, high) in zip(LIMITS[side], found)]


def separation(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def ee_position(sample, side):
    key = "ee_" + side
    data = sample["data"]
    age = data["ros"]["feedback_age_s"].get(key)
    if data["feedback"].get(key, {}).get("frame") != "base_link":
        raise Rejected("末端坐标系未确认，请检查 base_link 反馈")
    pos = data["feedback"][key].get("pos")
    if not vector(pos, 3) or not number(age) or not 0 <= age < 0.1:
        raise Rejected("末端位置反馈缺失或过期")
    return list(pos)


def matched_tip(sample, side, kinematics, at_rest=False):
    """Compare one coherent estimate with the SDK, never mix unrelated frames."""
    pair = sample.get("aligned", {}).get(side)
    if (not pair or not number(pair.get("age")) or not 0 <= pair["age"] < .1
            or not number(pair.get("skew_ms")) or not 0 <= pair["skew_ms"] <= 10
            or not number(pair.get("stamp")) or pair["stamp"] <= 0
            or not vector(pair.get("point"), 3) or not vector(pair.get("pos"), 7)
            or not vector(pair.get("torso"), 4)):
        raise Rejected("末端、关节和躯干反馈未同步，请检查源时间戳")
    if at_rest and (math.dist(ee_position(sample, side), pair["point"]) > .0005
                    or separation(sample["torso"], pair["torso"]) > .0015
                    or separation(sample["data"]["feedback"]["arm_" + side]["pos"], pair["pos"]) > .0015):
        raise Rejected("末端起点与同步反馈不一致，请等待机械臂静止")
    try:
        tip = kinematics.tip_position(side, pair["pos"], pair["torso"])
    except ValueError as exc:
        raise Rejected("末端正解不可用 · " + str(exc)) from exc
    if not vector(tip, 3):
        raise Rejected("末端正解数据无效")
    diff = math.dist(tip, pair["point"]) * 1000
    if diff > 1.0:
        raise Rejected(f"末端正解与反馈差 {diff:.2f} mm > 1.00 mm，"
                       f"配对时差 {pair['skew_ms']:.1f} ms，请检查模型和反馈")
    return pair


def holding_reference(sample, side, limits, planned=None):
    """Only a fresh, stationary motor output can define the command origin."""
    ref = sample.get("arm_reference", {}).get(side)
    if (not isinstance(ref, dict) or not vector(ref.get("pos"), 7)
            or not number(ref.get("age")) or not 0 <= ref["age"] < .05
            or not number(ref.get("stamp")) or ref["stamp"] <= 0
            or not number(ref.get("skew_ms")) or not 0 <= ref["skew_ms"] <= 10):
        raise IKPlanRejected("未取得同步且稳定的关节保持目标，请检查运控反馈并等待手臂静止")
    if not all(lo <= q <= hi for q, (lo, hi) in zip(ref["pos"], limits)):
        raise IKPlanRejected("关节保持参考超出限位，请检查运控")
    if planned is not None and (ref["stamp"] < planned["stamp"]
            or separation(ref["pos"], planned["pos"]) > 1e-6):
        raise IKPlanRejected("起步前保持目标已变化，已取消本步")
    return dict(pos=ref["pos"].copy(), stamp=ref["stamp"], age=ref["age"])


class Jog:
    """Synchronized joint trajectory for both a single axis and a solved end pose."""
    def __init__(self, side, start, target, limits, torso, now, fields, ee_start=None, ik=None,
                 path=None, reference=None, request_stamp=None, requested=None, expires=None):
        if not vector(target, 7):
            raise Rejected("机械臂目标无效")
        for q, goal, (lo, hi) in zip(start, target, limits):
            if not (lo <= q <= hi and lo <= goal <= hi):
                raise Rejected("关节已接近限位")
        peak = separation(start, target)
        if peak <= 1e-6:
            raise Rejected("机械臂位移无效")
        if ee_start is None and peak > math.radians(5) + 1e-12:
            raise Rejected("手动关节步进超过 5°")
        self.side, self.torso, self.limits = side, torso, limits
        self.start, self.target, self.last = start, target, start
        self.path, self.reference, self.request_stamp = path, reference, request_stamp
        self.requested, self.expires = requested, expires
        self.offset = [b - a for a, b in zip(start, target)]
        self.started = self.last_tick = now
        self.elapsed = self.progress = 0.0
        self.settled = 0
        self.settle_frames = None
        self.commanded = False
        self.hold_pose = None
        self.hold_arrived = False
        self.fields = fields
        self.key = "ee_step" if ee_start is not None else "arm_jog"
        self.axis_goal = None
        if ee_start is not None:
            if path is None or reference is None or path.command(0) != reference["pos"]:
                raise Rejected("末端起点与保持目标不一致")
            self.last = reference["pos"].copy()
            self.ee_start = ee_start
            self.axis = "xyz".index(fields["axis"])
            self.axis_goal = ee_start[self.axis] + fields["mm"] / 1000
            self.tolerance = max(.5, min(1.5, .15 * abs(fields["mm"])))
        # Max absolute derivatives of 35u^4 - 84u^5 + 70u^6 - 20u^7.
        # One duration for all axes. Speed, acceleration and jerk vanish at both ends.
        self.duration = max(0.7, 2.1875 * peak / JOG_SPEED, math.sqrt(7.514 * peak / JOG_ACCEL),
                            (52.5 * peak / JOG_JERK) ** (1 / 3))

        if self.axis_goal is not None:
            self.ik = ik
            self.last_pair = None
            self.last_fresh = now
            self.command_fraction = 0.
            self.lateral_warned = self.progress_warned = False
            # The septic reference peaks at 2.1875 times average speed.
            # Joint derivative bounds can only lengthen the selected ramp.
            self.duration = max(self.duration, 2.1875 * abs(fields["mm"]) / fields["speed_mm_s"],
                                path.duration(JOG_SPEED, JOG_ACCEL, JOG_JERK))
            # Wall time can outpace the bounded trajectory clock. Allow
            # scheduling jitter, but never chase a stalled arm indefinitely.
            self.ee_deadline = now + 1.2 * self.duration + .6

    def leading_at_goal(self, along):
        # Feedback can enter the target band well before the ramp finishes.
        # A small lead on an otherwise tracking trajectory is ordinary jitter.
        distance = abs(self.fields["mm"])
        return (self.commanded and self.command_fraction < 1
                and along >= distance - self.tolerance
                and along - self.command_fraction * distance >= .5 * self.tolerance)

    def axial_drift(self, distances):
        # Each stream has its own baseline. A small forward drift can still
        # use up the remaining margin before the next stable window.
        boundary = abs(self.fields["mm"]) + self.tolerance
        for value, initial in zip(distances, self.rest_distances):
            change = value - initial
            if abs(change) > .2 or (change > 0 and change >= boundary - value):
                return True
        return False

    def joint_drift(self, pos):
        for q, initial, (lo, hi) in zip(pos, self.rest_joints, self.limits):
            delta = q - initial
            if (abs(delta) > .0015 or (delta < 0 and -delta >= q-lo)
                    or (delta > 0 and delta >= hi-q)):
                return True
        return False

    def check_path(self, point, sample, now):
        mm = self.fields["mm"]
        label = f"{'左' if self.side == 'left' else '右'}臂 {self.fields['axis'].upper()}{mm:+d} mm"
        delta = [(x - x0) * 1000 for x, x0 in zip(point, self.ee_start)]
        along = delta[self.axis] * (1 if mm > 0 else -1)
        lateral = math.hypot(*(d for i, d in enumerate(delta) if i != self.axis))
        tolerance = self.tolerance
        # Cross-track distance is telemetry only, including during settling.
        lateral_warning = max(1., .1 * abs(mm))
        # Always check the latest actual point, even when pairing selects a
        # slightly older measurement. Never use FK as a substitute for feedback.
        if along < -tolerance:
            if self.commanded and self.hold_pose is None:
                self.hold_pose = self.last.copy()
            raise Rejected(f"末端反向 · {label} · 反向 {-along:.2f} mm > {tolerance:.2f} mm，"
                           f"参考进度 {self.command_fraction*abs(mm):.2f} mm，Z 变化 {delta[2]:+.2f} mm")
        if along > abs(mm) + tolerance:
            # Never turn an out-of-bounds reading into a farther target.
            if self.commanded and self.hold_pose is None:
                self.hold_pose = self.last.copy()
            raise Rejected(f"末端越程 · {label} · 沿向 {along:.2f} mm > {abs(mm)+tolerance:.2f} mm")
        pair = matched_tip(sample, self.side, self.ik, at_rest=not self.commanded)
        stamp = pair["stamp"]
        if self.last_pair is not None and (stamp < self.last_pair or now-self.last_fresh >= .1):
            raise Rejected(f"末端配对反馈时间异常 · {label}")
        if stamp != self.last_pair:
            self.last_pair, self.last_fresh = stamp, now
        # An arm is redundant. Projecting measured joint angles onto a joint
        # vector does not measure how far the tool has moved. Compare metric
        # feedback with the previous command on the same Cartesian axis.
        reference = self.command_fraction * abs(mm)
        limit = max(1.5, .2 * abs(mm))
        self.fields["displacement_mm"] = delta[self.axis]
        self.fields["lateral_mm"] = lateral
        self.progress = min(.99, max(0., along / abs(mm)))
        notices = []
        if lateral > lateral_warning and not self.lateral_warned:
            notices.append(f"末端侧偏提醒 · {label} · 侧偏约 {lateral:.2f} mm（超过提醒线 {lateral_warning:.2f} mm），"
                           f"沿向 {along:.2f} mm，仅提醒")
            self.lateral_warned = True
        if self.hold_pose is None and abs(along - reference) > limit and not self.progress_warned:
            notices.append(f"末端进度偏差 · {label} · 实测 {along:.2f} mm，参考 {reference:.2f} mm，"
                           f"提醒线 {limit:.2f} mm，配对时差 {pair['skew_ms']:.1f} ms")
            self.progress_warned = True
        paired = 1000 * (pair["point"][self.axis] - self.ee_start[self.axis]) * (1 if mm > 0 else -1)
        return (along, paired), self.leading_at_goal(along), notices

    def holding_pose(self, pos):
        # The reference difference belongs to this step, never to a later one.
        pose = list(pos) if self.path is None else [v+d for v, d in zip(pos, self.path.bias)]
        if not all(lo <= v <= hi for v, (lo, hi) in zip(pose, self.limits)):
            raise Rejected("保持目标超出关节限位")
        return pose

    def tracking_error(self, command, pos):
        # The static difference must not hide a dynamic tracking error.
        absolute = separation(command, pos)
        if self.path is None:
            return absolute
        expected = [q-d for q, d in zip(command, self.path.bias)]
        return max(absolute, separation(expected, pos))

    def settle_hold(self, bridge, sample, now, distances, ahead, close, notices, send):
        """Latch once, then monitor the real arm independently of the ramp."""
        fb = sample["data"]["feedback"]["arm_" + self.side]
        pos = fb["pos"]
        pair = sample["aligned"][self.side] if self.axis_goal is not None else None
        if pair is not None:
            error, paired_error = (abs(value - abs(self.fields["mm"])) for value in distances)
        first = self.hold_pose is None
        if first:
            self.early_hold = ahead
            if pair is not None:
                past_goal = distances[0] >= abs(self.fields["mm"])
            else:
                j = self.fields["joint"] - 1
                past_goal = (pos[j] - self.target[j]) * self.offset[j] >= 0
            self.hold_pose = self.last.copy() if ahead or past_goal else self.holding_pose(pos)
            self.hold_started = now
            self.settle_frames = None
            self.settled = self.goal_frames = 0
        elapsed = now - self.hold_started
        # Check motion relative to the fixed hold independently of the goal.
        moving = max(map(abs, fb["vel"])) >= .05
        hold_error = self.tracking_error(self.hold_pose, pos)
        if pair is not None:
            hold_error = max(hold_error, self.tracking_error(self.hold_pose, pair["pos"]))
        if elapsed >= .20 and hold_error > math.radians(.3):
            raise Rejected(f"保持后关节偏离固定目标 · 最大偏差 {math.degrees(hold_error):.3f}° > 0.300°")
        point = ee_position(sample, self.side) if pair is not None else None
        drifting = self.settle_frames is not None and self.joint_drift(pos)
        if pair is not None and self.settle_frames is not None:
            drifting = (drifting or self.joint_drift(pair["pos"])
                        or math.dist(point, self.rest_point) > .0005
                        or math.dist(pair["point"], self.rest_point) > .0005
                        or self.axial_drift(distances))
        if elapsed < .20:
            bridge.arm(self.side, self.hold_pose, .08)
            self.commanded = True
            self.last = self.hold_pose
        if first and pair is None:
            notices.append(f"关节步进未到位 · J{self.fields['joint']} 目标 {self.fields['delta_deg']:+d}°，"
                           f"反馈 {self.fields['traveled_deg']:+.2f}°，已结束本步，等待停稳")
        elif first and self.early_hold:
            send(event("info", f"末端反馈提前进入目标范围 · {self.fields['axis'].upper()} "
                               f"反馈 {self.fields['displacement_mm']:+.2f} mm，"
                               f"固定上一帧目标（参考 {self.command_fraction * self.fields['mm']:+.2f} mm），等待停稳"))
        elif first:
            notices.append(f"末端本步未到位 · 轴向误差 {error:.2f} mm，配对误差 {paired_error:.2f} mm，"
                           "已结束目标跟踪，保持使能")
        if notices:
            send(event("warn", " · ".join(notices)))
        # Keep the motion interlock until the prior setpoint's DDS lifespan
        # has elapsed and three distinct observations confirm rest.
        if elapsed < .15 or moving:
            self.settle_frames = None
            self.settled = self.goal_frames = 0
            return False
        frames = (sample["frames"]["arm_" + self.side],)
        if pair is not None:
            frames += (sample["frames"]["ee_" + self.side], self.last_pair)
        if self.settle_frames is None or drifting:
            self.rest_joints = list(pos)
            self.rest_point = point
            self.rest_distances = distances
            self.settle_frames = frames
            self.rest_since = now
            self.settled = self.goal_frames = 0
        elif all(new > old for new, old in zip(frames, self.settle_frames)):
            self.settled += 1
            self.goal_frames += 1
            self.settle_frames = frames
        if not close:
            self.goal_frames = 0
        if self.settled < 3:
            return False
        # Observe past the last hold publication and its DDS lifetime.
        if (self.early_hold or pair is None) and (elapsed < .35 or now - self.rest_since < .16):
            return False
        if self.early_hold:
            self.hold_arrived = self.goal_frames >= 3
            if not self.hold_arrived:
                send(event("warn", f"末端本步未到位 · 轴向误差 {error:.2f} mm，配对误差 {paired_error:.2f} mm，"
                                   "已停稳，保持使能"))
        return True

    def publish(self, bridge, sample, now, clock, deadline, send):
        fb = sample["data"]["feedback"]["arm_" + self.side]
        pos = fb["pos"]
        if (not vector(fb.get("vel"), 7) or max(map(abs, fb["vel"])) > 0.40
                or (self.tracking_error(self.last, pos) > .035 if self.commanded
                    else separation(self.start, pos) > .0015)):
            raise Rejected("关节跟踪异常")
        if not all(lo <= q <= hi for q, (lo, hi) in zip(pos, self.limits)):
            raise Rejected("关节反馈超出限位，无法保持")
        # Do not catch up after a delayed tick. The timeout runs on real time.
        dt = min(PERIOD, now - self.last_tick)
        self.last_tick = now
        # Start the EE ramp only after publishing the unchanged servo target.
        if self.path is None or self.commanded:
            self.elapsed += dt
        u = min(1.0, self.elapsed / self.duration)
        h = min(u, 1 - u)
        scale = h**4 * (35 - h * (84 - h * (70 - 20 * h)))
        if u > .5:
            scale = 1 - scale
        pose = (self.path.command(scale) if self.path is not None
                else [a + d * scale for a, d in zip(self.start, self.offset)])
        if not vector(pose, 7) or not all(lo <= q <= hi for q, (lo, hi) in zip(pose, self.limits)):
            raise Rejected("关节指令无效或超出限位")
        if dt < 0 or (self.hold_pose is None and separation(pose, self.last) > dt * JOG_SPEED + 1e-12):
            raise Rejected("单帧关节变化超过速度限制")
        if self.axis_goal is None:
            j = self.fields["joint"] - 1
            self.fields["traveled_deg"] = math.degrees(pos[j] - self.start[j])
            self.progress = min(.99, max(0., (pos[j] - self.start[j]) / self.offset[j]))
        close = (separation(self.target, pos) < math.radians(0.3)
                 and max(map(abs, fb["vel"])) < 0.05)
        notices = []
        if self.axis_goal is not None:
            distances, ahead, notices = self.check_path(ee_position(sample, self.side), sample, now)
            pair = sample["aligned"][self.side]
            ref_error = None
            if not self.commanded:
                reason = readiness(sample, False)
                if reason:
                    raise Rejected(reason)
                if (separation(sample["torso"], self.torso) > .0015
                        or math.dist(ee_position(sample, self.side), self.ee_start) > .0005):
                    raise Rejected("末端起步前姿态发生变化")
                try:
                    ref = holding_reference(sample, self.side, self.limits, self.reference)
                except IKPlanRejected as exc:
                    ref_error = exc
            # Account for time spent in graph checks, FK and final reference
            # validation. The live watchdog always precedes a local refusal.
            ages = sample["data"]["ros"]["feedback_age_s"]
            oldest = max(pair["age"], ages["torso"], ages["chassis"],
                         ages["ee_" + self.side], ages["arm_" + self.side])
            end = clock()
            sample_delay = end - sample.get("captured_at", now)
            if sample_delay < 0 or oldest + sample_delay >= .10:
                raise Rejected("末端复核超时，已放弃本帧目标")
            if self.commanded and end - now > PERIOD:
                raise Rejected("末端复核超时，已放弃本帧目标")
            if not self.commanded:
                if end >= self.expires:
                    raise Rejected("末端原始指令在首帧前已过期")
            if end >= deadline:
                raise PauseRequired("末端复核期间控制心跳已过期")
            if not self.commanded:
                if end >= self.requested + EE_PREPARE_S:
                    raise IKPlanRejected(prepare_timeout(end-self.requested))
                if ref_error is not None:
                    raise ref_error
                if ref["age"] + sample_delay >= .05:
                    raise IKPlanRejected("首帧保持目标已过期")
            close = (close and all(abs(value - abs(self.fields["mm"])) <= self.tolerance for value in distances)
                     and separation(pair["pos"], self.target) < math.radians(.3))
            if self.hold_pose is not None or ahead or now > self.ee_deadline:
                return self.settle_hold(bridge, sample, now, distances, ahead, close, notices, send)
            if u == 1:
                self.ee_deadline = min(self.ee_deadline, now + .6)
            self.command_fraction = scale
        elif self.hold_pose is not None or now - self.started > self.duration + .6:
            return self.settle_hold(bridge, sample, now, None, False, close, notices, send)
        initial = not self.commanded
        bridge.arm(self.side, pose, JOG_SPEED)
        self.commanded = True
        self.last = pose
        if initial and self.path is not None:
            index = max(range(7), key=lambda i: abs(self.offset[i]))
            send(event("info", f"开始末端位移 · 峰值上限 {self.fields['speed_mm_s']:g} mm/s · 目标关节变化最大为 J{index+1} "
                       f"{math.degrees(self.offset[index]):+.2f}°，规划 {self.duration:.2f} s"))
            x, y, z = self.path.reference_delta_mm
            send(event("info", f"末端首帧沿用保持目标 · 保持参考相对实测 X {x:+.2f}、Y {y:+.2f}、Z {z:+.2f} mm"))
        # Emit only after all safety checks and the publication succeeded.
        if notices:
            send(event("warn", " · ".join(notices)))
        if u == 1:
            # The first goal publication supplies the baseline. Each standstill
            # observation thereafter requires fresh frames on every relevant stream.
            frames = (sample["frames"]["arm_" + self.side],)
            if self.axis_goal is not None:
                frames += (sample["frames"]["ee_" + self.side], self.last_pair)
            if (not close or self.settle_frames is None
                    or (self.axis_goal is not None and self.axial_drift(distances))):
                self.settled = 0
                self.settle_frames = frames
                if self.axis_goal is not None:
                    self.rest_distances, self.rest_since = distances, now
            elif all(new > old for new, old in zip(frames, self.settle_frames)):
                self.settled = min(3, self.settled + 1)
                self.settle_frames = frames
            if self.axis_goal is not None and now - self.rest_since < .16:
                return False
        return self.settled >= 3

    def hold(self, bridge):
        sample = bridge.snapshot()
        data = sample["data"]
        key = "arm_" + self.side
        pos = data["feedback"][key]["pos"]
        age = data["ros"]["feedback_age_s"][key]
        if (not vector(pos, 7) or not number(age) or not 0 <= age < .10
                or not sample.get("frames", {}).get(key)
                or self.tracking_error(self.last, pos) > 0.035
                or not all(lo <= p <= hi for (lo, hi), p in zip(self.limits, pos))):
            # Do not chase an implausible reading during cancellation.
            return False
        # During cancellation subsequent observations may invalidate a hold,
        # but must never move its setpoint. Preserve any existing anchor.
        if self.hold_pose is None:
            anchor = None
            if self.axis_goal is not None:
                # A manual stop or a watchdog can preempt check_path entirely.
                # Never relabel a beyond-goal measurement as a new setpoint.
                point = ee_position(sample, self.side)
                mm = self.fields["mm"]
                along = (point[self.axis] - self.ee_start[self.axis]) * 1000 * (1 if mm > 0 else -1)
                if along < -self.tolerance or along >= abs(mm) or self.leading_at_goal(along):
                    anchor = self.last
            self.hold_pose = list(anchor) if anchor is not None else self.holding_pose(pos)
        if self.tracking_error(self.hold_pose, pos) > .035:
            return False
        bridge.arm(self.side, self.hold_pose, 0.08)
        return True


class ControlPause:
    """Brake without queuing any future motion. A link ACK is not a deadman."""
    def __init__(self, now, job):
        self.started = now
        self.link_deadline = now + LINK_TIMEOUT
        self.last_ack = 0
        self.neutral = False
        self.job = job if job and job.commanded else None
        self.holds = 0
        self.hold_failed = False
        self.baseline = self.frames = None
        self.stable_frames = 0
        self.still = False

    def hold_once(self, bridge):
        # A pause followed by release is one cancellation, not two. A failed
        # hold must never be re-anchored from a later observation.
        if self.job and not self.hold_failed and self.holds < 10:
            self.hold_failed = True
            if self.job.hold(bridge):
                self.hold_failed = False
                self.holds += 1
        return not self.hold_failed

    def check_rest(self, sample, now):
        fb = sample["data"]["feedback"]
        elapsed = now - self.started
        joints = list(sample["torso"])
        frames, grips = [], []
        moving = False
        distances = None
        for side in LIMITS:
            key = "arm_"+side
            vel = fb[key].get("vel")
            if not vector(vel, 7) or max(map(abs,vel)) > .40:
                raise Rejected("暂停时机械臂速度反馈异常")
            if sample["data"]["ros"]["feedback_age_s"]["gripper_"+side] >= .10:
                raise Rejected("暂停时夹爪反馈过期")
            moving |= max(map(abs,vel)) >= .05
            joints.extend(fb[key]["pos"])
            frames.append(sample["frames"][key])
            grips.append(fb["gripper_"+side]["pos"])
        if self.job:
            job = self.job
            if separation(job.torso, sample["torso"]) > .003:
                raise Rejected("暂停时躯干姿态发生变化")
            if job.axis_goal is not None:
                point = ee_position(sample, job.side)
                distances, _, _ = job.check_path(point, sample, now)
                pair = sample["aligned"][job.side]
                frames.extend((sample["frames"]["ee_"+job.side], job.last_pair))
            pos = fb["arm_"+job.side]["pos"]
            if job.hold_pose is not None:
                err = job.tracking_error(job.hold_pose, pos)
                if distances is not None:
                    err = max(err, job.tracking_error(job.hold_pose, pair["pos"]))
                if elapsed >= .20 and err > math.radians(.3):
                    raise Rejected("暂停时关节偏离保持目标")
            if self.baseline is not None:
                moving |= job.joint_drift(pos)
                if distances is not None:
                    moving |= (job.joint_drift(pair["pos"]) or job.axial_drift(distances)
                               or math.dist(point, job.rest_point) > .0005
                               or math.dist(pair["point"], job.rest_point) > .0005)
        if self.baseline is not None:
            q, fingers = self.baseline
            moving |= separation(joints,q) > .0015 or separation(grips,fingers) > .5
        if moving:
            if self.still:
                raise Rejected("暂停后上肢仍在运动，请现场确认")
            self.baseline = None
            return False
        if self.baseline is None:
            if self.job:
                job.rest_joints = list(pos)
                if distances is not None:
                    job.rest_distances, job.rest_point = distances, point
            self.baseline = (joints,grips)
            self.since, self.frames, self.stable_frames = now,frames,0
        elif all(new > old for new, old in zip(frames,self.frames)):
            self.frames = frames
            self.stable_frames += 1
        # Pending rest only extends the hold; motion after a confirmed stop
        # still trips.
        self.still = (self.stable_frames >= 3 and now-self.since >= .16
                      and (not self.job or elapsed >= .35))
        return self.still


class Guard:
    def __init__(self, bridge, model, sdk, send=emit, clock=time.monotonic,
                 sleep=time.sleep, lock=acquire_lock, executor=None):
        self.bridge, self.sdk, self.send = bridge, sdk, send
        self.clock, self.sleep, self.acquire = clock, sleep, lock
        self.block = ("机器人型号未经确认" if model != "R1PRO" else
                      "SDK 版本未经确认" if sdk != "2.4.0" else "")
        self.ik = ArmKinematics()
        self.executor = executor if executor is not None else ThreadPoolExecutor(max_workers=1)
        self.pending_ee = self.ik_flight = None
        self.last_drive_stop = -math.inf
        self.stop_source = None
        self.lock = self.jog = self.grip = self.step = None
        self.completed = {}
        self.enabled = self.exiting = False
        self.stamps = {}
        self.serial = self.next_report = self.next_output = self.next_brake = 0
        self.pulse_deadline = self.last_pulse = self.arm_deadline = 0
        self.pulse_basis = self.motion_floor = 0
        self.paused = None
        self.velocity = ZERO
        self.brake_requested = False
        self.brake_monitor = None
        self.braked_stamp = 0
        self.drive_stamp = 0
        self.epoch = None

    def cancel_planning(self):
        self.pending_ee = None
        if self.ik_flight is not None:
            # A running calculation can finish, but can never publish or
            # attach itself to a new control session.
            self.ik_flight.cancel()

    def stop(self):
        self.stamps.clear()
        self.next_report = 0
        self.cancel_planning()
        if self.lock is None:
            return
        failed = False
        try:
            # Only publish after our session actually took control. Repeat for
            # ~200 ms to cover DDS delivery before destroying the publishers.
            if self.enabled:
                job = self.paused.job if self.paused else self.jog
                holding = job is not None and job.commanded
                for _ in range(10):
                    for action in (lambda: self.bridge.drive(*ZERO), lambda: self.bridge.brake(True)):
                        try:
                            action()
                        except Exception:
                            failed = True
                    if holding:
                        try:
                            holding = self.paused.hold_once(self.bridge) if self.paused else job.hold(self.bridge)
                        except Exception:
                            holding = False
                        if not holding:
                            failed = True
                    self.sleep(PERIOD)
        finally:
            self.enabled = False
            self.paused = None
            self.motion_floor = 0
            self.jog = self.grip = self.step = self.epoch = None
            self.completed.clear()
            self.velocity = ZERO
            self.last_drive_stop = -math.inf
            self.stop_source = None
            self.brake_requested = False
            self.brake_monitor = None
            try:
                self.bridge.close()
            finally:
                self.lock.close()
                self.lock = None
        if failed:
            self.send(dict(type="event", level="warn", code="stop_unconfirmed",
                           message="停车指令发送不完整，请立即现场确认"))
        else:
            self.send(event("info", "已退出控制，请现场确认制动"))

    def verify(self, sample, now):
        reason = self.block or readiness(sample, self.enabled)
        if reason:
            raise Rejected(reason)
        if self.epoch is not None and self.epoch != sample["epoch"]:
            raise Rejected(sample.get("epoch_reason") or "遥控模式、故障状态或控制权发生变化")
        if self.lock is not None:
            self.check_joint_limits(sample)
        if (self.jog or self.grip or self.pending_ee) and not stationary(sample["data"]["feedback"]):
            raise Rejected("底盘未静止，已停止上肢动作")
        ages = sample["data"]["ros"]["feedback_age_s"]
        if (self.step or self.brake_requested or self.pending_ee) and ages["chassis"] >= 0.10:
            raise Rejected("底盘速度反馈过期")
        if self.pending_ee:
            side, start, torso, point, _, _ = self.pending_ee.basis
            self.check_arm(sample, side)
            self.check_stationary_origin(sample, side, start, torso, point)
        if self.brake_requested and not self.step and not self.paused and not stationary(sample["data"]["feedback"]):
            raise Rejected("已请求制动的底盘再次移动")
        if self.jog:
            self.check_arm(sample, self.jog.side)
            if separation(self.jog.torso, sample["torso"]) > 0.003:
                raise Rejected("躯干姿态发生变化")
            if self.jog.axis_goal is not None:
                ee_position(sample, self.jog.side)
        if self.paused:
            for side in LIMITS:
                self.check_arm(sample, side)
            if now >= self.paused.link_deadline:
                raise Rejected("暂停期间通信链路未获确认，已释放控制权")
        elif self.enabled and now >= self.pulse_deadline:
            cause = "控制心跳中断" if now >= self.last_pulse + MAX_PULSE_AGE else "心跳引用的状态已过期"
            raise PauseRequired(f"{cause} · 上次心跳距今 {1000*(now-self.last_pulse):.0f} ms，"
                                f"引用状态距今 {1000*(now-self.pulse_basis):.0f} ms")

    @staticmethod
    def check_arm(sample, side):
        ages = sample["data"]["ros"]["feedback_age_s"]
        age = ages.get("torso")
        if not number(age) or not 0 <= age < 0.10 or ages["arm_" + side] >= 0.10:
            raise Rejected("关节反馈延迟过高")
        if not sample.get("frames", {}).get("arm_" + side):
            raise Rejected("缺少有效的关节源时间戳")

    def step_fields(self):
        return dict(dir=self.step.dir, mm=self.step.mm, traveled_mm=self.step.traveled_mm)

    def complete(self, key, fields, message):
        self.completed[key] = dict(active=False, status="done", progress=1., **fields)
        self.next_report = 0
        self.send(event("info", message))

    def report(self, sample, now):
        mode = "armed" if self.enabled else ("arming" if self.lock else "disarmed")
        reason = self.block or readiness(sample, self.enabled)
        if mode == "arming":
            reason = "正在等待 ROS 控制接口"
        state = dict(mode=mode, control_paused=bool(self.paused), brake_engaged=None, brake_requested=self.brake_requested,
                     has_owner=bool(self.lock), is_owner=bool(self.lock))
        motions = {key: dict(active=False, status="idle", progress=0.)
                   for key in ("step", "arm_jog", "ee_step")}
        motions.update(self.completed)
        if self.pending_ee:
            motions["ee_step"] = dict(active=True, status="planning", progress=0.,
                                      **self.pending_ee.fields)
        if self.jog:
            phase = "holding" if self.jog.hold_pose is not None else "running"
            motions[self.jog.key] = dict(active=True, status=phase, progress=self.jog.progress,
                                         **self.jog.fields)
        if self.step:
            phase = "holding" if self.step.stopping else "running"
            motions["step"] = dict(active=True, status=phase, progress=self.step.progress,
                                   **self.step_fields())
        available = {side: sample.get("arm_reference", {}).get(side) is not None for side in LIMITS}
        motions["ee_step"] = dict(motions["ee_step"], reason=self.ik.reason, reference_ready=available)
        data = dict(sample["data"], state=state, grip={"active": bool(self.grip)}, **motions,
                    joint_limits={**self.ik.limits, **{k: arm_limits(k, self.ik.limits) for k in LIMITS}}, version="ROS 2 Humble", dry_run=False)
        self.serial = max(self.serial + 1, int(now * 1000))
        self.stamps = {k: v for k, v in self.stamps.items() if now - v[0] < MAX_STAMP_AGE}
        if reason:
            self.stamps.clear()
        else:
            self.stamps[self.serial] = now, sample["epoch"]
        self.next_report = now + STATUS_PERIOD
        self.send(dict(type="status", data=data, mode=sample["mode"], torso=sample["torso"],
                       hdas=sample["hdas"], sdk=self.sdk, stamp=self.serial,
                       reason=reason, enabled=self.enabled))

    def check_joint_limits(self, sample):
        fb = sample["data"]["feedback"]
        for arm in LIMITS:
            limits = arm_limits(arm, self.ik.limits)
            if not all(lo <= q <= hi for q, (lo, hi) in zip(fb["arm_" + arm]["pos"], limits)):
                raise Rejected("机械臂反馈超出关节限位")
        bounds = self.ik.limits.get("torso")
        if bounds is not None and (len(bounds) != 4 or not all(
                lo <= q <= hi for q, (lo, hi) in zip(sample["torso"], bounds))):
            raise Rejected("躯干反馈超出关节限位")

    @staticmethod
    def check_stationary_origin(sample, side, start, torso, ee_start):
        reason = readiness(sample, False)
        if reason:
            raise Rejected(reason)
        fb = sample["data"]["feedback"]
        if (separation(start, fb["arm_" + side]["pos"]) > .0015
                or separation(torso, sample["torso"]) > .0015
                or (ee_start is not None and math.dist(ee_start, ee_position(sample, side)) > .0005)):
            raise Rejected("规划期间机器人姿态发生变化")

    def check_plan_start(self, sample, side, start, torso, ee_start, requested, expires):
        # Take a new snapshot after IK, and use the same test on the exact
        # snapshot passed to the control loop before retaining an idle lease.
        self.verify(sample, self.clock())
        self.check_stationary_origin(sample, side, start, torso, ee_start)
        self.check_arm(sample, side)
        if ee_start is not None:
            matched_tip(sample, side, self.ik, at_rest=True)
        end = self.clock()
        self.verify(sample, end)
        if end >= expires:
            raise Rejected("规划期间原始指令已过期")
        if ee_start is None and end - requested > PERIOD:
            raise Rejected("机械臂请求复核超时")
        return end

    def poll_ee(self, sample):
        pending = self.pending_ee
        cmd, basis, reference, limits, fields = pending
        side, start, torso, ee_start, requested, expires = basis
        future = self.ik_flight
        now = self.clock()
        if not future.done() and now < min(requested + EE_PREPARE_S, expires):
            return
        # All robot I/O and final decisions stay on the guard thread.
        # Re-check safety first, even when we already know the answer is late.
        end = self.check_plan_start(sample, *basis)
        self.pending_ee = None
        self.next_report = 0
        if not future.done():
            future.cancel()
            return prepare_timeout(end-requested), basis
        try:
            path = future.result(timeout=0)
            if end >= requested + EE_PREPARE_S:
                return prepare_timeout(end-requested), basis
            holding_reference(sample, side, limits, reference)
        except IKPlanRejected as exc:
            return str(exc), basis
        except ValueError as exc:
            raise Rejected(str(exc)) from exc
        self.jog = Jog(side, start, path.target, limits, torso, end, fields, ee_start, self.ik,
                       path, reference, cmd["stamp"], requested, expires)

    def start_jog(self, cmd, sample, now, expires):
        side = cmd["arm"]
        self.check_arm(sample, side)
        fb = sample["data"]["feedback"]["arm_" + side]
        if not vector(fb.get("vel"), 7) or max(map(abs, fb["vel"])) > 0.10:
            raise Rejected("机械臂仍在运动或速度反馈缺失")
        start, torso = list(fb["pos"]), list(sample["torso"])
        limits = arm_limits(side, self.ik.limits)
        if not all(lo <= q <= hi for q, (lo, hi) in zip(start, limits)):
            raise Rejected("机械臂反馈超出关节限位")
        if cmd["op"] == "jog":
            joint, delta = cmd.get("joint"), cmd.get("delta")
            if (type(joint) is not int or not 1 <= joint <= 7
                    or type(delta) is not int or abs(delta) not in (1, 2, 5)):
                raise Rejected("关节步进超出允许范围")
            target = start.copy()
            target[joint - 1] += math.radians(delta)
            lo, hi = limits[joint - 1]
            if not lo <= target[joint - 1] <= hi:
                return f"J{joint} 目标超出限位", (side, start, torso, None, now, expires)
            fields = dict(arm=side, joint=joint, delta_deg=delta)
            self.jog = Jog(side, start, target, limits, torso, now, fields)
            self.send(event("info", "开始关节步进"))
        else:
            axis, mm = cmd.get("axis"), cmd.get("mm")
            if axis not in ("x", "y", "z") or not valid_ee_step(mm):
                raise Rejected("末端步进参数无效")
            speed = cmd.get("speed_mm_s")
            if not number(speed) or speed not in EE_SPEEDS_MM_S:
                raise Rejected("末端速度档位无效")
            if self.ik.reason:
                return self.ik.reason, (side, start, torso, None, now, expires)
            ee_start = ee_position(sample, side)
            matched_tip(sample, side, self.ik, at_rest=True)
            basis = (side, start, torso, ee_start, now, expires)
            received = sample.get("captured_at", now) - sample["data"]["ros"]["feedback_age_s"]["chassis"]
            source = sample["data"]["feedback"]["chassis"].get("stamp_s")
            if now - received >= .10:
                raise Rejected("底盘速度反馈过期")
            if (received <= self.last_drive_stop or (self.stop_source is not None and
                    (not number(source) or source <= self.stop_source))):
                return "请等待底盘零速指令后的新反馈", basis
            if self.ik_flight is not None and not self.ik_flight.done():
                return "上次求解尚未结束，本次不排队", basis
            try:
                reference = holding_reference(sample, side, limits)
            except IKPlanRejected as exc:
                return str(exc), basis
            fields = dict(arm=side, axis=axis, mm=mm, speed_mm_s=speed, displacement_mm=0., lateral_mm=0.)
            self.pending_ee = PendingEE(cmd.copy(), basis, reference, limits, fields)
            self.ik_flight = self.executor.submit(self.ik.plan, side, start.copy(), axis, mm,
                                                  torso.copy(), reference["pos"].copy(), limits.copy())
            if self.ik_flight.done():
                return self.poll_ee(self.bridge.snapshot())

    def command(self, cmd, sample, now):
        if not isinstance(cmd, dict):
            raise Rejected("无效的消息")
        op, stamp = cmd.get("op"), cmd.get("stamp")
        # Stop repeats braking for 200 ms. Pulses already in transit cannot
        # renew the released lease or overwrite the reason for losing it.
        if op == "pulse" and not self.enabled and self.lock is None:
            return
        if op == "stop":
            self.stop()
            return
        if op == "park_ack" and not self.paused:
            return
        self.verify(sample, now)
        issued = self.stamps.get(stamp) if type(stamp) is int else None
        if self.paused:
            # In-flight motion is discarded. Only a newer response to a
            # paused status may establish liveness, never a previous press.
            pause = self.paused
            if not issued or issued[1] != self.epoch or now-issued[0] >= MAX_STAMP_AGE:
                return
            if op == "park_ack" and stamp > pause.last_ack:
                pause.last_ack = stamp
                pause.link_deadline = now + LINK_TIMEOUT
            if (op == "pulse" and cmd.get("dir") == "stop" and number(cmd.get("speed"))
                    and cmd["speed"] in TURN_SPEED and issued[0] >= self.pulse_basis):
                self.renew_motion(now, issued[0])
                pause.neutral = True
                pause.link_deadline = now + LINK_TIMEOUT
            return
        if self.enabled and self.motion_floor and type(stamp) is int and stamp <= self.motion_floor:
            return
        if not issued or now - issued[0] >= MAX_STAMP_AGE or issued[1] != sample["epoch"]:
            if (op == "pulse" and self.enabled and type(stamp) is int
                    and 0 <= stamp <= now*1000 - MAX_STAMP_AGE*1000):
                raise PauseRequired("收到过期心跳，未执行该方向")
            if type(stamp) is int and 0 <= stamp <= now * 1000:
                raise Rejected(f"指令过期或状态已失效（反馈时间戳距今 {now*1000-stamp:.0f} ms）")
            raise Rejected("控制指令缺少有效的反馈时间戳")
        if op == "arm" and not self.lock:
            self.lock = self.acquire()
            self.epoch = sample["epoch"]
            self.arm_deadline = issued[0] + MAX_STAMP_AGE
            self.next_report = 0
            self.stamps.clear()
            self.bridge.open()
            return
        if not self.enabled:
            raise Rejected("控制未启用")
        if op in ("pulse", "step"):
            if op == "step" or cmd.get("dir") != "stop":
                if stamp <= self.braked_stamp or stamp < self.drive_stamp:
                    raise Rejected("底盘指令早于停稳确认或新的控制指令")
            self.drive_stamp = max(self.drive_stamp, stamp)
        if op == "pulse":
            direction, speed = cmd.get("dir"), cmd.get("speed")
            if (not number(speed) or speed not in TURN_SPEED
                    or not isinstance(direction, str) or direction not in DIRECTIONS):
                raise Rejected("无效的底盘指令")
            if direction != "stop" and (self.jog or self.grip or self.step or self.pending_ee):
                raise Rejected("不能同时执行手动移动和步进动作")
            x, y, z = DIRECTIONS[direction]
            self.velocity = x * speed, y * speed, z * TURN_SPEED[speed]
            if issued[0] >= self.pulse_basis:
                self.renew_motion(now, issued[0])
            return
        fb = sample["data"]["feedback"]
        if self.velocity != ZERO or self.step or self.jog or self.grip or self.pending_ee or not stationary(fb):
            raise Rejected("请等待上一次动作结束，且底盘静止")
        self.completed.clear()
        self.next_report = 0
        if op == "step":
            direction, mm, speed = cmd.get("dir"), cmd.get("mm"), cmd.get("speed")
            if (direction not in ("forward", "back", "left", "right") or type(mm) is not int
                    or not 10 <= mm <= 300 or not number(speed) or speed not in TURN_SPEED):
                raise Rejected("底盘步进参数无效")
            try:
                self.step = DistanceStep(direction, mm, speed, sample, now)
            except ValueError as exc:
                raise Rejected(str(exc)) from exc
            self.step_bound = tuple(x * speed for x in DIRECTIONS[direction])
            self.send(event("info", f"开始底盘步进 {mm} mm"))
            return
        side, delta = cmd.get("arm"), cmd.get("delta")
        if side not in ("left", "right"):
            raise Rejected("无效的机械臂或夹爪指令")
        if op in ("jog", "ee"):
            return self.start_jog(cmd, sample, now, issued[0] + MAX_STAMP_AGE)
        elif op == "grip" and type(delta) is int and abs(delta) in (2, 5, 10):
            pos = fb["gripper_" + side]["pos"]
            if not -1 <= pos <= 101:
                raise Rejected("夹爪位置反馈异常")
            self.grip = dict(side=side, target=max(0, min(100, pos + delta)), until=now + 1.5, next=now)
        else:
            raise Rejected("无效的控制指令")

    def renew_motion(self, now, basis):
        self.last_pulse, self.pulse_basis = now, basis
        self.pulse_deadline = min(now + MAX_PULSE_AGE, basis + MAX_STAMP_AGE)

    def pause_control(self, message):
        sample = self.bridge.snapshot()
        now = self.clock()
        self.cancel_planning()
        self.paused = ControlPause(now, self.jog)
        self.velocity = ZERO
        self.step = self.grip = self.jog = None
        self.completed.clear()
        self.stamps.clear()
        self.brake_requested = True
        if self.brake_monitor is None:
            try:
                self.brake_monitor = PauseBrake(sample, now)
            except ValueError as exc:
                raise Rejected(str(exc)) from exc
        self.next_output = min(self.next_output, now)
        self.control(sample)
        self.report(sample, self.clock())
        if message:
            self.send(event("warn", message + "，已请求制动并保留控制权，旧动作不会恢复"))

    def check_brake(self, sample, now):
        try:
            return self.brake_monitor.check_parked(sample, now)
        except ParkedDrift as exc:
            # Keep the brake engaged. A fresh zero-speed interval and a new
            # foreground handshake are required before accepting any motion.
            try:
                self.brake_monitor = PauseBrake(sample, now, recheck=True)
            except ValueError as fault:
                raise Rejected(str(fault)) from fault
            if not self.paused:
                raise PauseRequired(str(exc)) from exc
            # Already parked: never replace an existing fixed arm hold.
            self.paused.neutral = False
            self.stamps.clear()
            self.next_report = 0
            self.send(event("warn", f"{exc}，继续制动并保留控制权，等待停稳"))
            return False
        except ValueError as exc:
            raise Rejected(str(exc)) from exc

    def park(self, sample, now):
        pause = self.paused
        self.bridge.drive(*ZERO)
        self.bridge.brake(True)
        if self.last_drive_stop == math.inf:
            self.last_drive_stop = self.clock()
            self.stop_source = sample["data"]["feedback"]["chassis"].get("stamp_s")
        if not pause.hold_once(self.bridge):
            raise Rejected("暂停时无法发送可靠的关节保持目标")
        parked = self.check_brake(sample, now)
        still = pause.check_rest(sample, now)
        if (parked and still and now-pause.started >= .20 and pause.neutral
                and self.clock() < self.pulse_deadline and (not pause.job or pause.holds >= 10)):
            # Clear the old and neutral stamp space before opening the next
            # idle frame. Keep braking until an explicit new drive request.
            self.braked_stamp = self.motion_floor = self.serial
            self.stamps.clear()
            self.brake_monitor.recheck = False
            self.paused = None
            self.next_report = 0
            self.send(event("info", "通信及停稳反馈已确认，等待新操作，底盘继续请求制动"))

    def control(self, sample):
        ready = self.bridge.ready()
        if self.exiting:
            return
        now = self.clock()
        self.verify(sample, now)
        if not self.enabled:
            if now >= self.arm_deadline:
                raise Rejected("使能请求已过期，请检查 ROS 控制接口")
            if not ready:
                return
            self.enabled = True
            self.renew_motion(now, now)
            self.next_report = self.next_brake = 0
            self.next_output = now
        if not ready:
            raise Rejected("ROS 运控订阅失联")
        if now - self.next_output > 0.10:
            raise Rejected(f"控制循环超时（延迟 {1000*(now-self.next_output):.0f} ms）")
        if now < self.next_output:
            return
        self.next_output = max(self.next_output + PERIOD, now + 0.5 * PERIOD)
        if self.paused:
            self.park(sample, now)
            return
        velocity = self.velocity
        notice = None
        if self.brake_monitor:
            fresh = self.check_brake(sample, now)
            if fresh and (self.step or velocity != ZERO):
                self.brake_monitor = None
                self.brake_requested = False
                self.next_brake = self.next_report = 0
            elif self.step or velocity != ZERO:
                # A duplicate observation cannot authorize brake release.
                # Keep zero output while the existing source watchdog runs.
                self.bridge.drive(*ZERO)
                self.bridge.brake(True)
                return
        if self.step:
            stopping = self.step.stopping
            warned = bool(self.step.warning)
            try:
                velocity = self.step.update(sample, now)
            except ValueError as exc:
                raise Rejected(str(exc)) from exc
            if (not isinstance(velocity, (tuple, list)) or not vector(list(velocity), 3)
                    or any(not min(0, cap) <= value <= max(0, cap)
                           for value, cap in zip(velocity, self.step_bound))
                    or ((self.step.stopping or self.step.done or self.step.warning) and any(velocity))):
                raise Rejected("底盘步进速度或方向异常")
            if self.step.stopping and not stopping:
                self.next_report = 0
            if self.step.braking_since is not None and not self.brake_requested:
                self.brake_requested = True
                self.next_report = 0
            if self.step.warning and not warned:
                notice = (f"{self.step.warning} · 目标 {self.step.mm} mm，估算 {self.step.traveled_mm:.1f} mm，"
                          "已请求零速和制动，等待停稳")
        self.bridge.drive(*velocity)
        if any(velocity):
            self.last_drive_stop = math.inf
        elif self.last_drive_stop == math.inf:
            self.last_drive_stop = self.clock()
            self.stop_source = sample["data"]["feedback"]["chassis"].get("stamp_s")
        if now >= self.next_brake or (self.step and self.brake_requested):
            self.bridge.brake(self.brake_requested)
            self.next_brake = now + 0.1
        if notice:
            self.send(event("warn", notice))
        if self.step and self.step.done:
            if self.brake_requested:
                self.braked_stamp = self.serial
                try:
                    self.brake_monitor = PauseBrake.from_step(self.step, sample, now)
                except ValueError as exc:
                    raise Rejected(str(exc)) from exc
            if self.step.warning:
                self.completed["step"] = dict(active=False, status="incomplete",
                                              progress=self.step.progress, **self.step_fields())
                self.next_report = 0
                self.send(event("info", f"底盘反馈已停稳 · 目标 {self.step.mm} mm，估算 {self.step.traveled_mm:.1f} mm，"
                                        "保留控制权，继续请求制动"))
            else:
                self.complete("step", self.step_fields(), f"底盘步进完成，估算位移 {self.step.traveled_mm:.1f} mm")
            self.step = None
        if self.jog:
            job = self.jog
            was_holding = job.hold_pose is not None
            try:
                finished = job.publish(self.bridge, sample, now, self.clock, self.pulse_deadline, self.send)
            except IKPlanRejected as exc:
                if job.commanded or job.path is None:
                    raise Rejected(str(exc)) from exc
                self.jog = None
                self.next_report = 0
                self.send(dict(type="event", level="warn", code="plan_rejected", op="ee",
                               stamp=job.request_stamp, message=f"末端请求未执行 · {exc}"))
                return
            if job.hold_pose is not None and not was_holding:
                self.next_report = 0
            if finished:
                fields = job.fields
                if job.hold_pose is not None and not job.hold_arrived:
                    self.completed[job.key] = dict(active=False, status="incomplete",
                                                   progress=job.progress, **fields)
                    self.next_report = 0
                    detail = (f"关节 J{fields['joint']} 反馈 {fields['traveled_deg']:+.2f}°"
                              if job.key == "arm_jog" else
                              f"末端 {fields['axis'].upper()} 反馈 {fields['displacement_mm']:+.2f} mm，"
                              f"侧偏 {fields['lateral_mm']:.2f} mm")
                    self.send(event("info", f"已停稳 · 本步未确认到位 · {detail}"))
                else:
                    message = ("关节步进完成" if job.key == "arm_jog" else
                               f"末端轴向到位 · {fields['axis'].upper()} 反馈 {fields['displacement_mm']:+.2f} mm，"
                               f"侧偏 {fields['lateral_mm']:.2f} mm")
                    self.complete(job.key, fields, message)
                self.jog = None
        if self.grip:
            if now >= self.grip["until"]:
                self.grip = None
                self.next_report = 0
            elif now >= self.grip["next"]:
                self.bridge.grip(self.grip["side"], self.grip["target"])
                self.grip["next"] = now + 0.1

    def process(self, commands):
        # A queued stop supersedes all motion and refusal handling.
        if any(isinstance(c, dict) and c.get("op") == "stop" for c in commands):
            commands = [{"op": "stop"}]
        elif any(isinstance(c, dict) and c.get("op") == "pause" for c in commands):
            if not self.enabled:
                self.stop()
            elif not self.paused:
                # The desktop already reports the specific reason for its request.
                raise PauseRequired()
            else:
                self.paused.neutral = False
                self.stamps.clear()
                self.next_report = 0
            commands = ()
        sample = self.bridge.snapshot()
        refusal = None
        for cmd in commands:
            if refusal is not None:
                # Never queue a replacement motion. An independent idle
                # heartbeat must still pass the usual lease/epoch checks.
                if isinstance(cmd, dict) and cmd.get("op") == "pulse" and cmd.get("dir") == "stop":
                    self.command(cmd, sample, self.clock())
                continue
            result = self.command(cmd, sample, self.clock())
            if result is not None:
                refusal = (cmd, *result)
        if commands:
            sample = self.bridge.snapshot()
        if self.pending_ee:
            request = self.pending_ee.request
            result = self.poll_ee(sample)
            if result is not None:
                refusal = (request, *result)
                sample = self.bridge.snapshot()
        if refusal is not None:
            request, message, basis = refusal
            self.check_plan_start(sample, *basis)
        if self.lock:
            self.control(sample)
        if self.clock() >= self.next_report:
            self.report(sample, self.clock())
        if refusal is not None:
            label = "关节" if request["op"] == "jog" else "末端"
            self.send(dict(type="event", level="warn", code="plan_rejected",
                           op=request["op"], stamp=request["stamp"],
                           message=f"{label}请求未执行 · {message}"))

    def tick(self, commands=()):
        try:
            try:
                self.process(commands)
            except PauseRequired as exc:
                self.pause_control(str(exc))
        except Rejected as exc:
            releasing = self.lock is not None
            self.stop()
            if releasing:
                self.report(self.bridge.snapshot(), self.clock())
            self.send(event("error", str(exc)))
        except Exception:
            self.stop()
            raise


def run(guard):
    pending = b""
    try:
        while not guard.exiting:
            delay = max(0.0, guard.next_output - guard.clock()) if guard.enabled else PERIOD
            commands = []
            if select.select([0], [], [], delay)[0]:
                chunk = os.read(0, 4096)
                if not chunk:
                    break
                lines = (pending + chunk).split(b"\n")
                pending = lines.pop()
                if len(pending) > 1024 or len(lines) > 16:
                    raise ValueError("input overflow")
                commands = [json.loads(line) for line in lines]
            guard.tick(commands)
    finally:
        guard.stop()


def main():
    # The ROS callbacks and the IK solver share this dedicated interpreter.
    # Keep the worker responsive without changing the independent control
    # loop or heartbeat watchdogs.
    sys.setswitchinterval(min(sys.getswitchinterval(), .0005))
    os.set_blocking(1, False)
    bridge = Bridge()
    guard = Guard(bridge, read_text("/opt/galaxea/body/ROBOT_NAME"),
                  sdk_version(read_text("~/galaxea/sdk/package_info.txt")))
    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(guard, "exiting", True))
    try:
        run(guard)
    except (BrokenPipeError, BlockingIOError):
        pass
    except Exception:
        emit(event("error", "机器人 ROS 接口或数据连接异常，控制已中断"))
    finally:
        guard.executor.shutdown(wait=False, cancel_futures=True)
        bridge.shutdown()


if __name__ == "__main__":
    main()
