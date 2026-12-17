"""Single-client ROS 2 controls. The launcher prepends ros.py before running this file."""
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import socket
import time


PERIOD = 0.02
STATUS_PERIOD = 0.15
MAX_STAMP_AGE = 0.45
MAX_PULSE_AGE = 0.35
TURN_SPEED = {0.03: 0.1, 0.06: 0.2, 0.1: 0.3}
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


class Rejected(Exception):
    """Fail closed on invalid input, stale telemetry, or conflicting control."""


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


class Jog:
    """One joint only. Smooth start/end; hold the other six at their initial pose."""
    def __init__(self, side, joint, delta, feedback, now):
        if type(joint) is not int or not 1 <= joint <= 7 or abs(delta) not in (1, 2, 5):
            raise Rejected("关节步进超出允许范围")
        if not vector(feedback.get("vel"), 7) or max(map(abs, feedback["vel"])) > 0.10:
            raise Rejected("机械臂仍在运动或速度反馈缺失")
        self.side, self.index = side, joint - 1
        self.start = list(feedback["pos"])
        self.last = self.start.copy()
        self.amount = math.radians(delta)
        self.target = self.start[self.index] + self.amount
        for i, (lo, hi) in enumerate(LIMITS[side]):
            if not lo <= self.start[i] <= hi or (i == self.index and not lo <= self.target <= hi):
                raise Rejected("关节已接近限位")
        self.started = now
        # Peak derivative of the quintic interpolation below is 1.875.
        self.duration = max(0.5, 1.875 * abs(self.amount) / JOG_SPEED)

    def publish(self, bridge, feedback, now):
        elapsed = now - self.started
        u = min(1.0, elapsed / self.duration)
        pose = self.start.copy()
        pose[self.index] += self.amount * (u ** 3 * (10 - 15 * u + 6 * u ** 2))
        if (not vector(feedback.get("vel"), 7) or max(map(abs, feedback["vel"])) > 0.40
                or max(abs(a - b) for a, b in zip(self.last, feedback["pos"])) > 0.035
                or elapsed > self.duration + 0.6):
            raise Rejected("关节跟踪异常或步进超时")
        bridge.arm(self.side, pose, JOG_SPEED)
        self.last = pose
        return u == 1 and abs(self.target - feedback["pos"][self.index]) < math.radians(0.3)

    def hold(self, bridge):
        data = bridge.snapshot()["data"]
        key = "arm_" + self.side
        pos = data["feedback"][key]["pos"]
        age = data["ros"]["feedback_age_s"][key]
        if (not vector(pos, 7) or not number(age) or not 0 <= age <= 0.15
                or any(abs(a - b) > 0.035 for a, b in zip(pos, self.last))):
            # An outlier is unsafe both as a new goal and as a reference for
            # moving back to an old pose. Continue chassis braking only.
            return False
        hold = [max(lo, min(hi, p)) for (lo, hi), p in zip(LIMITS[self.side], pos)]
        bridge.arm(self.side, hold, 0.08)
        return True


class Guard:
    def __init__(self, bridge, model, sdk, send=emit, clock=time.monotonic,
                 sleep=time.sleep, lock=acquire_lock):
        self.bridge, self.sdk, self.send = bridge, sdk, send
        self.clock, self.sleep, self.acquire = clock, sleep, lock
        self.block = ("机器人型号未经确认" if model != "R1PRO" else
                      "SDK 版本未经确认" if sdk != "2.4.0" else "")
        self.lock = self.jog = self.grip = None
        self.enabled = self.exiting = False
        self.stamps = {}
        self.serial = self.next_report = self.next_output = self.next_brake = 0
        self.pulse_deadline = self.arm_deadline = 0
        self.velocity = ZERO
        self.epoch = None

    def stop(self):
        self.stamps.clear()
        self.next_report = 0
        if self.lock is None:
            return
        failed = False
        try:
            # Only publish after our session actually took control. Repeat for
            # ~200 ms to cover DDS delivery before destroying the publishers.
            if self.enabled:
                for _ in range(10):
                    for action in (lambda: self.bridge.drive(*ZERO), lambda: self.bridge.brake(True)):
                        try:
                            action()
                        except Exception:
                            failed = True
                    if self.jog:
                        try:
                            if not self.jog.hold(self.bridge):
                                failed = True
                        except Exception:
                            failed = True
                    self.sleep(PERIOD)
        finally:
            self.enabled = False
            self.jog = self.grip = self.epoch = None
            self.velocity = ZERO
            try:
                self.bridge.close()
            finally:
                self.lock.close()
                self.lock = None
        if failed:
            self.send(event("warn", "停车指令发送不完整，请立即现场确认"))
        else:
            self.send(event("info", "已退出控制，请现场确认制动"))

    def verify(self, sample, now):
        reason = self.block or readiness(sample, self.enabled)
        if reason:
            raise Rejected(reason)
        if self.epoch is not None and self.epoch != sample["epoch"]:
            raise Rejected("遥控模式、故障状态或控制权发生变化")
        if self.enabled and now >= self.pulse_deadline:
            raise Rejected("控制心跳超时")
        if (self.jog or self.grip) and not stationary(sample["data"]["feedback"]):
            raise Rejected("底盘未静止，已停止上肢动作")
        if self.jog and sample["data"]["ros"]["feedback_age_s"]["arm_" + self.jog.side] > 0.10:
            raise Rejected("关节反馈延迟过高")

    def report(self, sample, now):
        mode = "armed" if self.enabled else ("arming" if self.lock else "disarmed")
        reason = self.block or readiness(sample, self.enabled)
        if mode == "arming":
            reason = "正在等待 ROS 控制接口"
        state = dict(mode=mode, brake_engaged=None, has_owner=bool(self.lock), is_owner=bool(self.lock))
        idle = dict(active=False, status="idle")
        jog = self.jog
        arm_jog = (dict(active=True, status="running", arm=jog.side, joint=jog.index + 1,
                        delta_deg=round(math.degrees(jog.amount))) if jog else idle)
        data = dict(sample["data"], state=state, step=idle, ee_step=idle, arm_jog=arm_jog,
                    version="ROS 2 Humble", dry_run=False)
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

    def command(self, cmd, sample, now):
        if not isinstance(cmd, dict):
            raise Rejected("无效的消息")
        op, stamp = cmd.get("op"), cmd.get("stamp")
        if op == "stop":
            self.stop()
            return
        self.verify(sample, now)
        issued = self.stamps.get(stamp) if type(stamp) is int else None
        if not issued or now - issued[0] >= MAX_STAMP_AGE or issued[1] != sample["epoch"]:
            raise Rejected("指令过期，请重新操作")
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
        if op == "pulse":
            direction, speed = cmd.get("dir"), cmd.get("speed")
            if (not number(speed) or speed not in TURN_SPEED
                    or not isinstance(direction, str) or direction not in DIRECTIONS):
                raise Rejected("无效的底盘指令")
            if direction != "stop" and (self.jog or self.grip):
                raise Rejected("机械臂或夹爪动作期间禁止移动底盘")
            x, y, z = DIRECTIONS[direction]
            self.velocity = x * speed, y * speed, z * TURN_SPEED[speed]
            self.pulse_deadline = min(now + MAX_PULSE_AGE, issued[0] + MAX_STAMP_AGE)
            return
        fb = sample["data"]["feedback"]
        if self.velocity != ZERO or self.jog or self.grip or not stationary(fb):
            raise Rejected("请等待上一次动作结束，且底盘静止")
        side, delta = cmd.get("arm"), cmd.get("delta")
        if side not in ("left", "right") or type(delta) is not int:
            raise Rejected("无效的机械臂或夹爪指令")
        if op == "jog":
            self.jog = Jog(side, cmd.get("joint"), delta, fb["arm_" + side], now)
        elif op == "grip" and abs(delta) in (2, 5, 10):
            pos = fb["gripper_" + side]["pos"]
            if not -1 <= pos <= 101:
                raise Rejected("夹爪位置反馈异常")
            self.grip = dict(side=side, target=max(0, min(100, pos + delta)), until=now + 1.5, next=now)
        else:
            raise Rejected("无效的控制指令")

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
            self.pulse_deadline = now + MAX_PULSE_AGE
            self.next_report = self.next_brake = 0
            self.next_output = now
        if not ready or now - self.next_output > 0.10:
            raise Rejected("控制接口失联或控制循环超时")
        if now < self.next_output:
            return
        self.next_output = max(self.next_output + PERIOD, now + 0.5 * PERIOD)
        self.bridge.drive(*self.velocity)
        if now >= self.next_brake:
            self.bridge.brake(False)
            self.next_brake = now + 0.1
        if self.jog:
            feedback = sample["data"]["feedback"]["arm_" + self.jog.side]
            if self.jog.publish(self.bridge, feedback, now):
                self.jog = None
                self.send(event("info", "关节步进完成"))
        if self.grip:
            if now >= self.grip["until"]:
                self.grip = None
            elif now >= self.grip["next"]:
                self.bridge.grip(self.grip["side"], self.grip["target"])
                self.grip["next"] = now + 0.1

    def tick(self, commands=()):
        try:
            sample = self.bridge.snapshot()
            for cmd in commands:
                self.command(cmd, sample, self.clock())
            if commands:
                sample = self.bridge.snapshot()
            if self.lock:
                self.control(sample)
            if self.clock() >= self.next_report:
                self.report(sample, self.clock())
        except Rejected as exc:
            self.stop()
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
                # A queued stop supersedes all motion commands in the batch.
                if any(isinstance(c, dict) and c.get("op") == "stop" for c in commands):
                    commands = [{"op": "stop"}]
            guard.tick(commands)
    finally:
        guard.stop()


def main():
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
        bridge.shutdown()


if __name__ == "__main__":
    main()
