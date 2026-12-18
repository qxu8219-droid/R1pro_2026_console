"""On-robot control session. Feedback is reported for display and never gates a command."""
import json
import math
import os
import select
import signal
import sys
import time
from concurrent.futures import ThreadPoolExecutor

if __package__:
    from .ros import (PERIOD, STATUS_PERIOD, TURN_SPEED, EE_SPEEDS_MM_S, DIRECTIONS, ZERO, LIMITS,
                       JOG_SPEED, JOG_ACCEL, JOG_JERK, Rejected, event, number, vector, read_text,
                       sdk_version, emit, acquire_lock, arm_limits, separation)
    from .kinematics import ArmKinematics, IKPlanRejected, valid_ee_step
    from .step import DistanceStep

HOLD_S = .35  # Keep the last arm goal published past the DDS lifespan.


def time_law(u):
    # Derivatives of 35u^4 - 84u^5 + 70u^6 - 20u^7 vanish at both ends.
    h = min(u, 1 - u)
    scale = h**4 * (35 - h * (84 - h * (70 - 20 * h)))
    return scale if u <= .5 else 1 - scale


def ee_position(feedback, side):
    pose = feedback.get("ee_" + side, {})
    if pose.get("frame") == "base_link" and vector(pose.get("pos"), 3):
        return list(pose["pos"])
    return None


class Jog:
    """Synchronized joint trajectory for a single axis and a solved end pose."""
    def __init__(self, side, start, target, limits, fields, now, path=None, ee_start=None):
        # The first command is the start pose, even when jogging inward.
        for initial, goal, (lo, hi) in zip(start, target, limits):
            if not (lo <= initial <= hi and lo <= goal <= hi):
                raise Rejected("关节目标超出限位")
        self.side, self.limits = side, limits
        self.start, self.target, self.last = start, target, start
        self.path, self.ee_start = path, ee_start
        self.offset = [b - a for a, b in zip(start, target)]
        self.started = self.last_tick = now
        self.elapsed = self.progress = 0.0
        self.fields = fields
        self.key = "ee_step" if path is not None else "arm_jog"
        # One duration for all axes. Speed, acceleration and jerk vanish at both ends.
        peak = separation(start, target)
        self.duration = max(0.7, 2.1875 * peak / JOG_SPEED, math.sqrt(7.514 * peak / JOG_ACCEL),
                            (52.5 * peak / JOG_JERK) ** (1 / 3))
        if path is not None:
            # The septic reference peaks at 2.1875 times average speed.
            # Joint derivative bounds can only lengthen the selected ramp.
            self.duration = max(self.duration, 2.1875 * abs(fields["mm"]) / fields["speed_mm_s"],
                                path.duration(JOG_SPEED, JOG_ACCEL, JOG_JERK))
            self.axis = "xyz".index(fields["axis"])

    def publish(self, bridge, sample, now):
        # Do not catch up after a delayed tick.
        dt = min(PERIOD, now - self.last_tick)
        self.last_tick = now
        self.elapsed += dt
        self.progress = time_law(min(1.0, self.elapsed / self.duration))
        pose = (self.path.measured(self.progress) if self.path is not None
                else [a + d * self.progress for a, d in zip(self.start, self.offset)])
        bridge.arm(self.side, pose, JOG_SPEED)
        self.last = pose
        fb = sample["data"]["feedback"]
        if self.path is None:
            j = self.fields["joint"] - 1
            pos = fb.get("arm_" + self.side, {}).get("pos")
            if pos is not None:
                self.fields["traveled_deg"] = math.degrees(pos[j] - self.start[j])
        else:
            # Measured displacement is telemetry; progress follows the command.
            point = ee_position(fb, self.side)
            if self.ee_start is not None and point is not None:
                delta = [(x - x0) * 1000 for x, x0 in zip(point, self.ee_start)]
                self.fields["displacement_mm"] = delta[self.axis]
                self.fields["lateral_mm"] = math.hypot(*(d for i, d in enumerate(delta) if i != self.axis))
            else:
                self.fields.pop("displacement_mm", None)
                self.fields.pop("lateral_mm", None)
        return self.elapsed >= self.duration + HOLD_S


class Guard:
    def __init__(self, bridge, sdk="", send=emit, clock=time.monotonic,
                 sleep=time.sleep, lock=acquire_lock, executor=None):
        self.bridge, self.sdk, self.send = bridge, sdk, send
        self.clock, self.sleep, self.acquire = clock, sleep, lock
        self.ik = ArmKinematics()
        self.executor = executor if executor is not None else ThreadPoolExecutor(max_workers=1)
        self.flight = self.pending_ee = None
        self.lock = self.jog = self.grip = self.step = None
        self.completed = {}
        self.enabled = self.exiting = False
        self.serial = self.next_report = self.next_output = self.next_brake = 0
        self.velocity = ZERO

    def discard_plan(self):
        # A running worker may still finish. Ignore its result once superseded.
        if self.flight is not None:
            self.flight.cancel()
        self.flight = self.pending_ee = None

    def stop(self):
        """Operator stop: request zero speed and the brake, then release control."""
        self.discard_plan()
        if self.lock is None:
            return
        failed = False
        try:
            if self.enabled:
                # Repeat for ~200 ms to cover DDS delivery before destroying the publishers.
                for _ in range(10):
                    for action in (lambda: self.bridge.drive(*ZERO), lambda: self.bridge.brake(True)):
                        try:
                            action()
                        except Exception:
                            failed = True
                    self.sleep(PERIOD)
            if failed:
                self.send(event("error", "停控指令发送不完整，已退出控制，请立即现场确认机器人状态"))
            else:
                self.send(event("info", "已退出控制"))
        finally:
            self.enabled = False
            self.jog = self.grip = self.step = None
            self.completed.clear()
            self.velocity = ZERO
            try:
                self.bridge.close()
            finally:
                self.lock.close()
                self.lock = None

    def complete(self, key, fields, message):
        self.completed[key] = dict(active=False, status="done", progress=1., **fields)
        self.next_report = 0
        self.send(event("info", message))

    def report(self, sample, now):
        state = dict(mode="armed" if self.enabled else "disarmed",
                     has_owner=bool(self.lock), is_owner=bool(self.lock))
        motions = {key: dict(active=False, status="idle", progress=0.)
                   for key in ("step", "arm_jog", "ee_step")}
        motions.update(self.completed)
        if self.pending_ee:
            motions["ee_step"] = dict(active=True, status="planning", progress=0., **self.pending_ee["fields"])
        if self.jog:
            motions[self.jog.key] = dict(active=True, status="running", progress=self.jog.progress,
                                         **self.jog.fields)
        if self.step:
            motions["step"] = dict(active=True, status="running", progress=self.step.progress,
                                   dir=self.step.dir, mm=self.step.mm, traveled_mm=self.step.traveled_mm)
        motions["ee_step"] = dict(motions["ee_step"], reason=self.ik.reason)
        data = dict(sample["data"], state=state, grip={"active": bool(self.grip)}, **motions,
                    joint_limits={**self.ik.limits, **{k: arm_limits(k, self.ik.limits) for k in LIMITS}},
                    version="ROS 2 Humble", dry_run=False)
        self.serial = max(self.serial + 1, int(now * 1000))
        self.next_report = now + STATUS_PERIOD
        self.send(dict(type="status", data=data, mode=sample["mode"], torso=sample["torso"],
                       hdas=sample["hdas"], sdk=self.sdk, stamp=self.serial, enabled=self.enabled))

    def start_jog(self, cmd, sample, now, side):
        fb = sample["data"]["feedback"]
        arm = fb.get("arm_" + side, {}).get("pos")
        if not vector(arm, 7):
            raise Rejected("未收到机械臂关节位置反馈，无法确定起点")
        start, torso = list(arm), sample["torso"]
        limits = arm_limits(side, self.ik.limits)
        self.completed.clear()
        self.next_report = 0
        if cmd["op"] == "jog":
            joint, delta = cmd.get("joint"), cmd.get("delta")
            if (type(joint) is not int or not 1 <= joint <= 7
                    or type(delta) is not int or abs(delta) not in (1, 2, 5)):
                raise Rejected("关节步进超出允许范围")
            target = start.copy()
            target[joint - 1] += math.radians(delta)
            if not limits[joint - 1][0] <= target[joint - 1] <= limits[joint - 1][1]:
                raise Rejected(f"J{joint} 目标超出限位")
            fields = dict(arm=side, joint=joint, delta_deg=delta)
            self.jog = Jog(side, start, target, limits, fields, now)
            self.discard_plan()
            self.send(event("info", "开始关节步进"))
            return
        axis, mm, speed = cmd.get("axis"), cmd.get("mm"), cmd.get("speed_mm_s")
        if axis not in ("x", "y", "z") or not valid_ee_step(mm):
            raise Rejected("末端步进参数无效")
        if not number(speed) or speed not in EE_SPEEDS_MM_S:
            raise Rejected("末端速度档位无效")
        if self.ik.reason:
            raise Rejected(self.ik.reason)
        if not vector(torso, 4):
            raise Rejected("未收到躯干关节反馈，无法规划末端步进")
        if self.flight is not None and not self.flight.done():
            raise Rejected("上次求解尚未结束，本次不排队")
        # The IK solver runs off the control thread; its result starts the job later.
        self.pending_ee = dict(side=side, start=start, limits=limits, ee_start=ee_position(fb, side),
                               fields=dict(arm=side, axis=axis, mm=mm, speed_mm_s=speed))
        self.flight = self.executor.submit(self.ik.plan, side, start.copy(), axis, mm, list(torso), limits.copy())

    def launch_ee(self, now):
        flight, pending = self.flight, self.pending_ee
        self.flight = self.pending_ee = None
        try:
            path = flight.result()
            self.jog = Jog(pending["side"], pending["start"], path.target, pending["limits"],
                           pending["fields"], now, path, pending["ee_start"])
        except (IKPlanRejected, ValueError) as exc:
            self.send(event("warn", f"末端请求未执行 · {exc}"))
        self.next_report = 0

    def command(self, cmd, sample, now):
        if not isinstance(cmd, dict):
            raise Rejected("无效的消息")
        op = cmd.get("op")
        if op == "stop":
            self.stop()
            return
        if op == "arm":
            if self.lock is None:
                self.lock = self.acquire()
                self.bridge.open()
                self.enabled = True
                self.completed.clear()
                self.next_report = self.next_output = self.next_brake = 0
            return
        if not self.enabled:
            raise Rejected("控制未启用")
        if op == "pulse":
            direction, speed = cmd.get("dir"), cmd.get("speed")
            if (not number(speed) or speed not in TURN_SPEED
                    or not isinstance(direction, str) or direction not in DIRECTIONS):
                raise Rejected("无效的底盘指令")
            # The latest request wins. A new direction replaces a running step.
            if direction != "stop":
                self.step = None
            x, y, z = DIRECTIONS[direction]
            self.velocity = x * speed, y * speed, z * TURN_SPEED[speed]
            return
        if op == "step":
            direction, mm, speed = cmd.get("dir"), cmd.get("mm"), cmd.get("speed")
            if (direction not in ("forward", "back", "left", "right") or type(mm) is not int
                    or not 10 <= mm <= 300 or not number(speed) or speed not in TURN_SPEED):
                raise Rejected("底盘步进参数无效")
            self.step = DistanceStep(direction, mm, speed, now)
            self.velocity = ZERO
            self.completed.clear()
            self.next_report = 0
            self.send(event("info", f"开始底盘步进 {mm} mm"))
            return
        side, delta = cmd.get("arm"), cmd.get("delta")
        if side not in ("left", "right"):
            raise Rejected("无效的机械臂或夹爪指令")
        if op in ("jog", "ee"):
            self.start_jog(cmd, sample, now, side)
        elif op == "grip" and type(delta) is int and abs(delta) in (2, 5, 10):
            pos = sample["data"]["feedback"].get("gripper_" + side, {}).get("pos")
            if not number(pos):
                raise Rejected("未收到夹爪位置反馈，无法计算目标开度")
            self.grip = dict(side=side, target=max(0, min(100, pos + delta)), until=now + 1.5, next=now)
            self.completed.clear()
            self.next_report = 0
        else:
            raise Rejected("无效的控制指令")

    def control(self, sample, now):
        if not self.enabled or now < self.next_output:
            return
        self.next_output = max(self.next_output + PERIOD, now + 0.5 * PERIOD)
        velocity = self.velocity
        if self.step:
            velocity = self.step.update(sample, now)
            if self.step.done:
                self.complete("step", dict(dir=self.step.dir, mm=self.step.mm, traveled_mm=self.step.traveled_mm),
                              f"底盘步进完成，反馈估算位移 {self.step.traveled_mm:.1f} mm")
                self.step = None
        self.bridge.drive(*velocity)
        if now >= self.next_brake:
            self.bridge.brake(False)
            self.next_brake = now + 0.1
        if self.jog:
            job = self.jog
            if job.publish(self.bridge, sample, now):
                message = ("关节步进完成" if job.key == "arm_jog" else
                           f"末端步进完成 · {job.fields['axis'].upper()} {job.fields['mm']:+d} mm")
                self.complete(job.key, job.fields, message)
                self.jog = None
        if self.grip:
            if now >= self.grip["until"]:
                self.grip = None
                self.next_report = 0
            elif now >= self.grip["next"]:
                self.bridge.grip(self.grip["side"], self.grip["target"])
                self.grip["next"] = now + 0.1

    def process(self, commands):
        sample = self.bridge.snapshot()
        for cmd in commands:
            try:
                self.command(cmd, sample, self.clock())
            except Rejected as exc:
                # A later line in the same read may be the operator's stop.
                self.send(event("warn", str(exc)))
        if self.flight is not None and self.flight.done():
            self.launch_ee(self.clock())
        now = self.clock()
        if self.lock:
            self.control(self.bridge.snapshot(), now)
        if now >= self.next_report:
            self.report(self.bridge.snapshot(), now)

    def tick(self, commands=()):
        try:
            self.process(commands)
        except Rejected as exc:
            # A command that cannot be formed is reported. Control stays enabled.
            self.send(event("warn", str(exc)))


def run(guard):
    pending = b""
    while not guard.exiting:
        delay = max(0.0, guard.next_output - guard.clock()) if guard.enabled else PERIOD
        commands = []
        if select.select([0], [], [], delay)[0]:
            chunk = os.read(0, 4096)
            if not chunk:
                break
            lines = (pending + chunk).split(b"\n")
            pending = lines.pop()
            # A bounded read may contain many valid pulses followed by stop.
            if len(pending) > 1024 or any(len(line) > 1024 for line in lines):
                raise ValueError("input overflow")
            commands = [json.loads(line) for line in lines]
        guard.tick(commands)
    # A closed channel ends this process. No command is issued on the way out.


def main():
    # The ROS callbacks and the IK solver share this dedicated interpreter.
    sys.setswitchinterval(min(sys.getswitchinterval(), .0005))
    os.set_blocking(1, False)
    bridge = Bridge()
    guard = Guard(bridge, sdk_version(read_text("~/galaxea/sdk/package_info.txt")))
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
