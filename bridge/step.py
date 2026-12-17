"""Bounded body-axis translation. Progress uses observed speed, never command time."""
import math


class DistanceStep:
    _axes = {"forward": (0, 1), "back": (0, -1), "left": (1, 1), "right": (1, -1)}
    _zero = (0., 0., 0.)

    @staticmethod
    def _read(sample, now):
        data = sample["data"]
        age = data["ros"]["feedback_age_s"].get("chassis")
        body = data["feedback"].get("chassis", {})
        values = [body.get(k) for k in ("vx", "vy", "wz")]
        if (not all(type(v) in (int, float) and math.isfinite(v) for v in [age, *values])
                or not 0 <= age < .1):
            raise ValueError("底盘速度反馈缺失或过期")
        # ROS samples carry a device stamp. Synthetic inputs may only have an age.
        received = now - age
        stamp = body.get("stamp_s", received)
        if type(stamp) not in (int, float) or not math.isfinite(stamp):
            raise ValueError("速度反馈时间无效")
        return stamp, values, received

    def __init__(self, direction, mm, speed, sample, now):
        if (not isinstance(direction, str) or direction not in self._axes
                or type(mm) is not int or not 10 <= mm <= 300
                or type(speed) not in (float, int) or speed not in (.03, .06, .1)):
            raise ValueError("底盘步进参数无效")
        self.dir, self.mm, self.speed = direction, mm, speed
        self.axis, self.sign = self._axes[direction]
        self.stamp, self.v, self.start_receipt = self._read(sample, now)
        self.start_stamp = self.stamp
        if max(map(abs, self.v)) >= .01:
            raise ValueError("请等待底盘停稳")
        self.last_tick = self.last_frame = self.last_advance = now
        self.deadline = now + 2.5 + 1.5 * mm / (speed * 1000)
        self.traveled_mm = self.cross_mm = self.yaw = self.command = self.marker = 0.
        self.stopping = self.done = False
        self.settled_since = None

    @property
    def progress(self):
        return 1. if self.done else min(.99, max(0., self.traveled_mm / self.mm))

    def update(self, sample, now):
        if self.done:
            return self._zero
        elapsed = now - self.last_tick
        self.last_tick = now
        stamp, velocity, received = self._read(sample, now)
        dt = stamp - self.stamp
        # Small per-frame clock errors can otherwise accumulate into unbounded
        # overtravel. Compare elapsed times, not the clocks' different epochs.
        drift = (stamp - self.start_stamp) - (received - self.start_receipt)
        if (not 0 <= elapsed <= .1 or not 0 <= dt <= .1 or now - self.last_frame > .1
                or abs(drift) > .03 or now >= self.deadline):
            raise ValueError("底盘步进超时或反馈时钟异常")
        if dt > 0:
            # Trapezoidal integration in the start frame, using actual sample times.
            self.last_frame = now
            vx, vy, wz = [(a+b)*.5 for a, b in zip(self.v, velocity)]
            mid = self.yaw + .5 * dt * wz
            self.yaw += dt * wz
            dx = math.cos(mid)*vx - math.sin(mid)*vy
            dy = math.sin(mid)*vx + math.cos(mid)*vy
            self.traveled_mm += self.sign * (dx, dy)[self.axis] * dt * 1000
            self.cross_mm += (dy, dx)[self.axis] * dt * 1000
            self.stamp, self.v = stamp, velocity
        if (abs(self.cross_mm) > 6. or abs(self.yaw) > .035 or abs(velocity[2]) > .1
                or abs(velocity[1-self.axis]) > .035 or self.traveled_mm < -2.
                or velocity[self.axis]*self.sign < -.02 or abs(velocity[self.axis]) > self.speed+.035):
            raise ValueError("底盘速度或运动方向异常")
        remaining = (self.mm-self.traveled_mm) / 1000.
        if remaining < -.004:
            raise ValueError("底盘步进超出目标范围")
        if self.traveled_mm >= self.marker + .5:
            self.marker, self.last_advance = self.traveled_mm, now
        if not self.stopping and now - self.last_advance > 1.25:
            raise ValueError("底盘步进无进展")
        if remaining <= .001:
            self.stopping = True
        if self.stopping:
            if max(map(abs, velocity)) < .005:
                if self.settled_since is None:
                    self.settled_since = now
                self.done = now - self.settled_since >= .16 and dt > 0
            else:
                self.settled_since = None
            if self.done and abs(remaining) > .003:
                raise ValueError("底盘步进未在目标范围停稳")
            return self._zero

        # Reserve one control interval for response lag. Approach at a low
        # speed near the goal. Never reverse or accelerate to recover a stall.
        maximum = math.sqrt(2 * .11 * max(0., remaining - .02*abs(velocity[self.axis])))
        target = min(self.speed, maximum, max(.0035, 3.4*remaining))
        period = min(.025, elapsed)
        self.command = max(self.command - .18*period, min(target, self.command + .14*period))
        if remaining > .001 and self.command*elapsed > remaining:
            self.command = remaining / elapsed
        out = [0., 0., 0.]
        out[self.axis] = self.sign * self.command
        return tuple(out)
