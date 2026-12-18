"""Bounded body-axis translation. Progress uses observed speed, never command time."""
import math


class ParkedDrift(ValueError):
    """Integrated low-speed drift with valid, uninterrupted feedback."""
    def __init__(self, distance_mm, yaw, elapsed):
        super().__init__(f"制动后底盘发生漂移 · 估算位移 {distance_mm:.4f} mm，"
                         f"偏航 {yaw:.6f} rad，累计 {elapsed:.2f} s")


class DistanceStep:
    _axes = {"forward": (0, 1), "back": (0, -1), "left": (1, 1), "right": (1, -1)}
    _zero = (0., 0., 0.)
    _settle_s = .16
    _tolerance_mm = 3.

    @staticmethod
    def _read(sample, now):
        data = sample["data"]
        age = data["ros"]["feedback_age_s"].get("chassis")
        body = data["feedback"].get("chassis", {})
        values = [body.get(k) for k in ("vx", "vy", "wz")]
        if (not all(type(v) in (int, float) and math.isfinite(v) for v in [age, *values])
                or not 0 <= age < .1):
            raise ValueError("底盘速度反馈缺失或过期")
        received = now - age
        stamp = body.get("stamp_s")
        if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp <= 0:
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
        self.warning = ""
        self.braking_since = None

    @property
    def progress(self):
        return 1. if self.done and not self.warning else min(.99, max(0., self.traveled_mm / self.mm))

    def _brake(self, cause, now):
        # End propulsion immediately. Only an observed stop can finish the
        # step without releasing the session. Never reverse or retry.
        self.warning = self.warning or cause
        if self.braking_since is None:
            self.braking_since = now
            self.stopping = True
            self.settled_since = None

    def _settle(self, now, dt, velocity):
        # Keep braking until rest is observed. Pending rest never ends the
        # session; stale feedback, clock and direction faults still do.
        if max(map(abs, velocity)) >= .005:
            self.settled_since = None
        elif dt > 0:
            if self.settled_since is None:
                self.settled_since, self.rest_stamp = now, self.stamp
                self.rest_position = (self.traveled_mm, self.cross_mm)
                self.rest_frames = 0
            self.rest_frames += 1
            if math.dist(self.rest_position, (self.traveled_mm, self.cross_mm)) > .5:
                self.settled_since = None
            elif (self.rest_frames >= 3 and now-self.settled_since >= self._settle_s
                  and self.stamp-self.rest_stamp >= self._settle_s):
                if not self.warning and abs(self.mm-self.traveled_mm) > self._tolerance_mm:
                    self._brake("底盘步进未在目标范围停稳", now)
                elif self.braking_since is None or now-self.braking_since >= .20:
                    self.done = True
        return self._zero

    def _observe(self, sample, now):
        elapsed = now - self.last_tick
        self.last_tick = now
        stamp, velocity, received = self._read(sample, now)
        dt = stamp - self.stamp
        # Small per-frame clock errors can otherwise accumulate into unbounded
        # overtravel. Compare elapsed times, not the clocks' different epochs.
        drift = (stamp - self.start_stamp) - (received - self.start_receipt)
        if (not 0 <= elapsed <= .1 or not 0 <= dt <= .1 or now - self.last_frame > .1
                or abs(drift) > .03):
            raise ValueError("底盘步进反馈时钟异常")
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
        if (abs(velocity[2]) > .1
                or abs(velocity[1-self.axis]) > .035 or self.traveled_mm < -2.
                or velocity[self.axis]*self.sign < -.02 or abs(velocity[self.axis]) > self.speed+.035):
            raise ValueError("底盘速度或运动方向异常")
        return elapsed, dt, velocity

    def update(self, sample, now):
        if self.done:
            return self._zero
        elapsed, dt, velocity = self._observe(sample, now)
        error_mm = self.mm - self.traveled_mm
        remaining = error_mm / 1000.
        if remaining < -.004:
            self._brake("底盘步进超出目标范围", now)
        if abs(self.cross_mm) > 6. or abs(self.yaw) > .035:
            self._brake(f"底盘步进偏离路径 · 横移 {self.cross_mm:.1f} mm，偏航 {self.yaw:.3f} rad", now)
        if self.traveled_mm >= self.marker + .5:
            self.marker, self.last_advance = self.traveled_mm, now
        stalled = now - self.last_advance > 1.25
        in_range = abs(error_mm) <= self._tolerance_mm
        # Do not keep requesting micro-motion once the drive has stopped
        # within the same tolerance used for final distance acceptance.
        if error_mm <= 1. or (in_range and max(map(abs, velocity)) < .001):
            self.stopping = True
        # Braking and a distance warning are independent. A slow final
        # coast inside the acceptance band does not imply an obstruction.
        if now >= self.deadline:
            self._brake("" if in_range else "底盘步进超时", now)
        elif stalled and in_range:
            self._brake("", now)
        elif stalled and not self.stopping:
            self._brake("底盘步进无进展，请检查是否有障碍", now)
        if self.stopping:
            return self._settle(now, dt, velocity)

        # Reserve response travel as well as braking distance. Solve
        # v * response + v² / (2 * decel) <= remaining for the speed cap.
        # The reserve concerns drive dynamics, never feedback age or clocks.
        decel, response = .11, .40
        maximum = math.sqrt((decel * response)**2 + 2 * decel * remaining) - decel * response
        target = min(self.speed, maximum)
        period = min(.025, elapsed)
        self.command = max(self.command - .18*period, min(target, self.command + .14*period))
        if remaining > .001 and self.command*elapsed > remaining:
            self.command = remaining / elapsed
        out = [0., 0., 0.]
        out[self.axis] = self.sign * self.command
        return tuple(out)


class PauseBrake:
    """Observe a zero-speed/brake request. This monitor never issues commands."""

    def __init__(self, sample, now, *, recheck=False):
        self.frame, self.stamp, self.v, self.received = self._feedback(sample, now)
        self.recheck = recheck
        if recheck and max(map(abs, self.v)) >= .005:
            raise ValueError("已请求制动的底盘再次移动")
        self.start_stamp, self.start_receipt = self.stamp, self.received
        self.started = self.last_tick = self.last_frame = now
        self.rest_since = None
        self.parked = self.failed = False

    @classmethod
    def from_step(cls, step, sample, now):
        """Keep the step's clock and drift budget when switching to parked monitoring."""
        monitor = cls(sample, now)
        if (not step.done or step.settled_since is None or monitor.stamp != step.stamp
                or monitor.v != tuple(step.v) or max(map(abs, monitor.v)) >= .005):
            raise ValueError("底盘步进停稳反馈不一致")
        monitor.start_stamp, monitor.start_receipt = step.start_stamp, step.start_receipt
        monitor.started = monitor.rest_since = step.settled_since
        monitor.rest_stamp, monitor.rest_frames = step.rest_stamp, step.rest_frames
        # Undo the signed travel axis, then rotate the residual from the
        # step's origin into the chassis frame at the moment it stopped.
        along = step.sign * (step.traveled_mm - step.rest_position[0])
        cross = step.cross_mm - step.rest_position[1]
        dx, dy = (cross, along) if step.axis else (along, cross)
        c, s = math.cos(step.yaw), math.sin(step.yaw)
        monitor.x = (c*dx + s*dy) / 1000
        monitor.y = (c*dy - s*dx) / 1000
        monitor.yaw = 0.
        monitor.parked = True
        return monitor

    @staticmethod
    def _feedback(sample, now):
        try:
            captured = sample.get("captured_at", now)
            if not all(type(t) in (int, float) and math.isfinite(t) for t in (now, captured)) or captured > now:
                raise ValueError("制动反馈时间无效")
            stamp, v, received = DistanceStep._read(sample, captured)
            frame = sample["frames"]["chassis"]
            seq, source, velocity, receipt = sample["chassis_history"][-1]
            if (type(frame) is not int or seq != frame or source != stamp
                    or velocity != tuple(v) or not abs(receipt-received) <= 1e-9):
                raise ValueError("底盘制动反馈不一致")
        except (KeyError, IndexError, TypeError, AttributeError, OverflowError) as exc:
            raise ValueError("制动反馈缺失或无效") from exc
        if now - received >= .1:
            raise ValueError("底盘速度反馈过期")
        # A manual turn can still be coasting at the 0.30 rad/s limit. Bound
        # the measured speed including the existing .035 m/s and .1 rad/s margins.
        if math.hypot(v[0], v[1]) > .135 or abs(v[2]) > .40:
            raise ValueError("制动时底盘速度异常")
        return frame, stamp, tuple(v), received

    def check_parked(self, sample, now):
        """True only for a distinct, fresh observation after verified standstill."""
        if self.failed:
            raise ValueError("本次制动复核已失效")
        try:
            return self._observe(sample, now)
        except ValueError:
            self.parked = False
            self.failed = True
            raise

    def _batch(self, sample, now):
        """Use the latest frame for freshness and the unseen suffix for integration."""
        frame, stamp, velocity, received = self._feedback(sample, now)
        if (not 0 <= now-self.last_tick <= .1 or now-self.last_frame > .1
                or not 0 <= stamp-self.stamp <= .1):
            raise ValueError("底盘制动反馈时钟异常")
        self.last_tick = now
        history = sample["chassis_history"]
        count = frame - self.frame
        if not 0 <= count <= len(history):
            raise ValueError("底盘制动反馈帧缺失")
        if not count:
            if stamp != self.stamp:
                raise ValueError("底盘制动反馈帧异常")
            return ((stamp, velocity, received),)
        rows = history[-count:]
        for expected, (seq, stamp, velocity, received) in enumerate(rows, self.frame+1):
            if (seq != expected or not 0 <= now-received < .1 or not 0 < stamp < math.inf
                    or not all(map(math.isfinite, velocity))
                    or math.hypot(*velocity[:2]) > .135 or abs(velocity[2]) > .40):
                raise ValueError("底盘制动反馈帧异常")
        self.frame = frame
        return tuple(row[1:] for row in rows)

    def _observe(self, sample, now):
        # A later hard fault in the same batch takes precedence over drift.
        drift = None
        for stamp, v, received in self._batch(sample, now):
            try:
                fresh = self._observe_frame(stamp, v, received, now)
            except ParkedDrift as exc:
                drift = drift or exc
        if drift is not None:
            raise drift
        return fresh

    def _observe_frame(self, stamp, v, received, now):
        dt = stamp - self.stamp
        drift = (stamp - self.start_stamp) - (received - self.start_receipt)
        if (not 0 <= dt <= .1 or abs(drift) > .03
                or (dt > 0 and received <= self.received)
                or (dt == 0 and (v != self.v or received < self.received - 1e-9))):
            raise ValueError("底盘制动反馈时钟异常")
        # Not settling only extends the wait under brake. Rest is still
        # required before any release; feedback, clock and motion after a
        # confirmed stop still trip.
        moving = max(map(abs, v)) >= .005
        if moving and (self.parked or self.recheck):
            raise ValueError("已请求制动的底盘再次移动")
        # After a drift event only continuous exact zero can establish a
        # new stationary origin. Never re-anchor while a slow slide persists.
        if self.recheck and any(v):
            self.parked = False
            moving = True
        if moving:
            self.rest_since = None
        if dt == 0:
            return False
        prev = self.v
        self.last_frame, self.stamp, self.v, self.received = now, stamp, v, received
        if moving or received <= self.started:
            return False

        if self.rest_since is None:
            self.rest_since, self.rest_stamp, self.rest_receipt = now, stamp, received
            self.rest_frames = 1
            self.x = self.y = self.yaw = 0.
            return False
        self.rest_frames += 1
        # Continue integrating observed drift from the same fixed origin even
        # after confirmation. A slow slide must not permit a later brake release.
        vx, vy, wz = [(a + b) * .5 for a, b in zip(prev, v)]
        mid = self.yaw + .5 * dt * wz
        self.x += (math.cos(mid)*vx - math.sin(mid)*vy) * dt
        self.y += (math.sin(mid)*vx + math.cos(mid)*vy) * dt
        self.yaw += wz * dt
        distance = math.hypot(self.x, self.y)
        if distance > .0005 or abs(self.yaw) > .005:
            if self.parked:
                raise ParkedDrift(distance*1000, self.yaw, stamp-self.rest_stamp)
            self.rest_since = None
            return False
        if (not self.parked and self.rest_frames >= 3 and now >= self.started + .20
                and min(now - self.rest_since, stamp - self.rest_stamp,
                        received - self.rest_receipt) >= DistanceStep._settle_s):
            self.parked = True
        return self.parked
