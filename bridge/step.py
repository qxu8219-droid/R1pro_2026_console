"""Bounded body-axis translation. The distance follows the issued command."""
import math


class DistanceStep:
    _axes = {"forward": (0, 1), "back": (0, -1), "left": (1, 1), "right": (1, -1)}
    _zero = (0., 0., 0.)
    _decel, _response = .11, .40  # Drive dynamics reserve for the braking distance.

    def __init__(self, direction, mm, speed, now):
        if (not isinstance(direction, str) or direction not in self._axes
                or type(mm) is not int or not 10 <= mm <= 300
                or type(speed) not in (float, int) or speed not in (.03, .06, .1)):
            raise ValueError("底盘步进参数无效")
        self.dir, self.mm, self.speed = direction, mm, speed
        self.axis, self.sign = self._axes[direction]
        self.started = self.last_tick = now
        self.deadline = now + 2.5 + 1.5 * mm / (speed * 1000)
        self.command = self.traveled = 0.
        self.traveled_mm = 0.  # Integrated speed feedback, for display only.
        self.done = False

    @property
    def progress(self):
        return 1. if self.done else min(.99, max(0., self.traveled * 1000 / self.mm))

    def update(self, sample, now):
        """Return this tick's velocity. The step ends when its distance is issued."""
        if self.done:
            return self._zero
        # The previous velocity was in effect for the entire elapsed interval.
        elapsed = max(0., now - self.last_tick)
        self.last_tick = now
        self.traveled += self.command * elapsed
        period = min(.1, elapsed)  # Limit the next ramp increment after a delay.
        body = sample["data"]["feedback"].get("chassis")
        if body is not None:
            self.traveled_mm += self.sign * body[("vx", "vy")[self.axis]] * period * 1000
        remaining = max(0., self.mm / 1000. - self.traveled)
        # Solve v * response + v² / (2 * decel) <= remaining for the speed cap.
        maximum = math.sqrt((self._decel * self._response)**2 + 2 * self._decel * remaining) - self._decel * self._response
        target = min(self.speed, maximum)
        self.command = max(self.command - .18*period, min(target, self.command + .14*period))
        # A short first tick can also produce a small speed while ramping up.
        if remaining == 0 or (target <= 1e-3 and self.command <= 1e-3) or now >= self.deadline:
            self.command = 0.
            self.done = True
            return self._zero
        out = [0., 0., 0.]
        out[self.axis] = self.sign * self.command
        return tuple(out)
