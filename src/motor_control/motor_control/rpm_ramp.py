"""Optional owner-side chassis ramp; zero/expired commands bypass the ramp."""

import math


class RpmRamp:
    def __init__(self, rate):
        if isinstance(rate, bool) or not math.isfinite(rate) or not 0 <= rate <= 60:
            raise ValueError("target_slew_rpm_s must be in [0, 60]; zero preserves legacy behavior")
        self.rate = rate
        self.reset()

    def reset(self):
        self.last = None
        self.output = None

    def step(self, targets, now):
        targets = list(targets)
        if not math.isfinite(now) or not targets or not all(math.isfinite(t) for t in targets):
            raise ValueError("Ramp requires finite targets and monotonic time")
        if self.output is None:
            self.output = [0.] * len(targets)
        if len(targets) != len(self.output):
            raise ValueError("Ramp motor count changed")
        dt = 0 if self.last is None else max(0., min(now - self.last, .04))
        self.last = now
        if not self.rate or not any(targets):
            self.output = targets
        else:
            delta = [target - old for target, old in zip(targets, self.output)]
            largest = max(abs(d) for d in delta)
            factor = min(1., self.rate * dt / largest) if largest else 1.
            self.output = [old + d * factor for old, d in zip(self.output, delta)]
        return list(self.output)
