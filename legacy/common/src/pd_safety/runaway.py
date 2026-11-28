"""Runaway (positive feedback) detector.

If we keep commanding motion toward the ball but the image error keeps growing, the
camera-to-body mapping is probably wrong (rotated / mirrored camera, sign error).
The requester then stops sending forever; the supervisor brakes and hands over.
"""
from collections import deque


class RunawayDetector:
    def __init__(self, window=2.0, growth=1.6, min_speed=0.2, min_error=0.15):
        self.window, self.growth = window, growth
        self.min_speed, self.min_error = min_speed, min_error
        self.samples = deque()

    def update(self, now, error, cmd_speed):
        """error: normalized image error (0 = centre); returns True when runaway."""
        if error is None or cmd_speed < self.min_speed:
            self.samples.clear()
            return False
        self.samples.append((now, error))
        while self.samples and now - self.samples[0][0] > self.window:
            self.samples.popleft()
        if len(self.samples) < 6 or now - self.samples[0][0] < 0.9 * self.window:
            return False
        third = max(1, len(self.samples) // 3)
        errs = [e for _, e in self.samples]
        first, last = sum(errs[:third]) / third, sum(errs[-third:]) / third
        return last > self.min_error and last > self.growth * max(first, 1e-3)
