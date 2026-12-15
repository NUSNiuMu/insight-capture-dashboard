"""Keep SDK translation revisions out of the continuous motion coordinate frame."""

from collections import deque

import numpy as np

from .geometry import PoseSample


class FrameOdometry:
    def __init__(self):
        self.imu = deque(maxlen=1000)
        self.offset = np.zeros(3)
        self.revisions = 0
        self.reset_motion()

    def add_imu(self, stamp, acceleration):
        magnitude = float(np.linalg.norm(acceleration))
        if np.isfinite(magnitude):
            self.imu.append((stamp, magnitude))

    def reset_motion(self):
        """Discard velocity across a transport gap, retaining the coordinate offset."""
        self.last = self.velocity = None
        self.interval = self.acceleration = 0.
        self.revision_streak = 0
        self.diagnostics = {"revision_count": self.revisions, "translation_revision": False,
                            "consecutive_revisions": 0}
        self.imu.clear()

    def update(self, sample):
        if self.last is not None and sample.stamp_ns <= self.last.stamp_ns:
            return None
        norm = np.linalg.norm(sample.orientation_xyzw)
        if not np.isfinite(sample.translation).all() or not np.isfinite(norm) or norm < 1e-12:
            return None
        position = sample.translation + self.offset
        revised = False
        if self.last is not None:
            dt = (sample.stamp_ns - self.last.stamp_ns) / 1e9
            while self.imu and self.imu[0][0] < self.last.stamp_ns:
                self.imu.popleft()
            acceleration = max((a for t, a in self.imu if self.last.stamp_ns <= t <= sample.stamp_ns),
                               default=0.) + 9.81
            # Offset cancels here. Take the SDK displacement before adjusting it.
            measured = position - self.last.translation
            if self.velocity is not None:
                predicted = self.velocity * dt
                bound = .05 + .5 * max(acceleration, self.acceleration) * dt * (dt + self.interval)
                # After a revision the old velocity may itself have been drift.
                # A small fresh step can resume immediately, even from rest.
                revised = (np.linalg.norm(measured - predicted) > bound
                           and (not self.revision_streak or np.linalg.norm(measured) > bound))
                if revised:
                    # Do not extrapolate across missing frames or repeatedly
                    # integrate a velocity unsupported by the measurement.
                    if self.revision_streak or np.linalg.norm(predicted) > bound:
                        predicted = np.zeros(3)
                    elif dt > self.interval:
                        predicted = self.velocity * self.interval
                    self.offset += predicted - measured
                    position = self.last.translation + predicted
                    self.revisions += 1
            # Keep the last good speed across one jump. After two, the new
            # measured speed is only a hypothesis for the next consistency test.
            if not revised or self.revision_streak:
                self.velocity = measured / dt
            self.revision_streak = self.revision_streak + 1 if revised else 0
            self.interval, self.acceleration = dt, acceleration
        self.last = PoseSample(sample.stamp_ns, position.copy(), sample.orientation_xyzw.copy())
        self.diagnostics = {"revision_count": self.revisions, "translation_revision": bool(revised),
                            "consecutive_revisions": self.revision_streak}
        return self.last
