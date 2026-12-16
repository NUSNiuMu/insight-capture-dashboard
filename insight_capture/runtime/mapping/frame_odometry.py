"""Keep SDK translation revisions out of the continuous motion coordinate frame."""

from collections import deque

import numpy as np

from .geometry import PoseSample


class FrameOdometry:
    def __init__(self):
        self.imu = deque(maxlen=1000)
        self.offset = np.zeros(3)
        self.revisions = 0
        self.stereo_adjustments = 0
        self.suppressed_m = 0.
        self.reset_motion()

    def add_imu(self, stamp, acceleration):
        magnitude = float(np.linalg.norm(acceleration))
        if np.isfinite(magnitude):
            self.imu.append((stamp, magnitude))

    def reset_motion(self):
        """Discard velocity across a transport gap, retaining the coordinate offset."""
        self.last = self.velocity = None
        self.drift = self.last_revision_ns = None
        self.interval = self.acceleration = 0.
        self.revision_streak = 0
        self.diagnostics = {"revision_count": self.revisions, "translation_revision": False,
                            "consecutive_revisions": 0}
        self.imu.clear()

    def check_drift(self, drift):
        """Keep recent historical evidence. Only a fresh check can affect velocity."""
        if drift is None or self.last is None:
            return False
        age = self.last.stamp_ns - drift.end_ns
        if not 0 <= age <= 800_000_000:
            return False
        revision = self.last_revision_ns
        if revision is not None and drift.start_ns < revision <= drift.end_ns:
            return False
        if age <= 200_000_000 and (revision is None or drift.start_ns >= revision):
            self.drift = drift
        return True

    def _limit_drift(self, stamp, measured, dt):
        # Only attenuate continuation of the *observed* excess velocity.
        # Never add predicted motion, reverse direction or clamp a new gesture.
        drift = self.drift
        velocity = measured / dt
        speed = np.linalg.norm(velocity)
        prior = np.linalg.norm(drift.velocity)
        if (stamp - drift.end_ns > 400_000_000 or dt > .06
                or not .4 * prior < speed < 1.9 * prior
                or velocity @ drift.velocity <= .9 * speed * prior):
            self.drift = None
            return 0.
        excess = (1. - drift.ratio) * measured
        self.offset -= excess
        self.stereo_adjustments += 1
        self.suppressed_m += float(np.linalg.norm(excess))
        return excess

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
                    if self.drift is not None or self.revision_streak or np.linalg.norm(predicted) > bound:
                        predicted = np.zeros(3)
                    elif dt > self.interval:
                        predicted = self.velocity * self.interval
                    self.offset += predicted - measured
                    position = self.last.translation + predicted
                    self.revisions += 1
                    self.last_revision_ns = sample.stamp_ns
                    self.drift = None
            if self.drift is not None:
                position -= self._limit_drift(sample.stamp_ns, measured, dt)
            # Keep the last good speed across one jump. After two, the new
            # measured speed is only a hypothesis for the next consistency test.
            if not revised or self.revision_streak:
                self.velocity = measured / dt
            self.revision_streak = self.revision_streak + 1 if revised else 0
            self.interval, self.acceleration = dt, acceleration
        self.last = PoseSample(sample.stamp_ns, position.copy(), sample.orientation_xyzw.copy())
        self.diagnostics = {"revision_count": self.revisions, "translation_revision": bool(revised),
                            "consecutive_revisions": self.revision_streak}
        if self.stereo_adjustments or self.drift is not None:
            self.diagnostics.update(stereo_adjusted_steps=self.stereo_adjustments,
                                    stereo_suppressed_m=self.suppressed_m,
                                    stereo_support=self.drift.support if self.drift is not None else 0)
        return self.last
