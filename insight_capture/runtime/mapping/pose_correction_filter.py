"""Camera-centred error-state EKF and continuous injection of small corrections."""
import numpy as np
from scipy.spatial.transform import Rotation


RELOCALIZATION_DISTANCE_M = .05
MOTION_SPEED_M_S = .10
MOTION_RATE_RAD_S = 1.
VIEW_DISTANCE_M = .01
VIEW_ROTATION_RAD = np.deg2rad(1.)
SLOW_VIEW_SCALE = 10.
REPEATED_VIEW_WEIGHT = .01


def _skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def _innovation(estimate, measurement):
    return np.r_[measurement[:3, 3] - estimate[:3, 3],
                 Rotation.from_matrix(measurement[:3, :3] @ estimate[:3, :3].T).as_rotvec()]


class PoseCorrectionFilter:
    def __init__(self):
        self.posterior = self.emitted = self.raw = None
        self.covariance = np.diag([.003**2] * 3 + [np.deg2rad(.3)**2] * 3)
        self.measurement_noise = self.covariance.copy()
        self.native = None
        self.anchor = None
        self.source_ns = None
        self.influence = np.zeros((6, 6))
        self.cov_stamp = self.output_stamp = 0
        self.valid = False
        self._decision = {"mode": "uninitialized"}
        self.break_continuity()

    def break_continuity(self):
        # Neither an old candidate nor small endpoint motion proves the
        # intervening path was quiet across an input or clock interruption.
        self.pending = None
        self.view_weight = 1.

    @property
    def settled(self):
        return self.valid and np.allclose(self.posterior @ self.native, self.emitted @ self.native,
                                          atol=1e-4, rtol=0)

    @property
    def diagnostics(self):
        # A newly accepted solution can still be far from the published camera.
        # Report the current residual even before the next output tick.
        if not self.valid:
            return self._decision.copy()
        remaining = _innovation(self.emitted @ self.native, self.posterior @ self.native)
        distance = float(np.linalg.norm(remaining[:3]))
        angle = float(np.rad2deg(np.linalg.norm(remaining[3:])))
        return {**self._decision, "injection_remaining_mm": distance * 1000,
                "injection_remaining_deg": angle,
                "correcting": distance > RELOCALIZATION_DISTANCE_M or angle > 1.}

    def suspend(self, reason):
        self.break_continuity()
        self.valid = False
        self._decision = {"mode": "invalid", "reason": reason}

    def rebase_clock(self, stamp):
        """Keep the estimate and remaining correction across a clock adjustment."""
        self.break_continuity()
        self.cov_stamp = self.output_stamp = stamp

    def reject(self, reason):
        self._decision = {"mode": "predicting" if self.valid else "uninitialized",
                          "accepted": False, "reason": reason}

    def recover_translation(self, delta):
        # Change the target only. An initialized filter can share its first
        # matrix with the emitted transform; output() must still limit each step.
        self.posterior = self.posterior.copy()
        self.posterior[:3, 3] += self.posterior[:3, :3] @ delta
        self._decision = {"mode": "recovering_odometry", "accepted": False,
                          "recovery_mm": float(np.linalg.norm(delta)) * 1000}

    def _predict(self, native, stamp):
        if self.posterior is None or stamp <= self.cov_stamp:
            return
        dt = (stamp - self.cov_stamp) / 1e9
        motion = (self.posterior @ native)[:3, 3] - (self.posterior @ self.native)[:3, 3]
        transition = np.eye(6)
        transition[:3, 3:] = -_skew(motion)
        # A stationary camera does not accumulate the same VIO drift as a
        # moving one. Use the angular chord (2 sin(theta / 2)) and travelled
        # distance, independently of the SDK's static flag. Keep a small
        # random walk even at rest, and the full noise for a missing interval.
        rotation = native[:3, :3] - self.native[:3, :3]
        motion_sq = motion @ motion / MOTION_SPEED_M_S**2
        motion_sq += .5 * np.sum(rotation * rotation) / MOTION_RATE_RAD_S**2
        if dt > .2:
            self.break_continuity()
            scale = 1.
        else:
            scale = min(1., .02**2 + motion_sq / dt**2)
            # Use peak excursion, not total path length. Summing VIO noise
            # would eventually treat a quiet camera as a new viewpoint. A
            # return to the origin after real movement is still a new view.
            if self.view_weight < 1.:
                dp = native[:3, 3] - self.anchor[:3, 3]
                dr = native[:3, :3] - self.anchor[:3, :3]
                baseline = dp @ dp / VIEW_DISTANCE_M**2 + .5 * np.sum(dr * dr) / VIEW_ROTATION_RAD**2
                # Crossing 1 cm very slowly can still give nearly identical
                # images. At low speed restore full weight over 10 cm or 10°.
                novelty = min(baseline, scale + baseline / SLOW_VIEW_SCALE**2)
                self.view_weight = min(1., max(self.view_weight, REPEATED_VIEW_WEIGHT + novelty))
        noise = np.diag([.01**2] * 3 + [np.deg2rad(.5)**2] * 3) * dt * scale
        self.covariance = transition @ self.covariance @ transition.T + noise
        self.influence = transition @ self.influence
        self.native, self.cov_stamp = native.copy(), stamp

    def observe(self, correction, native, stamp, source_ns, *, verified=False, holding=False, wrist=False,
                translation_sigma_m=0., rotation_sigma_rad=0.):
        if wrist and self.valid and source_ns <= self.source_ns:
            # Reprocessing an old exposure must use revise(), never a new anchor.
            self.reject("stale_observation")
            return False
        # Retain the existing noise floor for older backends and close,
        # well-conditioned observations. Weak depth geometry gets less weight.
        noise = np.maximum(self.measurement_noise,
                           np.diag([translation_sigma_m**2] * 3 + [rotation_sigma_rad**2] * 3))
        if self.posterior is None:
            self.posterior = self.emitted = correction.copy()
            self.covariance = noise.copy()
            self.native, self.cov_stamp, self.output_stamp = native.copy(), stamp, stamp
            self.valid = True
            self.influence = np.eye(6)
            mode, accepted, distance = "initialized", True, 0.
        else:
            self._predict(native, stamp)
            estimate, measurement = self.posterior @ native, correction @ native
            innovation = _innovation(estimate, measurement)
            distance = float(np.linalg.norm(innovation[:3]))
            if holding:
                # Repeated views of a stationary scene check the frozen transform.
                # Do not integrate their correlated noise or pull the pose around.
                accepted = bool(distance <= RELOCALIZATION_DISTANCE_M
                                and np.linalg.norm(innovation[3:]) <= np.deg2rad(3.))
                self._decision = {"mode": "stationary_confirmed" if accepted else "stationary_disagreement",
                                  "accepted": accepted, "innovation_mm": distance * 1000}
                return accepted
            repeated_view = wrist and self.valid and self.view_weight < 1.
            if repeated_view:
                # Two reference frames can share the same biased landmarks.
                # A jump inconsistent with continuous VIO needs a distinct
                # exposure, not another refit of either image.
                # Test the innovation before adjusting for repeated views.
                nis = float(innovation @ np.linalg.solve(self.covariance + noise, innovation))
                jump = (distance > RELOCALIZATION_DISTANCE_M
                        or np.linalg.norm(innovation[3:]) > np.deg2rad(3.)
                        or (distance > VIEW_DISTANCE_M and nis > 16.))
                if jump and (verified or distance <= RELOCALIZATION_DISTANCE_M):
                    if not self._corroborated(correction, native, source_ns):
                        self._decision = {"mode": "awaiting_confirmation", "accepted": False,
                                          "innovation_mm": distance * 1000, "innovation_chi2": nis}
                        return False
                if nis > 9.:
                    noise *= nis / 9.
            # A large correction still needs independent reference agreement.
            # Two fresh exposures can repeat the same systematic error. With
            # little change of viewpoint, even a confirmed jump updates the
            # filter gradually instead of replacing its entire posterior.
            if distance <= RELOCALIZATION_DISTANCE_M or (verified and (
                    repeated_view or distance <= 3 * translation_sigma_m)):
                # The stereo mapper constrains its own head pose. Correlated
                # cross-camera observations only enter the wrist filters.
                if wrist:
                    noise /= self.view_weight
                gain = np.linalg.solve((self.covariance + noise).T,
                                       self.covariance.T).T
                delta = gain @ innovation
                estimate[:3, 3] += delta[:3]
                estimate[:3, :3] = Rotation.from_rotvec(delta[3:]).as_matrix() @ estimate[:3, :3]
                self.posterior = estimate @ np.linalg.inv(native)
                residual = np.eye(6) - gain
                covariance = residual @ self.covariance @ residual.T + gain @ noise @ gain.T
                reset = np.eye(6)
                reset[3:, 3:] += .5 * _skew(delta[3:])
                self.covariance = reset @ covariance @ reset.T
                self.influence = reset @ gain
                self.valid = True
                mode, accepted = "ekf", True
            else:
                if verified:
                    self.posterior = correction.copy()
                    self.covariance = noise.copy()
                    self.influence = np.eye(6)
                    self.valid = True
                    mode, accepted = "relocalizing", True
                else:
                    mode, accepted = "awaiting_relocalization", False
        if accepted:
            self.pending = None
            self.view_weight = REPEATED_VIEW_WEIGHT
            self.raw = correction.copy()
            self.anchor = native.copy()
            self.source_ns = source_ns
        self._decision = {"mode": mode, "accepted": accepted, "innovation_mm": distance * 1000}
        return accepted

    def _corroborated(self, correction, native, source_ns):
        if self.pending is not None:
            stamp, prior = self.pending
            if source_ns <= stamp:
                return False
            delta = _innovation(prior @ native, correction @ native)
            if (source_ns - stamp <= 4_000_000_000 and np.linalg.norm(delta[:3]) <= VIEW_DISTANCE_M
                    and np.linalg.norm(delta[3:]) <= VIEW_ROTATION_RAD):
                return True
        self.pending = source_ns, correction.copy()
        return False

    def revise(self, correction, native, stamp, source_ns):
        # Replace this image's contribution, without counting its revised pose twice.
        if self.raw is None or source_ns != self.source_ns:
            self.reject("unmatched_map_observation")
            return False
        self._predict(native, stamp)
        distance = float(np.linalg.norm(_innovation(self.raw @ native, correction @ native)[:3]))
        accepted = distance <= RELOCALIZATION_DISTANCE_M
        if accepted:
            delta = self.influence @ _innovation(self.raw @ self.anchor, correction @ self.anchor)
            # A map refit can move even the first localization (unit
            # influence) while the native camera pose has barely changed.
            delta *= self.view_weight
            estimate = self.posterior @ native
            estimate[:3, 3] += delta[:3]
            estimate[:3, :3] = Rotation.from_rotvec(delta[3:]).as_matrix() @ estimate[:3, :3]
            self.posterior = estimate @ np.linalg.inv(native)
            reset = np.eye(6)
            reset[3:, 3:] += .5 * _skew(delta[3:])
            self.covariance = reset @ self.covariance @ reset.T
            self.influence = reset @ self.influence
            self.raw = correction.copy()
            mode = "map_revision"
        else:
            mode = "awaiting_relocalization"
        self._decision = {"mode": mode, "accepted": accepted, "innovation_mm": distance * 1000}
        return accepted

    def output(self, native, stamp, *, speed=.15, lever_arm=0.):
        if not self.valid:
            return None
        self._predict(native, stamp)
        dt = min(1. / 30., max(0., (stamp - self.output_stamp) / 1e9))
        target, emitted = self.posterior @ native, self.emitted @ native
        difference = _innovation(emitted, target)
        distance, angle = np.linalg.norm(difference[:3]), np.linalg.norm(difference[3:])
        # Inject the posterior in camera coordinates; native VIO motion is never smoothed.
        fraction = min(1. - np.exp(-dt / .05), speed * dt / max(distance + angle * lever_arm, 1e-12),
                       np.deg2rad(15.) * dt / max(angle, 1e-12))
        emitted[:3, 3] += fraction * difference[:3]
        emitted[:3, :3] = Rotation.from_rotvec(fraction * difference[3:]).as_matrix() @ emitted[:3, :3]
        self.emitted = emitted @ np.linalg.inv(native)
        self.output_stamp = max(self.output_stamp, stamp)
        return self.emitted.copy()
