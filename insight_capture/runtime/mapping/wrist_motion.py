"""Check implausible VIO translation against a short, independent stereo track."""

from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

from .geometry import matrix_from_pose
from .synchronization import PoseBuffer, StereoPairSynchronizer


@dataclass(frozen=True)
class Drift:
    start_ns: int
    end_ns: int
    velocity: np.ndarray
    ratio: float
    support: int


def _track(a, b, points, seed=None):
    options = dict(winSize=(15, 15), maxLevel=2, minEigThreshold=.0002)
    initial = cv2.OPTFLOW_USE_INITIAL_FLOW
    forward, found, error = cv2.calcOpticalFlowPyrLK(
        a, b, points, seed, flags=initial if seed is not None else 0, **options)
    back, tracked, _ = cv2.calcOpticalFlowPyrLK(
        b, a, forward, points.copy(), flags=initial, **options)
    good = (found[:, 0] != 0) & (tracked[:, 0] != 0) & (error[:, 0] < 19.)
    return forward, good & (np.linalg.norm(back - points, axis=1) < .7)


def stereo_motion(left, right, new_left, new_right, k, baseline, rotation):
    """Triangulate at t0, fit t1 with the left eye and check the unused right eye."""
    points = cv2.goodFeaturesToTrack(left, 240, .004, 6)
    if points is None or len(points) < 20:
        return None
    p = points[:, 0]
    q, good = _track(left, right, p)
    # Both images have been rectified to the left camera's orientation.
    tr = -baseline.reshape(3, 1)
    x = cv2.triangulatePoints(k @ np.eye(3, 4), k @ np.c_[np.eye(3), tr], p.T, q.T).T
    xyz = x[:, :3] / np.where(abs(x[:, 3:]) > 1e-8, x[:, 3:], 1.)
    projected = cv2.projectPoints(xyz, np.zeros(3), tr, k, None)[0][:, 0]
    good &= (xyz[:, 2] > .25) & (xyz[:, 2] < 6.) & (np.linalg.norm(projected - q, axis=1) < .8)
    if good.sum() < 20:
        return None
    p, q, xyz = p[good], q[good], xyz[good]
    warp = k @ rotation @ np.linalg.inv(k)
    seed = cv2.perspectiveTransform(p[:, None], warp)[:, 0].copy()
    current, tracked = _track(left, new_left, p, seed)
    check, valid = _track(right, new_right, q, current + (q - p))
    good = tracked & valid
    if good.sum() < 20:
        return None
    pixels, check, xyz = current[good], check[good], xyz[good]
    ok, r, t, inliers = cv2.solvePnPRansac(
        xyz, pixels, k, None, iterationsCount=120, reprojectionError=1.5, flags=cv2.SOLVEPNP_EPNP)
    if not ok or len(inliers) < 20:
        return None
    idx = inliers[:, 0]
    r, t = cv2.solvePnPRefineLM(xyz[idx], pixels[idx], k, None, r, t)
    transform = np.eye(4)
    transform[:3, :3] = cv2.Rodrigues(r)[0]
    transform[:3, 3] = t[:, 0]
    angle = np.linalg.norm(cv2.Rodrigues(transform[:3, :3].T @ rotation)[0])
    predicted = cv2.projectPoints(xyz[idx], r, t + tr, k, None)[0][:, 0]
    error = np.linalg.norm(predicted - check[idx], axis=1)
    support = int((error <= 2.).sum())
    cells = (pixels[idx[error <= 2.]] * 4 / left.shape[::-1]).astype(int)
    if (support < max(20, .7 * len(xyz)) or len(set(map(tuple, cells))) < 4
            or not (angle <= np.deg2rad(1.) and np.median(error) <= 1.35)):
        return None
    return transform, support


class WristMotion:
    """Optional input. Never wait for a right image or use it as a map reference."""

    def __init__(self):
        self.info = None
        self.sync = StereoPairSynchronizer(tolerance_ns=2_000_000, queue_size=3)
        self.pairs = deque(maxlen=4)
        self.raw = PoseBuffer(max_samples=32)
        self.previous = self.calibration = None

    def clear(self):
        self.sync.clear()
        self.pairs.clear()
        self.raw.clear()
        self.previous = None

    def push(self, eye, stamp, image):
        pair = (self.sync.push_left if eye == 0 else self.sync.push_right)(stamp, image)
        if pair is not None:
            self.pairs.append(pair)

    def sample(self, stamp, *, last_revision_ns=None):
        pair = next((p for p in reversed(self.pairs) if 0 <= stamp - p.left_stamp_ns <= 100_000_000), None)
        if pair is None or self.info is None:
            return None
        # VIO can arrive before or after its JPEG pair. Keep a useful
        # temporal baseline even when all three inputs arrive at 30 Hz.
        prior = self.previous
        if prior is not None and pair.left_stamp_ns - prior[1].stamp_ns < 200_000_000:
            return None
        pose = self.raw.lookup(pair.left_stamp_ns)
        if pose is None:
            return None
        self.previous = pair, pose
        if prior is None or (last_revision_ns is not None and prior[1].stamp_ns < last_revision_ns):
            return None
        dt = (pose.stamp_ns - prior[1].stamp_ns) / 1e9
        delta = pose.translation - prior[1].translation
        if dt <= .4 and np.linalg.norm(delta) > max(.14, .55 * dt):
            return prior, self.previous, self.info
        return None

    def check(self, sample, left, model, lookup, mask):
        (a, start), (b, end), right = sample
        infos = (left, right)
        if any(m.header.frame_id != info.header.frame_id
               for pair in (a, b) for m, info in zip((pair.left, pair.right), infos)):
            return None
        if any(i.distortion_model != "equidistant" or len(i.d) != 4 or len(i.k) != 9
               or not np.isfinite([*i.k, *i.d]).all() or min(i.k[0], i.k[4]) <= 0.
               for i in infos):
            raise ValueError("Expected calibrated equidistant cameras for the stereo motion check")
        relative = lookup(left.header.frame_id, right.header.frame_id)
        if not np.isfinite(relative).all() or np.linalg.norm(relative[:3, 3]) < 1e-6:
            raise ValueError("Missing wrist stereo baseline. Check the right camera frame and TF")
        key = (tuple((i.width, i.height, *i.k, *i.d) for i in infos), tuple(relative.ravel()),
               model["width"], model["height"])
        if key != self.calibration:
            size = (model["width"] // 2, model["height"] // 2)
            f = min(size) / 2.
            self.k = np.array([[f, 0., (size[0]-1)/2], [0., f, (size[1]-1)/2], [0., 0., 1.]])
            maps = []
            for info, rotation in zip(infos, (np.eye(3), relative[:3, :3])):
                k = np.array(info.k).reshape(3, 3)
                k[:2] *= .5
                k[:2, 2] -= .25
                maps.append(cv2.fisheye.initUndistortRectifyMap(
                    k, np.asarray(info.d), rotation, self.k, size, cv2.CV_16SC2))
            self.maps, self.calibration = maps, key
        images = []
        for pair in (a, b):
            for m, info, maps in zip((pair.left, pair.right), infos, self.maps):
                im = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2)
                if im is None or im.shape != (info.height // 2, info.width // 2):
                    return None
                view = cv2.remap(im, *maps, cv2.INTER_LINEAR)
                images.append(view[:int(view.shape[0] * (1. - mask))])
        # Compare the same physical IMU origin at both exposures.
        # This pair was rectified to the physical left eye, independently of
        # the pitched virtual image used for matching against the head.
        extrinsic = np.asarray(model["imu_from_left"])
        previous, current = matrix_from_pose(start) @ extrinsic, matrix_from_pose(end) @ extrinsic
        rotation = current[:3, :3].T @ previous[:3, :3]
        estimate = stereo_motion(*images, self.k, relative[:3, 3], rotation)
        if estimate is None:
            return None
        transform, support = estimate
        estimated = previous @ np.linalg.inv(transform) @ np.linalg.inv(extrinsic)
        observed = np.linalg.norm(estimated[:3, 3] - start.translation)
        delta = end.translation - start.translation
        ratio = observed / np.linalg.norm(delta)
        if observed < .05 and ratio < .25:
            dt = (end.stamp_ns - start.stamp_ns) / 1e9
            return Drift(start.stamp_ns, end.stamp_ns, delta / dt, ratio, support)
        return None
