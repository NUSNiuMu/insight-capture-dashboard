"""Short stereo tracks can disprove a VIO step but cannot register a wrist in the map."""

from types import SimpleNamespace as S

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from insight_capture.runtime.mapping.geometry import PoseSample
from insight_capture.runtime.mapping.synchronization import PoseBuffer
from insight_capture.runtime.mapping.wrist_motion import Drift, WristMotion, stereo_motion


@pytest.mark.parametrize("case", [
    "single", "overlap", "gap", "late", "new_anchor", "forward", "sideways", "reset",
    "missing_pose", "motion_stopped", "already_suppressed", "inconsistent_direction", "insufficient_support",
])
def test_unsupported_origin_changes_do_not_pull_a_track_back(case):
    motion = WristMotion()
    aligned = PoseBuffer()

    def pose(ms, x, y=0.):
        return PoseSample(ms*1_000_000, np.array([x, y, 0.]), np.array([0., 0., 0., 1.]))

    motion.raw.append(pose(1000, 0.))
    if case != "missing_pose":
        aligned.append(pose(1000, 0.))
    previous = pose(1600, .2 if case == "already_suppressed" else .6)
    travel = 1.2 if case == "insufficient_support" else .6
    motion.raw.append(pose(1600, travel))
    motion.record_excess(Drift(1_000_000_000, 1_250_000_000, np.array([1., 0., 0.]), .05, 42))
    if case != "single":
        start = {"overlap": 1200, "gap": 1610}.get(case, 1250) * 1_000_000
        velocity = np.array([0., 1., 0.]) if case == "inconsistent_direction" else np.array([1., 0., 0.])
        motion.record_excess(Drift(start, start + 250_000_000, velocity, .05, 36))
    if case == "reset":
        motion.clear()
    if case == "late":
        previous = pose(2500, travel)
        motion.raw.append(previous)
    now = {"late": 2533, "motion_stopped": 1720}.get(case, 1633)
    x, y = {"forward": (.4, 0.), "sideways": (0., .4)}.get(case, (-.4, 0.))
    rollback = motion.recovery(previous, pose(now, travel+x, y), pose(now, previous.translation[0]),
                               aligned, 1_100_000_000 if case == "new_anchor" else 0)
    assert rollback is None


def test_recovery_is_limited_by_measured_support_and_consumed_once():
    motion, aligned = WristMotion(), PoseBuffer()
    q = np.array([0., 0., 0., 1.])
    for t, y in ((0, -2.), (600_000_000, -2.8)):
        before = PoseSample(t, np.array([0., y, 0.]), q)
        motion.raw.append(before)
        aligned.append(before)
    for start in [0, 250_000_000]:
        motion.record_excess(Drift(start, start + 250_000_000, np.array([0., -1., 0.]), .1, 55))
    sdk = PoseSample(633_000_000, np.array([0., -2.1, 0.]), q)
    continuous = PoseSample(633_000_000, before.translation, q)
    recovered = motion.recovery(before, sdk, continuous, aligned, 0)
    np.testing.assert_allclose(recovered, [0., .45, 0.])
    # Finishing an old job cannot resurrect evidence that a rollback used.
    for start in [0, 250_000_000]:
        motion.record_excess(Drift(start, start + 250_000_000, np.array([0., -1., 0.]), .1, 55))
    assert not motion.excess
    assert motion.recovery(before, sdk, continuous, aligned, 0) is None


def test_motion_needs_both_eyes_and_agreement_with_rotation():
    rng = np.random.default_rng(41)
    left = cv2.GaussianBlur(rng.integers(0, 256, (320, 272), dtype=np.uint8), (5, 5), 0)
    right = np.empty_like(left)
    for i, disparity in enumerate((6, 9, 7, 5)):
        rows = slice(i * 80, (i + 1) * 80)
        right[rows] = np.roll(left[rows], -disparity, axis=1)
    k = np.array([[136., 0., 135.5], [0., 136., 159.5], [0., 0., 1.]])
    baseline = np.array([.06, 0., 0.])
    relative, count = stereo_motion(left, right, left, right, k, baseline, np.eye(3))
    assert count >= 80
    np.testing.assert_allclose(relative, np.eye(4), atol=1e-4)
    # The original left pixels remain perfect. The withheld eye disagrees.
    wrong = np.roll(right, 6, axis=0)
    assert stereo_motion(left, right, left, wrong, k, baseline, np.eye(3)) is None
    rotation = Rotation.from_euler("z", 4., degrees=True).as_matrix()
    assert stereo_motion(left, right, left, right, k, baseline, rotation) is None
    assert stereo_motion(left * 0, right, left, right, k, baseline, np.eye(3)) is None


@pytest.mark.parametrize("offset,step,expected", [(0, .21, True), (2_100_000, .21, False), (0, .08, False)])
def test_measure_only_fresh_pairs_with_substantial_motion(offset, step, expected):
    motion = WristMotion()
    motion.info = S()
    for i in range(2):
        t = 1_000_000_000 + i * 250_000_000
        motion.push(1, t + offset, S())
        motion.push(0, t, S())
        motion.raw.append(PoseSample(t, np.array([i * step, 0., 0.]), np.array([0., 0., 0., 1.])))
        assert motion.sample(t + 150_000_000) is None
        assert (motion.sample(t) is not None) == bool(i and expected)
    motion.clear()
    assert not motion.pairs and motion.previous is None
    assert motion.raw.lookup(t) is None


def test_check_never_spans_a_revision_and_rejects_missing_calibration():
    motion = WristMotion()
    motion.info = S(header=S(frame_id="right"), distortion_model="equidistant", d=[], k=[])
    left = S(header=S(frame_id="left"), distortion_model="equidistant", d=[0.] * 4, k=np.eye(3).ravel())
    for i in range(3):
        t = 1_000_000_000 + i * 250_000_000
        motion.push(0, t, left)
        motion.push(1, t, motion.info)
        motion.raw.append(PoseSample(t, np.array([i * .2, 0., 0.]), np.array([0., 0., 0., 1.])))
        sample = motion.sample(t, last_revision_ns=1_180_000_000)
        assert (sample is not None) == (i == 2)
    with pytest.raises(ValueError, match="equidistant"):
        motion.check(sample, left, {}, None, 0.)
    motion.info.k, motion.info.d = left.k, left.d
    with pytest.raises(ValueError, match="baseline"):
        motion.check(sample, left, {}, lambda *_: np.eye(4), 0.)


def test_adjacent_windows_only_reuse_the_same_pair_with_the_same_calibration(monkeypatch):
    motion = WristMotion()
    left, right = [S(header=S(frame_id=name), width=64, height=64, distortion_model="equidistant",
                     d=[0.] * 4, k=[32., 0., 32., 0., 32., 32., 0., 0., 1.]) for name in ("l", "r")]
    model = dict(width=64, height=64, imu_from_left=np.eye(4))
    baseline = np.eye(4)
    baseline[0, 3] = .06
    calls, sizes = [], []

    def decode(data, mode):
        calls.append(data[0])
        return np.full((32, 32), data[0], np.uint8)

    def inspect(*args):
        sizes.append([view.shape[0] for view in args[:4]])

    monkeypatch.setattr(cv2, "imdecode", decode)
    monkeypatch.setattr("insight_capture.runtime.mapping.wrist_motion.stereo_motion", inspect)

    def exposure(index):
        pair = S(left=S(header=left.header, data=bytes([index])),
                 right=S(header=right.header, data=bytes([index+1])))
        return pair, PoseSample(index, np.zeros(3), np.array([0., 0., 0., 1.]))

    def check(a, b, mask=0.):
        motion.check((a, b, right), left, model, lambda *_: baseline, mask)

    a, b, c, d = map(exposure, (1, 3, 5, 7))
    check(a, b, .25)
    check(b, c)
    assert calls == [1, 2, 3, 4, 5, 6] and sizes == [[24]*4, [32]*4]
    left.k[0] += 1.
    check(c, d)
    assert calls[-4:] == [5, 6, 7, 8]
    check(exposure(7), a)
    assert calls[-4:] == [7, 8, 1, 2]
    motion.clear()
    check(a, b)
    assert calls[-4:] == [1, 2, 3, 4]
