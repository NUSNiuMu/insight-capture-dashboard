"""Short stereo tracks can disprove a VIO step but cannot register a wrist in the map."""

from types import SimpleNamespace as S

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from insight_capture.runtime.mapping.geometry import PoseSample
from insight_capture.runtime.mapping.wrist_motion import WristMotion, stereo_motion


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
