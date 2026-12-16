"""A geometry decision is distinct from the currently published pose."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from insight_capture.runtime.mapping.pose_correction_filter import PoseCorrectionFilter


def test_noisy_depth_is_downweighted_without_weakening_relocalization():
    fusion = PoseCorrectionFilter()
    native, shifted = np.eye(4), np.eye(4)
    assert fusion.observe(native, native, 0, 0)
    shifted[0, 3] = .08
    uncertain = dict(translation_sigma_m=.04, rotation_sigma_rad=.01)
    assert not fusion.observe(shifted, native, 250_000_000, 1, **uncertain)
    assert fusion.source_ns == 0
    assert fusion.observe(shifted, native, 250_000_000, 2, verified=True, **uncertain)
    assert fusion.diagnostics["mode"] == "ekf"
    assert 0 < fusion.posterior[0, 3] < .003
    assert fusion.observe(shifted, native, 500_000_000, 3, verified=True, translation_sigma_m=.01)
    assert fusion.diagnostics["mode"] == "relocalizing"
    np.testing.assert_allclose(fusion.posterior, shifted)
    np.testing.assert_allclose(fusion.covariance[:3, :3], .01**2 * np.eye(3))


def test_a_sharper_measurement_can_correct_an_uncertain_first_observation():
    fusion = PoseCorrectionFilter()
    native, shifted = np.eye(4), np.eye(4)
    shifted[0, 3] = .04
    assert fusion.observe(shifted, native, 0, 0, translation_sigma_m=.04)
    assert fusion.observe(native, native, 250_000_000, 1)
    assert 0 < fusion.posterior[0, 3] < .001


@pytest.mark.parametrize("degrees, correcting", [(.5, False), (10., True)])
def test_rotation_is_measured_at_the_camera_center(degrees, correcting):
    fusion = PoseCorrectionFilter()
    native = np.eye(4)
    native[:3, 3] = [12., -1., 0.]
    rotation = np.eye(4)
    rotation[:3, :3] = Rotation.from_euler("z", degrees, degrees=True).as_matrix()
    pivot = native @ rotation @ np.linalg.inv(native)
    assert np.linalg.norm(pivot[:3, 3]) > .05
    assert fusion.observe(np.eye(4), native, 0, 0)
    assert fusion.observe(pivot, native, 10**9, 10**9)
    pending = fusion.diagnostics
    assert pending["correcting"] is correcting
    assert pending["injection_remaining_mm"] == pytest.approx(0., abs=1e-8)
    assert 0. < pending["injection_remaining_deg"] <= degrees
    assert not fusion.settled
    fusion.reject("unmatched_map_observation")
    assert fusion.diagnostics["injection_remaining_deg"] == pending["injection_remaining_deg"]
    for i in range(1, 61):
        fusion.output(native, 10**9 + i * 10**9 // 30)
    assert fusion.settled and not fusion.diagnostics["correcting"]


def test_clock_rebase_neither_discards_nor_teleports_pending_correction():
    fusion = PoseCorrectionFilter()
    native, target = np.eye(4), np.eye(4)
    target[0, 3] = .30
    assert fusion.observe(native, native, 10**15, 0)
    assert fusion.observe(target, native, 10**15 + 10**8, 10**8, verified=True)
    before = fusion.output(native, 10**15 + 10**8)
    fusion.rebase_clock(0)
    np.testing.assert_allclose(fusion.output(native, 0), before)
    after = fusion.output(native, 33_333_333)
    assert after[0, 3] - before[0, 3] == pytest.approx(.005)
    assert fusion.diagnostics["injection_remaining_mm"] == pytest.approx(290.)
