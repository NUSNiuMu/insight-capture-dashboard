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


def test_quiet_vio_noise_cannot_accumulate_into_a_new_viewpoint():
    f = PoseCorrectionFilter()
    origin, native, outlier = np.eye(4), np.eye(4), np.eye(4)
    assert f.observe(origin, native, 0, 0, wrist=True)
    for i in range(1, 301):
        native[0, 3] = .0001 if i % 2 else -.0001
        stamp = i * 1_000_000_000 // 30
        f.output(native, stamp)
    # 60 mm integrated noise, but the camera never left its original view.
    outlier[1, 3] = .064
    assert not f.observe(outlier, native, stamp, stamp, wrist=True, verified=True)
    assert f.diagnostics["innovation_chi2"] > 16
    np.testing.assert_allclose(f.posterior, origin)
    assert f.source_ns == 0


def test_slow_native_motion_passes_through_without_unlocking_an_isolated_jump():
    f = PoseCorrectionFilter()
    origin, native, outlier = np.eye(4), np.eye(4), np.eye(4)
    assert f.observe(origin, native, 0, 0, wrist=True)
    for step in range(1, 91):
        native[0, 3] = .015 * step / 90
        emitted = f.output(native, step * 10**9 // 30)
        np.testing.assert_allclose(emitted @ native, native, atol=1e-12)
    outlier[0, 3] = .065
    assert not f.observe(outlier, native, 3_000_000_000, 3_000_000_000, wrist=True, verified=True)
    assert f.diagnostics["mode"] == "awaiting_confirmation"
    np.testing.assert_allclose(f.posterior, origin)


@pytest.mark.parametrize("movement", ["translation", "rotation"])
def test_real_excursion_then_return_restores_full_correction(movement):
    f = PoseCorrectionFilter()
    origin, native, trusted = np.eye(4), np.eye(4), np.eye(4)
    assert f.observe(origin, origin, 0, 0, wrist=True)
    if movement == "translation":
        native[1, 3] = .02
    else:
        native[:3, :3] = Rotation.from_euler("x", 2., degrees=True).as_matrix()
    np.testing.assert_allclose(f.output(native, 33_333_333) @ native, native, atol=1e-12)
    trusted[2, 3] = .08
    assert f.observe(trusted, origin, 66_666_667, 66_666_667, wrist=True, verified=True)
    np.testing.assert_allclose(f.posterior, trusted)


def test_refit_of_first_frame_cannot_displace_a_quiet_wrist():
    f = PoseCorrectionFilter()
    origin, refit = np.eye(4), np.eye(4)
    assert f.observe(origin, origin, 0, 0, wrist=True)
    refit[0, 3] = .02
    assert f.revise(refit, origin, 33_333_333, 0)
    assert 0. < f.posterior[0, 3] < .0003
    once = f.posterior.copy()
    assert f.revise(refit, origin, 66_666_667, 0)
    np.testing.assert_allclose(f.posterior, once)


@pytest.mark.parametrize("change", ["expired", "orientation", "position"])
def test_jump_requires_a_consistent_fresh_exposure(change):
    f = PoseCorrectionFilter()
    origin, target = np.eye(4), np.eye(4)
    assert f.observe(origin, origin, 0, 0, wrist=True)
    target[0, 3] = .071
    assert not f.observe(target, origin, 100_000_000, 100_000_000, wrist=True, verified=True)
    if change == "orientation":
        target[:3, :3] = Rotation.from_euler("y", 2., degrees=True).as_matrix()
    if change == "position":
        target[0, 3] -= .015
    stamp = 4_300_000_000 if change == "expired" else 400_000_000
    for t in range(200_000_000, stamp, 100_000_000):
        f.output(origin, t)
    assert not f.observe(target, origin, stamp, stamp, wrist=True, verified=True)
    np.testing.assert_allclose(f.posterior, origin)
    assert f.observe(target, origin, stamp + 1, stamp + 1, wrist=True, verified=True)
    assert f.pending is None and f.source_ns == stamp + 1
    assert 0. < f.posterior[0, 3] < .0001


def test_repeated_biased_views_do_not_reset_a_continuous_wrist():
    f = PoseCorrectionFilter()
    origin, biased = np.eye(4), np.eye(4)
    biased[0, 3] = .065
    assert f.observe(origin, origin, 0, 0, wrist=True)
    for i in range(1, 101):
        stamp = i * 100_000_000
        if i % 10 == 0:
            accepted = f.observe(biased, origin, stamp, stamp, wrist=True, verified=True)
            assert accepted == (i % 20 == 0)
        assert abs(f.output(origin, stamp)[0, 3]) < .0002
    assert 0. < f.posterior[0, 3] < .0002
    saved = f.posterior.copy()
    for source in (stamp, stamp - 1):
        assert not f.observe(biased, origin, stamp, source, wrist=True, verified=True)
        assert f.diagnostics["reason"] == "stale_observation"
        np.testing.assert_allclose(f.posterior, saved)
    # A real discontinuity must still allow an independent alignment.
    f.break_continuity()
    assert f.observe(biased, origin, stamp + 1, stamp + 1, wrist=True, verified=True)
    np.testing.assert_allclose(f.posterior, biased)
