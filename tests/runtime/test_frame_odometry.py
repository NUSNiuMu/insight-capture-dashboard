"""A prediction cannot serve as the next independent velocity observation."""

import numpy as np
import pytest

from insight_capture.runtime.mapping.frame_odometry import FrameOdometry
from insight_capture.runtime.mapping.geometry import PoseSample
from insight_capture.runtime.mapping.wrist_motion import Drift


def pose(i, x):
    return PoseSample(round(i * 1e9 / 30), np.array([x, 0., 0.]), np.array([0., 0., 0., 1.]))


def trace(xs):
    stream = FrameOdometry()
    points = []
    for i, x in enumerate(xs):
        raw = pose(i, x)
        stream.add_imu(raw.stamp_ns, [0., 0., 9.81])
        points.append(stream.update(raw).translation[0])
        assert raw.translation[0] == x
    return np.array(points), stream


@pytest.mark.parametrize("speed", [-3.53, 3.89, 10.31])
def test_large_revision_followed_by_slow_motion_cannot_run_away(speed):
    prefix = np.arange(6) * speed / 30
    following = 5.69 + np.arange(1500) * .001
    output, stream = trace(np.r_[prefix, following])
    np.testing.assert_allclose(output[:len(prefix)], prefix)
    np.testing.assert_allclose(np.diff(output[len(prefix):]), .001, atol=1e-9)
    assert abs(output[len(prefix)] - prefix[-1]) < .05
    assert stream.revisions == 1


def test_single_coordinate_shift_keeps_measured_velocity():
    motion = np.arange(50) * .025
    raw = motion.copy()
    raw[10:] -= 4.
    output, stream = trace(raw)
    np.testing.assert_allclose(output, motion, atol=1e-8)
    assert stream.revisions == 1


def test_stereo_check_only_attenuates_ongoing_drift_without_feedback():
    _, stream = trace(np.arange(9) / 30.)
    check = Drift(0, pose(8, 0.).stamp_ns, np.array([1., 0., 0.]), .1, 55)
    stream.check_drift(check)
    start = stream.last.translation[0]
    for i in range(9, 21):
        raw = pose(i, i / 30.)
        point = stream.update(raw)
        assert point.translation[0] == pytest.approx(start + .1 * (i - 8) / 30.)
        assert raw.translation[0] == i / 30.
    assert stream.diagnostics["stereo_adjusted_steps"] == 12
    assert stream.diagnostics["stereo_suppressed_m"] == pytest.approx(.36)
    assert stream.diagnostics["stereo_support"] == 55
    # The evidence has expired. Resume full measured motion with no jump.
    assert stream.update(pose(21, .7)).translation[0] == pytest.approx(.34)
    assert stream.drift is None and stream.revisions == 0
    stream.check_drift(check)
    assert stream.drift is None


@pytest.mark.parametrize("change", [-.01, .002, .067])
def test_new_gesture_cancels_stereo_limit_immediately(change):
    _, stream = trace(np.arange(9) / 30.)
    stream.check_drift(Drift(0, stream.last.stamp_ns, np.array([1., 0., 0.]), .01, 33))
    x = 8 / 30. + change
    assert stream.update(pose(9, x)).translation[0] == pytest.approx(x)
    assert stream.drift is None


@pytest.mark.parametrize("late", [False, True])
@pytest.mark.parametrize("acceleration", [3., 6.])
def test_acceleration_after_stereo_exposure_preserves_a_same_direction_reach(late, acceleration):
    _, stream = trace(np.arange(8) * .05)
    for i in range(1, 14):
        stream.add_imu(pose(7, 0.).stamp_ns + i * 2_500_000, [0., 0., 9.81])
    stream.update(pose(8, .40))
    end = stream.last.stamp_ns
    check = Drift(0, end, np.array([1.5, 0., 0.]), 0., 80)
    if not late:
        assert stream.check_drift(check)
    # Motion starts in the same direction. The reported SDK speed alone
    # cannot distinguish it from the preceding drift.
    for i in range(1, 14):
        stream.add_imu(end + i * 2_500_000, [acceleration, 0., 9.81])
    assert stream.update(pose(9, .45)).translation[0] == pytest.approx(.45)
    if late:
        assert stream.check_drift(check)  # Still valid evidence about the past.
    assert stream.drift is None
    assert stream.update(pose(10, .50)).translation[0] == pytest.approx(.50)
    assert stream.stereo_adjustments == 0


def test_future_imu_and_an_isolated_peak_do_not_cancel_stereo():
    _, stream = trace(np.arange(9) * .05)
    end = stream.last.stamp_ns
    assert stream.check_drift(Drift(0, end, np.array([1.5, 0., 0.]), 0., 80))
    for i in range(1, 27):
        stream.add_imu(end + i * 2_500_000, [0., 0., 15. if i == 1 or i > 13 else 9.81])
    assert stream.update(pose(9, .45)).translation[0] == pytest.approx(.40)
    assert stream.update(pose(10, .50)).translation[0] == pytest.approx(.45)
    assert stream.stereo_adjustments == 1
    stream.reset_motion()
    assert stream.last_acceleration_ns is None


def test_stereo_check_cannot_cross_a_revision_or_input_reset():
    _, stream = trace(np.arange(9) / 30.)
    check = Drift(0, stream.last.stamp_ns, np.array([1., 0., 0.]), .01, 33)
    stream.check_drift(check)
    stream.update(pose(9, 5.))
    stream.check_drift(check)
    assert stream.drift is None and stream.revisions == 1
    stream.reset_motion()
    stream.check_drift(check)
    assert stream.drift is None


def test_historical_check_cannot_change_the_current_gesture():
    _, stream = trace(np.arange(20) / 30.)
    velocity = np.array([1., 0., 0.])
    past = Drift(0, pose(10, 0.).stamp_ns, velocity, .01, 55)
    assert stream.check_drift(past)
    assert stream.drift is None
    assert stream.update(pose(20, 20. / 30)).translation[0] == pytest.approx(20. / 30)
    stream.update(pose(21, 5.))
    crossing = Drift(past.end_ns, stream.last.stamp_ns, velocity, .01, 55)
    assert not stream.check_drift(crossing)
    assert stream.check_drift(past) and stream.drift is None
    assert not stream.check_drift(Drift(0, stream.last.stamp_ns - 800_000_001, velocity, .01, 55))


def test_adjacent_outliers_never_reuse_a_synthetic_step():
    output, stream = trace([0., .02, .04, 4., -3., 2., .08, .09, .10])
    assert output[3] == pytest.approx(.06)
    np.testing.assert_allclose(output[4:7], output[3])
    np.testing.assert_allclose(np.diff(output[6:]), .01)
    assert stream.revisions == 4


def test_fast_consistent_motion_recovers_after_a_discontinuity():
    output, _ = trace([0., .02, .04, 5., 5.15, 5.30, 5.45, 5.60])
    np.testing.assert_allclose(np.diff(output[-4:]), .15)


def test_a_jump_after_missing_frames_can_bridge_only_one_measured_interval():
    _, stream = trace([0., .1, .2])
    jump = pose(32, 150.)
    stream.add_imu(jump.stamp_ns, [0., 0., 9.81])
    assert stream.update(jump).translation[0] == pytest.approx(.3)
    assert stream.update(pose(33, 150.01)).translation[0] == pytest.approx(.31)


def test_future_imu_spike_does_not_mask_a_current_jump():
    stream = FrameOdometry()
    for i in range(2):
        stream.update(pose(i, 0.))
    stream.add_imu(pose(2, 0.).stamp_ns, [0., 0., 9.81])
    stream.add_imu(pose(3, 0.).stamp_ns, [0., 0., 100.])
    assert stream.update(pose(2, .12)).translation[0] == pytest.approx(0.)
    assert stream.update(pose(3, .24)).translation[0] == pytest.approx(.12)


def test_delayed_imu_from_an_old_interval_cannot_mask_a_jump():
    _, stream = trace([0., 0., 0.])
    stream.add_imu(pose(3, 0.).stamp_ns, [0., 0., 9.81])
    stream.add_imu(pose(0, 0.).stamp_ns, [0., 0., 100.])
    assert stream.update(pose(3, .12)).translation[0] == pytest.approx(0.)


def test_invalid_samples_do_not_consume_the_stamp_or_poison_velocity():
    _, stream = trace([0., .01])
    stream.add_imu(pose(2, 0.).stamp_ns, [0., 0., np.inf])
    assert stream.update(pose(2, np.nan)) is None
    for invalid in (np.zeros(4), np.full(4, np.nan), np.full(4, 1e200)):
        assert stream.update(PoseSample(pose(2, 0.).stamp_ns, np.zeros(3), invalid)) is None
    assert stream.update(pose(2, 4.02)).translation[0] == pytest.approx(.02)
    assert stream.update(pose(3, 4.03)).translation[0] == pytest.approx(.03)


def test_reset_retains_the_coordinate_offset_but_forgets_motion():
    _, stream = trace([0., .01, .02, 1.03])
    assert stream.update(pose(3, 2.)) is None
    assert stream.update(pose(2, 3.)) is None
    stream.reset_motion()
    assert stream.update(pose(100, 1.05)).translation[0] == pytest.approx(.05)
    assert stream.revisions == 1
    assert not stream.diagnostics["translation_revision"]
