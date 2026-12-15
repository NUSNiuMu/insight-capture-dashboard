"""A geometry decision is distinct from the currently published pose."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from insight_capture.runtime.mapping.pose_correction_filter import PoseCorrectionFilter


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
