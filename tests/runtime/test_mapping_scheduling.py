import queue
from types import SimpleNamespace

import numpy as np
import pytest

from insight_capture.runtime.mapping.geometry import PoseSample
from insight_capture.runtime.mapping.rig import LatestViewQueue
from insight_capture.runtime.mapping.synchronization import PoseBuffer


def test_latest_head_alternates_with_both_wrists_when_saturated():
    views = ("a", "b", "head")
    pending = LatestViewQueue(views, primary="head")
    order = []
    for tick in range(8):
        for view in views:
            pending.put_nowait(SimpleNamespace(view=view, tick=tick))
        value = pending.get_nowait()
        assert value.tick == tick
        order.append(value.view)
    assert order == ["head", "a", "head", "b"] * 2
    pending.clear()
    with pytest.raises(queue.Empty):
        pending.get_nowait()
    for view in ("a", "b", "a", "head", "head"):
        pending.put_nowait(SimpleNamespace(view=view))
        assert pending.get_nowait().view == view
    pending.put_nowait(None)
    assert pending.get_nowait() is None


def test_priority_does_not_starve_the_only_active_wrist():
    pending = LatestViewQueue(("head", "a", "b"), primary="head")
    for expected in ["head", "b"] * 4:
        for view in ("b", "head"):
            pending.put_nowait(SimpleNamespace(view=view))
        assert pending.get_nowait().view == expected
    pending.clear()
    for view in ("b", "a"):
        pending.put_nowait(SimpleNamespace(view=view))
    assert [pending.get_nowait().view for _ in range(2)] == ["a", "b"]


def test_pose_lookup_after_eviction_gap_and_rollback():
    poses = PoseBuffer(max_samples=4, max_bracket_gap_ns=5)

    def sample(t):
        return PoseSample(t, np.array([float(t), 0., 0.]), np.array([0., 0., 0., 1.]))

    assert poses.lookup(1) is None
    for t in (0, 5, 10, 20, 40):
        poses.append(sample(t))
    assert poses.lookup(0) is None
    assert poses.lookup(5).stamp_ns == 5
    assert poses.lookup(15).translation[0] == pytest.approx(15.)
    assert poses.lookup(16) is None
    assert poses.lookup(30) is None
    assert poses.lookup(40).stamp_ns == 40
    assert poses.lookup(41) is None
    assert poses.append(sample(2))
    assert poses.lookup(40) is None
    assert poses.lookup(2).stamp_ns == 2
