import json
import sys
import threading
import unittest
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from insight_capture.runtime.mapping.stream import MappingStream, localization_stage


def test_head_map_progress_requires_mature_points_and_active_tracking():
    head = dict(online=True, clock_ready=True, localized=True, state="building",
                raw_landmarks=6495, multiview_landmarks=0, map_point_count=0)
    assert localization_stage(head) == "waiting_multiview"
    head.update(multiview_landmarks=15, map_point_count=1)
    assert localization_stage(head) == "building"
    head.update(state="mapping", map_point_count=10)
    assert localization_stage(head) == "mapping"
    assert localization_stage(dict(head, tracking_status="TRACKING_LOST")) == "tracking_lost"
    assert localization_stage(dict(head, tracking_status="RESTARTING")) == "recovering"
    assert localization_stage(dict(head, online=False)) == "offline"
    assert localization_stage(dict(head, localized=False)) == "waiting_pose"


def test_snapshot_never_displays_old_wrist_match_as_current():
    stream = MappingStream(SimpleNamespace())
    head = dict(state="mapping", localized=True, clock_ready=True, map_point_count=40,
                session_id="test", generation=2, map_revision=8)
    wrist = dict(state="tracking", clock_ready=True, localized=True, tracking_mode="map_match",
                 session_id="test", generation=2, confirmed=True, map_revision=8)

    def stage(**changes):
        for name, state in [("insight9", head), ("insight1_a", dict(wrist, **changes))]:
            stream._status_callback(name)(SimpleNamespace(data=json.dumps(state)))
        return stream.snapshot()["statuses"]["insight1_a"]["localization_stage"]

    assert stage() == "map_matched"
    assert stage(localized=False, tracking_status="TRACKING", frame_pose_fresh=False,
                 match_failure="insufficient_correspondences") == "waiting_pose"
    assert stage(localized=False, frame_pose_fresh=True,
                 match_failure="insufficient_correspondences") == "insufficient_correspondences"
    assert stage(map_revision=7) == "updating"
    assert stage(map_revision=None) == "updating"
    assert stage(session_id="old") == "waiting_map"
    assert stage(generation=4) == "waiting_map"
    assert stage(tracking_mode="vio_only", confirmed=True) == "vio_only"
    assert stage(tracking_status="TRACKING_STATIC", holding_map_correction=True) == "static_hold"
    assert stage(holding_map_correction=True, waiting_for_fresh_match=True) == "reacquiring"
    assert stage(fusion={"mode": "awaiting_confirmation"}, geometric_match=True,
                 confirmed=False) == "awaiting_relocalization"
    assert stage(fusion={"mode": "map_revision"}, reason="awaiting_confirmation",
                 geometric_match=True, confirmed=False) == "awaiting_relocalization"
    assert stage(fusion={"correcting": True}) == "correcting"
    assert stage(fusion={"mode": "awaiting_relocalization"}, geometric_match=True,
                 confirmed=False, waiting_for_fresh_match=True) == "awaiting_relocalization"
    assert stage(fusion={"mode": "awaiting_relocalization"}, geometric_match=False,
                 confirmed=False, waiting_for_fresh_match=True) == "reacquiring"
    assert stage(fusion=None) == "map_matched"
    head["fusion"] = {"correcting": True}
    assert stage() == "correcting"
    assert stream.snapshot()["statuses"]["insight9"]["localization_stage"] == "correcting"
    head.pop("fusion")
    assert stage(localized=False, match_failure="insufficient_correspondences") == "insufficient_correspondences"
    assert stage(localized=False, reason="map_not_ready") == "waiting_map"
    assert stage(localized=False, match_failure="map_matched") == "searching"
    head.update(tracking_status="TRACKING_LOST")
    assert stage() == "waiting_map"


class MappingStreamResetTest(unittest.TestCase):
    def setUp(self):
        self.request_patch = patch('insight_capture.runtime.mapping.stream.Empty',
                                   SimpleNamespace(Request=object))
        self.request_patch.start()
        self.addCleanup(self.request_patch.stop)
        self.owner = SimpleNamespace(clear_traces=Mock())
        self.stream = MappingStream(self.owner)

    def test_waits_for_one_reset_response(self):
        future = Future()
        calls = []

        def call(request):
            calls.append(request)
            threading.Timer(.01, lambda: future.set_result(object())).start()
            return future

        self.stream._reset_client = SimpleNamespace(service_is_ready=lambda: True, call_async=call)
        self.assertTrue(self.stream.request_reset()['ok'])
        self.assertTrue(future.done())
        self.assertEqual(len(calls), 1)
        self.owner.clear_traces.assert_called_once_with()

    def test_timeout_does_not_claim_success(self):
        self.stream._reset_client = SimpleNamespace(service_is_ready=lambda: True,
                                                   call_async=lambda _: Future())
        result = self.stream.request_reset(.001)
        self.assertFalse(result['ok'])
        self.assertEqual(result['error'], 'mapping_reset_timeout')

    def test_unavailable_service(self):
        self.assertFalse(self.stream.request_reset()['ok'])

    def test_service_error_is_preserved(self):
        future = Future()
        future.set_exception(RuntimeError('engine unavailable'))
        self.stream._reset_client = SimpleNamespace(service_is_ready=lambda: True,
                                                   call_async=lambda _: future)
        self.assertEqual(self.stream.request_reset()['error'], 'engine unavailable')


    def test_dispatch_notification_precedes_response_wait(self):
        future = Future()
        observed = []
        self.stream._reset_client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda _: future)
        result = self.stream.request_reset(.001, on_dispatched=lambda: observed.append(future.done()))
        self.assertEqual(observed, [False])
        self.assertEqual(result['error'], 'mapping_reset_timeout')
        self.owner.clear_traces.assert_not_called()

    def test_unavailable_service_notifies_admission_complete(self):
        notification = Mock()
        self.assertFalse(self.stream.request_reset(on_dispatched=notification)['ok'])
        notification.assert_called_once_with()

    def test_dispatch_error_notifies_admission_complete(self):
        notification = Mock()
        self.stream._reset_client = SimpleNamespace(service_is_ready=lambda: True,
            call_async=Mock(side_effect=RuntimeError('dispatch failed')))
        with self.assertRaisesRegex(RuntimeError, 'dispatch failed'):
            self.stream.request_reset(on_dispatched=notification)
        notification.assert_called_once_with()


if __name__ == '__main__':
    unittest.main()
