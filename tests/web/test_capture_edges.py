"""Regression coverage for capture transitions, clocks, and invalid inputs."""

import asyncio
import struct
import threading
import time
from collections import deque

import pytest
from types import SimpleNamespace
from insight_capture.api.routes.recording import RecordingRoutes
from insight_capture.api.routes.tasks import TaskRoutes
from insight_capture.runtime.tasks import CaptureTask, CaptureTaskCatalog
from insight_capture.runtime.take import SessionTakeStore

def test_task_cannot_change_during_preflight(tmp_path):

    async def scenario():
        store = SessionTakeStore(tmp_path, task_catalog=CaptureTaskCatalog([CaptureTask('qa_a', 'A', 'A', 'capture'), CaptureTask('qa_b', 'B', 'B', 'capture')], default_task_id='qa_a'))
        (entered, release) = (threading.Event(), threading.Event())

        def preflight(*a, **kw):
            entered.set()
            release.wait(5)
            return {'ok': True}
        manager = SimpleNamespace(status=lambda: {'recording': False}, start=lambda **kw: {'recording': True, 'output_path': str(tmp_path / kw['bag_name'])})
        context = SimpleNamespace(take_store=store, recording_manager=manager, capture_preflight=SimpleNamespace(evaluate=preflight))
        recording = RecordingRoutes(context)
        tasks = TaskRoutes(context, recording)
        operation = asyncio.create_task(recording._start_with_preflight(topics=None, bag_name=None))
        await asyncio.to_thread(entered.wait, 3)
        try:
            response = await tasks._handle_activate(SimpleNamespace(match_info={'task_id': 'qa_b'}))
            assert response.status == 409, 'Task changed while an accepted recording start was checking inputs'
        finally:
            release.set()
            await operation
        assert store.task_status()['task']['task_id'] == 'qa_a'
    asyncio.run(scenario())
from insight_capture.runtime.preflight import CapturePreflight
from insight_capture.runtime.recording import clock_sync as clocks
from insight_capture.media.image_pipeline import ImagePipeline
from insight_capture.quality.topic_rates import nominal_for


def test_raw_preflight_keeps_only_insight9_image_covariance_optional(tmp_path):
    head_covariance = '/insight9_a/camera/vio_image_cov'
    wrist_covariance = '/insight3_a/camera/vio_image_cov'
    imu = '/insight9_a/camera/imu'
    names = ('insight3_a', 'insight3_b', 'insight9_a')
    now = time.monotonic()
    cameras = [SimpleNamespace(name=n, device_name=n, topic=f'/{n}/camera/image') for n in names]
    image_topics = {camera.topic for camera in cameras}
    node = SimpleNamespace(
        cameras=cameras,
        poses=[SimpleNamespace(name=n) for n in names],
        camera_input_lock=threading.Lock(),
        camera_input_times={n: deque([now - .03, now]) for n in names},
        camera_liveness_times={n: now for n in names},
    )
    available = image_topics | {wrist_covariance, imu}
    manager = SimpleNamespace(
        rosbag_root=tmp_path,
        default_topics=[head_covariance, wrist_covariance, imu],
        current_topic_catalog=lambda **kw: {'topics': list(available)},
    )
    preflight = CapturePreflight(node, manager, {'minimum_free_gb': 0})

    report = preflight.evaluate(require_global_pose=False)
    assert report['ok'], report['failures']
    assert report['topics']['selected'] == manager.default_topics
    assert report['topics']['required'] == sorted(image_topics | {wrist_covariance, imu})
    assert report['topics']['optional_missing'] == [head_covariance]

    available.difference_update({wrist_covariance, imu})
    available.add(head_covariance)
    report = preflight.evaluate(require_global_pose=False)
    assert report['topics']['missing'] == sorted([wrist_covariance, imu])
    assert not report['topics']['optional_missing']
    assert nominal_for(head_covariance) is None
    assert nominal_for(wrist_covariance) == 30

@pytest.mark.parametrize('fault,code', [('healthy', None), ('image', 'camera_inputs_missing'), ('vio', 'camera_inputs_missing'), ('ntp', 'clock_not_ready'), ('distributed_ntp', 'distributed_not_ready'), ('epoch', 'image_clock_invalid'), ('stale', 'image_clock_unavailable'), ('stale_epoch', 'image_clock_unavailable'), ('missing_stamp', 'image_clock_unavailable'), ('disk_full', 'storage_low'), ('readonly', 'storage_unwritable'), ('publisher', 'recorder_topics_missing')])
def test_preflight_fault_matrix(tmp_path, monkeypatch, fault, code):
    now = time.monotonic()
    names = ['insight3_a', 'insight3_b', 'insight9_a']
    cameras = [SimpleNamespace(name=n, device_name=n, topic='/' + n + '/camera/image', label=n) for n in names]
    node = SimpleNamespace(cameras=cameras, poses=[SimpleNamespace(name=n) for n in names], camera_input_lock=threading.Lock(), camera_input_times={n: deque([now - 0.03, now]) for n in names}, camera_liveness_times={n: now for n in names})
    node._image_pipeline = ImagePipeline(node)
    node._image_pipeline._clock_samples = {name: (100_000_000_000, 100_000_000_000, now) for name in names}
    if fault in {'epoch', 'stale_epoch'}:
        node._image_pipeline._clock_samples[names[0]] = (0, 100_000_000_000, now)
    if fault in {'stale', 'stale_epoch'}:
        stamp, wall, _ = node._image_pipeline._clock_samples[names[0]]
        node._image_pipeline._clock_samples[names[0]] = (stamp, wall, now - 3)
        node.camera_input_times[names[0]].clear()
    if fault == 'missing_stamp':
        node._image_pipeline._clock_samples.pop(names[0])
    if fault == 'image':
        node.camera_input_times[names[0]].clear()
    if fault == 'vio':
        node.camera_liveness_times[names[0]] = 0
    topics = [c.topic for c in cameras]
    manager = SimpleNamespace(rosbag_root=tmp_path, default_topics=topics, storage_status={}, clock_monitor=SimpleNamespace(status=lambda: {'ok': fault != 'ntp'}), current_topic_catalog=lambda **kw: {'topics': topics[:-1] if fault == 'publisher' else topics})
    if fault == 'distributed_ntp':
        from insight_capture.runtime.recording.distributed import CameraClockNotReady
        measured = {'ok': False, 'devices': {'egohalo': {'ok': False, 'error': 'timed out'}}}
        def distributed_preflight():
            raise CameraClockNotReady(measured)
        manager.distributed_preflight = distributed_preflight
    import insight_capture.runtime.preflight as pre
    monkeypatch.setattr(pre.shutil, 'disk_usage', lambda p: SimpleNamespace(free=0 if fault == 'disk_full' else 10 * 1024 ** 3))
    monkeypatch.setattr(pre, 'probe_recording_root', lambda p: 'readonly' if fault == 'readonly' else None)
    r = CapturePreflight(node, manager).evaluate(require_global_pose=False)
    assert r['ok'] == (code is None)
    if code:
        assert code in {f['code'] for f in r['failures']}
    if fault != 'epoch':
        assert 'image_clock_invalid' not in {f['code'] for f in r['failures']}
    if fault == 'distributed_ntp':
        assert r['distributed'] == {'ok': False, 'clocks': measured}

def test_new_wrist_reports_setup_cause_without_new_admission_checks(tmp_path):
    from insight_capture.runtime.discovery import CameraLink
    now = time.monotonic()
    names = ['insight1_a', 'insight1_b', 'egohalo']
    topics = [f'/{name}/camera/infra1/image_raw/compressed' for name in names]
    links = {CameraLink('usbA', 2, '10.2.1.2'), CameraLink('usbB', 3, '10.2.1.2')}
    node = SimpleNamespace(
        cameras=[SimpleNamespace(name=n, device_name=n, topic=t) for n, t in zip(names, topics)],
        poses=[SimpleNamespace(name=n) for n in names], camera_inputs=SimpleNamespace(links=links),
        camera_input_lock=threading.Lock(), camera_input_times={n: deque([now]) for n in names},
        camera_liveness_times={n: now for n in names})
    catalog = {'topics': topics[1:], 'default_infra_namespace': True}
    manager = SimpleNamespace(rosbag_root=tmp_path, default_topics=topics, storage_status={},
                              current_topic_catalog=lambda **kw: catalog)
    check = CapturePreflight(node, manager)
    issue, = check.evaluate(require_global_pose=False)['failures']
    assert '地址冲突' in issue['message']
    links.clear()
    issue, = check.evaluate(require_global_pose=False)['failures']
    assert '/camera/camera' in issue['message']
    assert issue['code'] == 'recorder_topics_missing' and issue['details']['topics'] == topics[:1]
    catalog['topics'] = topics
    assert check.evaluate(require_global_pose=False)['ok']


@pytest.mark.parametrize('difference,age,good', [(0, 0, True), (-2, 0, True), (1, 0, True), (-2.001, 0, False), (1.001, 0, False), (0, 2.1, False)])
def test_image_epoch_boundaries(difference, age, good):
    n = SimpleNamespace(camera_input_lock=threading.Lock(), cameras=[SimpleNamespace(name='cam')])
    p = ImagePipeline(n)
    p._clock_samples['cam'] = (int((100 + difference) * 1000000000.0), int(100 * 1000000000.0), time.monotonic() - age)
    assert p.clock_status()['ok'] == good

@pytest.mark.parametrize('fault', ['valid', 'short', 'unsynced', 'client_mode', 'bad_origin', 'bad_stratum', 'host_clock_step'])
def test_ntp_reply_validation(monkeypatch, fault):

    class FakeSocket:

        def __enter__(self):
            return self

        def __exit__(self, *a):
            pass

        def settimeout(self, *a):
            pass

        def connect(self, *a):
            pass

        def setsockopt(self, *a):
            pass

        def send(self, packet):
            self.packet = packet

        def recvmsg(self, *a):
            reply = bytearray(48)
            reply[0] = 0x24
            reply[1] = 11
            reply[24:32] = self.packet[40:48]
            for (index, stamp) in [(32, 1000.001), (40, 1000.002)]:
                sec = stamp + clocks.NTP_EPOCH
                struct.pack_into('!II', reply, index, int(sec), int(sec % 1 * 2 ** 32))
            if fault == 'short':
                reply = reply[:10]
            if fault == 'unsynced':
                reply[0] |= 0xC0
            if fault == 'client_mode':
                reply[0] = 0x23
            if fault == 'bad_origin':
                reply[24:32] = b'\x00' * 8
            if fault == 'bad_stratum':
                reply[1] = 16
            return (reply, [], 0, None)
    wall = iter([1000.0, 1000.02 if fault == 'host_clock_step' else 1000.004])
    mono = iter([0.0, 0.0, 0.004, 0.004])
    monkeypatch.setattr(clocks.socket, 'socket', lambda *a: FakeSocket())
    monkeypatch.setattr(clocks.time, 'time', lambda: next(wall))
    monkeypatch.setattr(clocks.time, 'monotonic', lambda: next(mono))
    if fault == 'valid':
        assert clocks.ntp_sample('192.0.2.1')['offset_bound_ms'] < 2.1
    else:
        with pytest.raises(ValueError):
            clocks.ntp_sample('192.0.2.1')

def test_clock_result_expires_and_missing_camera_invalidates(monkeypatch):
    monitor = object.__new__(clocks.ClockMonitor)
    monitor._lock = threading.Lock()
    monitor.config = {'discover_usb': True}
    monitor._report = {'ok': True, 'checked_at_epoch_s': time.time() - 31, 'devices': {'wrist': {'host': '169.254.40.1', 'ok': True}}}
    monkeypatch.setattr(clocks, 'resolved_cameras', lambda: [{'namespace': 'wrist', 'host': '169.254.40.1'}])
    assert not monitor.status()['ok']
    monitor._report['checked_at_epoch_s'] = time.time()
    assert monitor.status()['ok']
    monkeypatch.setattr(clocks, 'resolved_cameras', lambda: [])
    assert not monitor.status()['ok']

@pytest.mark.parametrize('value', [None, False, 7, {}, [], '', '   ', 'x' * 101])
def test_invalid_command_id_never_starts_capture(value, tmp_path):
    from insight_capture.api.routes.mobile import MobileCaptureRoutes

    class Request:
        headers = {}
        can_read_body = True
        match_info = {'action': 'start'}

        async def json(self):
            return {'command_id': value}
    route = MobileCaptureRoutes(SimpleNamespace(results_root=tmp_path), SimpleNamespace())
    with pytest.raises(ValueError):
        asyncio.run(route.command(Request()))

def test_recording_status_uses_current_clock_not_start_snapshot(monkeypatch, tmp_path):
    from insight_capture.api.routes import mobile
    current = {'ok': False, 'checked_at_epoch_s': 12345, 'age_sec': 1}
    node = SimpleNamespace(cameras=[], poses=[], _preview_manager=SimpleNamespace(paused=True), _image_pipeline=SimpleNamespace(clock_status=lambda: {'ok': False}))
    manager = SimpleNamespace(rosbag_root=tmp_path, status=lambda: {'recording': True}, clock_monitor=SimpleNamespace(config={}, status=lambda: dict(current)))
    context = SimpleNamespace(results_root=tmp_path, node=node, recording_manager=manager, prepared_playback_manager=SimpleNamespace(status=lambda: {'state': 'idle'}), take_store=SimpleNamespace(task_status=lambda: {'active': True}, current=lambda: None), capture_preflight=SimpleNamespace(camera_stale_sec=2))
    monkeypatch.setattr(mobile, 'evaluate_calibration_cameras', lambda *a: ({}, []))
    monkeypatch.setattr(mobile, 'resolved_cameras', lambda: [])
    route = mobile.MobileCaptureRoutes(context, None)
    route._last_preflight = {'clocks': {'ok': True, 'checked_at_epoch_s': 1}, 'image_clocks': {'ok': True}}
    value = route._snapshot()
    assert value['preflight']['clocks'] == current
    assert value['preflight']['image_clocks']['ok'] is False
    assert value['recording'] is True


def test_mobile_uses_distributed_clock_from_same_preflight(monkeypatch, tmp_path):
    from insight_capture.api.routes import mobile

    clock = {'ok': False, 'devices': {'egohalo': {'ok': False, 'error': 'timed out'}}}
    device_status = {'clock': {'ok': True, 'extra_usb_devices': {'spare': {'ok': True}}}}
    report = {'distributed': {'ok': False, 'clocks': clock}, 'ok': False,
              'failures': [{'code': 'distributed_not_ready'}]}
    node = SimpleNamespace(cameras=[], poses=[], _preview_manager=SimpleNamespace(paused=False))
    manager = SimpleNamespace(rosbag_root=tmp_path, status=lambda: {'recording': False, 'distributed': device_status})
    context = SimpleNamespace(results_root=tmp_path, node=node, recording_manager=manager,
        prepared_playback_manager=SimpleNamespace(status=lambda: {'state': 'idle'}),
        take_store=SimpleNamespace(task_status=lambda: {'active': True}, current=lambda: None))
    monkeypatch.setattr(mobile, 'resolved_cameras', lambda: [])
    route = mobile.MobileCaptureRoutes(context, None)
    monkeypatch.setattr(route, '_idle_preflight', lambda task_active: report)
    status = route._snapshot()
    assert status['distributed']['clock'] == {**clock, 'extra_usb_devices': {'spare': {'ok': True}}}
    assert status['preflight']['failures'] == [{'code': 'distributed_not_ready'}]
    assert device_status['clock']['ok']


def test_mobile_refreshes_cached_graph_when_distributed_inputs_recover(tmp_path):
    from insight_capture.api.routes.mobile import MobileCaptureRoutes

    calls = []

    def evaluate(*, refresh_topics, require_global_pose):
        calls.append(refresh_topics)
        return {
            'camera_health': {name: {'ready': True} for name in ('head', 'left', 'right')},
            'clocks': None,
            'distributed': {'clocks': {'ok': True}},
            'image_clocks': {'ok': True},
            'topics': {'missing': [] if refresh_topics else ['/egohalo/camera/vio_100hz']},
        }

    context = SimpleNamespace(results_root=tmp_path, capture_preflight=SimpleNamespace(evaluate=evaluate))
    route = MobileCaptureRoutes(context, None)
    route._next_discovery = time.monotonic() + 10
    report = route._idle_preflight(task_active=True)
    assert calls == [False, True]
    assert report['topics']['recovery_refresh']['missing_after'] == []


@pytest.mark.parametrize('phase', ['recording', 'starting', 'saving'])
@pytest.mark.parametrize('nvme_mount', ['recording', 'results', None])
def test_mobile_storage_is_live_without_rerunning_preflight(tmp_path, monkeypatch, phase, nvme_mount):
    from insight_capture.api.routes import mobile
    node = SimpleNamespace(cameras=[], poses=[], _preview_manager=SimpleNamespace(paused=True))
    recording_root = tmp_path / 'recording'
    context = SimpleNamespace(results_root=tmp_path, node=node,
        recording_manager=SimpleNamespace(rosbag_root=recording_root, status=lambda: {'recording': True}),
        prepared_playback_manager=SimpleNamespace(status=lambda: {'state': 'idle'}),
        take_store=SimpleNamespace(task_status=lambda: {'active': True}, current=lambda: None),
        capture_preflight=SimpleNamespace(camera_stale_sec=2, evaluate=lambda **kw: pytest.fail('reran preflight')))
    monkeypatch.setattr(mobile, 'evaluate_calibration_cameras', lambda *a: ({}, []))
    monkeypatch.setattr(mobile, 'resolved_cameras', lambda: [])
    nvme_path = {'recording': recording_root, 'results': tmp_path}.get(nvme_mount)
    monkeypatch.setattr(mobile, 'is_nvme_filesystem', lambda path: path == nvme_path)
    route = mobile.MobileCaptureRoutes(context, None)
    route._last_preflight = {'ok': True, 'storage': {'free_bytes': 20, 'minimum_free_bytes': 5}}
    if phase != 'recording':
        route._task = SimpleNamespace(done=lambda: False)
        route._operation = {'action': 'start' if phase == 'starting' else 'stop', 'accepted_at_epoch_s': 100}
    for free in [18, 10, None]:
        monkeypatch.setattr(mobile, 'read_disk_space', lambda path: {
            'path': str(path), 'free_bytes': free if path == recording_root else 25, 'total_bytes': 100,
        })
        value = route._snapshot()
        assert value['preflight']['storage']['free_bytes'] == free
        assert value['preflight']['storage']['minimum_free_bytes'] == 5
        assert value['preflight']['ok'] is True
        if nvme_mount is None:
            assert value['nvme_storage'] is None
        elif nvme_mount == 'recording':
            assert value['nvme_storage']['free_bytes'] == free
        else:
            assert value['nvme_storage'] == {'path': str(tmp_path), 'free_bytes': 25, 'total_bytes': 100}
    assert route._last_preflight['storage']['free_bytes'] == 20


def test_task_changed_during_mobile_receipt_commit_never_allocates_take(tmp_path, monkeypatch):
    from insight_capture.api.routes.mobile import MobileCaptureRoutes
    import json

    async def scenario():
        store = SessionTakeStore(tmp_path, task_catalog=CaptureTaskCatalog([
            CaptureTask('qa_a', 'A', 'A', 'capture'),
            CaptureTask('qa_b', 'B', 'B', 'capture'),
        ], default_task_id='qa_a'))
        starts = []
        context = SimpleNamespace(results_root=tmp_path, take_store=store,
            recording_manager=SimpleNamespace(status=lambda: {'recording': False}, start=lambda **kw: starts.append(kw)),
            node=SimpleNamespace(get_logger=lambda: SimpleNamespace(error=lambda _: None)))
        mobile = MobileCaptureRoutes(context, RecordingRoutes(context))
        reserve = mobile._commands.reserve
        def change_after_commit(*args):
            reserve(*args)
            store.activate_task('qa_b')
        monkeypatch.setattr(mobile._commands, 'reserve', change_after_commit)
        async def body():
            return {'command_id': 'stale-commit', 'task_id': 'qa_a'}
        request = SimpleNamespace(headers={}, can_read_body=True, match_info={'action': 'start'}, json=body)
        assert (await mobile.command(request)).status == 202
        await mobile._task
        assert starts == []
        assert store.current() is None
        receipt = json.loads((await mobile.command_status(SimpleNamespace(match_info={'command_id': 'stale-commit'}))).body)['operation']
        assert receipt['state'] == 'error'
        assert '采集任务已变更' in receipt['error']
        assert store.task_status()['stats']['next_take_id'] == 1
    asyncio.run(scenario())
