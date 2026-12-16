"""Ordinary catalog, lifecycle and persistence regressions from the code review."""
import asyncio
import json
import subprocess
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import pytest
import yaml

from insight_capture.core.bag import is_mcap_bag
from insight_capture.postprocess.bags.catalog import BagLibrary
from insight_capture.runtime.take import SessionTakeStore
from insight_capture.runtime.anomaly import ActiveQcMonitor
from insight_capture.api.routes.recording import RecordingRoutes


@pytest.mark.parametrize('relative', [None, 42, [{}]])
def test_catalog_skips_invalid_metadata(tmp_path, relative):
    for name, files in [('valid', ['data.mcap']), ('invalid', relative)]:
        bag = tmp_path / name
        bag.mkdir()
        (bag / 'data.mcap').touch()
        (bag / 'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
            'storage_identifier': 'mcap', 'relative_file_paths': files}}))
    library = BagLibrary(lambda: [tmp_path], lambda: tmp_path)
    assert [item.path.name for item in library.locations()] == ['valid']
    assert not is_mcap_bag(tmp_path / 'invalid')


def test_takes_sort_numerically(tmp_path):
    for number in (9999, 10000):
        (tmp_path / f'take_{number:04d}.json').write_text(json.dumps({'take_id': number}))
    (tmp_path / 'take_notes.json').write_text('{}')
    assert [item['take_id'] for item in SessionTakeStore._list_takes_from(
        tmp_path, include_timing=False)] == [10000, 9999]


def test_anomaly_persistence_retries_start_and_resolution():
    writes = []
    fail = [True]
    def persist(event):
        if fail[0]:
            fail[0] = False
            raise OSError('temporary write failure')
        writes.append(event['event'])
    qc = ActiveQcMonitor(None, None, SimpleNamespace(add_anomaly=persist))
    qc._pending_since['dummy'] = 0
    with patch('insight_capture.runtime.anomaly.time.monotonic', return_value=10):
        with pytest.raises(OSError):
            qc._observe('dummy', True, 'fault')
        qc._observe('dummy', True, 'fault')
        fail[0] = True
        with pytest.raises(OSError):
            qc._observe('dummy', False, 'fault')
        qc._observe('dummy', False, 'fault')
    assert writes == ['started', 'resolved']


def test_raw_capture_does_not_require_global_localization(tmp_path):
    events = []
    manager = SimpleNamespace(is_recording=lambda: True, rosbag_root=tmp_path,
        status=lambda: {'recording_mode': 'capture', 'require_global_pose': False,
                        'output_path': 'dummy'})
    node = SimpleNamespace(cameras=[], build_mapping_payload=lambda: {'statuses': {}})
    qc = ActiveQcMonitor(node, manager, SimpleNamespace(add_anomaly=events.append),
                         {'minimum_free_gb': 0})
    with patch('insight_capture.runtime.anomaly.time.monotonic', return_value=10):
        qc.poll()
    with patch('insight_capture.runtime.anomaly.time.monotonic', return_value=20):
        qc.poll()
    assert not any(event['code'].startswith('localization:') for event in events)


def test_qc_monitors_the_configured_insight1_global_poses(tmp_path):
    events = []
    manager = SimpleNamespace(is_recording=lambda: True, rosbag_root=tmp_path,
        status=lambda: {'recording_mode': 'capture', 'output_path': 'dummy'})
    wrists = ('insight1_a', 'insight1_b')
    poses = [SimpleNamespace(name=name, topic=f'/insight_global/{name}/pose') for name in wrists]
    node = SimpleNamespace(cameras=[], poses=poses, build_mapping_payload=lambda: {'statuses': {
        'insight9': {'online': True}, 'insight1_a': {'online': True, 'localized': True},
        'insight1_b': {'online': True, 'localized': False},
    }})
    qc = ActiveQcMonitor(node, manager, SimpleNamespace(add_anomaly=events.append), {'minimum_free_gb': 0})
    for stamp in (10, 20):
        with patch('insight_capture.runtime.anomaly.time.monotonic', return_value=stamp):
            qc.poll()
    assert [event['code'] for event in events if event['code'].startswith('localization:')] == [
        'localization:insight1_b',
    ]


def test_cancelled_stop_keeps_transition_until_finalized():
    async def scenario():
        entered, release = threading.Event(), threading.Event()
        completed = []
        def stop():
            entered.set()
            assert release.wait(3)
            return {'recording': False}
        context = SimpleNamespace(recording_manager=SimpleNamespace(
            status=lambda: {'recording_mode': 'capture'}, stop=stop),
            take_store=SimpleNamespace(complete_current=completed.append))
        route = RecordingRoutes(context)
        operation = asyncio.create_task(route.stop_recording())
        while not entered.is_set():
            await asyncio.sleep(.001)
        operation.cancel()
        await asyncio.sleep(.01)
        try:
            assert route.busy
            assert not operation.done()
        finally:
            release.set()
        with pytest.raises(asyncio.CancelledError):
            await operation
        assert completed == [{'recording': False}]
        assert not route.busy
    asyncio.run(scenario())


def test_missing_static_topic_fails_integrity(tmp_path):
    from insight_capture.postprocess.bags.integrity import _add_missing_selected_topics
    (tmp_path / 'recording_manifest.json').write_text(json.dumps({
        'selected_topics': ['/camera/tf_static']}))
    topics = []
    _add_missing_selected_topics(tmp_path, topics)
    assert topics[0]['msgs'] == 0
    assert topics[0]['ok'] is False


@pytest.mark.parametrize('payload', [None, [], {'cameras': [None]}])
def test_invalid_playback_cache_rebuilds(tmp_path, payload):
    from insight_capture.postprocess.bags.synchronization import PreparedPlaybackManager, SCHEMA_VERSION, _cache_key
    if isinstance(payload, dict):
        payload = {**payload, "schema_version": SCHEMA_VERSION, "source_signature": [],
                   "configuration": {}, "cache_key": _cache_key([], {})}
    manager = PreparedPlaybackManager.__new__(PreparedPlaybackManager)
    manager._review_dir = lambda name: tmp_path
    manager._bag_resolver = None
    (tmp_path / 'manifest.json').write_text(json.dumps(payload))
    assert manager._cache_valid('dummy', [], {}) is False


def test_completed_merge_status_without_stop_timestamp():
    from insight_capture.runtime.recording.distributed import DistributedRecordingManager
    manager = DistributedRecordingManager.__new__(DistributedRecordingManager)
    manager.local = SimpleNamespace(status=lambda: {})
    manager._bypass = False
    manager._lock = threading.RLock()
    manager._session = {'phase': 'done', 'output_path': '/unused',
                        'finished_at_epoch_s': 30, 'merge_started_at_epoch_s': 20}
    manager._clock = {}
    manager._last_error = None
    assert manager.status()['merge_timings']['total_sec'] == 10


def test_stop_retains_writer_that_survives_signals(tmp_path, monkeypatch):
    import subprocess
    from insight_capture.runtime.recording import manager as module
    manager = module.RecordingManager({}, 0, tmp_path, 1024, ['/dummy'])
    def wait(timeout):
        raise subprocess.TimeoutExpired('dummy writer', timeout)
    process = SimpleNamespace(pid=999999, returncode=None, poll=lambda: None, wait=wait)
    manager.processes = {'single': process}
    manager._staging_dir = tmp_path
    monkeypatch.setattr(module.os, 'killpg', lambda *args: None)
    monkeypatch.setattr(module.os, 'getpgid', lambda pid: pid)
    monkeypatch.setattr(module, 'capture_network_snapshot', lambda: {})
    status = manager._stop(timeout_sec=.01)
    assert status['recording'] and status['merge_state'] == 'error'
    assert manager.processes == {'single': process}
    with pytest.raises(RuntimeError, match='already running'):
        manager._start()
    with pytest.raises(RuntimeError):
        manager.delete_saved_recordings(lambda: pytest.fail('delete while writer is alive'))


def test_start_failure_shuts_down_spawned_writer(tmp_path, monkeypatch):
    from insight_capture.runtime.recording import manager as module
    manager = module.RecordingManager({}, 0, tmp_path, 1024, ['/dummy'])
    manager._recorder_ready = SimpleNamespace(clear=lambda: None, wait=lambda timeout: True)
    process = SimpleNamespace(pid=999999, returncode=None)
    process.poll = lambda: process.returncode
    def terminate(*args):
        process.returncode = 0
    process.wait = lambda timeout: process.returncode
    monkeypatch.setattr(module.subprocess, 'Popen', lambda *args, **kwargs: process)
    monkeypatch.setattr(module.pty, 'openpty', lambda: (23456, 23457))
    monkeypatch.setattr(module.os, 'close', lambda fd: None)
    monkeypatch.setattr(module.os, 'getpgid', lambda pid: pid)
    monkeypatch.setattr(module.os, 'killpg', terminate)
    monkeypatch.setattr(module.threading, 'Thread', lambda **kwargs: SimpleNamespace(start=lambda: None))
    monkeypatch.setattr(Path, 'write_text', lambda *args, **kwargs: (_ for _ in ()).throw(OSError('marker write failed')))
    with pytest.raises(OSError, match='marker write failed'):
        manager._start(bag_name='dummy', output_subdirectory='task_dummy')
    assert process.poll() == 0
    assert not manager.processes


def test_dynamic_network_refresh_keeps_exclusions(tmp_path, monkeypatch):
    from insight_capture.runtime.ros import network
    selected = []
    def addresses(value):
        selected.append(value.decode().split(','))
        return 0
    library = SimpleNamespace(insight_set_capture_addresses=addresses)
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    monkeypatch.delenv('FASTDDS_DEFAULT_PROFILES_FILE', raising=False)
    monkeypatch.setattr(network, '_dynamic_profile', None)
    monkeypatch.setattr(network, '_dynamic_excluded', frozenset())
    monkeypatch.setattr(network, '_dynamic_namespaces', None)
    monkeypatch.setattr(network, '_transport_library', library)
    monkeypatch.setattr(network, 'camera_links', lambda: [SimpleNamespace(address='192.0.2.1'), SimpleNamespace(address='192.0.2.2')])
    profile = network.configure_ros_network({'ros_transport': {
        'camera_usb_only': True, 'exclude_host_addresses': ['192.0.2.1']}})
    try:
        network.refresh_ros_network()
        assert selected == [['127.0.0.1', '192.0.2.2']] * 2
    finally:
        profile.unlink(missing_ok=True)
        monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)


def test_same_basename_scores_keep_separate_results(tmp_path, monkeypatch):
    from insight_capture.services import scoring
    bags = {key: tmp_path / key / 'same' for key in ('a', 'b')}
    for bag in bags.values():
        bag.mkdir(parents=True)
    manager = scoring.ScoringManager(tmp_path, tmp_path / 'results', bag_resolver=bags.__getitem__)
    monkeypatch.setattr(scoring.threading, 'Thread', lambda **kwargs: SimpleNamespace(start=lambda: None))
    def score(command, **kwargs):
        assert command[:3] == ['nice', '-n', '5']
        Path(command[-1]).write_text(json.dumps({'source': command[command.index('-m') + 2]}))
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(scoring.subprocess, 'run', score)
    for key in bags:
        assert manager.run(key, '/dummy/cov')
        manager._worker(manager._current_job)
        assert manager.status['bag_name'] == key
    summaries = list((tmp_path / 'results/scores').glob('bag-*.json'))
    summaries = [path for path in summaries if '__' not in path.name]
    assert len(summaries) == 2
    assert {json.loads(path.read_text())['cameras'][0]['source'] for path in summaries} == {str(path) for path in bags.values()}


@pytest.mark.parametrize('stamps,traces,median,sigma', [
    ([1., 2.], [float('nan'), float('nan')], -3., .4),
    ([1., float('inf')], [.01, .02], -3., .4),
    ([1.], [.01, .02], -3., .4),
    ([], [], -3., .4),
    ([1., 2.], [.01, .02], -3., 0),
    ([1., 2.], [.01, .02], float('nan'), .4),
])
def test_scoring_rejects_unusable_measurements(stamps, traces, median, sigma):
    from insight_capture.postprocess.quality.trajectory_score import compute_stats
    with pytest.raises(ValueError):
        compute_stats(stamps, traces, median, sigma)


def test_finite_trajectory_keeps_a_finite_score():
    import math
    from insight_capture.postprocess.quality.trajectory_score import compute_stats
    result = compute_stats([1., 2.], [.001, .002], -3., .4)
    assert math.isfinite(result['score']) and 0 <= result['score'] <= 100



@pytest.mark.parametrize('shutdown', ['ExternalShutdownException', 'ShutdownException'])
def test_expected_ros_shutdown_is_orderly(shutdown, monkeypatch):
    from insight_capture.runtime import app
    def spin():
        raise getattr(app, shutdown)()
    monkeypatch.setattr(app.os, '_exit', lambda code: pytest.fail('normal shutdown must not exit the process'))
    node = SimpleNamespace(get_logger=lambda: SimpleNamespace(fatal=lambda text: pytest.fail(text)))
    app._run_executor(SimpleNamespace(spin=spin), node)


def test_same_basename_catalog_badges_use_stable_ids(tmp_path):
    from insight_capture.postprocess.bags.catalog import list_rosbag_locations
    for directory in ('a', 'b'):
        bag = tmp_path / directory / 'same'
        bag.mkdir(parents=True)
        (bag / 'data.mcap').touch()
        (bag / 'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
            'storage_identifier': 'mcap', 'relative_file_paths': ['data.mcap']}}))
    library = BagLibrary(lambda: [tmp_path], lambda: tmp_path)
    locations = sorted(library.locations(), key=lambda item: str(item.path))
    results = tmp_path / '_outputs'
    for category in ('scores', 'integrity'):
        (results / category).mkdir(parents=True)
        # An old ambiguous basename report must not badge both recordings.
        (results / category / 'same.json').write_text('{"ok": true}')
        (results / category / (locations[0].bag_id + '.json')).write_text('{"ok": true}')
    rows = list_rosbag_locations(locations, results)
    assert [(row['scored'], row['integrity']) for row in rows] == [(True, True), (False, None)]


def test_raw_capture_still_reports_device_vio_outage(tmp_path, monkeypatch):
    now = 10.
    events = []
    camera = SimpleNamespace(name='head_stream', device_name='insight9_a', label='Head')
    node = SimpleNamespace(cameras=[camera], poses=[SimpleNamespace(name='insight9_a')],
        camera_input_lock=threading.RLock(), camera_input_times={'head_stream': [now]},
        camera_liveness_times={'head_stream': now}, camera_vio_status={})
    manager = SimpleNamespace(is_recording=lambda: True, rosbag_root=tmp_path,
        status=lambda: {'recording_mode': 'capture', 'require_global_pose': False, 'output_path': 'raw'})
    qc = ActiveQcMonitor(node, manager, SimpleNamespace(add_anomaly=events.append), {'minimum_free_gb': 0})
    monkeypatch.setattr('insight_capture.runtime.anomaly.time.monotonic', lambda: now)
    for now in (10., 14., 20.):
        node.camera_input_times['head_stream'].append(now)
        qc.poll()
    assert [event['code'] for event in events] == ['vio_stale:insight9_a']


def _scoring_manager(tmp_path, monkeypatch, run):
    from insight_capture.services import scoring
    bag = tmp_path / 'bag'
    bag.mkdir()
    manager = scoring.ScoringManager(tmp_path, tmp_path / 'results', bag_resolver=lambda _: bag)
    monkeypatch.setattr(scoring.threading, 'Thread', lambda **kwargs: SimpleNamespace(start=lambda: None))
    monkeypatch.setattr(scoring.subprocess, 'run', run)
    return scoring, manager


def test_scoring_where_every_topic_fails_is_an_error_and_keeps_the_old_summary(tmp_path, monkeypatch):
    scoring, manager = _scoring_manager(tmp_path, monkeypatch, lambda *a, **k: SimpleNamespace(
        returncode=1, stdout='', stderr='scorer crashed'))
    assert manager.run('bag', '/dummy/cov')
    summary = tmp_path / 'results/scores' / f'{manager._current_job.result_id}.json'
    summary.parent.mkdir(parents=True)
    summary.write_text('{"cameras": [{"topic": "/earlier"}]}')
    manager._worker(manager._current_job)
    assert manager.status['status'] == 'error' and 'scorer crashed' in manager.status['error']
    assert json.loads(summary.read_text()) == {'cameras': [{'topic': '/earlier'}]}


def test_scoring_timeout_on_one_topic_keeps_the_other_scores(tmp_path, monkeypatch):
    def score(command, **kwargs):
        if command[command.index('--topic') + 1] == '/slow':
            raise subprocess.TimeoutExpired(command, 300)
        Path(command[-1]).write_text(json.dumps({'topic': '/fast'}))
        return SimpleNamespace(returncode=0)
    scoring, manager = _scoring_manager(tmp_path, monkeypatch, score)
    monkeypatch.setattr(manager, '_find_cov_topics', lambda _: ['/slow', '/fast'])
    assert manager.run('bag')
    manager._worker(manager._current_job)
    assert manager.status['status'] == 'done'
    assert [entry['topic'] for entry in manager.status['result']['cameras']] == ['/slow', '/fast']
    assert 'error' in manager.status['result']['cameras'][0]


@pytest.mark.parametrize('failure', [subprocess.CalledProcessError(1, 'chronyc'), FileNotFoundError('chronyc')])
def test_chrony_acl_change_failure_is_reported_not_raised(monkeypatch, failure):
    from insight_capture.runtime import discovery
    def run(*args, **kwargs):
        raise failure
    monkeypatch.setattr(discovery.subprocess, 'run', run)
    assert discovery._chronyc('deny', '169.254.10.2') is False
    monkeypatch.setattr(discovery.subprocess, 'run', lambda *a, **k: SimpleNamespace(returncode=0))
    assert discovery._chronyc('allow', '169.254.10.2') is True


@pytest.mark.parametrize("query,strict", [({}, True), ({"require_global_pose": "false"}, False)])
def test_qt_check_matches_ordinary_capture_without_changing_headless_defaults(query, strict):
    from insight_capture.api.routes.runtime import RuntimeRoutes

    def evaluate(*, require_global_pose):
        assert require_global_pose is strict
        return {"ok": not strict, "warnings": [{"message": "fallback"}]}

    service = SimpleNamespace(evaluate=evaluate, message=lambda _: "Need localization")
    routes = RuntimeRoutes(SimpleNamespace(capture_preflight=service))
    response = asyncio.run(routes._handle_preflight(SimpleNamespace(query=query)))
    assert response.status == (422 if strict else 200)
    report = json.loads(response.body)
    assert report["warnings"][0]["message"] == "fallback"
    assert ("公共地图定位未纳入检查" in report["message"]) is not strict


def test_scoring_catalog_scan_does_not_block_status_or_replace_another_job(tmp_path, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    from insight_capture.services.scoring import ScoringManager

    scanning, release = threading.Event(), threading.Event()
    def resolve(name):
        if name == "slow":
            scanning.set()
            assert release.wait(5)
        return tmp_path / name

    manager = ScoringManager(tmp_path, tmp_path, bag_resolver=resolve)
    monkeypatch.setattr(manager, "_worker", lambda job: None)
    with ThreadPoolExecutor(max_workers=2) as pool:
        slow = pool.submit(manager.run, "slow")
        try:
            assert scanning.wait(2)
            assert pool.submit(lambda: manager.status).result(timeout=1) == {"status": "idle"}
            assert manager.run("fast")
        finally:
            release.set()
        assert not slow.result(timeout=2)
    assert manager.status["bag_name"] == "fast"


def test_integrity_scan_and_result_io_run_off_the_http_loop(tmp_path, monkeypatch):
    from insight_capture.api.routes import recording

    loop_thread = threading.get_ident()
    def resolve(name):
        assert threading.get_ident() != loop_thread
        return tmp_path / name

    def analyze(path, deep):
        assert threading.get_ident() != loop_thread and deep
        return {"ok": True}

    async def body():
        return {"bag_name": "saved"}

    routes = RecordingRoutes(SimpleNamespace(bag_library=SimpleNamespace(resolve=resolve), results_root=tmp_path))
    monkeypatch.setattr(recording, "analyze_bag", analyze)
    response = asyncio.run(routes._handle_integrity_run(SimpleNamespace(can_read_body=True, json=body)))
    assert response.status == 200
    result = tmp_path / "integrity" / f"{BagLibrary._id_for_path(tmp_path / 'saved')}.json"
    assert json.loads(result.read_text()) == {"ok": True}


def test_scoring_run_reports_a_missing_bag_as_404(tmp_path):
    class Scoring:
        def run(self, bag_name, topic):
            raise FileNotFoundError(bag_name)
    async def body():
        return {'bag_name': 'gone'}
    request = SimpleNamespace(can_read_body=True, json=body)
    routes = RecordingRoutes(SimpleNamespace(scoring_manager=Scoring(), take_store=None))
    response = asyncio.run(routes._handle_scoring_run(request))
    assert response.status == 404


def test_web_server_start_fails_loudly_when_the_port_is_taken(monkeypatch):
    import socket
    from aiohttp import web
    from insight_capture.api import server as server_module
    monkeypatch.setattr(server_module, 'create_app', lambda context: web.Application())
    with socket.socket() as taken:
        taken.bind(('127.0.0.1', 0))
        taken.listen()
        dashboard = server_module.WebDashboardServer(SimpleNamespace(), '127.0.0.1', taken.getsockname()[1])
        with pytest.raises(RuntimeError, match='failed to start'):
            dashboard.start()
        dashboard.stop()


def test_gstreamer_probe_does_not_mark_timeouts_as_complete_or_cache_them(monkeypatch):
    from insight_capture.api.routes import cameras
    monkeypatch.setattr(cameras.shutil, 'which', lambda name: '/usr/bin/gst-inspect-1.0')
    def inspect(command, **kwargs):
        if command[-1] == 'nvjpegenc':
            raise subprocess.TimeoutExpired(command, 2.0)
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(cameras.subprocess, 'run', inspect)
    elements, complete = cameras.CameraRoutes._probe_gstreamer_elements(['webrtcbin', 'nvjpegenc'])
    assert elements == {'webrtcbin': True, 'nvjpegenc': False} and complete is False

    context = SimpleNamespace(_image_capabilities_cache=None)
    routes = cameras.CameraRoutes(context)
    monkeypatch.setattr(routes, '_build_image_capabilities', lambda elements: {'elements': elements})
    asyncio.run(routes._handle_image_capabilities(None))
    assert context._image_capabilities_cache is None
    monkeypatch.setattr(cameras.subprocess, 'run', lambda *a, **k: SimpleNamespace(returncode=0))
    asyncio.run(routes._handle_image_capabilities(None))
    assert context._image_capabilities_cache is not None
