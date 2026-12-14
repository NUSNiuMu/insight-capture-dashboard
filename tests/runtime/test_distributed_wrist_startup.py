import fcntl
from unittest.mock import Mock

from insight_capture.runtime import discovery


def test_distributed_startup_recovers_only_discovered_invalid_wrists(monkeypatch, tmp_path):
    lock = tmp_path / 'capture.lock'
    lock.touch()
    monkeypatch.setattr(discovery, 'capture_upgrade_lock_path', lambda: lock)
    monkeypatch.setattr(discovery, 'STARTUP', tmp_path / 'startup.json')
    monkeypatch.setattr(discovery, 'recording_status', lambda: {'recording': False})
    head, left, right = (
        {'namespace': name, 'host': name}
        for name in ('egohalo', 'insight3_b', 'insight3_a')
    )
    monkeypatch.setattr(discovery, 'resolved_cameras', lambda: [head, left, right, right])
    calls = []
    monkeypatch.setattr(discovery, 'restart_acquisition', calls.append)
    status = {
        'devices': [{'name': camera['namespace'], 'role': role}
                    for camera, role in zip((head, left, right), ('head', 'left_hand', 'right_hand'))],
        'preflight': {'image_clocks': {'devices': {
            camera['namespace']: {'state': 'invalid'} for camera in (head, left, right)
        }}},
    }
    completed = {}
    with lock.open() as admission:
        fcntl.flock(admission, fcntl.LOCK_SH)
        discovery.recover_distributed_wrists(status, completed)
    assert calls == []
    assert completed == {}

    discovery.recover_distributed_wrists(status, completed)
    assert calls == [left]
    assert completed['insight3_b']['action'] == 'acquisition_restarted'
    assert discovery.startup_ready() == completed

    discovery.recover_distributed_wrists(status, completed)
    assert calls == [left]


def test_late_switch_from_ego_to_insight9_finishes_managed_startup(tmp_path, monkeypatch):
    monkeypatch.setenv('DASHBOARD_PORT', '8899')
    monkeypatch.setattr(discovery, 'STARTUP', tmp_path / 'startup.json')
    peers = [{'namespace': name, 'host': name} for name in ('insight9_a', 'insight3_a', 'insight3_b')]
    monkeypatch.setattr(discovery, 'resolved_cameras', lambda: peers)
    restart = Mock()
    monkeypatch.setattr(discovery, 'restart_acquisition', restart)
    sleeps = []
    def sleep(seconds):
        sleeps.append(seconds)
        if len(sleeps) > 5:
            raise SystemExit('startup did not complete')
    monkeypatch.setattr(discovery.time, 'sleep', sleep)
    def request(url):
        if url.endswith('/time-sync-setting'):
            return {'data': {'synced': True}}
        assert url.startswith('http://127.0.0.1:8899/api/')
        if url.endswith('/recording/status'):
            return {'recording': len(sleeps) == 2, 'managed_camera_startup': len(sleeps) >= 2}
        assert url.endswith('/mobile/status')
        if not sleeps:
            return {'state': 'idle', 'system': {'uptime_s': 181}, 'distributed': {'enabled': True}}
        assert len(sleeps) >= 3
        return {'state': 'idle', 'system': {'managed_camera_startup': True},
                'devices': [{'name': p['namespace']} for p in peers],
                'preflight': {'camera_health': {p['namespace']: {'ready': True} for p in peers},
                              'image_clocks': {'devices': {p['namespace']: {'ok': True} for p in peers}}}}
    monkeypatch.setattr(discovery, 'json_request', request)
    discovery.recover_camera_startup()
    assert set(discovery.startup_ready()) == {peer['namespace'] for peer in peers}
    restart.assert_not_called()


def test_distributed_clock_recheck_retries_late_wrist_and_maps_head_stream(monkeypatch, tmp_path):
    lock = tmp_path / 'capture.lock'
    lock.touch()
    monkeypatch.setattr(discovery, 'capture_upgrade_lock_path', lambda: lock)
    monkeypatch.setattr(discovery, 'recording_status', lambda: {'recording': False})
    monkeypatch.setenv('DASHBOARD_PORT', '8899')
    now = 10
    monkeypatch.setattr(discovery.time, 'monotonic', lambda: now)
    clocks = {'checked_at_epoch_s': 99, 'ok': False, 'devices': {'Insight3 B': {'ok': False}}}
    images = {'ok': False, 'devices': {}}
    status = {'preflight': {'clocks': None, 'distributed': {'clocks': clocks}, 'image_clocks': images},
              'preview': {'sources': [{'id': 'egohalo_side_left', 'role': 'head'}]},
              'devices': [{'name': 'egohalo', 'role': 'head'}]}
    request = Mock(return_value=status)
    monkeypatch.setattr(discovery, 'json_request', request)
    head = {'namespace': 'egohalo'}
    wrist = {'namespace': 'insight3_b'}
    peers = [head]
    monkeypatch.setattr(discovery, 'resolved_cameras', lambda: peers)
    recover = Mock(side_effect=[OSError('offline'), None, None])
    monkeypatch.setattr(discovery, 'recover_camera_clock', recover)
    attempts = {}
    assert not discovery.recheck_stepped_camera_clocks(100, attempts)
    request.assert_called_once_with('http://127.0.0.1:8899/api/mobile/status')
    clocks['checked_at_epoch_s'] = 101
    assert not discovery.recheck_stepped_camera_clocks(100, attempts)
    recover.assert_not_called()
    peers.append(wrist)
    assert not discovery.recheck_stepped_camera_clocks(100, attempts)
    assert not discovery.recheck_stepped_camera_clocks(100, attempts)
    recover.assert_called_once_with(wrist)
    now += 16
    assert not discovery.recheck_stepped_camera_clocks(100, attempts)
    assert recover.call_count == 2
    clocks['ok'] = clocks['devices']['Insight3 B']['ok'] = True
    images['devices']['egohalo_side_left'] = {'state': 'invalid'}
    assert not discovery.recheck_stepped_camera_clocks(100, attempts)
    recover.assert_called_with(head)
    images['ok'] = True
    assert discovery.recheck_stepped_camera_clocks(100, attempts)
    assert recover.call_count == 3
