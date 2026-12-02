import fcntl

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
