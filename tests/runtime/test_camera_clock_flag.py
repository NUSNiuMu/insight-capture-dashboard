"""An incomplete sync flag makes camera publishers change timestamp domains."""
import importlib.util
from pathlib import Path

import pytest


@pytest.fixture
def clock(tmp_path, monkeypatch):
    path = Path(__file__).resolve().parents[2] / 'deploy/camera-clock/clock.py'
    spec = importlib.util.spec_from_file_location('qa_camera_clock', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'SYNC_FLAG', tmp_path / 'is_time_sync')
    return module


def test_flag_transition_never_exposes_partial_data(clock, monkeypatch):
    clock.SYNC_FLAG.write_bytes(b'1\n')
    replace = clock.os.replace
    observed = []
    def inspect_before_replace(source, target):
        # A reader scheduled while the writer prepares the new value still
        # reads the entire previous value, including a real loss of sync.
        observed.append((Path(target).read_bytes(), Path(source).read_bytes()))
        replace(source, target)
    monkeypatch.setattr(clock.os, 'replace', inspect_before_replace)
    clock.publish_sync_state(False)
    assert clock.SYNC_FLAG.read_bytes() == b'0\n'
    clock.publish_sync_state(True)
    assert clock.SYNC_FLAG.read_bytes() == b'1\n'
    assert observed == [(b'1\n', b'0\n'), (b'0\n', b'1\n')]


def test_unchanged_flag_does_not_rewrite_storage(clock):
    clock.publish_sync_state(True)
    before = clock.SYNC_FLAG.stat()
    clock.publish_sync_state(True)
    after = clock.SYNC_FLAG.stat()
    assert (before.st_ino, before.st_mtime_ns) == (after.st_ino, after.st_mtime_ns)
    assert after.st_mode & 0o777 == 0o644


def test_failed_replace_preserves_old_value_and_removes_temporary(clock, monkeypatch):
    clock.publish_sync_state(True)
    def fail(*args):
        raise OSError('simulated storage failure')
    monkeypatch.setattr(clock.os, 'replace', fail)
    with pytest.raises(OSError):
        clock.publish_sync_state(False)
    assert clock.SYNC_FLAG.read_bytes() == b'1\n'
    assert list(clock.SYNC_FLAG.parent.iterdir()) == [clock.SYNC_FLAG]


def test_invalid_existing_flag_is_replaced(clock):
    clock.SYNC_FLAG.write_bytes(b'\xff')
    clock.publish_sync_state(False)
    assert clock.SYNC_FLAG.read_bytes() == b'0\n'


def test_failed_boot_does_not_reuse_previous_ready_flag(clock, tmp_path, monkeypatch):
    clock.publish_sync_state(True)
    monkeypatch.setattr(clock, 'RUN', tmp_path / 'run')
    monkeypatch.setattr(clock, 'acquiring', lambda: False)
    monkeypatch.setattr(clock.time, 'monotonic', iter([0, 121]).__next__)
    with pytest.raises(SystemExit, match='USB clock unavailable'):
        clock.main()
    assert clock.SYNC_FLAG.read_bytes() == b'0\n'


def test_service_cleanup_clears_flag_without_starting_clock(clock, monkeypatch):
    clock.publish_sync_state(True)
    monkeypatch.setattr(clock, 'main', lambda: pytest.fail('cleanup must not start a daemon'))
    clock.cli(['--clear-sync-state'])
    assert clock.SYNC_FLAG.read_bytes() == b'0\n'
    previous = clock.SYNC_FLAG.stat()
    clock.cli(['--clear-sync-state'])
    assert clock.SYNC_FLAG.stat().st_mtime_ns == previous.st_mtime_ns


@pytest.fixture
def camera(clock, tmp_path, monkeypatch):
    monkeypatch.setattr(clock, 'RUN', tmp_path / 'run')
    monkeypatch.setattr(clock, 'DNSMASQ', tmp_path / 'dnsmasq.conf')
    clock.DNSMASQ.write_text('dhcp-range=usb0,192.0.2.3,192.0.2.3,1h\n')
    monkeypatch.setattr(clock, 'acquiring', lambda: False)
    monkeypatch.setattr(clock.time, 'sleep', lambda _: None)
    monkeypatch.setattr(clock.time, 'time', lambda: 1800000000.0)
    steps = []
    monkeypatch.setattr(clock.time, 'clock_settime', lambda *args: steps.append(args))
    return steps


def test_transient_failure_then_single_step_and_exit(clock, camera, monkeypatch):
    import subprocess
    calls = []

    def measure(args, **kw):
        calls.append(args)
        assert args[1] == '-Q'
        assert args[-1] == 'server 192.0.2.3 iburst'
        if len(calls) == 1:
            raise subprocess.CalledProcessError(1, args)
        return subprocess.CompletedProcess(args, 0, '', 'System clock wrong by -0.125000 seconds (ignored)')

    monkeypatch.setattr(clock.subprocess, 'run', measure)
    clock.main()
    assert len(calls) == 2
    assert camera == [(clock.time.CLOCK_REALTIME, 1799999999.875)]
    assert clock.SYNC_FLAG.read_bytes() == b'1\n'
    assert (clock.RUN / 'calibrated-peer').read_text().strip() == '192.0.2.3'


def test_acquisition_only_measures_and_never_changes_the_clock(clock, camera, monkeypatch):
    clock.publish_sync_state(True)
    monkeypatch.setattr(clock, 'acquiring', lambda: True)
    monkeypatch.setattr(clock, 'query_offset', lambda _: .003)
    clock.main()
    monkeypatch.setattr(clock, 'query_offset', lambda _: -.030)
    with pytest.raises(SystemExit, match='Stop acquisition'):
        clock.main()
    assert camera == []
    assert clock.SYNC_FLAG.read_bytes() == b'1\n'


def test_changed_peer_discards_old_sample(clock, camera, monkeypatch):
    def query(target):
        if target == '192.0.2.3':
            clock.DNSMASQ.write_text('dhcp-range=192.0.2.4,192.0.2.4,1h\n')
            return 100
        return .125

    monkeypatch.setattr(clock, 'query_offset', query)
    clock.main()
    assert camera == [(clock.time.CLOCK_REALTIME, 1800000000.125)]


def test_service_exits_without_restarting_or_clearing_readiness(clock):
    import configparser
    service = configparser.ConfigParser()
    service.read(Path(clock.__file__).with_name('insight-capture-clock.service'))
    assert service['Service']['Type'] == 'oneshot'
    assert 'Restart' not in service['Service']
    assert 'ExecStopPost' not in service['Service']
