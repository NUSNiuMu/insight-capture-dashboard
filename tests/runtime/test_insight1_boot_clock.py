"""Run the installed discovery flow against simulated Jetson and RV1126B clocks."""

import fcntl
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from insight_capture.runtime import discovery as host


@pytest.fixture
def rig(monkeypatch, tmp_path):
    # The phone corrects the Jetson by almost three hours. The wrists still
    # advertise synced even though they used the previous Jetson time.
    wall = 1797995506.0
    mono = 432.0
    peers = [{"name": f"usb{i}", "index": i, "address": f"169.254.{i}.2",
              "host": f"169.254.{i}.1", "namespace": "insight1_" + role}
             for i, role in [(60, "a"), (70, "b")]]
    links = {host.CameraLink(p["name"], p["index"], p["address"]): p["host"] for p in peers}
    state = SimpleNamespace(peers=peers, links=links, wall=wall, mono=mono, recording=False,
                            lock=tmp_path / "lock", writes=[], reject=False, wrong=False,
                            skew={p["host"]: -9833.558 for p in peers}, stopped=set())
    state.lock.touch()
    monkeypatch.setattr(host, "capture_upgrade_lock_path", lambda: state.lock)
    monkeypatch.setattr(host, "BOOT_CLOCK", tmp_path / "last-trusted-epoch")
    monkeypatch.setattr(host, "PHONE_CLOCK", tmp_path / "phone.json")
    monkeypatch.setattr(host, "persist_boot_clock", Mock())
    monkeypatch.setattr(host, "camera_links", lambda: set(links))
    monkeypatch.setattr(host, "dhcp_peer", links.__getitem__)
    monkeypatch.setattr(host, "resolved_cameras", lambda: state.peers)
    monkeypatch.setattr(host, "time", SimpleNamespace(
        time=lambda: state.wall, time_ns=lambda: round(state.wall * 1e9),
        monotonic=lambda: state.mono, sleep=lambda _: None, CLOCK_REALTIME=0,
        clock_settime=lambda _, epoch: setattr(state, "wall", epoch)))
    monkeypatch.setattr(host, "recording_status", lambda: {"recording": state.recording})
    state.sample = {"epoch_s": wall + 9833.558, "received_monotonic_s": mono}

    def request(url, body=None, timeout=4):
        ip, path = url.removeprefix("http://").split("/api/")
        peer = next(p for p in peers if p["host"] == ip)
        if path == "ota/product-names":
            return {"success": True, "data": ["insight1"]}
        if path == "camera-config":
            name = "camera" if state.wrong else peer["namespace"]
            return {"success": True, "data": {"cameraNamespace": name}}
        if path == "time-sync-setting":
            return {"data": {"enabled": True, "synced": True}}
        if path == "time-sync/ping":
            return {"timestamp": body["clientTime"], "measurementId": body["measurementId"],
                    "serverTimeNanos": round((state.wall + state.skew[ip]) * 1e9)}
        assert not state.recording
        with state.lock.open() as guard, pytest.raises(BlockingIOError):
            fcntl.flock(guard, fcntl.LOCK_SH | fcntl.LOCK_NB)
        state.writes.append((ip, path))
        if path == "insight-stop":
            state.stopped.add(ip)
        elif path == "set-time-v2":
            assert ip in state.stopped
            assert host.phone_clock_status()["state"] == "synced"
            if state.reject:
                raise OSError("clock unavailable")
            state.skew[ip] = body["targetTimeMs"] / 1000 - state.wall
        elif path == "insight-start":
            state.stopped.remove(ip)
        else:
            pytest.fail(path)
        return {"success": True}

    monkeypatch.setattr(host, "json_request", request)
    return state


def test_phone_step_corrects_both_wrist_epochs_inside_lock(rig):
    result = host.synchronize_phone_clock(rig.sample)
    assert result["adjusted"] and "camera_recovery_errors" not in result
    assert rig.wall == pytest.approx(rig.sample["epoch_s"], abs=0.001)
    assert not rig.stopped
    for ip, offset in rig.skew.items():
        assert abs(offset) < 0.001
        assert [path for address, path in rig.writes if address == ip] == [
            "insight-stop", "set-time-v2", "insight-start"]
    host.synchronize_phone_clock(rig.sample)
    assert len(rig.writes) == 6


def test_maintenance_or_recording_prevents_any_write(rig):
    with rig.lock.open() as admission:
        fcntl.flock(admission, fcntl.LOCK_SH)
        with pytest.raises(BlockingIOError):
            host.synchronize_phone_clock(rig.sample)
    rig.recording = True
    assert host.synchronize_phone_clock(rig.sample)["state"] == "deferred"
    assert not rig.writes and rig.wall != rig.sample["epoch_s"]


def test_failed_step_restarts_acquisition_and_reports_error(rig):
    rig.reject = True
    result = host.synchronize_phone_clock(rig.sample)
    assert set(result["camera_recovery_errors"]) == {"insight1_a", "insight1_b"}
    assert not rig.stopped
    assert len(rig.writes) == 6


def test_no_step_without_trust_or_with_changed_identity(rig):
    with pytest.raises(RuntimeError, match="trusted"):
        host.recover_camera_clock(rig.peers[0])
    rig.wrong = True
    result = host.synchronize_phone_clock(rig.sample)
    assert len(result["camera_recovery_errors"]) == 2
    assert not rig.writes


def test_ambiguous_usb_pair_is_skipped(rig):
    rig.peers[1]["namespace"] = rig.peers[0]["namespace"]
    host.synchronize_phone_clock(rig.sample)
    assert not rig.writes


def test_unadjusted_phone_still_recovers_late_wrist_and_checks_frames(rig, monkeypatch):
    rig.sample["epoch_s"] = rig.wall
    assert host.synchronize_phone_clock(rig.sample)["adjusted"] is False
    name = rig.peers[0]["namespace"]
    images = {"ok": False, "devices": {name: {"state": "invalid"}}}
    clocks = {"checked_at_epoch_s": rig.wall, "ok": False, "devices": {name: {"ok": False}}}
    status = {"recording": False, "preflight": {"image_clocks": images},
              "distributed": {"clock": clocks}}
    reads = []
    def read(_):
        reads.append(rig.mono)
        rig.mono += 2
        if len(reads) == 1:
            raise TimeoutError("dashboard starting")
        if len(reads) == 2:
            raise RuntimeError("mounts not ready")
        if len(reads) == 4:
            clocks["ok"] = clocks["devices"][name]["ok"] = True
        if len(reads) == 5:
            images["ok"] = True
        assert len(reads) < 10
        return status
    monkeypatch.setattr(host, "dashboard_status", read)
    host.recover_after_phone_clock_step()
    assert len(reads) == 7
    assert len(rig.writes) == 3
    assert {ip for ip, _ in rig.writes} == {rig.peers[0]["host"]}


def test_shutdown_checkpoint_requires_confirmed_continuous_host_time(rig):
    host.checkpoint_on_stop()
    host.persist_boot_clock.assert_not_called()
    host.synchronize_phone_clock(rig.sample)
    host.persist_boot_clock.reset_mock()
    rig.wall += 900
    host.checkpoint_on_stop()
    host.persist_boot_clock.assert_not_called()
    rig.mono += 900
    host.checkpoint_on_stop()
    host.persist_boot_clock.assert_called_once_with()


def test_rtc_boot_recovers_even_after_old_startup_window(rig, monkeypatch):
    host.BOOT_CLOCK.write_text(str(int(rig.wall - 600)))
    peer = rig.peers[1]
    name = peer["namespace"]
    clocks = {"checked_at_epoch_s": rig.wall, "ok": False, "devices": {name: {"ok": False}}}
    status = {"state": "idle", "recording": False, "system": {"uptime_s": 400},
              "devices": [{"name": name, "role": "left_hand"}],
              "preflight": {"image_clocks": {"ok": False}},
              "distributed": {"enabled": True, "clock": clocks}}
    monkeypatch.setattr(host, "dashboard_status", lambda _: status)
    monkeypatch.setattr(host, "startup_ready", lambda: {})
    recover = Mock()
    monkeypatch.setattr(host, "recover_camera_clock", recover)
    def stop_after_scan(delay):
        if delay == 3:
            raise SystemExit
        if delay:
            pytest.fail("unexpected retry")
    monkeypatch.setattr(host.time, "sleep", stop_after_scan)
    with pytest.raises(SystemExit):
        host.recover_camera_startup()
    recover.assert_called_once_with(peer)


def test_pairwise_failure_and_noisy_measurements(rig, monkeypatch):
    a, b = rig.peers
    clocks = {"checked_at_epoch_s": rig.wall, "ok": False,
              "pairwise_clock_bound_ms": 22, "max_pairwise_clock_bound_ms": 20,
              "devices": {p["namespace"]: {"ok": True, "offset_ms": 10} for p in (a, b)}}
    status = {"preflight": {"clocks": clocks, "image_clocks": {"ok": True}}}
    recover = Mock()
    monkeypatch.setattr(host, "recover_camera_clock", recover)
    assert not host.recheck_stepped_camera_clocks(rig.wall, {}, status=status)
    assert recover.call_count == 2
    recover.reset_mock()
    clocks["devices"][a["namespace"]].update(ok=False, round_trip_ms=90)
    assert not host.recheck_stepped_camera_clocks(rig.wall, {}, status=status)
    recover.assert_not_called()


def test_residual_slew_is_remeasured_before_start(rig, monkeypatch):
    probe = Mock(side_effect=[(-9811000, [2, 3, 4]), (65, [3, 4, 5]), (0.2, [2, 2, 3])])
    monkeypatch.setattr(host, "camera_clock_sample", probe)
    rig.peers.pop()
    result = host.synchronize_phone_clock(rig.sample)
    assert "camera_recovery_errors" not in result
    assert [path for _, path in rig.writes] == [
        "insight-stop", "set-time-v2", "set-time-v2", "insight-start"]


@pytest.mark.parametrize("busy,mode,fail", [(True, "usb", False), (False, "wireless", False),
                                             (False, "usb", False), (False, "usb", True)])
def test_ego_ignored_clock_step_only_temporarily_pauses_idle_usb_ntp(
        rig, monkeypatch, busy, mode, fail):
    monkeypatch.setattr(host, "camera_clock_sample", lambda _: (5500, [2, 2, 2]))
    monkeypatch.setattr(host, "ntp_clock_ready", lambda: True)
    operations = []
    def request(url, body=None, timeout=4):
        if url.endswith("/status"):
            return {"network": {"ntp_mode": mode}, "recorder": {"state": "saving" if busy else "idle"}}
        if url.endswith("/time-sync-setting"):
            return {"data": {"enabled": True}, "success": True}
        if url.endswith("/time/ntp"):
            operations.append(body["mode"])
            return {}
        assert url.endswith("/time")
        if not body.get("manual"):
            return {"time": {"valid": True}, "applied": False}
        operations.append("step")
        if fail:
            raise OSError("test")
        return {"time": {"valid": True}}
    monkeypatch.setattr(host, "json_request", request)
    camera = {"host": "169.254.50.1", "namespace": "egohalo"}
    if busy or mode != "usb" or fail:
        with pytest.raises(RuntimeError):
            host.recover_camera_clock(camera)
    else:
        host.recover_camera_clock(camera)
    assert operations == ([] if busy or mode != "usb" else ["off", "step", "usb"])


def test_usb_lease_replacement_cannot_redirect_clock_write(rig):
    # The snapshot still points to the old host after a lease change.
    for link in rig.links:
        rig.links[link] = "169.254.90.1"
    result = host.synchronize_phone_clock(rig.sample)
    assert len(result["camera_recovery_errors"]) == 2
    assert not rig.writes


def test_delayed_status_cannot_restart_camera_after_recovery(rig):
    status = {"server_time": rig.wall, "preflight": {
        "clocks": {"checked_at_epoch_s": rig.wall - 60, "ok": False,
                   "devices": {"insight1_a": {"ok": False}}},
        "image_clocks": {"devices": {"insight1_a": {"state": "invalid"}}}}}
    assert not host.recheck_stepped_camera_clocks(rig.wall - 120, {}, status=status)
    assert not rig.writes
