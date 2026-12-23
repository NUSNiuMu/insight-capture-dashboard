import asyncio
import json
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from insight_capture.api.context import capture_transition_lock
from insight_capture.api.routes import time_sync as module


class Request:
    can_read_body = True
    def __init__(self, **body):
        self.body = {"epoch_ms": 1794900000000, "rtt_ms": 4, **body}
    async def json(self):
        return self.body


class PhoneClockTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.context = SimpleNamespace(node=SimpleNamespace(get_logger=lambda: SimpleNamespace(warning=lambda *_: None, info=lambda *_: None)))
        with mock.patch.object(module, "phone_clock_status", return_value={"state": "idle", "source": "phone"}):
            self.route = module.TimeSyncRoutes(self.context)

    async def test_phone_sample_goes_to_fixed_host_helper(self):
        with mock.patch.object(self.route, "_host_sync", return_value={"state": "synced"}) as helper:
            response = await self.route.synchronize(Request())
            self.assertEqual(response.status, 202)
            await self.route._task
            self.assertAlmostEqual(helper.call_args.args[0]["epoch_s"], 1794900000.002)
            self.assertEqual(self.context.phone_time_sync["state"], "synced")
            self.assertFalse(capture_transition_lock(self.context).locked())

    async def test_transition_rejects_without_queueing_stale_time(self):
        async with capture_transition_lock(self.context):
            with self.assertRaises(RuntimeError):
                await self.route.synchronize(Request())

    async def test_failed_phone_sync_cannot_restart_cameras_automatically(self):
        with mock.patch.object(self.route, "_host_sync", side_effect=OSError("unavailable")):
            await self.route.synchronize(Request());await self.route._task
            self.assertEqual(self.context.phone_time_sync["state"], "error")
        with mock.patch.object(self.route, "_host_sync", return_value={"state": "synced", "adjusted": False}) as helper:
            refused = await self.route.synchronize(Request())
            accepted = await self.route.synchronize(Request(epoch_ms=time.time() * 1000))
            self.assertEqual(refused.status, 409)
            self.assertEqual(accepted.status, 202)
            await self.route._task
            self.assertEqual(self.context.phone_time_sync["state"], "synced")
            helper.assert_called_once()

    async def test_legacy_helper_failure_reports_clock_verified_after_time_step(self):
        wall = [1700000000.0]

        def adjust_then_fail(payload):
            wall[0] = payload["epoch_s"]
            raise RuntimeError("egohalo: already running")

        with mock.patch.object(module.time, "time", side_effect=lambda: wall[0]), \
             mock.patch.object(self.route, "_host_sync", side_effect=adjust_then_fail):
            self.assertEqual((await self.route.synchronize(Request())).status, 202)
            await self.route._task
        status = self.context.phone_time_sync
        self.assertEqual(status["state"], "synced")
        self.assertEqual(status["camera_recovery_errors"], {"host": "egohalo: already running"})

    async def test_persisted_confirmation_blocks_phone_writes_after_api_restart(self):
        confirmed = {"state": "synced", "adjusted": False, "source": "phone"}
        with mock.patch.object(module, "phone_clock_status", return_value=confirmed):
            route = module.TimeSyncRoutes(self.context)
        with mock.patch.object(route, "_host_sync") as helper:
            response = await route.synchronize(Request())
        self.assertEqual(json.loads(response.text), confirmed)
        helper.assert_not_called()

    def camera_manager(self, measure):
        self.context.recording_manager = SimpleNamespace(
            status=lambda: {"recording": False}, measure_camera_clocks=measure,
        )
        self.context.prepared_playback_manager = SimpleNamespace(status=lambda: {"state": "idle"})

    async def test_aligned_cameras_confirm_without_using_phone_or_host_helper(self):
        clock = {"ok": True, "pairwise_clock_bound_ms": 2.2}
        self.camera_manager(lambda: clock)
        with mock.patch.object(self.route, "_host_sync") as helper:
            response = await self.route.synchronize(Request(epoch_ms=None, resync_cameras=True))
            self.assertEqual(response.status, 202)
            await self.route._task
            self.assertEqual(self.context.camera_time_sync["state"], "synced")
            self.assertEqual(self.context.phone_time_sync["state"], "idle")
            helper.assert_not_called()

    async def test_camera_recovery_is_explicit_once_and_verifies_the_result(self):
        stale = {"ok": False, "devices": {"egohalo": {"ok": False, "host": "169.254.10.1"},
                                          "wrist": {"ok": True, "host": "169.254.20.1"}}}
        measure = mock.Mock(side_effect=[stale, stale, {"ok": True}])
        self.camera_manager(measure)
        image_clock = mock.Mock(side_effect=[{"ok": False}, {"ok": True}])
        self.context.node._image_pipeline = SimpleNamespace(clock_status=image_clock)
        with mock.patch.object(self.route, "_host_sync", return_value={"state": "synced"}) as helper:
            check = await self.route.synchronize(Request(resync_cameras=True, recover_cameras=False))
            self.assertEqual(check.status, 200)
            self.assertEqual(json.loads(check.text)["state"], "needs_recovery")
            helper.assert_not_called()
            response = await self.route.synchronize(Request(resync_cameras=True, recover_cameras=True))
            self.assertEqual(response.status, 202)
            self.assertEqual(measure.call_count, 1)
            await self.route._task
            self.assertEqual(self.context.camera_time_sync["state"], "synced")
            self.assertEqual(self.context.phone_time_sync["state"], "idle")
            self.assertEqual(set(self.context.camera_time_sync["timings_ms"]),
                             {"idle_check_ms", "initial_clock_check_ms", "host_recovery_ms",
                              "clock_convergence_ms", "image_validation_ms", "total_ms"})
            helper.assert_called_once()
            args = helper.call_args.args[0]
            self.assertTrue(args["resync_cameras"])
            self.assertEqual(args["camera_hosts"], ["169.254.10.1"])
            self.assertAlmostEqual(args["epoch_s"], time.time(), delta=1)
            self.assertEqual(measure.call_count, 3)
            self.assertEqual(image_clock.call_count, 2)

    async def test_default_camera_action_recovers_wrist_with_bad_frame_clock(self):
        clock = {"ok": True, "devices": {"insight3_a": {"ok": True, "host": "169.254.30.1"},
                                           "insight3_b": {"ok": True, "host": "169.254.20.1"}}}
        self.camera_manager(lambda: clock)
        self.context.node.cameras = [SimpleNamespace(name="left_ir", device_name="insight3_b")]
        image_clock = mock.Mock(side_effect=[
            {"ok": False, "devices": {"left_ir": {"state": "invalid"}}}, {"ok": True},
        ])
        self.context.node._image_pipeline = SimpleNamespace(clock_status=image_clock)
        with mock.patch.object(self.route, "_host_sync", return_value={"state": "synced"}) as helper:
            response = await self.route.synchronize(Request(resync_cameras=True))
            self.assertEqual(response.status, 202)
            await self.route._task
        self.assertEqual(self.context.camera_time_sync["state"], "synced")
        helper.assert_called_once()
        self.assertEqual(helper.call_args.args[0]["camera_hosts"], ["169.254.20.1"])

    async def test_recovery_error_preserves_completed_timings(self):
        self.camera_manager(lambda: {"ok": False, "devices": {"egohalo": {"ok": False, "host": "169.254.10.1"}}})
        with mock.patch.object(self.route, "_host_sync", side_effect=OSError("offline")):
            await self.route.synchronize(Request(resync_cameras=True, recover_cameras=True))
            await self.route._task
        self.assertEqual(self.context.camera_time_sync["state"], "error")
        self.assertEqual(self.context.camera_time_sync["error"], "offline")
        self.assertIn("host_recovery_ms", self.context.camera_time_sync["timings_ms"])

    async def test_active_take_rejects_both_camera_clock_actions(self):
        measurement = mock.Mock()
        self.camera_manager(measurement)
        self.context.recording_manager.status = lambda: {"recording": True}
        for recover in [False, True]:
            with self.assertRaisesRegex(RuntimeError, "设备忙"):
                await self.route.synchronize(Request(resync_cameras=True, recover_cameras=recover))
        measurement.assert_not_called()

    async def test_nonfinite_dates_and_long_rtt_rejected(self):
        for body in [{"epoch_ms": 0}, {"epoch_ms": float("nan")}, {"epoch_ms": True}, {"rtt_ms": -1}, {"rtt_ms": 3000}]:
            with self.assertRaises(ValueError):await self.route.synchronize(Request(**body))


from insight_capture.runtime import discovery

class HostClockTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory();self.addCleanup(self.directory.cleanup)
        snapshot = mock.patch.object(discovery, "PHONE_CLOCK", Path(self.directory.name) / "phone-clock.json")
        snapshot.start();self.addCleanup(snapshot.stop)
        persist = mock.patch.object(discovery, "persist_boot_clock")
        self.persist = persist.start()
        self.addCleanup(persist.stop)
        wall = mock.patch.object(discovery.time, 'time', return_value=1700000000.0)
        wall.start();self.addCleanup(wall.stop)
        mounts = [{"Source": self.directory.name, "Destination": "/workspaces/insight_capture/config", "Type": "bind"}]
        patch = mock.patch.object(discovery.subprocess, "run", return_value=SimpleNamespace(stdout=json.dumps(mounts)))
        patch.start();self.addCleanup(patch.stop)

    def sample(self, epoch=None):
        return {"epoch_s": epoch if epoch is not None else 1794900000, "received_monotonic_s": time.monotonic()}

    def test_idle_step_and_current_dynamic_camera_links(self):
        peers = [{"host": "169.254.40.1", "namespace": "head"}, {"host": "169.254.50.1", "namespace": "wrist"}]
        with mock.patch.object(discovery, "json_request", return_value={"state": "idle", "recording": False}), mock.patch.object(discovery, "resolved_cameras", return_value=peers), mock.patch.object(discovery.time, "clock_settime") as setter, mock.patch.object(discovery, "restart_acquisition") as restart:
            result = discovery.synchronize_phone_clock(self.sample())
            setter.assert_called_once();self.assertEqual(restart.call_count, 2)
            self.persist.assert_called_once_with()
            self.assertEqual(result["state"], "synced")

    def test_busy_never_changes_clock(self):
        for state in ["starting", "recording", "saving", "playback"]:
            with mock.patch.object(discovery, "json_request", return_value={"state": state, "recording": False}), mock.patch.object(discovery.time, "clock_settime") as setter:
                self.assertEqual(discovery.synchronize_phone_clock(self.sample())["state"], "deferred")
                setter.assert_not_called()
        self.persist.assert_not_called()

    def test_small_offset_avoids_camera_restart(self):
        with mock.patch.object(discovery, "json_request", return_value={"state": "idle", "recording": False}), mock.patch.object(discovery.time, "clock_settime") as setter, mock.patch.object(discovery, "resolved_cameras") as peers:
            first = discovery.synchronize_phone_clock(self.sample(time.time()))
            self.assertEqual(first["state"], "synced")
            self.assertFalse(first["adjusted"])
            self.assertEqual(discovery.phone_clock_status(), first)
            self.assertEqual(discovery.synchronize_phone_clock(self.sample()), first)
            setter.assert_not_called();peers.assert_not_called()

    def test_failed_camera_recovery_preserves_host_success_and_does_not_repeat(self):
        peers = [{"host": "169.254.40.1", "namespace": "head"}]
        with mock.patch.object(discovery, "json_request", return_value={"state": "idle", "recording": False}), mock.patch.object(discovery, "resolved_cameras", return_value=peers), mock.patch.object(discovery.time, "clock_settime") as setter, mock.patch.object(discovery, "restart_acquisition", side_effect=OSError("offline")):
            first = discovery.synchronize_phone_clock(self.sample())
            setter.assert_called_once()
        self.assertEqual(first["state"], "synced")
        self.assertEqual(first["camera_recovery_errors"], {"head": "offline"})
        self.assertEqual(discovery.phone_clock_status(), first)
        with mock.patch.object(discovery, "json_request", return_value={"state": "idle", "recording": False}), mock.patch.object(discovery.time, "clock_settime") as setter, mock.patch.object(discovery, "restart_acquisition") as restart:
            self.assertEqual(discovery.synchronize_phone_clock(self.sample(time.time())), first)
            setter.assert_not_called()
            restart.assert_not_called()

    def test_requested_camera_recovery_still_reports_restart_failure(self):
        peers = [{"host": "169.254.40.1", "namespace": "head"}]
        with mock.patch.object(discovery, "json_request", return_value={"state": "idle", "recording": False}), mock.patch.object(discovery, "resolved_cameras", return_value=peers), mock.patch.object(discovery.time, "clock_settime") as setter, mock.patch.object(discovery, "recover_camera_clock", side_effect=RuntimeError("already running")):
            with self.assertRaisesRegex(RuntimeError, "head: already running"):
                discovery.synchronize_phone_clock({**self.sample(), "resync_cameras": True})
            setter.assert_not_called()

    def test_expired_sample_rejected(self):
        body=self.sample();body["received_monotonic_s"]-=10
        with self.assertRaises(ValueError):discovery.synchronize_phone_clock(body)

    def test_other_process_lock_prevents_clock_change(self):
        import fcntl
        lock=Path(self.directory.name)/'.capture-upgrade.lock'
        with lock.open('w')as stream:
            fcntl.flock(stream,fcntl.LOCK_SH|fcntl.LOCK_NB)
            with mock.patch.object(discovery.time, "clock_settime")as setter:
                with self.assertRaises(BlockingIOError):discovery.synchronize_phone_clock(self.sample())
                setter.assert_not_called()

    def test_source_mount_uses_same_config_lock_as_recording(self):
        config = Path(self.directory.name) / 'config'
        config.mkdir()
        mounts = [{"Source": self.directory.name, "Destination": "/workspaces/insight_capture", "Type": "bind"}]
        with mock.patch.object(discovery.subprocess, "run", return_value=SimpleNamespace(stdout=json.dumps(mounts))), mock.patch.object(discovery, "json_request", return_value={"state": "idle", "recording": False}):
            result = discovery.synchronize_phone_clock(self.sample(time.time()))
        self.assertEqual(result['state'], 'synced')
        self.assertTrue((config / '.capture-upgrade.lock').is_file())
        self.assertFalse((Path(self.directory.name) / '.capture-upgrade.lock').exists())

    def test_camera_recovery_checks_lightweight_status_and_only_targets_failed_camera(self):
        peers=[{"host":"169.254.10.1","namespace":"egohalo"}, {"host":"169.254.40.1","namespace":"head"}]
        sample={**self.sample(),'resync_cameras':True,'camera_hosts':['169.254.10.1']}
        status = {"recording": False, "merge_state": "saved", "playback_state": "idle",
                  "operation_in_progress": True}
        with mock.patch.object(discovery, "json_request", return_value=status) as request, \
             mock.patch.object(discovery, "resolved_cameras", return_value=peers), \
             mock.patch.object(discovery.time, "clock_settime") as setter, \
             mock.patch.object(discovery, "recover_camera_clock", return_value={"ntp_request_ms": 5}) as recover:
            result = discovery.synchronize_phone_clock(sample)
        self.assertEqual(result['state'],'synced')
        self.assertEqual(result['camera_timings_ms'], {'egohalo': {'ntp_request_ms': 5}})
        request.assert_called_once_with('http://127.0.0.1:8765/api/recording/status')
        setter.assert_not_called()
        recover.assert_called_once_with(peers[0])

    def test_ego_recovery_refreshes_clock_and_requests_usb_ntp_without_restarting(self):
        camera = {"host": "169.254.10.1", "namespace": "egohalo"}
        with mock.patch.object(discovery, "json_request", side_effect=[
            {"data": {"enabled": True}}, {"time": {"valid": True}}, {"success": True},
        ]) as request, mock.patch.object(discovery, "restart_acquisition") as restart:
            timings = discovery.recover_camera_clock(camera)
        self.assertEqual([call.args[0] for call in request.call_args_list], [
            "http://169.254.10.1/api/time-sync-setting",
            "http://169.254.10.1:8765/api/time",
            "http://169.254.10.1/api/time-sync-setting",
        ])
        self.assertEqual(request.call_args_list[-1].args[1], {"enabled": True})
        self.assertEqual(set(timings), {"ntp_setting_check_ms", "image_clock_request_ms", "ntp_request_ms"})
        restart.assert_not_called()

    def test_boot_and_manual_camera_recovery_do_not_interleave(self):
        from concurrent.futures import ThreadPoolExecutor
        calls=[]
        def request(url,*args,**kwargs):
            calls.append(url.rsplit('/',1)[-1]);time.sleep(.01);return {'success':True}
        camera={'host':'169.254.40.1','namespace':'qa_serialization'}
        with mock.patch.object(discovery,'json_request',side_effect=request),ThreadPoolExecutor(max_workers=2)as pool:
            list(pool.map(discovery.restart_acquisition,[camera,camera]))
        self.assertEqual(calls,['insight-stop','insight-start','insight-stop','insight-start'])

    def test_host_step_rechecks_a_wrist_that_was_absent_during_initial_recovery(self):
        wrist = {'host': '169.254.20.1', 'namespace': 'insight3_b'}
        idle = {'state': 'idle', 'recording': False}
        epoch = 1794900000.0
        clocks = {'checked_at_epoch_s': epoch - 1, 'ok': False,
                  'devices': {'insight3_b': {'ok': False}}}
        images = {'ok': False, 'devices': {'insight3_b': {'state': 'invalid'}}}
        report = {'preflight': {'clocks': clocks, 'image_clocks': images}}
        attempts = {}
        lock = Path(self.directory.name) / '.capture-upgrade.lock'
        lock.touch()
        with mock.patch.object(discovery, 'capture_upgrade_lock_path', return_value=lock), \
             mock.patch.object(discovery, 'recording_status', return_value=idle) as status, \
             mock.patch.object(discovery, 'json_request', return_value=report), \
             mock.patch.object(discovery, 'resolved_cameras', side_effect=[[], [wrist], [wrist], [wrist]]) as peers, \
             mock.patch.object(discovery, 'recover_camera_clock') as recover:
            self.assertFalse(discovery.recheck_stepped_camera_clocks(epoch, attempts))
            peers.assert_not_called()
            clocks['checked_at_epoch_s'] = epoch + 1
            self.assertFalse(discovery.recheck_stepped_camera_clocks(epoch, attempts))
            recover.assert_not_called()
            status.return_value = {'recording': True}
            self.assertFalse(discovery.recheck_stepped_camera_clocks(epoch, attempts))
            recover.assert_not_called()
            status.return_value = idle
            self.assertFalse(discovery.recheck_stepped_camera_clocks(epoch, attempts))
            recover.assert_called_once_with(wrist)
            self.assertFalse(discovery.recheck_stepped_camera_clocks(epoch, attempts))
            recover.assert_called_once_with(wrist)
            clocks['ok'] = images['ok'] = True
            self.assertTrue(discovery.recheck_stepped_camera_clocks(epoch, attempts))


def test_usb_display_measurement_keeps_recording_profile_gate():
    from insight_capture.runtime.recording import clock_sync

    config = {"clock_devices": [{"name": "configured_head", "host": "169.254.10.1"}], "ntp_samples": 1}
    attached = [{"namespace": "usb_head", "host": "169.254.40.1"}]

    def sample(host):
        if host == "169.254.10.1":
            raise TimeoutError()
        return {"host": host, "offset_ms": 0.1, "round_trip_ms": 1.0, "offset_bound_ms": 0.6}

    with mock.patch.object(clock_sync, "resolved_cameras", return_value=attached) as discovery, \
         mock.patch.object(clock_sync, "http_clock_sample", side_effect=TimeoutError), \
         mock.patch.object(clock_sync, "ntp_sample", side_effect=sample), \
         mock.patch.object(clock_sync, "json_request", return_value={"data": {"synced": True}}):
        capture_report = clock_sync.measure_clocks(config)
        discovery.assert_not_called()
        display_report = clock_sync.measure_clocks(config, include_usb_devices=True)

    assert not capture_report["ok"]
    assert not display_report["ok"]
    assert set(display_report["devices"]) == {"configured_head"}
    assert display_report["extra_usb_devices"]["usb_head"]["ok"]


def test_boot_clock_restores_only_when_behind(tmp_path):
    path = tmp_path / "last-trusted-epoch"
    path.write_text("1796190000\n")
    with mock.patch.object(discovery.time, "clock_settime") as set_clock:
        with mock.patch.object(discovery.time, "time", return_value=17):
            discovery.restore_boot_clock(path)
        set_clock.assert_called_once_with(discovery.time.CLOCK_REALTIME, 1796190000)
        set_clock.reset_mock()
        with mock.patch.object(discovery.time, "time", return_value=1796190120):
            discovery.restore_boot_clock(path)
        set_clock.assert_not_called()


def test_boot_clock_checkpoint_survives_rtc_write_failure(tmp_path):
    import subprocess
    path = tmp_path / "clock" / "last-trusted-epoch"
    with mock.patch.object(discovery.time, "time", return_value=1796190000.25), \
            mock.patch.object(discovery.subprocess, "run", side_effect=subprocess.CalledProcessError(1, "hwclock")):
        try:
            discovery.persist_boot_clock(path)
        except subprocess.CalledProcessError:
            pass
        else:
            raise AssertionError("Expected RTC write failure to be reported")
    assert path.read_text() == "1796190000\n"


def test_usb_ntp_waits_for_trusted_clock_and_revokes_access_on_invalid_time(tmp_path, monkeypatch):
    from insight_capture.runtime.usb_fallback import UsbFallback

    class EndOfScans(Exception):
        pass

    host = '169.254.10.1'
    snapshot = tmp_path / 'cameras.json'
    boot_clock = tmp_path / 'boot-clock'
    phone_clock = tmp_path / 'phone-clock.json'
    now = 92
    actions = []
    observed = []

    def next_scan(_delay):
        nonlocal now
        observed.append(actions[:])
        actions.clear()
        if len(observed) == 1:
            now = 1609502400  # A plausible factory clock is still untrusted.
        elif len(observed) == 2:
            now = 1796190120
            boot_clock.write_text('1796190000\n')
        elif len(observed) == 3:
            now = 92
        elif len(observed) == 4:
            now = 1796190240
            boot_clock.unlink()
            phone_clock.write_text(json.dumps({'state': 'synced', 'synced_at_epoch_s': now}))
        else:
            raise EndOfScans

    monkeypatch.setattr(discovery, 'SNAPSHOT', snapshot)
    monkeypatch.setattr(discovery, 'BOOT_CLOCK', boot_clock)
    monkeypatch.setattr(discovery, 'PHONE_CLOCK', phone_clock)
    # Other recording monitors may still be running. Their sleeps must
    # not advance this test's discovery scans or the synthetic clock.
    monkeypatch.setattr(discovery, 'threading', SimpleNamespace(Thread=mock.Mock()))
    monkeypatch.setattr(discovery, 'subprocess', SimpleNamespace(
        run=mock.Mock(), SubprocessError=discovery.subprocess.SubprocessError))
    monkeypatch.setattr(discovery, '_chronyc', lambda action, peer: actions.append((action, peer)) or True)
    monkeypatch.setattr(discovery, 'camera_links', lambda: {discovery.CameraLink('usb0', 1, '169.254.10.2')})
    monkeypatch.setattr(discovery, 'camera_interfaces', lambda: ())
    monkeypatch.setattr(discovery, 'dhcp_peer', lambda _: host)
    monkeypatch.setattr(UsbFallback, 'refresh', lambda *a: [])
    monkeypatch.setattr(discovery, 'discover_cameras', lambda _: ([{'host': host}], {}))
    monkeypatch.setattr(discovery, 'restrict_egohalo_arp', lambda _: None)
    monkeypatch.setattr(discovery, 'time', SimpleNamespace(time=lambda: now,
                                                        monotonic=time.monotonic, sleep=next_scan))

    try:
        discovery.serve_discovery()
    except EndOfScans:
        pass

    assert observed == [[], [], [('allow', host)], [('deny', host)], [('allow', host)]]
    assert json.loads(snapshot.read_text())['cameras'] == [{'host': host}]


def test_phone_clock_defers_until_discovery_socket_exists():
    for failure in (ConnectionRefusedError(), FileNotFoundError()):
        with mock.patch.object(module.socket, "socket") as new_socket:
            connection = new_socket.return_value.__enter__.return_value
            connection.connect.side_effect = failure
            assert module.TimeSyncRoutes._host_sync({"epoch_s": 1794900000}) == {"state": "deferred"}
            connection.sendall.assert_not_called()
