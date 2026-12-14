import asyncio
import json
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from insight_capture.api.context import capture_transition_lock
from insight_capture.api.routes.tasks import TaskRoutes
from insight_capture.api.routes.recording import RecordingRoutes
from insight_capture.runtime.recording.distributed import DistributedRecordingManager
from insight_capture.runtime.recording.manager import RecordingManager
from insight_capture.runtime.take import SessionTakeStore
from insight_capture.runtime.tasks import CaptureTaskCatalog
from insight_capture.postprocess.bags import BagLibrary
from insight_capture.postprocess.bags.synchronization import PreparedPlaybackManager

class TaskDeletionTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.config = self.root / "tasks.json"
        self.config.write_text(json.dumps({"default_task_id":"builtin", "tasks":[
            {"id":"builtin","name":"Builtin","instruction":"Do it"}]}))
        self.sessions = self.root / "results" / "sessions"
        self.catalog = CaptureTaskCatalog.load(self.config, managed_root=self.sessions)
        self.store = SessionTakeStore(self.root / "results", task_catalog=self.catalog)
        self.raw = self.root / "bags"
        self.raw.mkdir()
        self.manager = SimpleNamespace(status=lambda:{"recording":False}, storage_browse_roots=lambda:[self.raw])
        self.context = SimpleNamespace(take_store=self.store,recording_manager=self.manager)
        self.routes = TaskRoutes(self.context)

    async def delete(self, task="builtin", count=0):
        class Request:
            can_read_body=True
            match_info={"task_id":task}
            async def json(self): return {"expected_recorded_takes":count}
        return await self.routes._handle_delete(Request())

    def record(self):
        take=self.store.reserve_take()
        bag=self.raw / take["recording_subdirectory"] / take["bag_name"]
        bag.mkdir(parents=True)
        (bag / "data.mcap").write_bytes(b"synthetic test data")
        self.store.mark_recording(bag)
        self.store.complete_current({"output_path":str(bag)})
        return bag

    async def test_removes_recordings_and_builtin_persistently_preserves_other_task(self):
        bag=self.record()
        self.store.update_task("builtin", {"name":"Renamed"})
        renamed_bag=self.record()
        self.store.create_task({"id":"other","name":"Builtin","instruction":"Keep"})
        other = next(task for task in self.store.list_tasks() if task["task_id"] == "other")
        sentinel=self.raw / other["recording_subdirectory"] / "keep";sentinel.parent.mkdir();sentinel.write_text("keep")
        response=await self.delete(count=2)
        self.assertEqual(response.status,200,response.text)
        self.assertFalse(bag.parent.exists())
        self.assertFalse(renamed_bag.parent.exists())
        self.assertFalse((self.sessions / "builtin").exists())
        self.assertEqual(sentinel.read_text(),"keep")
        catalog=CaptureTaskCatalog.load(self.config,managed_root=self.sessions)
        restored=SessionTakeStore(self.root / "results",task_catalog=catalog)
        self.assertFalse(restored.task_status()["active"])
        self.assertEqual([t["task_id"] for t in catalog.list()],["other"])
        self.assertEqual((await self.delete(count=2)).status,404)

    async def test_managed_task_stays_deleted_after_reload(self):
        self.store.create_task({"id":"qa","name":"QA","instruction":"Test"})
        self.assertEqual((await self.delete("qa")).status,200)
        self.assertEqual([t["task_id"] for t in CaptureTaskCatalog.load(self.config,managed_root=self.sessions).list()],["builtin"])
        self.assertTrue(self.store.task_status()["active"])

    async def test_delete_preserves_other_tasks_and_unknown_files_in_old_task_folders(self):
        parent = self.record().parent
        note = parent / "operator.txt"
        note.write_bytes(b"keep this")
        legacy = self.raw / "builtin"
        legacy.mkdir()
        (legacy / "old.mcap").write_bytes(b"unknown origin")
        self.store.create_task({"id": "other", "name": "Other", "instruction": "Keep"})
        self.store.activate_task("other")
        # Older clients could select a task's folder as a storage destination.
        with patch.object(self, "raw", parent):
            other = self.record()
        response = await self.delete(count=1)
        self.assertEqual(response.status, 200, response.text)
        self.assertEqual(note.read_bytes(), b"keep this")
        self.assertEqual((legacy / "old.mcap").read_bytes(), b"unknown origin")
        self.assertEqual((other / "data.mcap").read_bytes(), b"synthetic test data")
        self.assertEqual(self.store.current()["bag_path"], str(other))

    async def test_delete_refuses_legacy_bag_containing_another_recording(self):
        bag = self.record()
        nested = bag / "older" / "take2" / "data.mcap"
        nested.parent.mkdir(parents=True)
        nested.write_bytes(b"preserve")
        self.assertEqual((await self.delete_take(1, bag.name)).status, 409)
        self.assertEqual((await self.delete(count=1)).status, 409)
        self.assertEqual(nested.read_bytes(), b"preserve")
        self.assertTrue((bag / "data.mcap").exists())
        self.assertEqual(self.store.current()["bag_path"], str(bag))

    async def test_stale_count_and_active_take_preserve_files(self):
        bag=self.record()
        self.assertEqual((await self.delete()).status,409)
        self.assertTrue(bag.exists())
        self.store.reserve_take()
        self.assertEqual((await self.delete(count=1)).status,409)
        self.assertTrue(bag.exists())

    async def test_recording_and_transition_reject_delete(self):
        self.manager.status=lambda:{"recording":True}
        self.assertEqual((await self.delete()).status,409)
        self.manager.status=lambda:{"recording":False}
        async with capture_transition_lock(self.context):
            self.assertEqual((await self.delete()).status,409)
        self.manager.status=lambda:{"recording":False,"merge_state":"merging"}
        self.assertEqual((await self.delete()).status,409)

    async def test_symlink_or_mount_preserves_all_targets(self):
        outside=self.root / "outside";outside.mkdir();(outside / "keep").write_text("keep")
        (self.raw / "builtin").symlink_to(outside,target_is_directory=True)
        self.assertEqual((await self.delete()).status,409)
        self.assertTrue((outside / "keep").exists())
        self.assertTrue((self.sessions / "builtin").exists())
        (self.raw / "builtin").unlink();(self.raw / "builtin").mkdir()
        with patch.object(Path,"is_mount",lambda p:p == self.raw / "builtin"):
            self.assertEqual((await self.delete()).status,409)
        self.assertTrue((self.sessions / "builtin").exists())

    async def test_rejects_boolean_or_missing_confirmation(self):
        for value in [True,-1,None,"0"]:
            self.assertEqual((await self.delete(count=value)).status,400)

    async def test_cancelled_request_keeps_transition_until_worker_finishes(self):
        entered=threading.Event();finish=threading.Event()
        original=self.store.delete_task
        def slow(*args, **kwargs):
            entered.set();finish.wait(3);return original(*args, **kwargs)
        with patch.object(self.store,"delete_task",slow):
            request=asyncio.create_task(self.delete())
            await asyncio.to_thread(entered.wait,2)
            request.cancel()
            await asyncio.sleep(.02)
            self.assertTrue(capture_transition_lock(self.context).locked())
            self.assertFalse(request.done())
            finish.set()
            with self.assertRaises(asyncio.CancelledError):await request
        self.assertFalse(capture_transition_lock(self.context).locked())

    async def test_playback_only_blocks_the_selected_task(self):
        bag=self.record()
        current={"bag_name":"bag","state":"playing"}
        self.context.prepared_playback_manager=SimpleNamespace(status=lambda:current,stop=lambda:current.update(state="idle"))
        self.context.bag_library=SimpleNamespace(resolve=lambda name:bag)
        self.assertEqual((await self.delete(count=1)).status,409)
        self.store.create_task({"id":"qa","name":"QA","instruction":"Test"})
        self.assertEqual((await self.delete("qa")).status,200)
        current["state"]="ready"
        self.assertEqual((await self.delete(count=1)).status,200)
        self.assertEqual(current["state"],"idle")

    async def test_invalid_unrelated_staging_markers_do_not_block_task_deletion(self):
        bag = self.record()
        for name, contents in (("truncated", "{"), ("array", "[]"), ("null", "null")):
            staging = self.raw / "_staging" / name
            staging.mkdir(parents=True)
            (staging / ".recording_target.json").write_text(contents)
        response = await self.delete(count=1)
        self.assertEqual(response.status, 200, response.text)
        self.assertFalse(bag.exists())
        for name, contents in (("truncated", "{"), ("array", "[]"), ("null", "null")):
            marker = self.raw / "_staging" / name / ".recording_target.json"
            self.assertEqual(marker.read_text(), contents)

    async def test_unreadable_staging_marker_is_preserved_without_blocking_deletion(self):
        bag = self.record()
        marker = self.raw / "_staging" / "unreadable" / ".recording_target.json"
        marker.parent.mkdir(parents=True)
        marker.write_text('{"output_subdirectory":"unknown"}')
        read_text = Path.read_text
        def read(path, *args, **kwargs):
            if path == marker:
                raise PermissionError("fixture")
            return read_text(path, *args, **kwargs)
        with patch.object(Path, "read_text", read):
            response = await self.delete(count=1)
        self.assertEqual(response.status, 200, response.text)
        self.assertFalse(bag.exists())
        self.assertTrue(marker.exists())

    async def test_missing_old_playback_selection_does_not_block_other_task_deletion(self):
        bag = self.record()
        selected = self.raw / "other" / "selected"
        selected.mkdir(parents=True)
        (selected / "data.mcap").write_bytes(b"synthetic recording")
        (selected / "metadata.yaml").write_text("rosbag2_bagfile_information:\n  storage_identifier: mcap\n")
        library = BagLibrary(lambda: [self.raw], lambda: self.raw)
        reference = library.reference_for_path(selected)
        self.assertIsNotNone(reference)
        self.assertEqual(library.resolve(reference), selected)
        playback = PreparedPlaybackManager(self.raw, self.root / "cache")
        playback._state, playback._bag_name = "ready", reference
        self.context.prepared_playback_manager = playback
        self.context.bag_library = library
        selected.rename(selected.with_name("moved"))
        response = await self.delete(count=1)
        self.assertEqual(response.status, 200, response.text)
        self.assertFalse(bag.exists())
        self.assertEqual(playback.status()["state"], "idle")
        self.assertTrue(selected.with_name("moved").exists())

    async def delete_take(self, take_id, bag_name, task="builtin"):
        class Request:
            can_read_body=True
            match_info={"task_id":task,"take_id":str(take_id)}
            async def json(self): return {"bag_name":bag_name}
        return await self.routes._handle_take_delete(Request())

    async def test_single_delete_keeps_task_and_other_take_bytes(self):
        first=self.record();second=self.record()
        second_meta=self.sessions / "builtin/takes/take_0002.json"
        saved=second_meta.read_bytes()
        response=await self.delete_take(1,first.name)
        self.assertEqual(response.status,200,response.text)
        self.assertFalse(first.exists())
        self.assertFalse((self.sessions / "builtin/takes/take_0001.json").exists())
        self.assertEqual(second_meta.read_bytes(),saved)
        self.assertTrue(second.exists())
        self.assertEqual(self.store.task_status()["stats"]["recorded_takes"],1)
        self.assertTrue(self.store.task_status()["active"])
        self.assertEqual(self.store.current()["take_id"],2)
        self.assertEqual((await self.delete_take(1,first.name)).status,404)

    async def test_deleting_highest_or_all_never_reuses_a_take_number(self):
        first=self.record();second=self.record()
        self.assertEqual((await self.delete_take(2,second.name)).status,200)
        self.assertEqual(self.store.current()["take_id"],1)
        self.assertEqual((await self.delete_take(1,first.name)).status,200)
        self.assertIsNone(self.store.current())
        self.assertEqual(self.store.task_status()["stats"]["recorded_takes"],0)
        self.assertEqual(self.store.task_status()["stats"]["next_take_id"],3)
        self.store.end_task();self.store.activate_task("builtin")
        restored=SessionTakeStore(self.root / "results",task_catalog=self.catalog)
        self.assertEqual(restored.reserve_take()["take_id"],3)

    async def test_single_delete_of_inactive_task_keeps_selected_task(self):
        bag=self.record()
        self.store.create_task({"id":"other","name":"Other","instruction":"Keep"})
        self.store.activate_task("other")
        before=self.store.task_status()
        self.assertEqual((await self.delete_take(1,bag.name)).status,200)
        self.assertEqual(self.store.task_status(),before)

    async def test_single_delete_rejects_stale_identity_and_unsafe_paths(self):
        bag=self.record();meta=self.sessions / "builtin/takes/take_0001.json"
        saved=meta.read_bytes()
        self.assertEqual((await self.delete_take(1,"different")).status,409)
        self.assertEqual(meta.read_bytes(),saved);self.assertTrue(bag.exists())
        bag.rename(bag.with_name("kept"))
        outside=self.root / "outside";outside.mkdir();(outside / "keep").write_text("keep")
        bag.symlink_to(outside,target_is_directory=True)
        self.assertEqual((await self.delete_take(1,bag.name)).status,409)
        self.assertTrue((outside / "keep").exists());self.assertEqual(meta.read_bytes(),saved)

    async def test_single_delete_rejects_shared_directory(self):
        bag=self.record();self.record()
        meta=self.sessions / "builtin/takes/take_0002.json"
        data=json.loads(meta.read_text());data["bag_path"]=str(bag);meta.write_text(json.dumps(data))
        self.assertEqual((await self.delete_take(1,bag.name)).status,409)
        self.assertTrue(bag.exists())

    async def test_failed_take_deletes_owned_recovery_and_staging_only(self):
        bag=self.record()
        meta=self.sessions / "builtin/takes/take_0001.json"
        data=json.loads(meta.read_text());data["state"]="finalization_failed";meta.write_text(json.dumps(data))
        recovered=bag.with_name(bag.name+"_recovered");recovered.mkdir()
        archive=self.raw / "_staging" / ("."+bag.name+".original");archive.mkdir(parents=True)
        (archive / "raw.mcap").write_bytes(b"original")
        (recovered / "recording_manifest.json").write_text(json.dumps({"recovered":True,"bag_name":recovered.name,"recovery_source":str(archive)}))
        staging=self.raw / "_staging" / bag.name;staging.mkdir()
        (staging / ".recording_target.json").write_text(json.dumps({"output_subdirectory":bag.parent.name}))
        sentinel=self.raw / "_staging" / "unrelated";sentinel.mkdir()
        self.assertEqual((await self.delete_take(1,bag.name)).status,200)
        for path in [bag,recovered,archive,staging,meta]:self.assertFalse(path.exists(),path)
        self.assertTrue(sentinel.exists())

    async def test_single_failed_start_without_bag_can_be_removed(self):
        take=self.store.reserve_take();self.store.fail_start("fixture")
        self.assertEqual((await self.delete_take(take["take_id"],take["bag_name"])).status,200)
        self.assertEqual(self.store.task_status()["stats"]["next_take_id"],2)

    async def test_deleting_rejected_duplicate_start_preserves_previous_staging(self):
        first = self.store.reserve_take("named")
        bag = self.raw / first["recording_subdirectory"] / "named"
        staging = self.raw / "_staging" / "named"
        staging.mkdir(parents=True)
        (staging / ".recording_target.json").write_text(json.dumps({"output_subdirectory": bag.parent.name}))
        (staging / "data.mcap").write_bytes(b"unsaved")
        self.store.mark_recording(bag)
        self.store.complete_current({"output_path": str(bag), "merge_state": "error"})
        second = self.store.reserve_take("named")
        self.store.fail_start("staging already exists")
        self.assertEqual((await self.delete_take(second["take_id"], bag.name)).status, 200)
        self.assertEqual((staging / "data.mcap").read_bytes(), b"unsaved")

    async def test_single_delete_blocks_busy_capture_and_in_use_playback(self):
        first=self.record();second=self.record()
        current={"bag_name":"selected","state":"playing"}
        self.context.prepared_playback_manager=SimpleNamespace(status=lambda:current,stop=lambda:current.update(state="idle"))
        self.context.bag_library=SimpleNamespace(resolve=lambda name:first)
        self.assertEqual((await self.delete_take(1,first.name)).status,409)
        self.assertTrue(first.exists())
        self.assertEqual((await self.delete_take(2,second.name)).status,200)
        self.assertEqual(current["state"],"playing")
        self.manager.status=lambda:{"recording":True}
        self.assertEqual((await self.delete_take(1,first.name)).status,409)
        self.manager.status=lambda:{"recording":False}
        current["state"]="ready"
        self.assertEqual((await self.delete_take(1,first.name)).status,200)
        self.assertEqual(current["state"],"idle")

    async def test_single_delete_failure_is_visible_and_retryable(self):
        bag=self.record();meta=self.sessions / "builtin/takes/take_0001.json"
        with patch("insight_capture.runtime.take.shutil.rmtree",side_effect=OSError("fixture I/O error")):
            self.assertEqual((await self.delete_take(1,bag.name)).status,500)
        self.assertTrue(meta.exists());self.assertTrue(bag.exists())
        self.assertEqual((await self.delete_take(1,bag.name)).status,200)
        self.assertEqual(self.store.task_status()["stats"]["next_take_id"],2)

    async def test_single_cancelled_delete_keeps_the_admission_lock(self):
        bag=self.record();entered=threading.Event();finish=threading.Event();original=self.store.delete_take
        def slow(*args,**kwargs):entered.set();finish.wait(3);return original(*args,**kwargs)
        with patch.object(self.store,"delete_take",slow):
            request=asyncio.create_task(self.delete_take(1,bag.name))
            self.assertTrue(await asyncio.to_thread(entered.wait,2));request.cancel();await asyncio.sleep(.02)
            self.assertTrue(capture_transition_lock(self.context).locked());self.assertFalse(request.done())
            finish.set()
            with self.assertRaises(asyncio.CancelledError):await request
        self.assertFalse(capture_transition_lock(self.context).locked());self.assertFalse(bag.exists())

    async def test_single_delete_rejects_normalized_path_outside_storage(self):
        bag=self.record();meta=self.sessions / "builtin/takes/take_0001.json"
        outside=self.root / "outside" / bag.name;outside.mkdir(parents=True)
        (outside / "keep").write_text("keep")
        data=json.loads(meta.read_text());data["bag_path"]=str(self.raw / ".." / "outside" / bag.name);meta.write_text(json.dumps(data))
        self.assertEqual((await self.delete_take(1,bag.name)).status,409)
        self.assertTrue((outside / "keep").exists());self.assertTrue(meta.exists());self.assertTrue(bag.exists())

    def distributed_recording(self):
        take = self.store.reserve_take()
        bag = self.raw / "builtin" / take["bag_name"]
        sid = "a" * 32
        base = self.raw / "_distributed"
        base.mkdir()
        session = {
            "session_id": sid, "task_id": "builtin", "take_id": 1,
            "phase": "saved", "created_at_epoch_s": 1, "ego_url": "http://fixture",
            "output_path": str(bag), "jetson_path": str(base / (sid + "_jetson")),
            "ego_copy_path": str(base / (sid + "_ego")),
            "manifest_path": str(base / (sid + ".json")),
            "local_saved": True, "remote_saved": True,
        }
        for key in ("jetson_path", "ego_copy_path"):
            Path(session[key]).mkdir()
            Path(session[key], "data.mcap").write_bytes(b"synthetic original")
        distributed = {key: session[key] for key in (
            "session_id", "task_id", "take_id", "jetson_path")}
        self.store.mark_recording(bag, {"distributed": distributed})
        self.store.complete_current({"output_path": str(bag), "merge_state": "saved", "distributed": distributed})
        manager = DistributedRecordingManager.__new__(DistributedRecordingManager)
        manager.local = self.manager
        manager.local.is_recording = lambda: False
        manager._lock, manager._lifecycle = threading.RLock(), threading.Lock()
        manager._manifest_dirs, manager._scanned_roots = set(), set()
        manager._session = session
        manager._bypass, manager._clock, manager._last_error = False, {}, None
        manager.state_path = self.root / "distributed-recording.json"
        manager.ego = SimpleNamespace(base="http://fixture")
        manager._save()
        self.context.recording_manager = manager
        return bag, session, manager

    async def test_distributed_take_delete_removes_local_originals_and_merge_index(self):
        bag, session, manager = self.distributed_recording()
        other = self.raw / "_distributed" / ("b" * 32 + "_ego")
        other.mkdir()
        self.assertEqual(len(manager.saved_sessions()), 1)
        response = await self.delete_take(1, bag.name)
        self.assertEqual(response.status, 200, response.text)
        for key in ("jetson_path", "ego_copy_path", "manifest_path"):
            self.assertFalse(Path(session[key]).exists(), key)
        self.assertTrue(other.exists())
        self.assertEqual(manager.saved_sessions(), [])
        self.assertIsNone(manager.status()["distributed"]["session_id"])
        self.assertFalse(manager.state_path.exists())
        with self.assertRaises(ValueError):
            manager.start_merge(session["session_id"])

    async def test_manual_destination_survives_restart_and_can_merge_and_delete(self):
        nested = self.raw / "campaign" / "day 2"
        nested.mkdir(parents=True)
        with patch.object(self, "raw", nested):
            bag, session, manager = self.distributed_recording()
        self.manager.storage_browse_roots = lambda: [self.raw]
        self.manager.status = lambda: {"recording": False, "storage": {"active_path": str(self.raw)}}
        manager._manifest_dirs.clear()
        session["local_status"] = {"storage": {"active_path": str(nested)}, "staging_path": "/stale"}
        self.assertEqual(manager.status()["storage"]["active_path"], str(self.raw))
        self.assertIsNone(manager.status().get("staging_path"))
        sid = session["session_id"]
        self.assertEqual([item["session_id"] for item in manager.saved_sessions()], [sid])
        with patch("insight_capture.runtime.recording.distributed.os.walk",
                   side_effect=AssertionError("poll must not rescan storage")):
            self.assertEqual(len(manager.saved_sessions()), 1)
        with patch.object(manager, "_merge") as merge:
            manager.start_merge(sid)
            manager._worker.join(timeout=2)
            merge.assert_called_once()
        manager._update(phase="error")
        response = await self.delete_take(1, bag.name)
        self.assertEqual(response.status, 200, response.text)
        for key in ("jetson_path", "ego_copy_path", "manifest_path"):
            self.assertFalse(Path(session[key]).exists())
        self.assertEqual(manager.saved_sessions(), [])

    async def test_saved_unmerged_name_is_reserved_before_start(self):
        bag, session, manager = self.distributed_recording()
        self.assertFalse(bag.exists())
        self.manager.rosbag_root = self.raw
        self.manager._lock = threading.RLock()
        self.manager._refresh_recording_storage_unlocked = lambda: None
        manager.config = {"image_topics": ["/wrist"], "ego_topic_prefix": "/ego"}
        manager.distributed_preflight = lambda: None
        manager.ego.preflight = lambda: {"storage": {"media": {"token": "fixture"}}}
        manager.ego.task = lambda *args: self.fail("must reject a duplicate before changing the remote task")
        before = Path(session["manifest_path"]).read_bytes()
        with self.assertRaisesRegex(RuntimeError, "更换录制名称"):
            manager.start(["/wrist"], bag.name, output_subdirectory=bag.parent.name)
        self.assertEqual(Path(session["manifest_path"]).read_bytes(), before)
        self.assertEqual(manager.saved_sessions(), [session])

    async def test_local_recording_cannot_claim_unmerged_distributed_output(self):
        bag, session, _ = self.distributed_recording()
        local = RecordingManager({}, 0, self.raw, 1024, ["/wrist"])
        with self.assertRaisesRegex(RuntimeError, "更换录制名称"):
            local.start(["/wrist"], bag.name, output_subdirectory=bag.parent.name)
        self.assertFalse(bag.exists())
        self.assertTrue(Path(session["manifest_path"]).is_file())

    async def test_poll_tracks_new_destination_without_following_an_outside_link(self):
        outside = self.root / "external"
        outside.mkdir()
        with patch.object(self, "raw", outside):
            _, session, manager = self.distributed_recording()
        self.manager.storage_browse_roots = lambda: [self.raw]
        (self.raw / "link").symlink_to(outside, target_is_directory=True)
        self.assertEqual(manager.saved_sessions(), [])
        nested = self.raw / "new" / "_distributed"
        for key in ("jetson_path", "ego_copy_path", "manifest_path"):
            session[key] = str(nested / Path(session[key]).name)
        session["output_path"] = str(nested.parent / "task" / "bag")
        manager._save()
        self.assertEqual(manager.saved_sessions(), [session])

    async def test_retried_stop_after_merging_an_older_take_keeps_new_saved_take(self):
        _, session, manager = self.distributed_recording()
        self.manager.status = lambda: {"recording": False, "recording_mode": "capture"}
        latest = self.store.reserve_take()
        other_bag = self.raw / "builtin" / latest["bag_name"]
        other = {"output_path": str(other_bag), "merge_state": "saved", "distributed": {
            "session_id": "b" * 32, "task_id": "builtin", "take_id": 2,
        }}
        self.store.mark_recording(other_bag, other)
        self.store.complete_current(other)
        before = self.store._path(2).read_bytes()
        manager._update(phase="done", finished_at_epoch_s=5)
        self.store.complete_distributed(manager.status())
        response = await RecordingRoutes(self.context).stop_recording(
            expected_recording=(session["output_path"], "capture"))
        self.assertEqual(response.status, 200)
        self.assertEqual(self.store._path(2).read_bytes(), before)
        self.store.complete_distributed({**other, "merge_state": "done"})
        self.assertEqual(self.store.current()["state"], "complete")

    async def test_task_delete_removes_owned_staging_recovery_and_distributed_data(self):
        bag, session, manager = self.distributed_recording()
        staging = self.raw / "_staging" / bag.name
        staging.mkdir(parents=True)
        (staging / ".recording_target.json").write_text(json.dumps({"output_subdirectory": "builtin"}))
        recovered = bag.with_name(bag.name + "_recovered")
        recovered.mkdir(parents=True)
        archive = self.raw / "_staging" / ("." + bag.name + ".original")
        archive.mkdir()
        (recovered / "recording_manifest.json").write_text(json.dumps({
            "recovered": True, "bag_name": recovered.name, "recovery_source": str(archive)}))
        unrelated = self.raw / "_staging" / "other"
        unrelated.mkdir()
        response = await self.delete(count=1)
        self.assertEqual(response.status, 200, response.text)
        for path in (staging, archive, recovered, Path(session["manifest_path"]), Path(session["jetson_path"])):
            self.assertFalse(path.exists(), path)
        self.assertTrue(unrelated.exists())
        self.assertEqual(manager.saved_sessions(), [])

    async def test_distributed_identity_mismatch_preserves_all_data(self):
        bag, session, _ = self.distributed_recording()
        session["task_id"] = "other"
        Path(session["manifest_path"]).write_text(json.dumps(session))
        response = await self.delete_take(1, bag.name)
        self.assertEqual(response.status, 409, response.text)
        self.assertTrue((self.sessions / "builtin/takes/take_0001.json").exists())
        self.assertTrue(Path(session["jetson_path"]).exists())

    async def test_distributed_delete_rejects_symlinks_before_removing_any_data(self):
        bag, session, _ = self.distributed_recording()
        original = Path(session["ego_copy_path"])
        original.rename(original.with_name("keep"))
        original.symlink_to(self.root, target_is_directory=True)
        response = await self.delete_take(1, bag.name)
        self.assertEqual(response.status, 409, response.text)
        self.assertTrue(Path(session["jetson_path"]).exists())
        self.assertTrue(Path(session["manifest_path"]).exists())

    async def test_distributed_removal_failure_keeps_identity_and_can_retry(self):
        bag, session, manager = self.distributed_recording()
        with patch("insight_capture.runtime.take.shutil.rmtree", side_effect=OSError("fixture")):
            response = await self.delete(count=1)
        self.assertEqual(response.status, 500, response.text)
        self.assertEqual(len(manager.saved_sessions()), 1)
        self.assertTrue(manager.state_path.exists())
        self.assertTrue((self.sessions / "builtin/takes/take_0001.json").exists())
        self.assertEqual((await self.delete(count=1)).status, 200)

    async def test_distributed_staging_and_archive_are_owned_by_the_session(self):
        bag, session, _ = self.distributed_recording()
        jetson = Path(session["jetson_path"])
        staging = self.raw / "_staging" / jetson.name
        staging.mkdir(parents=True)
        (staging / ".recording_target.json").write_text(json.dumps({"output_subdirectory": "_distributed"}))
        archive = staging.with_name("." + jetson.name + ".original")
        archive.mkdir()
        recovered = jetson.with_name(jetson.name + "_recovered")
        recovered.mkdir()
        (recovered / "recording_manifest.json").write_text(json.dumps({
            "recovered": True, "bag_name": recovered.name, "recovery_source": str(archive)}))
        self.assertEqual((await self.delete_take(1, bag.name)).status, 200)
        for path in (staging, archive, recovered):
            self.assertFalse(path.exists(), path)

    async def test_task_delete_cleans_staging_without_take_metadata(self):
        staging = self.raw / "_staging" / "failed_start"
        staging.mkdir(parents=True)
        (staging / ".recording_target.json").write_text(json.dumps({"output_subdirectory": "builtin"}))
        self.assertEqual((await self.delete()).status, 200)
        self.assertFalse(staging.exists())

    async def test_direct_manager_merge_and_delete_use_same_lifecycle_guard(self):
        bag, session, manager = self.distributed_recording()
        with manager._lifecycle:
            response = await self.delete_take(1, bag.name)
        self.assertEqual(response.status, 409, response.text)
        self.assertTrue(Path(session["jetson_path"]).exists())

    async def test_merge_rejects_while_deletion_owns_shared_transition(self):
        called = []
        self.manager.start_merge = lambda sid: called.append(sid) or {}
        routes = RecordingRoutes(self.context)
        request = SimpleNamespace(can_read_body=True)
        async def body(): return {"session_id": "fixture"}
        request.json = body
        async with capture_transition_lock(self.context):
            with self.assertRaises(RuntimeError):
                await routes._handle_saved_recording_merge(request)
        self.assertEqual(called, [])

    async def test_cancelled_merge_admission_keeps_delete_blocked_until_worker_finishes(self):
        entered, finish = threading.Event(), threading.Event()
        def start_merge(sid):
            entered.set()
            finish.wait(3)
            return {}
        self.manager.start_merge = start_merge
        routes = RecordingRoutes(self.context)
        request = SimpleNamespace(can_read_body=True)
        async def body(): return {"session_id": "fixture"}
        request.json = body
        operation = asyncio.create_task(routes._handle_saved_recording_merge(request))
        try:
            self.assertTrue(await asyncio.to_thread(entered.wait, 2))
            operation.cancel()
            await asyncio.sleep(.02)
            self.assertTrue(capture_transition_lock(self.context).locked())
            self.assertEqual((await self.delete()).status, 409)
            self.assertFalse(operation.done())
        finally:
            finish.set()
            with self.assertRaises(asyncio.CancelledError):
                await operation
        self.assertFalse(capture_transition_lock(self.context).locked())
