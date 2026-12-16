"""RecordingRoutes HTTP handlers."""

from __future__ import annotations

import asyncio
import json
import shutil
import time

from aiohttp import web

from insight_capture.postprocess.bags.integrity import analyze_bag
from insight_capture.postprocess.bags import BagLibrary, list_rosbag_locations
from insight_capture.api.support import read_disk_space, read_json_body, read_system_load
from insight_capture.runtime.recording import (
    build_vio_calibration_topics,
    vio_calibration_raw_image_topics,
)

from insight_capture.api.context import DashboardContext, capture_transition_lock
from insight_capture.runtime.recording.storage import validate_recording_tree
from insight_capture.runtime.upgrade import recording_start_lock


class RecordingRoutes:
    def __init__(self, context: DashboardContext) -> None:
        self.context = context
        self._transition = capture_transition_lock(context)
        self._watchdog_stop = asyncio.Event()
        self._watchdog_task = None

    async def start_watchdog(self, _app) -> None:
        self._watchdog_stop.clear()
        self._watchdog_task = asyncio.create_task(self._watch_recorders())

    async def stop_watchdog(self, _app) -> None:
        self._watchdog_stop.set()
        if self._watchdog_task:
            # Let any in-progress finalization finish before app shutdown stops
            # the manager again. Cancelling to_thread would leave it running.
            await self._watchdog_task

    async def _finalize_failed_recorder(self) -> None:
        if self.busy:
            return
        failed = self._executor_failed
        status = await asyncio.to_thread(self.context.recording_manager.status)
        # Read the failure flag before the snapshot. New starts are refused once
        # it is set. An already admitted start, stop or save must finish first.
        if not status.get("recorder_failure") or status.get("merge_state") != "idle":
            if (failed and not self.busy and not status["recording"]
                    and status["merge_state"] not in {"finalizing", "merging"}):
                self.context.restart_requested.set()
            return
        # The identity is checked under the manager lock, so a late observer
        # cannot stop a newer Take after another caller finishes this one.
        await self.stop_recording(expected_recording=(
            status.get("output_path"), status.get("recording_mode")
        ))

    async def _watch_recorders(self) -> None:
        while not self._watchdog_stop.is_set():
            try:
                await self._finalize_failed_recorder()
            except Exception as exc:  # Retry independently of browser polling.
                self.context.node.get_logger().warning(f"Recorder monitoring: {exc}")
            try:
                await asyncio.wait_for(self._watchdog_stop.wait(), timeout=1.0)
            except asyncio.TimeoutError:
                pass

    @property
    def busy(self) -> bool:
        return self._transition.locked()

    def _bag_library(self) -> BagLibrary:
        library = getattr(self.context, "bag_library", None)
        if library is not None:
            return library
        manager = self.context.recording_manager
        return BagLibrary(manager.storage_browse_roots, lambda: manager.rosbag_root)

    async def _handle_recording_status(self, request: web.Request) -> web.Response:
        return web.json_response(await asyncio.to_thread(
            self._recording_status_snapshot, camera_topics=request.query.get("camera_topics") == "1",
        ))

    def _recording_status_snapshot(self, *, camera_topics=False) -> dict[str, object]:
        payload = self.context.recording_manager.status()
        payload["operation_in_progress"] = self.busy
        payload["executor_failed"] = self._executor_failed
        payload["upgrade_lock_supported"] = True
        monitor = getattr(self.context.recording_manager, "clock_monitor", None)
        payload["managed_camera_startup"] = bool(getattr(monitor, "config", {}).get("continuous_camera_clock"))
        playback = getattr(self.context, "prepared_playback_manager", None)
        payload["playback_state"] = playback.status()["state"] if playback is not None else None
        if camera_topics:
            inputs = self.context.node.camera_inputs
            payload["camera_topics"] = inputs.published_topics(with_types=True)
        payload["system_load"] = read_system_load()
        payload["disk_space"] = read_disk_space(self.context.recording_manager.rosbag_root)
        take_store = getattr(self.context, "take_store", None)
        payload["current_take"] = take_store.current() if take_store is not None else None
        payload["task_status"] = (
            take_store.task_status() if take_store is not None else {"active": True}
        )
        return payload

    async def _handle_recording_topics(self, _request: web.Request) -> web.Response:
        loop = asyncio.get_running_loop()
        catalog = await loop.run_in_executor(
            None,
            lambda: self.context.recording_manager.current_topic_catalog(refresh=True),
        )
        return web.json_response(catalog)

    async def _handle_recording_directories(self, request: web.Request) -> web.Response:
        path = str(request.query.get("path", "")).strip() or None
        return web.json_response(
            self.context.recording_manager.browse_recording_directories(path)
        )

    async def _handle_recording_directory_select(
        self, request: web.Request
    ) -> web.Response:
        payload = await read_json_body(request)
        path = str(payload.get("path", "")).strip()
        if not path:
            raise ValueError("Field 'path' is required.")
        return web.json_response(
            self.context.recording_manager.select_recording_root(path)
        )

    async def _handle_recording_start(self, request: web.Request) -> web.Response:
        payload = {}
        if request.can_read_body:
            try:
                payload = await request.json()
            except json.JSONDecodeError as exc:
                return web.json_response({"error": f"Invalid JSON body: {exc}"}, status=400)
        if payload is None:
            payload = {}
        if not isinstance(payload, dict):
            return web.json_response({"error": "Request body must be a JSON object."}, status=400)
        task_id = payload.get("task_id")
        if "task_id" in payload and (not isinstance(task_id, str) or not task_id.strip()):
            return web.json_response({
                "error": "Invalid task_id.",
                "message": "任务标识无效，请刷新后再开始录制。",
            }, status=400)
        topics = payload.get("topics")
        if "topics" in payload and not isinstance(topics, list):
            return web.json_response({"error": "Field 'topics' must be a list."}, status=400)
        bag_name = str(payload.get("bag_name", "")).strip() or None
        native_request = (
            request.remote in {"127.0.0.1", "::1"}
            and "Sec-Fetch-Mode" not in request.headers
        )
        return await self._start_with_preflight(
            topics=topics,
            bag_name=bag_name,
            expected_task_id=task_id,
            relaxed_preflight=(
                payload.get("native_relaxed_preflight") is True or native_request
            ),
        )

    async def _handle_recording_stop(self, request: web.Request) -> web.Response:
        payload = await read_json_body(request)
        if "output_path" not in payload and "recording_mode" not in payload:
            return await self.stop_recording()
        identity = (payload.get("output_path"), payload.get("recording_mode"))
        if any(not isinstance(value, str) or not value.strip() for value in identity):
            return web.json_response({
                "error": "Invalid recording identity.",
                "message": "录制标识无效，请刷新状态后再停止。",
            }, status=400)
        return await self.stop_recording(expected_recording=identity)

    async def stop_recording(self, **stop_arguments) -> web.Response:
        if self.busy:
            raise RuntimeError("A recording operation is still running.")

        async def stop():
            async with self._transition:
                return await self._stop_recording(**stop_arguments)

        operation = asyncio.create_task(stop())
        try:
            return await asyncio.shield(operation)
        except asyncio.CancelledError:
            await operation
            raise

    async def _stop_recording(self, **stop_arguments) -> web.Response:
        current = self.context.recording_manager.status()
        status = await asyncio.to_thread(self.context.recording_manager.stop, **stop_arguments)
        take_store = getattr(self.context, "take_store", None)
        take = (
            take_store.complete_current(status)
            if take_store is not None
            and not (status.get("recording") and status.get("merge_state") == "error")
            and current.get("recording_mode") != "vio_calibration"
            else None
        )
        return web.json_response({**status, "take": take})

    async def _handle_saved_recordings(self, _request: web.Request) -> web.Response:
        manager = self.context.recording_manager
        if not hasattr(manager, "saved_sessions"):
            return web.json_response({"enabled": False, "recordings": []})
        sessions = await asyncio.to_thread(manager.saved_sessions)
        status = manager.status()
        keys = ("session_id", "task_name", "take_id", "phase", "created_at_epoch_s", "output_path", "error")
        return web.json_response({
            "enabled": True, "busy": status["recording"] or status["merge_state"] in {"finalizing", "merging"},
            "recordings": [{key: session.get(key) for key in keys} for session in sessions],
        })

    async def _handle_saved_recording_merge(self, request: web.Request) -> web.Response:
        manager = self.context.recording_manager
        if not hasattr(manager, "start_merge"):
            raise ValueError("Distributed recording is not configured.")
        payload = await read_json_body(request)
        if self.busy:
            raise RuntimeError("A recording operation is still running.")

        def admit():
            with recording_start_lock():
                return manager.start_merge(payload.get("session_id"))

        async def start_merge():
            async with self._transition:
                self._require_executor()
                return await asyncio.to_thread(admit)

        admission = asyncio.create_task(start_merge())
        try:
            result = await asyncio.shield(admission)
        except asyncio.CancelledError:
            # A cancelled HTTP request must not release admission while its
            # thread can still publish a new merge session.
            await admission
            raise
        return web.json_response(result, status=202)

    @property
    def _executor_failed(self) -> bool:
        return getattr(getattr(self.context, "node", None), "executor_failed", False)

    def _require_executor(self):
        if self._executor_failed:
            raise RuntimeError("ROS 接入异常，请先保存当前录制，等待服务自动恢复。")

    async def _start_with_preflight(self, *, expected_task_id: str | None = None, **kwargs):
        self._require_executor()
        if self.busy:
            raise RuntimeError("A recording operation is still running.")
        async with self._transition:
            playback = getattr(self.context, "prepared_playback_manager", None)
            if playback is not None and playback.status().get("state") == "playing":
                return web.json_response({
                    "error": "playback_active",
                    "message": "请先结束回放并返回实时画面，再开始录制。",
                }, status=409)
            # A displayed task may predate another viewer's selection. Reject
            # under the transition lock before pausing preview or allocating a Take.
            if expected_task_id is not None:
                take_store = getattr(self.context, "take_store", None)
                current = take_store.task_status() if take_store is not None else {}
                if (not current.get("active")
                        or (current.get("task") or {}).get("task_id") != expected_task_id):
                    return web.json_response({
                        "error": "capture_task_changed",
                        "message": "采集任务已变更，请确认当前任务后再开始录制。",
                    }, status=409)
            # Hold through preflight, Take reservation, recorder startup and
            # status publication. The installer cannot stop this transition;
            # once it owns the exclusive lock, new starts cannot enter it.
            with recording_start_lock():
                start = asyncio.create_task(self._start_with_preview_paused(**kwargs))
                try:
                    return await asyncio.shield(start)
                except asyncio.CancelledError:
                    # Cancelling a request cannot cancel to_thread's recorder
                    # work. Retain both admission locks until it has finished.
                    while not start.done():
                        try:
                            await asyncio.shield(start)
                        except asyncio.CancelledError:
                            continue
                    start.result()
                    raise

    async def _start_with_preview_paused(self, **kwargs):
        gate = getattr(self.context.recording_manager, "preview_control", None)
        if gate is None:
            return await self._start_preflight_and_record(**kwargs)
        token = object()
        await asyncio.to_thread(gate.pause, token)
        try:
            return await self._start_preflight_and_record(**kwargs)
        finally:
            gate.resume(token)

    async def _start_preflight_and_record(
        self,
        *,
        topics,
        bag_name,
        preflight_mode: str = "capture",
        track_take: bool = True,
        relaxed_preflight: bool = False,
    ) -> web.Response:
        take_store = getattr(self.context, "take_store", None)
        if (
            track_take
            and take_store is not None
            and not take_store.task_status().get("active")
        ):
            return web.json_response(
                {
                    "error": "No capture task is active.",
                    "message": "当前没有数采任务，请先选择并启用数采任务。",
                },
                status=409,
            )
        preflight_service = getattr(self.context, "capture_preflight", None)
        if preflight_service is not None:
            report = await asyncio.to_thread(
                preflight_service.evaluate,
                topics,
                refresh_topics=True,
                mode=preflight_mode,
                require_global_pose=not relaxed_preflight,
            )
            if not report.get("ok"):
                message = preflight_service.message(report)
                return web.json_response(
                    {"error": "Recording preflight failed.", "message": message, "preflight": report},
                    status=422,
                )
        else:
            report = None
        if preflight_mode == "vio_calibration":
            probe = getattr(
                self.context.recording_manager, "probe_topic_payloads", None
            )
            if not callable(probe):
                return web.json_response(
                    {
                        "error": "Raw stereo payload check is unavailable.",
                        "message": "无法检查未校正双目图像，请检查数采服务。",
                    },
                    status=500,
                )
            payload_report = await asyncio.to_thread(
                probe, vio_calibration_raw_image_topics()
            )
            if report is not None:
                report["raw_image_payloads"] = payload_report
            if not payload_report.get("ok"):
                return web.json_response(
                    {
                        "error": "Raw stereo image payloads are missing.",
                        "message": "未校正双目图像没有数据，无法开始校准录制。",
                        "preflight": report,
                    },
                    status=422,
                )
        try:
            take = (
                take_store.reserve_take(
                    bag_name, trigger="web"
                )
                if track_take and take_store is not None
                else None
            )
        except RuntimeError as exc:
            task_active = bool(
                take_store is not None and take_store.task_status().get("active")
            )
            return web.json_response(
                {
                    "error": str(exc),
                    "message": (
                        "当前已有一条正在处理中。"
                        if task_active
                        else "当前没有数采任务，请先选择并启用数采任务。"
                    ),
                },
                status=409,
            )
        actual_name = take["bag_name"] if take is not None else bag_name
        try:
            start_arguments = {"topics": topics, "bag_name": actual_name,
                               "require_global_pose": not relaxed_preflight}
            if take is not None:
                start_arguments["task"] = take
                start_arguments["output_subdirectory"] = take["recording_subdirectory"]
            if preflight_mode != "capture":
                start_arguments["recording_mode"] = preflight_mode
            status = await asyncio.to_thread(
                self.context.recording_manager.start, **start_arguments
            )
            if track_take and take_store is not None:
                take = take_store.mark_recording(status.get("output_path"), recording_status=status)
        except Exception as exc:
            if track_take and take_store is not None:
                take_store.fail_start(exc)
            raise
        return web.json_response({
            **status,
            "trigger": "web",
            "recording_mode": preflight_mode,
            "preflight": report,
            "take": take,
        })

    async def _handle_vio_calibration_start(
        self, _request: web.Request
    ) -> web.Response:
        """Start the fixed 17-topic raw stereo VIO calibration recording."""

        current = self.context.recording_manager.status()
        if current.get("recording"):
            return web.json_response(
                {
                    "error": "Recording is already active.",
                    "recording": True,
                    "output_path": current.get("output_path"),
                },
                status=409,
            )
        return await self._start_with_preflight(
            topics=build_vio_calibration_topics(),
            bag_name=time.strftime("vio_calibration_%Y%m%d_%H%M%S"),
            preflight_mode="vio_calibration",
            track_take=False,
        )

    async def _handle_rosbag_list(self, request: web.Request) -> web.Response:
        scope = str(request.query.get("scope", "all")).strip().lower()
        if scope not in {"all", "current"}:
            return web.json_response({"error": "scope must be all or current"}, status=400)
        library = self._bag_library()
        loop = asyncio.get_event_loop()
        bags = await loop.run_in_executor(
            None,
            lambda: list_rosbag_locations(
                library.locations(scope), self.context.results_root
            ),
        )
        return web.json_response(
            {
                "type": "rosbag_list",
                "rosbag_root": str(self.context.recording_manager.rosbag_root),
                "scope": scope,
                "library_roots": [
                    str(path) for path in self.context.recording_manager.storage_browse_roots()
                ],
                "results_root": str(self.context.results_root),
                "bags": bags,
            }
        )

    async def _handle_rosbag_delete(self, request: web.Request) -> web.Response:
        bag_name = request.match_info.get("bag_name", "").strip()
        if not bag_name or "/" in bag_name or bag_name in (".", ".."):
            return web.json_response({"error": "Invalid bag name."}, status=400)

        def remove():
            bag_path = self._bag_library().resolve(bag_name)
            validate_recording_tree(bag_path)
            shutil.rmtree(bag_path)
            return {"bag_path": bag_path}

        async def delete():
            async with self._transition:
                playback = self.context.prepared_playback_manager
                current = playback.status()
                selected = current.get("bag_name") == bag_name
                if selected and current.get("state") in {"preparing", "playing"}:
                    return web.json_response(
                        {"error": "Stop playback before deleting this bag."}, status=409
                    )
                result = await asyncio.to_thread(
                    self.context.recording_manager.delete_saved_recordings, remove
                )
                bag_path = result["bag_path"]
                if selected and current.get("state") == "ready":
                    playback.stop()
                return web.json_response({"status": "deleted", "bag_name": bag_path.name})

        deletion = asyncio.create_task(delete())
        try:
            return await asyncio.shield(deletion)
        except asyncio.CancelledError:
            # Keep the transition until the filesystem worker finishes, even
            # when the requesting client disappears during removal.
            await deletion
            raise
        except FileNotFoundError:
            return web.json_response({"error": "Bag not found."}, status=404)
        except ValueError as exc:
            return web.json_response({"error": str(exc)}, status=400)

    async def _handle_integrity_run(self, request: web.Request) -> web.Response:
        payload = await read_json_body(request)
        bag_name = str(payload.get("bag_name", "")).strip()
        if not bag_name or bag_name in (".", ".."):
            return web.json_response({"error": "Invalid bag name."}, status=400)
        try:
            bag_path = await asyncio.to_thread(self._bag_library().resolve, bag_name)
        except FileNotFoundError:
            return web.json_response({"error": "Bag not found."}, status=404)
        except ValueError as exc:
            return web.json_response({"error": str(exc)}, status=400)
        try:
            # One MCAP pass checks source headers as well as counts. A recorder
            # clock alone cannot reveal unset or repeated source timestamps.
            report = await asyncio.to_thread(analyze_bag, bag_path, deep=True)
        except ValueError as exc:
            return web.json_response({"error": str(exc)}, status=422)
        await asyncio.to_thread(self._save_integrity_report, bag_path, report)
        return web.json_response({"type": "integrity_report", **report})

    def _save_integrity_report(self, bag_path, report) -> None:
        # Persisted next to scores/optimized so the bag catalog can surface a
        # per-bag integrity badge without re-scanning gigabytes per listing.
        bag_name = BagLibrary._id_for_path(bag_path)
        integrity_dir = self.context.results_root / "integrity"
        integrity_dir.mkdir(parents=True, exist_ok=True)
        (integrity_dir / f"{bag_name}.json").write_text(json.dumps(report, indent=2))

    async def _handle_scoring_run(self, request: web.Request) -> web.Response:
        if request.can_read_body:
            try:
                body = await request.json()
            except json.JSONDecodeError as exc:
                return web.json_response({"error": f"Invalid JSON: {exc}"}, status=400)
        else:
            body = {}
        if not isinstance(body, dict):
            body = {}
        bag_name = str(body.get("bag_name", "")).strip()
        if not bag_name:
            return web.json_response({"error": "bag_name is required"}, status=400)
        topic = str(body.get("topic", "")).strip()
        try:
            # Resolving a bag walks every storage root, so keep it off the event loop.
            started = await asyncio.to_thread(self.context.scoring_manager.run, bag_name, topic)
        except FileNotFoundError:
            return web.json_response({"error": "Bag not found."}, status=404)
        except ValueError as exc:
            return web.json_response({"error": str(exc)}, status=400)
        if not started:
            return web.json_response({"error": "A scoring job is already running."}, status=409)
        return web.json_response({"status": "started", "bag_name": bag_name})

    async def _handle_scoring_status(self, _request: web.Request) -> web.Response:
        return web.json_response(self.context.scoring_manager.status)
