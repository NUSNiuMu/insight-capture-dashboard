"""Coordinate wrist recording on Jetson and authoritative head recording on TF."""

from __future__ import annotations

from copy import deepcopy
import json
import os
from pathlib import Path
import threading
import time
import uuid

from .clock_sync import DEFAULT_CLOCK_BOUND_MS, measure_clocks
from .distributed_merge import file_hash, merge_session, write_json
from .ego_participant import EgoParticipant
from .storage import require_available_output, saved_recordings, valid_recording_subdirectory


TERMINAL = {"saved", "done", "error"}


class CameraClockNotReady(RuntimeError):
    def __init__(self, clocks):
        self.clocks = clocks
        names = [name for name, item in clocks["devices"].items() if not item["ok"]]
        super().__init__("设备校时检查失败：" + ("、".join(names) or "设备间偏差界限超过门槛"))


class DistributedRecordingManager:
    def __init__(self, local, config: dict, state_path: Path):
        self.local, self.config, self.state_path = local, config, state_path
        self.ego = EgoParticipant(config)
        self._lock = threading.RLock()
        self._lifecycle = threading.Lock()
        self._manifest_dirs = set()
        self._scanned_roots = set()
        self._callbacks = []
        self._finished_callbacks = []
        self._clock = {}
        self._last_clock_mono = 0.0
        self._baseline = None
        self._session = {}
        self._worker = None
        self._last_error = None
        self._bypass = False
        if state_path.exists():
            self._session = json.loads(state_path.read_text())
            if self._session.get("phase") not in TERMINAL:
                if self._session.get("ego_url") != self.ego.base:
                    raise RuntimeError("未完成的双端录制属于另一台 Ego，请先恢复原连接")
                self._session.update(stop_requested=True, phase="stop_pending", interrupted=True)
                self._save()
        self.local.add_recording_completed_callback(self._local_completed)
        self._closing = threading.Event()
        self._monitors = (
            threading.Thread(target=self._monitor, daemon=True, name="distributed-recording"),
            threading.Thread(target=self._monitor_idle_clocks, daemon=True, name="distributed-clock-display"),
        )
        for thread in self._monitors:
            thread.start()

    def close(self):
        # Don't block shutdown on a network probe or cancel a pending save.
        self._closing.set()
        self.local.close()

    def __getattr__(self, name):
        return getattr(self.local, name)

    @property
    def merge_state(self):
        return self.status()["merge_state"]

    def add_recording_completed_callback(self, callback):
        self._callbacks.append(callback)

    def add_session_finished_callback(self, callback):
        self._finished_callbacks.append(callback)

    def _local_completed(self, path):
        if not self._session or str(path) != self._session.get("jetson_path"):
            for callback in self._callbacks:
                callback(path)

    def _save(self):
        with self._lock:
            write_json(self.state_path, self._session)
            path = self._session.get("manifest_path")
            if path:
                write_json(Path(path), self._session)
                self._manifest_dirs.add(Path(path).parent)

    def _update(self, **values):
        with self._lock:
            self._session.update(values)
            self._save()

    def measure_camera_clocks(self, *, for_display=False):
        report = measure_clocks(self.config, include_usb_devices=for_display)
        with self._lock:
            if for_display and self._session.get("phase") not in TERMINAL | {None}:
                return report
            extra = (report.get("extra_usb_devices") if for_display
                     else self._clock.get("extra_usb_devices"))
            self._clock = {**report, "extra_usb_devices": extra or {}}
            if not for_display:
                self._last_clock_mono = time.monotonic()
        return report

    def distributed_preflight(self):
        if self._session and self._session.get("phase") not in TERMINAL:
            raise RuntimeError("上一条双端录制尚未保存，或正在手动合包，请先等待")
        remote = self.ego.preflight()
        clocks = self.measure_camera_clocks()
        if not clocks["ok"]:
            raise CameraClockNotReady(clocks)
        return {"ok": True, "clocks": clocks, "ego_storage": {k: remote["storage"].get(k) for k in ("path", "free_bytes", "mounted", "writable")}}

    def start(self, topics=None, bag_name=None, recording_mode="capture", output_subdirectory=None, task=None, require_global_pose=True):
        if recording_mode != "capture":
            if self._session and self._session.get("phase") not in TERMINAL:
                raise RuntimeError("上一条双端录制尚未结束")
            self._bypass = True
            return self.local.start(topics, bag_name, recording_mode, output_subdirectory, require_global_pose=require_global_pose)
        if not self._lifecycle.acquire(blocking=False):
            raise RuntimeError("双端录制正在启停，请稍候")
        try:
            if self.local.is_recording():
                raise RuntimeError("Recording is already running.")
            self._bypass = False
            self.distributed_preflight()
            task = task or {}
            task_name = task.get("task_name") or task.get("task") or output_subdirectory or "Ego capture"
            sid = uuid.uuid4().hex
            selected = self.local.default_topics if topics is None else list(topics)
            selected = [topic for topic in selected if not topic.startswith(self.config["ego_topic_prefix"])]
            required = [topic for topic in self.config["image_topics"] if not topic.startswith(self.config["ego_topic_prefix"])]
            if not all(topic in selected for topic in required):
                raise RuntimeError("双端录制必须包含左右腕部图像")
            missing = set(self.config.get("required_aux_topics", ())).difference(selected)
            if missing:
                raise RuntimeError("双端录制缺少 UQ2168 原始话题：" + ", ".join(sorted(missing)))
            # Resolve storage before assigning both participant paths to the same filesystem.
            with self.local._lock:
                self.local._refresh_recording_storage_unlocked()
            root = self.local.rosbag_root
            if output_subdirectory and not valid_recording_subdirectory(output_subdirectory):
                raise ValueError("Recording subdirectory must be a single safe task-set name.")
            name = bag_name or ("ego_capture_" + sid)
            if not name or any(c not in "-_" and not c.isalnum() for c in name):
                raise ValueError("Invalid distributed recording name")
            target = root / output_subdirectory / name if output_subdirectory else root / name
            require_available_output(root, target)
            remote = self.ego.preflight()
            task_id = self.ego.task(task_name, remote["storage"]["media"]["token"])
            with self._lock:
                self._session = {
                    "schema_version": 1, "session_id": sid, "phase": "starting",
                    "task_id": task.get("task_id") or output_subdirectory, "task_name": task_name,
                    "take_id": task.get("take_id"), "ego_url": self.ego.base,
                    "merge_video": {key: deepcopy(self.config[key]) for key in (
                        "image_topics", "image_rates", "max_video_header_gap_pct",
                        "required_aux_topics") if key in self.config},
                    "start_command": "dashboard_start_" + sid, "stop_command": "dashboard_stop_" + sid,
                    "created_at_epoch_s": time.time(), "stop_requested": False,
                    "require_global_pose": bool(require_global_pose),
                    "jetson_path": str(root / "_distributed" / (sid + "_jetson")),
                    "ego_copy_path": str(root / "_distributed" / (sid + "_ego")),
                    "output_path": str(target),
                    "manifest_path": str(root / "_distributed" / (sid + ".json")),
                    "clock_samples": [deepcopy(self._clock)], "clock_violations": [],
                    "local_saved": False, "remote_saved": False,
                }
                self._last_error = None
                self._baseline = (time.time(), time.monotonic())
                self._save()
            try:
                # Extra lead-in permits DDS warm-up and a complete head keyframe before action.
                self.local.start(selected, sid + "_jetson", "capture", "_distributed", require_global_pose=require_global_pose)
                self._update(jetson_path=self.local.output_path, local_started_at_epoch_s=time.time(), remote_start_attempted=True)
                try:
                    self.ego.request("/api/recording/start", {"command_id": self._session["start_command"], "session_id": sid, "task_id": task_id},
                                     headers={"X-Capture-Media": remote["storage"]["media"]["token"]})
                except OSError:
                    # The server may have accepted it. Resolve the original command, never create another.
                    pass
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    record = self.ego.lookup(self._session)
                    if record and record["status"] == "recording":
                        break
                    if record and record["status"] not in {"preparing", "recording"}:
                        raise RuntimeError("Ego 起录失败：" + record["status"])
                    time.sleep(0.2)
                else:
                    raise RuntimeError("Ego 起录确认超时")
                # At least one full GOP after the recording becomes active, before displaying ready.
                time.sleep(float(self.config.get("keyframe_lead_in_sec", 1.1)))
                clocks = self.measure_camera_clocks()
                self._session["clock_samples"].append(clocks)
                if not clocks["ok"]:
                    raise RuntimeError("起录过程中设备时钟检查失败")
                self._update(phase="recording", remote_recording_id=record["id"], remote_path=record["path"], ready_at_epoch_s=time.time())
            except Exception as exc:
                self._update(stop_requested=True, phase="stop_pending", start_error=str(exc), stopped_at_epoch_s=time.time())
                if self.local.is_recording():
                    self.local.stop()
                self._update(local_saved=Path(self._session["jetson_path"], "metadata.yaml").is_file())
                try:
                    self.ego.cancel(self._session)
                except Exception:
                    pass
                raise
            return self.status()
        finally:
            self._lifecycle.release()

    def stop(self, timeout_sec=30.0, *, expected_recording=None):
        if self._bypass:
            return self.local.stop(timeout_sec, expected_recording=expected_recording)
        with self._lifecycle:
            if expected_recording is not None and expected_recording != (
                self._session.get("output_path"), "capture"
            ):
                raise RuntimeError("采集已变化，停止请求未执行，请刷新状态。")
            if not self._session or self._session.get("phase") in TERMINAL:
                return self.local.stop(timeout_sec, expected_recording=expected_recording) if self.local.is_recording() else self.status()
            self._update(stop_requested=True, phase="stop_pending", stopped_at_epoch_s=time.time())
            # Request both stops concurrently; local finalization never waits for network recovery.
            def stop_ego():
                try:
                    self.ego.cancel(self._session)
                except Exception as exc:
                    self._last_error = str(exc)
            remote_thread = threading.Thread(target=stop_ego, daemon=True)
            remote_thread.start()
            if self.local.is_recording():
                result = self.local.stop(timeout_sec)
                self._update(local_saved=result.get("merge_state") == "done", local_error=result.get("merge_error"))
            remote_thread.join(timeout=self.ego.timeout * 2 + 1)
            clocks = self.measure_camera_clocks()
            self._record_clock(clocks)
            self._save()
            return self.status()

    def _record_clock(self, clocks):
        with self._lock:
            self._session.setdefault("clock_samples", []).append(clocks)
            wall, mono = self._baseline or (time.time(), time.monotonic())
            step_ms = abs((time.time() - wall) - (time.monotonic() - mono)) * 1000
            if not clocks["ok"] or step_ms > float(self.config.get("max_clock_bound_ms", DEFAULT_CLOCK_BOUND_MS)):
                self._session.setdefault("clock_violations", []).append({"at_epoch_s": time.time(), "reason": "clock check failed or Jetson clock step", "wall_monotonic_delta_ms": step_ms})
            self._save()

    def _finish(self):
        for callback in self._finished_callbacks:
            try:
                callback(self.status())
            except Exception as exc:
                self._last_error = str(exc)

    def _merge(self):
        self._lifecycle.acquire()
        try:
            output = Path(self._session["output_path"])
            if output.exists():
                published = json.loads((output / "distributed_session.json").read_text())
                report = json.loads((output / "time_alignment.json").read_text())
                if published.get("session_id") != self._session["session_id"] or report.get("session_id") != self._session["session_id"] or not (output / "metadata.yaml").is_file():
                    raise RuntimeError("已有输出不属于本次双端录制，拒绝覆盖")
                # Atomic publication may have completed immediately before a service crash.
                self._update(phase="done", alignment=report, finished_at_epoch_s=time.time(), error=None)
                self._finish()
                for callback in self._callbacks:
                    try:
                        callback(output)
                    except Exception as exc:
                        self._last_error = str(exc)
                return
            self._update(phase="copying")
            ego = Path(self._session["ego_copy_path"])
            verification = self.ego.download(self._session, ego)
            self._update(ego_copy_verification=verification, phase="merging")
            wrists = Path(self._session["jetson_path"])
            hashes = [{"name": path.name, "sha256": file_hash(path), "bytes": path.stat().st_size} for path in wrists.glob("*.mcap")]
            self._update(jetson_files=hashes)
            output.parent.mkdir(parents=True, exist_ok=True)
            video = self._session.get("merge_video")
            if video is None:
                # Takes from before automatic switching have their capture profile in the local bag.
                manifest_path = wrists / "recording_manifest.json"
                if manifest_path.is_file():
                    manifest = json.loads(manifest_path.read_text())
                    video = manifest.get("camera_configuration", {}).get("distributed_recording")
            report = merge_session(deepcopy(self._session), video or self.config, ego, wrists, output)
            self._update(phase="done", alignment=report, finished_at_epoch_s=time.time(), error=None)
            write_json(output / "distributed_session.json", deepcopy(self._session))
            self._last_error = None
            self._finish()
            for callback in self._callbacks:
                try:
                    callback(output)
                except Exception as exc:
                    self._last_error = str(exc)
        except Exception as exc:
            self._update(phase="error", error=str(exc))
            self._last_error = str(exc)
            self._finish()
        finally:
            self._lifecycle.release()

    def saved_sessions(self):
        roots = self.local.storage_browse_roots()
        # Discover historical manual destinations only once. New ones are
        # registered in _save. Do not hold the recorder lock during the walk.
        with self._lock:
            pending = set(roots) - self._scanned_roots
        for root in pending:
            if not root.is_dir():
                continue
            found = {root / "_distributed"}
            for parent, children, files in os.walk(root):
                if "_distributed" in children:
                    found.add(Path(parent) / "_distributed")
                children[:] = [] if "metadata.yaml" in files else [
                    name for name in children if not name.startswith(".")
                    and name not in {"_staging", "_distributed", "_outputs"}
                ]
            with self._lock:
                self._manifest_dirs.update(found)
                self._scanned_roots.add(root)
        with self._lock:
            directories = self._manifest_dirs.copy()
        sessions = {}
        for directory in directories:
            if any(directory.is_relative_to(root) for root in roots):
                for session in saved_recordings(directory):
                    sessions[session["session_id"]] = session
        return sorted(sessions.values(), key=lambda s: s["created_at_epoch_s"], reverse=True)

    def delete_saved_recordings(self, operation):
        # Serialize with direct manager callers and the background merge worker,
        # in addition to the HTTP capture transition lock.
        if not self._lifecycle.acquire(blocking=False):
            raise RuntimeError("录制或合包操作正在进行，不能删除。")
        try:
            if self.local.is_recording() or self._session.get("phase") not in TERMINAL | {None}:
                raise RuntimeError("请先结束录制或等待当前后处理完成")
            result = operation()
            with self._lock:
                if self._session.get("session_id") in result.get("distributed_session_ids", []):
                    self.state_path.unlink(missing_ok=True)
                    self._session = {}
                    self._last_error = None
            return result
        finally:
            self._lifecycle.release()

    def start_merge(self, session_id):
        with self._lifecycle:
            if self.local.is_recording() or self._session.get("phase") not in TERMINAL | {None}:
                raise RuntimeError("请先结束录制或等待当前后处理完成")
            session = next((s for s in self.saved_sessions() if s["session_id"] == session_id), None)
            if session is None or session["phase"] not in {"saved", "error"}:
                raise ValueError("请选择尚未合包的已保存录制")
            if session["ego_url"] != self.ego.base:
                raise RuntimeError("请连接保存该条数据的原 EgoHalo 设备")
            self._session = session
            self._bypass = False
            self._last_error = None
            self._update(phase="copying", error=None, merge_started_at_epoch_s=time.time())
            self._worker = threading.Thread(target=self._merge, daemon=True, name="distributed-merge")
            self._worker.start()
        return self.status()

    def _monitor_idle_clocks(self):
        interval = float(self.config.get("clock_sample_interval_sec", 5))
        while not self._closing.is_set():
            if not self._session or self._session.get("phase") in TERMINAL:
                try:
                    self.measure_camera_clocks(for_display=True)
                except Exception as exc:
                    with self._lock:
                        if self._session.get("phase") in TERMINAL | {None}:
                            self._clock = {"ok": False, "devices": {}, "error": str(exc)}
            self._closing.wait(interval)

    def _monitor(self):
        while True:
            if self._closing.wait(1):
                if self._session.get("phase") in TERMINAL | {None}:
                    return
                # The event remains set. Keep the normal polling interval
                # while a recording or its recovery still needs attention.
                time.sleep(1)
            if not self._session or self._session.get("phase") in TERMINAL or not self._lifecycle.acquire(blocking=False):
                continue
            try:
                phase = self._session["phase"]
                if phase in {"copying", "merging"}:
                    continue
                if phase == "recording":
                    if time.monotonic() - self._last_clock_mono >= float(self.config.get("clock_sample_interval_sec", 5)):
                        self._record_clock(self.measure_camera_clocks())
                    record = self.ego.lookup(self._session)
                    if not record or record["status"] != "recording" or not self.local.is_recording():
                        self._update(stop_requested=True, phase="stop_pending", start_error="某一端提前结束录制", stopped_at_epoch_s=time.time())
                    continue
                if self._session.get("stop_requested"):
                    if self.local.is_recording():
                        result = self.local.stop()
                        self._update(local_saved=result.get("merge_state") == "done", local_error=result.get("merge_error"))
                    record = self.ego.cancel(self._session)
                    if record and record["status"] == "complete":
                        self._update(remote_saved=True, remote_recording_id=record["id"], remote_path=record["path"])
                    elif record and record["status"] in {"error", "interrupted"}:
                        self._update(phase="error", error="Ego 录制保存失败：" + record["status"])
                        self._finish()
                        continue
                    elif record is None:
                        # Cancel acknowledgement makes a delayed original start impossible.
                        self._update(phase="error", error=self._session.get("start_error") or "Ego 未起录，双端原始文件保留")
                        self._finish()
                        continue
                    else:
                        continue
                    local_saved = Path(self._session["jetson_path"], "metadata.yaml").is_file()
                    staging = Path(self._session["jetson_path"]).parents[1] / "_staging" / Path(self._session["jetson_path"]).name
                    if not local_saved and self._session.get("interrupted") and staging.exists():
                        self._last_error = "等待 Jetson 中断录制恢复，Ego 原件已保存"
                        continue
                    self._update(local_saved=local_saved)
                    if not local_saved or self._session.get("local_error") or self._session.get("start_error"):
                        self._update(phase="error", error=self._session.get("local_error") or self._session.get("start_error") or "Jetson 原始文件尚未保存，请检查中断恢复")
                        self._finish()
                        continue
                    self._last_error = None
                    self._update(phase="saved", saved_at_epoch_s=time.time(), local_status=self.local.status())
                    self._finish()
            except Exception as exc:
                self._last_error = str(exc)
            finally:
                self._lifecycle.release()

    def is_recording(self):
        if self._bypass:
            return self.local.is_recording()
        return self.local.is_recording() or self._session.get("phase") in {"starting", "recording", "stop_pending"}

    def status(self):
        result = self.local.status()
        local_recording = result.get("recording", False)
        if self._bypass:
            return result
        with self._lock:
            session = deepcopy(self._session)
            phase = session.get("phase", "idle")
            active = phase in {"starting", "recording", "stop_pending"}
            if session:
                if not active:
                    # Storage can be switched after saving this session.
                    result.update({k: v for k, v in session.get("local_status", {}).items()
                                   if k not in {"storage", "staging_path"}})
                result.update(recording=active or local_recording, output_path=session["output_path"],
                              require_global_pose=session.get("require_global_pose", True),
                              merge_state="saved" if phase == "saved" else "done" if phase == "done" else "error" if phase == "error" else "merging" if phase in {"copying", "merging"} else "finalizing" if phase == "stop_pending" else "idle",
                              merge_error=session.get("error"))
                if phase == "done":
                    result["merge_timings"] = {
                        "method": "distributed_copy_merge",
                        "total_sec": round(session["finished_at_epoch_s"] - session.get("merge_started_at_epoch_s", session.get("stopped_at_epoch_s", session["finished_at_epoch_s"])), 3),
                    }
            clock = deepcopy(self._clock)
            if active:
                clock.pop("extra_usb_devices", None)
            result["distributed"] = {
                "enabled": True, "phase": phase, "session_id": session.get("session_id"),
                "task_id": session.get("task_id"), "take_id": session.get("take_id"),
                "ego_path": session.get("remote_path"), "jetson_path": session.get("jetson_path"),
                "local_saved": session.get("local_saved", False), "remote_saved": session.get("remote_saved", False),
                "clock": clock, "clock_violations": session.get("clock_violations", []),
                "quality_issues": session.get("alignment", {}).get("video_header_quality", {}).get("issues", []),
                "error": self._last_error or session.get("error"),
            }
        return result
