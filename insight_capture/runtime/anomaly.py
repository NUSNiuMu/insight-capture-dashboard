"""Sustained live-QC monitoring."""

from __future__ import annotations

import shutil
import threading
import time
from typing import Dict, Optional

from insight_capture.runtime.camera_health import evaluate_calibration_cameras


class ActiveQcMonitor:
    """Record only sustained faults; raw capture continues for forensics."""

    def __init__(self, node, recording_manager, take_store, config: Optional[Dict] = None) -> None:
        settings = dict(config or {})
        self.node = node
        self.recording_manager = recording_manager
        self.take_store = take_store
        self.sustain_sec = max(0.5, float(settings.get("sustain_sec", 3.0)))
        self.camera_stale_sec = max(0.5, float(settings.get("camera_stale_sec", 2.0)))
        self.minimum_free_gb = max(0.0, float(settings.get("minimum_free_gb", 2.0)))
        self._pending_since: Dict[str, float] = {}
        self._active: set[str] = set()
        self._frame_missing_seen: Dict[str, int] = {}
        self._recording_path = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True, name="active_capture_qc")
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        while not self._stop.wait(1.0):
            try:
                self.poll()
            except Exception as exc:  # noqa: BLE001 - QC must not affect recording
                logger = getattr(self.node, "get_logger", lambda: None)()
                if logger is not None:
                    logger.warning(f"active QC poll failed: {exc}")

    def _observe(
        self,
        code: str,
        present: bool,
        text: str,
        *,
        severity: str = "critical",
        affects_quality: bool = True,
        **details: object,
    ) -> None:
        now = time.monotonic()
        if not present:
            self._pending_since.pop(code, None)
            if code in self._active:
                self.take_store.add_anomaly({
                    "code": code,
                    "severity": "info",
                    "event": "resolved",
                    "affects_quality": affects_quality,
                    "details": details,
                })
                self._active.remove(code)
            return
        started = self._pending_since.setdefault(code, now)
        if code in self._active or now - started < self.sustain_sec:
            return
        anomaly = {
            "code": code,
            "severity": severity,
            "event": "started",
            "affects_quality": affects_quality,
            "message": text,
            "details": details,
        }
        self.take_store.add_anomaly(anomaly)
        self._active.add(code)

    def poll(self) -> None:
        if not self.recording_manager.is_recording():
            self._pending_since.clear()
            self._active.clear()
            self._frame_missing_seen.clear()
            self._recording_path = None
            return
        status = self.recording_manager.status()
        if status.get("output_path") != self._recording_path:
            # A new Take can begin between polls without an observed idle
            # state. Its warnings and sustain windows must start independently.
            self._pending_since.clear()
            self._active.clear()
            self._frame_missing_seen.clear()
            self._recording_path = status.get("output_path")
        clock_monitor = getattr(self.recording_manager, "clock_monitor", None)
        if clock_monitor is not None:
            clocks = clock_monitor.status()
            # Start/stop clock snapshots cannot describe an outage that
            # recovers within one Take. Preserve it without stopping capture;
            # a failed measurement means precision is unverified, not that
            # the recorded timestamps necessarily jumped.
            self._observe(
                "clock_sync", not clocks.get("ok", False),
                "NTP 校时测量未通过，同步精度待复检；录制继续。",
                severity="warning", clocks=clocks,
            )
        calibration_mode = status.get("recording_mode") == "vio_calibration"
        now = time.monotonic()
        if getattr(self.node, "executor_failed", False):
            # This reader can no longer provide evidence about the native writer.
            self._observe("ros_executor_failed", True,
                          "实时监测中断，请结束并保存本条后复检。服务将在保存后自动恢复。")
        elif calibration_mode:
            # Dashboard rectified streams are intentionally absent. The
            # calibration start route already proves all four raw image
            # payloads, so stale rectified callbacks are not a camera fault.
            for code in list(self._pending_since):
                if code.startswith(("camera_stale:", "localization:")):
                    self._pending_since.pop(code, None)
            self._active = {
                code
                for code in self._active
                if not code.startswith(("camera_stale:", "localization:"))
            }
        else:
            for camera in self.node.cameras:
                with self.node.camera_input_lock:
                    samples = list(self.node.camera_input_times.get(camera.name, []))
                age = None if not samples else now - samples[-1]
                self._observe(
                    f"camera_stale:{camera.name}",
                    age is None or age > self.camera_stale_sec,
                    f"{camera.label}图像中断，本条已记录异常。",
                    camera=camera.name,
                    age_sec=age,
                )

            if status.get("require_global_pose", True):
                mapping = self.node.build_mapping_payload()
                statuses = mapping.get("statuses") if isinstance(mapping, dict) else {}
                statuses = statuses if isinstance(statuses, dict) else {}
                wrists = (pose.name for pose in getattr(self.node, "poses", ())
                          if getattr(pose, "topic", "").startswith("/insight_global/")
                          and not getattr(pose, "visual_only", False))
                for name in ("insight9", *wrists):
                    mapping_status = (
                        statuses.get(name)
                        if isinstance(statuses.get(name), dict)
                        else {}
                    )
                    broken = (
                        not mapping_status.get("online")
                        or mapping_status.get("state") in {"error", "waiting_for_inference"}
                    )
                    if name != "insight9":
                        broken = broken or not mapping_status.get("localized")
                    self._observe(
                        f"localization:{name}", broken,
                        f"{name}定位异常，本条已标记复检。", service=name
                    )

            elif self.node.cameras:
                # Raw admission still requires device VIO; only global map
                # localization is optional. Reuse the same freshness evidence.
                health, _ = evaluate_calibration_cameras(self.node, self.camera_stale_sec, now=now)
                for name, camera in health.items():
                    self._observe(
                        f"vio_stale:{name}", not camera["vio_fresh"],
                        f"{name}设备 VIO 中断，本条已标记复检。", camera=name,
                    )

        bridge = getattr(self.node, "_recording_bridge", None)
        audit = bridge.snapshot_image_header_audit() if bridge is not None else {}
        if audit.get("recording_quality_authoritative") is True:
            current_topics = set()
            for topic, stat in (audit.get("topics") or {}).items():
                current_topics.add(topic)
                missing = int(stat.get("missing", 0))
                previous = self._frame_missing_seen.get(topic, 0)
                self._frame_missing_seen[topic] = missing
                self._observe(
                    f"frame_loss:{topic}", missing > previous,
                    "检测到持续丢帧，本条已标记复检。",
                    topic=topic,
                    missing=missing,
                    missing_delta=max(0, missing - previous),
                )
            self._frame_missing_seen = {
                topic: missing
                for topic, missing in self._frame_missing_seen.items()
                if topic in current_topics
            }
        else:
            # The Dashboard and native rosbag2 use separate DDS readers. A gap
            # here diagnoses Dashboard scheduling, not recorded-bag loss.
            self._frame_missing_seen.clear()
            for code in list(self._pending_since):
                if code.startswith("frame_loss:"):
                    self._pending_since.pop(code, None)
            self._active = {
                code for code in self._active if not code.startswith("frame_loss:")
            }

        storage = status.get("storage") or {}
        self._observe(
            "storage_fallback", bool(storage.get("using_fallback")),
            "当前正在使用备用存储。",
            severity="warning",
            affects_quality=False,
            reason=storage.get("fallback_reason"),
        )
        try:
            free = shutil.disk_usage(self.recording_manager.rosbag_root).free
        except OSError:
            free = 0
        self._observe(
            "storage_low", free < self.minimum_free_gb * 1024**3,
            "录制存储空间不足，请尽快停止采集。", free_bytes=free
        )
        output = "\n".join(status.get("recent_output") or []).lower()
        self._observe(
            "recorder_io", any(token in output for token in ("input/output error", "writer failure", "message loss")),
            "录制写入出现异常，本条已标记复检。",
        )
