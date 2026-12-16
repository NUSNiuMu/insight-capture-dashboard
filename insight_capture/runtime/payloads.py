"""Read-only pose, camera, and settings payload construction."""

from __future__ import annotations

import time
import os
from typing import Dict, Optional
from urllib.parse import quote

from insight_capture.core.localization_settings import load_gripper_mask_height_ratio
from insight_capture.runtime.diagnostics import input_snapshot

import numpy as np

from insight_capture.core.models import CameraFrame
from insight_capture.media.rate import observed_frame_rate


class PayloadBuilder:
    def __init__(self, owner) -> None:
        self.owner = owner
        self._trace_latency = os.environ.get("INSIGHT_LATENCY_TRACE") == "1"

    def build_pose_payload(
        self, trace_cursor: Optional[Dict[str, object]] = None
    ) -> Dict[str, object]:
        now = time.monotonic()
        poses = []
        cursor_sequences = {} if trace_cursor is None else trace_cursor.get("sequences", {})
        if not isinstance(cursor_sequences, dict):
            cursor_sequences = {}
        with self.owner.pose_lock:
            trace_generation = int(self.owner.trace_generation)
            cursor_generation = (
                -1 if trace_cursor is None else int(trace_cursor.get("generation", -1))
            )
            force_trace_snapshot = cursor_generation != trace_generation
            for pose in self.owner.poses:
                raw_sample = self.owner.latest_pose_sample.get(pose.name)
                visible = raw_sample is not None and (now - self.owner.last_pose_received_time[pose.name]) <= self.owner.pose_timeout_sec
                if raw_sample is None:
                    position = [0.0, 0.0, 0.0]
                    quaternion = [0.0, 0.0, 0.0, 1.0]
                else:
                    # Truncate visualization precision to keep broadcasts compact.
                    position = [round(float(value), 5) for value in raw_sample.position]
                    quaternion = [round(float(value), 5) for value in raw_sample.orientation_xyzw]
                raw_trace = list(self.owner.raw_traces[pose.name])
                trace_sequences = list(self.owner.raw_trace_sequences[pose.name])
                latest_trace_sequence = int(self.owner.trace_sequences[pose.name])
                first_trace_sequence = (
                    trace_sequences[0] if trace_sequences else latest_trace_sequence + 1
                )
                cursor_sequence = int(cursor_sequences.get(pose.name, -1))
                trace_mode = "delta"
                if (
                    force_trace_snapshot
                    or cursor_sequence < first_trace_sequence - 1
                    or cursor_sequence > latest_trace_sequence
                ):
                    trace_mode = "snapshot"
                    selected_trace = raw_trace
                    selected_sequences = trace_sequences
                else:
                    first_new_index = len(trace_sequences)
                    for index, sequence in enumerate(trace_sequences):
                        if sequence > cursor_sequence:
                            first_new_index = index
                            break
                    selected_trace = raw_trace[first_new_index:]
                    selected_sequences = trace_sequences[first_new_index:]
                if len(selected_trace) > 32:
                    trace_points = np.round(
                        np.asarray(selected_trace, dtype=np.float64), 4
                    ).tolist()
                else:
                    trace_points = [
                        [round(float(value), 4) for value in point]
                        for point in selected_trace
                    ]
                entry = {
                    "name": pose.name,
                    "role": pose.teleop_role,
                    "visible": visible,
                    "position": position,
                    "quaternion_xyzw": quaternion,
                    "trace_update": {
                        "mode": trace_mode,
                        "generation": trace_generation,
                        "from_seq": (
                            int(selected_sequences[0])
                            if selected_sequences
                            else latest_trace_sequence + 1
                        ),
                        "to_seq": latest_trace_sequence,
                        "drop_before_seq": int(first_trace_sequence),
                        "points": trace_points,
                    },
                    "avatar_model": pose.avatar_model,
                    "avatar_scale": pose.avatar_scale,
                    "avatar_rotation_deg_xyz": [
                        float(value) for value in pose.avatar_rotation_deg_xyz
                    ],
                    "avatar_offset_xyz": [
                        float(value) for value in pose.avatar_offset_xyz
                    ],
                }
                if self._trace_latency:
                    entry["latency_trace"] = {
                        "source_stamp_ns": self.owner.last_pose_source_stamp.get(pose.name, 0),
                        "received_ns": int(self.owner.last_pose_received_time[pose.name] * 1e9),
                    }
                anchors = getattr(self.owner, "trace_anchors", {}).get(pose.name)
                if anchors and not self.owner._playback_mode:
                    # A match may finish after its pose delta was sent.
                    marked, separate = [], []
                    for seq, point in anchors.marks.values():
                        if seq < first_trace_sequence:
                            continue
                        if point is None:
                            marked.append(seq)
                        elif point:
                            separate.append([seq, [round(x, 4) for x in point]])
                    if marked:
                        entry["reference_seqs"] = marked
                    if separate:
                        entry["unpaired_references"] = separate
                poses.append(entry)
            # Raw SDK motion is visualization data in each device's own frame.
            # It never replaces the common-map poses above or any ROS output.
            local_vio = [
                {"name": name, "coordinate_frame": "local_vio", "position": sample["position"],
                 "quaternion_xyzw": sample["quaternion_xyzw"],
                 "stamp_ns": sample["stamp_ns"], "generation": sample["generation"],
                 "available": now - sample["received"] <= self.owner.pose_timeout_sec}
                for name, sample in self.owner.local_vio_samples.items() if sample
            ]
        return {
            "type": "pose_update",
            "display_fps_limit": self.owner.display_fps_limit,
            "trace_capacity": self.owner.max_points,
            "trace_generation": trace_generation,
            "poses": poses,
            "local_vio": local_vio,
        }

    def build_camera_payload(self) -> Dict[str, object]:
        now = time.monotonic()
        inputs = input_snapshot(self.owner, now)
        cameras = []
        native_preview = getattr(self.owner, "native_preview", None)
        with self.owner._webrtc_metrics_lock:
            main_metrics = {
                name: dict(metrics)
                for name, metrics in self.owner._webrtc_main_metrics.items()
            }
            worker_stats = {
                name: dict(metrics)
                for name, metrics in self.owner._webrtc_worker_stats.items()
                if isinstance(metrics, dict)
            }
            browser_stats = {
                name: dict(metrics)
                for name, metrics in self.owner._webrtc_browser_stats.items()
                if isinstance(metrics, dict)
            }
        with self.owner.camera_frame_lock:
            for camera in self.owner.cameras:
                frame = self.owner.latest_camera_frames.get(camera.name)
                evidence = inputs[camera.name]
                input_fps = evidence["input_fps"]
                frame_times = list(self.owner.camera_frame_times.get(camera.name, []))
                fps = observed_frame_rate(frame_times, now)
                stale = evidence["image_state"] != "receiving"
                liveness_age = evidence["native_vio_age_sec"]
                browser = browser_stats.get(camera.name, {})
                browser_age_sec = now - float(
                    browser.pop("updated_monotonic", 0.0)
                )
                if browser_age_sec > 5.0:
                    browser = {}
                elif browser:
                    browser["age_sec"] = max(0.0, browser_age_sec)
                cameras.append(
                    {
                        "name": camera.name,
                        **evidence,
                        "native_preview_available": (
                            native_preview is not None and camera.name in native_preview.specs
                        ),
                        "native_preview": (
                            native_preview.status(camera.name) if native_preview is not None else {}
                        ),
                        "label": camera.label,
                        "device_name": camera.device_name or camera.name,
                        "encoding": camera.topic_type,
                        "topic": camera.topic,
                        "visible": not stale,
                        "stale": stale,
                        "native_vio_fresh": (
                            liveness_age is not None
                            and liveness_age <= self.owner.camera_stale_timeout_sec
                        ),
                        "fps": fps,
                        "webrtc_stats": {
                            "input_fps": input_fps,
                            "processed_fps": fps,
                            "main": main_metrics.get(camera.name, {}),
                            "worker": worker_stats.get(camera.name, {}),
                            "browser": browser,
                        },
                        "width": camera.width if frame is None else frame.width,
                        "height": camera.height if frame is None else frame.height,
                        "source_width": camera.width,
                        "uq2168": getattr(camera, "uq2168", False),
                        "source_height": camera.height,
                        "version": 0 if frame is None else frame.version,
                        "frame_url": "" if camera.topic_type == "h264" else f"/api/cameras/{quote(camera.name, safe='')}/frame",
                        "webrtc_available": self.owner._webrtc_available_cached,
                        "webrtc_port": self.owner.webrtc_port,
                        "rotation_deg": camera.rotation_deg,
                        "row": camera.row,
                        "column": camera.column,
                    }
                )
        return {
            "type": "camera_update",
            "runtime": self.owner.preview_status(),
            "cameras": cameras,
        }

    def latest_camera_frame(self, camera_name: str) -> Optional[CameraFrame]:
        with self.owner.camera_frame_lock:
            return self.owner.latest_camera_frames.get(camera_name)

    def model_asset_url(self, avatar_model: Optional[str]) -> Optional[str]:
        if not avatar_model:
            return None
        asset_path = (self.owner.project_root / avatar_model).resolve()
        try:
            version = asset_path.stat().st_mtime_ns
        except OSError:
            version = 0
        return f"/asset?path={quote(avatar_model, safe='')}&v={version}"

    def build_settings_payload(self) -> Dict[str, object]:
        return {
            "poses": [{"name": pose.name, "role": pose.teleop_role} for pose in self.owner.poses],
            "insight3_gripper_mask_height_ratio": load_gripper_mask_height_ratio(
                self.owner.runtime_config_path
            ),
        }
