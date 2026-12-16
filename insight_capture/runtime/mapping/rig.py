"""Bounded multi-view input scheduling and calibration identities."""

import hashlib
import json
import queue
import threading
import time

import numpy as np


def calibration_identity(infos, transforms):
    """Identify geometry independently of message timestamps or quaternion sign."""
    payload = []
    for info in infos:
        payload.append([info.header.frame_id, int(info.width), int(info.height),
                        info.distortion_model, *np.round(info.k, 10), *np.round(info.d, 10)])
    for transform in transforms:
        matrix = np.asarray(transform, dtype=float).reshape(4, 4)
        if not np.isfinite(matrix).all():
            raise ValueError("Rig transforms must be finite")
        payload.append(np.round(matrix, 10).tolist())
    return hashlib.sha256(json.dumps(payload, separators=(",", ":")).encode()).hexdigest()[:16]


class LatestViewQueue:
    """Keep one item per view. Alternate a busy primary with round-robin peers."""

    def __init__(self, names, *, primary=None):
        self.names = tuple(names)
        if not self.names or len(set(self.names)) != len(self.names):
            raise ValueError("Rig view names must be unique and nonempty")
        if primary is not None and primary not in self.names:
            raise ValueError("Primary view must be a configured rig view")
        self.primary = primary
        self.last = None
        self.pending = {}
        self.cursor = 0
        self.stopped = False
        self.condition = threading.Condition()

    def put_nowait(self, value):
        with self.condition:
            if value is None:
                self.stopped = True
            else:
                if value.view not in self.names:
                    raise ValueError("Unknown rig view")
                self.pending[value.view] = value
            self.condition.notify()

    def get(self, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        with self.condition:
            while not self.pending and not self.stopped:
                remaining = None if deadline is None else deadline - time.monotonic()
                if remaining is not None and remaining <= 0:
                    raise queue.Empty
                self.condition.wait(remaining)
            if self.stopped:
                return None
            if self.primary in self.pending and (self.last != self.primary or len(self.pending) == 1):
                self.last = self.primary
                return self.pending.pop(self.primary)
            for offset in range(len(self.names)):
                index = (self.cursor + offset) % len(self.names)
                name = self.names[index]
                if name != self.primary and name in self.pending:
                    self.last = name
                    self.cursor = (index + 1) % len(self.names)
                    return self.pending.pop(name)
            raise queue.Empty

    def get_nowait(self):
        return self.get(timeout=0)

    def peek(self, name):
        """Inspect the newest frame without advancing the normal queue order."""
        with self.condition:
            return None if self.stopped else self.pending.get(name)

    def discard(self, item):
        """A producer may have replaced this frame while it was being checked."""
        with self.condition:
            if self.pending.get(item.view) is item:
                del self.pending[item.view]

    def clear(self):
        with self.condition:
            self.pending.clear()
            self.cursor = 0
            self.last = None


def stereo_views(config):
    """Validate configured overlapping stereo pairs."""
    views = config.get("mapping", {}).get("stereo_views", [])
    if not views:
        return []
    if views[0].get("name") != "front":
        raise ValueError("The primary rig view must be named front")
    streams = {s["name"]: s for c in config["cameras"] for s in c.get("dashboard_streams", [])}
    names = set()
    required = {"name", "left_source", "right_source", "left_image_topic", "right_image_topic",
                "left_info_topic", "right_info_topic", "left_frame", "right_frame"}
    for view in views:
        if required - view.keys():
            raise ValueError(f"Incomplete stereo view: {sorted(required - view.keys())}")
        name = view["name"]
        if not isinstance(name, str) or not name or not name.replace("_", "").isalnum() or name in names:
            raise ValueError("Invalid or duplicate stereo view name")
        names.add(name)
        if view.get("reference_eye", "left") not in ("left", "right"):
            raise ValueError("Invalid reference eye")
        if view["left_source"] == view["right_source"]:
            raise ValueError("Stereo view needs two different sources")
        for side in ("left", "right"):
            if view[side + "_source"] not in streams:
                raise ValueError("Stereo view references an unknown source")
            if streams[view[side + "_source"]].get("type") != "h264":
                raise ValueError("Ego rig sources must be H.264")
    topics = [view[side + suffix] for view in views for side in ("left", "right")
              for suffix in ("_image_topic", "_info_topic")]
    frames = [view[side + "_frame"] for view in views for side in ("left", "right")]
    if len(set(topics)) != len(topics) or len(set(frames)) != len(frames):
        raise ValueError("Rig output topics and frames must be unique")
    return views
