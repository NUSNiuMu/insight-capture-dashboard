"""Which USB camera frames a recording keeps: per camera, only the frame
nearest in time to each head frame (capture.json "rgb_record": "head", the
default) instead of every frame ("all").

Standard library only: the capture host (capture.py) and the RDK X5 board's
recorder (edge_agent.py) both use it.
"""

import bisect
import threading
from collections import deque

MODES = ("head", "all")


def mode(config):
    """The config's rgb_record, checked."""
    value = config.get("rgb_record", "head")
    if value not in MODES:
        raise ValueError('rgb_record 只能是 "head" 或 "all"')
    return value


class NearestToHead:
    """Per USB camera, the frame nearest in time to each head frame.

    The DECXIN cameras only run 1280x720 MJPEG at 60 fps; the head runs at 30
    (Insight9 on the capture host) or 20 (on the RDK X5 board). The export
    matches every head frame to the nearest frame of each camera within
    sync_tolerance_ms, and the cameras are not synchronised with the head: at
    60 fps the nearest frame is at most 8.3 ms away, at 30 (every other frame,
    whichever the camera's phase gives) up to 16.7 ms. So the cameras keep
    running at 60 and only the frame the export would take is written: half
    of them with a 30 fps head, a third with a 20 fps one.

    Camera frames carry their V4L2 capture time, head frames their arrival
    time, same monotonic clock. A head frame is resolved for a camera once
    that camera has a frame at or after it: the nearest is then that frame or
    the one before (each camera's frames come in time order). Head frames
    come in time order too, so a frame whose successor is at or before the
    last head resolved can no longer be the nearest to anything and is
    dropped; a head frame given late (behind camera frames taken after it) is
    still resolved against the frames kept, up to keep_s back.

    head() and frame() return the frames to write now, [(name, t, item)];
    flush() at stop resolves the head frames still waiting on a later frame.
    A frame is written once at most, and not when it is more than max_gap_s
    from the head frame (a camera that had stopped)."""

    def __init__(self, keep_s=1.0, max_gap_s=0.1):
        self.keep_s = keep_s
        self.max_gap_s = max_gap_s
        self.heads = deque()  # head frame times, ascending
        self.cameras = {}  # name -> {"frames": deque[(t, item)], "done": t, "written": t}

    def head(self, t):
        if self.heads and t < self.heads[-1]:
            bisect.insort(self.heads, t)
        else:
            self.heads.append(t)
        while self.heads and self.heads[0] < t - self.keep_s:
            self.heads.popleft()
        out = []
        for name in self.cameras:
            out += self._resolve(name)
        return out

    def frame(self, name, t, item):
        camera = self.cameras.get(name)
        if camera is None:
            camera = self.cameras[name] = {"frames": deque(), "done": float("-inf"), "written": None}
        camera["frames"].append((t, item))
        out = self._resolve(name)
        frames = camera["frames"]
        # A head that has stopped coming must not keep frames piling up.
        while len(frames) > 1 and frames[0][0] < t - self.keep_s:
            frames.popleft()
        return out

    def flush(self):
        out = []
        for name in self.cameras:
            out += self._resolve(name, final=True)
        self.heads.clear()
        self.cameras.clear()
        return out

    def _resolve(self, name, final=False):
        camera = self.cameras[name]
        frames, out = camera["frames"], []
        for h in [h for h in self.heads if h > camera["done"]]:
            after = next((i for i, (t, _) in enumerate(frames) if t >= h), None)
            if after is None and not (final and frames):
                break
            candidates = (
                [len(frames) - 1] if after is None else [after] + ([after - 1] if after else [])
            )
            best = min(candidates, key=lambda i: abs(frames[i][0] - h))
            t, item = frames[best]
            if abs(t - h) <= self.max_gap_s and t != camera["written"]:
                out.append((name, t, item))
                camera["written"] = t
            camera["done"] = h
        while len(frames) > 1 and frames[1][0] <= camera["done"]:
            frames.popleft()
        return out



class SharedNearestToHead(NearestToHead):
    """NearestToHead for several threads: the board's ROS thread gives the
    head frames, one thread per camera the camera frames."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.lock = threading.Lock()

    def head(self, t):
        with self.lock:
            return super().head(t)

    def frame(self, name, t, item):
        with self.lock:
            return super().frame(name, t, item)

    def flush(self):
        with self.lock:
            return super().flush()
