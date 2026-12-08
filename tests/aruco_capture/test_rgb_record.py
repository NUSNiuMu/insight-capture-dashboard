import heapq
import unittest

import numpy as np

from insight_capture.aruco_capture.capture import NearestToHead
from insight_capture.aruco_capture.dataset import nearest

TOLERANCE = 0.010


def simulate(seconds=20.0, seed=0, head_gap=None, camera_gap=None):
    """Head frames at 30 fps (arrival time), four USB cameras at 60 fps each
    with its own phase (V4L2 capture time, delivered 3-25 ms later, in order), fed to a
    NearestToHead in the writer's order: by when each sample was queued."""
    rng = np.random.default_rng(seed)
    events = []  # (queued at, order, kind, name, t)
    heads = np.arange(0.1, seconds, 1 / 30) + rng.normal(0, 0.002, int(np.ceil((seconds - 0.1) * 30)))
    heads = np.sort(heads)
    if head_gap:
        heads = heads[(heads < head_gap[0]) | (heads > head_gap[1])]
    for i, h in enumerate(heads):
        events.append((h, len(events), "head", "head", h))
    cameras = {}
    for name in ("rgb_left_up", "rgb_left_down", "rgb_right_up", "rgb_right_down"):
        times = np.arange(rng.uniform(0, 1 / 60), seconds, 1 / 60) + rng.normal(0, 0.0005, 1)
        if camera_gap and name == "rgb_left_up":
            times = times[(times < camera_gap[0]) | (times > camera_gap[1])]
        cameras[name] = times
        arrived = 0.0
        for t in times:
            # One pipe per camera: frames arrive in the order they were taken.
            arrived = max(arrived, t + rng.uniform(0.003, 0.025))
            events.append((arrived, len(events), "camera", name, t))
    heapq.heapify(events)
    pick, written = NearestToHead(), {name: [] for name in cameras}
    while events:
        _, _, kind, name, t = heapq.heappop(events)
        out = pick.head(t) if kind == "head" else pick.frame(name, t, ("stamp", t))
        for camera, seconds_, item in out:
            written[camera].append(seconds_)
    for camera, seconds_, item in pick.flush():
        written[camera].append(seconds_)
    return heads, cameras, {name: np.array(sorted(v)) for name, v in written.items()}


class NearestToHeadTests(unittest.TestCase):
    def test_keeps_exactly_the_frames_the_export_matches(self):
        heads, cameras, written = simulate()
        for name, times in cameras.items():
            index, valid = nearest(times, heads, TOLERANCE, unique=True)
            wanted = set(times[index[valid]])
            # Every frame the export would use from the full 60 fps stream is
            # written, and (nearly) nothing else: about half of the frames.
            self.assertTrue(wanted <= set(written[name]), name)
            self.assertLessEqual(len(written[name]), len(heads))
            self.assertLess(len(written[name]), 0.55 * len(times))
            # Exporting the thinned stream matches every head frame again.
            kept_index, kept_valid = nearest(written[name], heads, TOLERANCE, unique=True)
            self.assertEqual(kept_valid.sum(), valid.sum())
            self.assertGreater(kept_valid.mean(), 0.99)

    def test_a_frame_is_written_once(self):
        _, _, written = simulate(seed=3)
        for name, times in written.items():
            self.assertEqual(len(times), len(set(times)), name)

    def test_head_dropout_writes_nothing_and_keeps_memory_bounded(self):
        heads, cameras, written = simulate(seed=1, head_gap=(5.0, 8.0))
        for name, times in written.items():
            self.assertFalse(((times > 5.05) & (times < 7.95)).any(), name)
        pick = NearestToHead()
        for i in range(600):  # 10 s of one camera, no head frames at all
            pick.frame("rgb_left_up", i / 60, None)
        self.assertLessEqual(len(pick.cameras["rgb_left_up"]["frames"]), 62)

    def test_camera_dropout_does_not_write_stale_frames(self):
        heads, cameras, written = simulate(seed=2, camera_gap=(5.0, 6.0))
        times = written["rgb_left_up"]
        self.assertFalse(((times > 5.0) & (times < 6.0)).any())
        index, valid = nearest(times, heads, TOLERANCE, unique=True)
        inside = (heads > 5.01) & (heads < 5.99)
        self.assertFalse(valid[inside].any())
        self.assertGreater(valid[~inside].mean(), 0.99)

    def test_stop_resolves_the_last_head_frames(self):
        pick = NearestToHead()
        pick.frame("cam", 0.990, "a")
        self.assertEqual(pick.head(1.000), [])  # no frame after it yet
        pick.frame("cam", 0.998, "b")
        self.assertEqual(pick.flush(), [("cam", 0.998, "b")])

    def test_late_frames_before_the_head_still_count(self):
        # Head at 1.000 written first; the camera's frames around it come later.
        pick = NearestToHead()
        pick.frame("cam", 0.980, "x")
        self.assertEqual(pick.head(1.000), [])
        self.assertEqual(pick.frame("cam", 0.996, "near"), [])
        self.assertEqual(pick.frame("cam", 1.0127, "after"), [("cam", 0.996, "near")])


if __name__ == "__main__":
    unittest.main()


class BoardRecorderTests(unittest.TestCase):
    """The RDK X5 recorder (edge_agent.Recorder) keeps the same fisheye frames."""

    def record(self, rgb_record, seconds=3.0, head_fps=20):
        import sqlite3
        import tempfile
        import time
        from pathlib import Path

        from insight_capture.aruco_capture import edge_agent

        class Store:
            config = {"rgb_record": rgb_record}

        class Edge:
            store = Store()

            def recording_problem(self):
                return None

            def session_meta(self, started_by):
                return {"config": self.store.config, "status": "recording"}

            def record_changed(self):
                pass

            def reconfigure(self):
                pass

        rng = np.random.default_rng(4)
        with tempfile.TemporaryDirectory() as tmp:
            recorder = edge_agent.Recorder(Edge(), tmp, 0, 0)
            name = recorder.start("test", "board")
            t0 = recorder.active["started_t"]
            # Fisheye frames reach the recorder 10 ms after they were taken,
            # head frames as they arrive.
            heads = t0 + 0.05 + np.arange(0, seconds, 1 / head_fps)
            events = [(h, "head", h) for h in heads]
            cameras = {}
            for camera in ("rgb_left_up", "rgb_right_up"):
                times = t0 + 0.001 + rng.uniform(0, 1 / 60) + np.arange(0, seconds + 0.1, 1 / 60)
                cameras[camera] = times - t0
                events += [(t + 0.01, camera, t) for t in times]
            for _, kind, t in sorted(events):
                if kind == "head":   # not a real image: its encoding fails, the pick stands
                    recorder.add_image("head", {}, b"", t, int(t * 1e9))
                else:
                    recorder.add_camera(kind, t, int(t * 1e9), b"jpeg")
            time.sleep(0.01)
            recorder.stop()
            db = sqlite3.connect(Path(tmp) / name / "capture.sqlite3")
            written = {
                camera: np.array([r[0] for r in db.execute(
                    "SELECT t FROM samples WHERE kind='image' AND name=? ORDER BY t", (camera,))])
                for camera in cameras
            }
            db.close()
        return heads - t0, cameras, written

    def test_head_mode_keeps_the_frame_nearest_each_head_frame(self):
        heads, cameras, written = self.record("head")
        for camera, times in cameras.items():
            index, valid = nearest(times, heads, TOLERANCE, unique=True)
            np.testing.assert_allclose(written[camera], times[index[valid]], atol=1e-9)
            self.assertEqual(valid.sum(), len(heads))   # a third of the 60 fps frames, all matched

    def test_all_mode_keeps_every_frame(self):
        heads, cameras, written = self.record("all")
        for camera, times in cameras.items():
            np.testing.assert_allclose(written[camera], times, atol=1e-9)
