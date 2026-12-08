import asyncio
import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer

from insight_capture.aruco_capture import profiles
from insight_capture.aruco_capture.app import create_app
from insight_capture.aruco_capture.capture import Capture

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config/devices/x86-aruco/capture.json"


def capture_in(mode, config=CONFIG):
    """A Capture whose page last chose ``mode`` (None: never chosen)."""
    folder = tempfile.mkdtemp()
    if mode:
        (Path(folder) / "_record_mode.json").write_text(json.dumps({"mode": mode}))
    capture = Capture(config, folder)
    return capture, folder


class SplitOverlayTests(unittest.TestCase):
    def setUp(self):
        self.cleanup = []

    def tearDown(self):
        for capture, folder in self.cleanup:
            capture.close()
            shutil.rmtree(folder, ignore_errors=True)

    def open(self, mode, config=CONFIG):
        capture, folder = capture_in(mode, config)
        self.cleanup.append((capture, folder))
        return capture

    def test_integrated_is_this_hosts_capture_json(self):
        capture = self.open("integrated")
        self.assertEqual(capture.record_mode, "integrated")
        self.assertNotIn("edge", capture.config)
        self.assertTrue(capture.config["head"]["image_topic"].startswith("/base_insight9/"))

    def test_never_chosen_is_integrated(self):
        """The page's 一体式录制 box starts ticked."""
        capture = self.open(None)
        self.assertEqual(capture.record_mode, "integrated")
        self.assertFalse(capture.mode_from_page)
        self.assertTrue(capture.config["head"]["image_topic"].startswith("/base_insight9/"))

    def test_never_chosen_with_edge_in_capture_json_is_split(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / "capture.json"
            data = json.loads(CONFIG.read_text())
            data["edge"] = {"host": "192.168.127.10", "port": 8765}
            config.write_text(json.dumps(data))
            capture = self.open(None, config)
            self.assertEqual(capture.record_mode, "split")

    def test_split_lays_the_board_setup_over_it(self):
        capture = self.open("split")
        local = json.loads(CONFIG.read_text())
        self.assertEqual(capture.record_mode, "split")
        self.assertEqual(capture.record_board, "192.168.127.10:8765")
        self.assertTrue(capture.config["head"]["image_topic"].startswith("/c1/"))
        self.assertEqual(capture.config["fps"], 20)
        # Nested objects merge key by key: the cube settings stay shared.
        self.assertEqual(capture.config["cube_marker_relative_localization"]["dictionary"],
                         local["cube_marker_relative_localization"]["dictionary"])
        self.assertEqual(capture.config["arms"], local["arms"])
        # No robot next to this host in 分离式.
        self.assertEqual(capture.config["capture_mode"], "umi")

    def test_split_without_the_overlay_uses_capture_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp) / "capture.json"
            shutil.copy(CONFIG, config)
            capture = self.open("split", config)
            self.assertEqual(capture.record_mode, "split")
            self.assertTrue(capture.config["head"]["image_topic"].startswith("/base_insight9/"))
            self.assertEqual(profiles.label(config, "split"), "分离式")

    @unittest.skipUnless(shutil.which("git"), "needs git")
    def test_overlay_reproduces_the_stereo_branch_config(self):
        """profiles/split.json over the pre-split capture.json is exactly the
        capture.json of lsm/StereoCapture (when that history is around)."""
        def show(ref):
            result = subprocess.run(["git", "show", f"{ref}:config/devices/x86-aruco/capture.json"],
                                    cwd=ROOT, capture_output=True, text=True)
            return json.loads(result.stdout) if result.returncode == 0 else None
        base, stereo = show("3c60029"), show("7572ea1")
        if base is None or stereo is None:
            self.skipTest("lsm/StereoCapture history not in this clone")
        # The current profile additionally names the physical IMU; older
        # configurations only named the VIO/optical frame.
        stereo["head"]["physical_imu_frame"] = "c1_camera_imu"
        # And runs the fisheyes at their native 60 fps (rgb_record "head":
        # only the frame nearest each head frame is recorded).
        for item in stereo["rgb"]:
            item["fps"] = 60
        self.assertEqual(profiles.merge(base, profiles.split_overlay(CONFIG)), stereo)

    def test_merge_rules(self):
        merged = profiles.merge({"a": {"x": 1, "y": 2}, "l": [1, 2], "k": 1},
                                {"a": {"y": 3}, "l": [9], "_label": "n", "new": True})
        self.assertEqual(merged, {"a": {"x": 1, "y": 3}, "l": [9], "k": 1, "new": True})


class RecordModeApiTests(unittest.TestCase):
    def test_labels_and_state(self):
        capture = SimpleNamespace(
            root=Path(tempfile.mkdtemp()), active=None, draining=False, reconfiguring=False,
            record_mode="integrated", record_board="192.168.127.10:8765", config_path=CONFIG,
            stop=lambda: None, close=lambda: None,
        )

        async def run():
            async with TestClient(TestServer(create_app(capture, ""))) as client:
                response = await client.get("/api/record-mode")
                return response.status, await response.json()

        status, body = asyncio.run(run())
        self.assertEqual(status, 200)
        self.assertEqual(body["mode"], "integrated")
        self.assertIsNone(body["blocked"])
        self.assertEqual(body["labels"], {"split": "分离式（RDK X5 采集板）", "integrated": "一体式（本机直连）"})
        shutil.rmtree(capture.root, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
