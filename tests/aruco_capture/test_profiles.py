import asyncio
import json
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from aiohttp.test_utils import TestClient, TestServer

from insight_capture.aruco_capture import app as app_module
from insight_capture.aruco_capture import profiles
from insight_capture.aruco_capture.app import create_app

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config/devices/x86-aruco/capture.json"


def config_copy(folder):
    """capture.json and profiles/ copied into a temporary config folder."""
    target = Path(folder) / "x86-aruco"
    target.mkdir()
    shutil.copy(CONFIG, target / "capture.json")
    shutil.copytree(CONFIG.parent / "profiles", target / "profiles")
    return target / "capture.json"


class ProfileTests(unittest.TestCase):
    def test_offers_this_host_and_the_board(self):
        found = profiles.available(CONFIG)
        self.assertEqual([p["id"] for p in found], ["local", "rdk_x5"])
        self.assertEqual(found[0]["label"], "本机直连")
        self.assertFalse(found[0]["edge"])
        self.assertEqual(found[1]["label"], "RDK X5 采集板")
        self.assertTrue(found[1]["edge"])

    def test_local_is_capture_json_and_the_board_overlays_it(self):
        local = profiles.load(CONFIG)
        self.assertNotIn("edge", local)
        self.assertEqual(local["device_profile"], "local")
        self.assertTrue(local["head"]["image_topic"].startswith("/base_insight9/"))
        board = profiles.load(CONFIG, "rdk_x5")
        self.assertEqual(board["edge"]["host"], "192.168.127.10")
        self.assertTrue(board["head"]["image_topic"].startswith("/c1/"))
        # Nested objects merge key by key: the board keeps the shared cube settings.
        self.assertEqual(board["cube_marker_relative_localization"]["dictionary"],
                         local["cube_marker_relative_localization"]["dictionary"])
        self.assertEqual(board["arms"], local["arms"])
        self.assertNotIn("_label", board)

    @unittest.skipUnless(shutil.which("git"), "needs git")
    def test_board_overlay_reproduces_the_stereo_branch_config(self):
        """profiles/rdk_x5.json over the pre-split capture.json is exactly the
        capture.json of lsm/StereoCapture (when that history is around)."""
        def show(ref):
            result = subprocess.run(["git", "show", f"{ref}:config/devices/x86-aruco/capture.json"],
                                    cwd=ROOT, capture_output=True, text=True)
            return json.loads(result.stdout) if result.returncode == 0 else None
        base, stereo = show("3c60029"), show("7572ea1")
        if base is None or stereo is None:
            self.skipTest("lsm/StereoCapture history not in this clone")
        overlay = json.loads((CONFIG.parent / "profiles/rdk_x5.json").read_text())
        self.assertEqual(profiles.merge(base, overlay), stereo)

    def test_choice_and_bindings_are_kept_per_setup(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "out"
            self.assertEqual(profiles.selected(output, CONFIG), "local")
            profiles.select(output, CONFIG, "rdk_x5")
            self.assertEqual(profiles.selected(output, CONFIG), "rdk_x5")
            with self.assertRaises(ValueError):
                profiles.select(output, CONFIG, "nope")
            self.assertEqual(profiles.devices_file(output, "local").name, "_devices.json")
            self.assertEqual(profiles.devices_file(output, "rdk_x5").name, "_devices.rdk_x5.json")

    def test_a_choice_no_longer_offered_falls_back_to_local(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = config_copy(tmp)
            output = Path(tmp) / "out"
            profiles.select(output, config, "rdk_x5")
            (config.parent / "profiles/rdk_x5.json").unlink()
            self.assertEqual(profiles.selected(output, config), "local")
            self.assertEqual([p["id"] for p in profiles.available(config)], ["local"])


class ProfileApiTests(unittest.TestCase):
    def capture(self, root, active=None):
        return SimpleNamespace(root=Path(root), active=active, config_path=CONFIG, profile="local",
                               stop=lambda: None, close=lambda: None)

    def call(self, capture, method, body=None):
        async def run():
            async with TestClient(TestServer(create_app(capture, ""))) as client:
                response = await client.request(method, "/api/profiles", json=body)
                return response.status, await response.json()
        return asyncio.run(run())

    def test_lists_the_setups(self):
        with tempfile.TemporaryDirectory() as tmp:
            status, body = self.call(self.capture(tmp), "GET")
            self.assertEqual(status, 200)
            self.assertEqual(body["active"], "local")
            self.assertEqual([p["id"] for p in body["profiles"]], ["local", "rdk_x5"])

    def test_refused_while_recording(self):
        with tempfile.TemporaryDirectory() as tmp:
            status, body = self.call(self.capture(tmp, active="Rec_1"), "POST", {"profile": "rdk_x5"})
            self.assertEqual(status, 400)
            self.assertIn("录制中", body["error"])
            self.assertEqual(profiles.selected(tmp, CONFIG), "local")
            self.assertFalse(app_module.RESTART["requested"])

    def test_same_setup_is_no_restart(self):
        with tempfile.TemporaryDirectory() as tmp:
            status, body = self.call(self.capture(tmp), "POST", {"profile": "local"})
            self.assertEqual(status, 200)
            self.assertNotIn("restarting", body)
            self.assertFalse(app_module.RESTART["requested"])


if __name__ == "__main__":
    unittest.main()
