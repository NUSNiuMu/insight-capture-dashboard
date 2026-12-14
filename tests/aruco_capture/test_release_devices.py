import json
import tempfile
import threading
import unittest
from pathlib import Path
from unittest import mock

from insight_capture.aruco_capture import sources
from insight_capture.aruco_capture.capture import Capture


CONFIG = Path(__file__).resolve().parents[2] / "config/devices/x86-aruco/capture.json"


class Devices:
    """Stand-in workers: each one 'holds' its device until told to stop."""

    def __init__(self):
        self.open = set()
        self.lock = threading.Lock()

    def worker(self, key):
        def run(capture, item, stop, *rest):
            name = key(item, *rest)
            with self.lock:
                self.open.add(name)
            capture.source_state(name, "ready", "", item.get("device"))
            stop.wait()
            with self.lock:
                self.open.discard(name)

        return run


class ReleaseDevicesTest(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.capture = self.make_capture()
        self.devices = Devices()
        patches = [
            mock.patch.object(sources, "usb_worker", self.devices.worker(lambda item: "image/" + item["name"])),
            mock.patch.object(sources, "serial_worker", self.devices.worker(lambda item, index: f"serial/{index}")),
        ]
        for patch in patches:
            patch.start()
            self.addCleanup(patch.stop)

    def make_capture(self):
        capture = Capture(CONFIG, self.folder.name)
        capture.config["rgb"] = [{"name": "wrist", "device": "/dev/video0"}]
        capture.config["serial"] = [{"device": "/dev/ttyUSB0", "baudrate": 115200}]
        self.addCleanup(capture.close)
        return capture

    def wait_open(self, names):
        for _ in range(100):
            with self.devices.lock:
                if self.devices.open == names:
                    return
            threading.Event().wait(0.01)
        self.assertEqual(self.devices.open, names)

    def test_release_closes_the_devices_and_connect_opens_them_again(self):
        manager = self.capture.sources = sources.SourceManager(self.capture)
        manager.start()
        self.wait_open({"image/wrist", "serial/0"})

        manager.set_connected(False)
        self.assertEqual(self.devices.open, set())
        status = self.capture.status()
        self.assertTrue(status["peripherals_released"])
        self.assertEqual(status["source_states"]["image/wrist"]["state"], "released")
        self.assertEqual(status["source_states"]["serial/0"]["state"], "released")
        with self.assertRaisesRegex(ValueError, "连接外设"):
            self.capture.start()

        manager.set_connected(True)
        self.wait_open({"image/wrist", "serial/0"})
        self.assertFalse(self.capture.status()["peripherals_released"])
        manager.close()

    def test_released_is_kept_across_a_restart(self):
        manager = self.capture.sources = sources.SourceManager(self.capture)
        manager.start()
        manager.set_connected(False)
        saved = json.loads((Path(self.folder.name) / "_devices.json").read_text())
        self.assertTrue(saved["peripherals_released"])

        again = self.make_capture()
        self.assertTrue(again.peripherals_released)
        again.sources = sources.SourceManager(again)
        again.sources.start()   # what startup does: nothing is opened
        threading.Event().wait(0.05)
        self.assertEqual(self.devices.open, set())
        self.assertEqual(again.status()["source_states"]["serial/0"]["state"], "released")

    def test_no_release_while_recording(self):
        manager = self.capture.sources = sources.SourceManager(self.capture)
        self.capture.active = "session"
        try:
            with self.assertRaisesRegex(ValueError, "停止录制"):
                manager.set_connected(False)
        finally:
            self.capture.active = None


if __name__ == "__main__":
    unittest.main()
