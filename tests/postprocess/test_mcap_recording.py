from __future__ import annotations

from collections import deque
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest import mock

import yaml


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from insight_capture.core.bag import (  # noqa: E402
    recorded_topics,
    single_mcap,
)
from insight_capture.runtime.recording.storage import (  # noqa: E402
    probe_recording_root,
    resolve_recording_root,
)
from insight_capture.postprocess.bags.playback import PlaybackManager  # noqa: E402
from insight_capture.runtime.recording.manager import RecordingManager  # noqa: E402
from insight_capture.runtime.recording.header_audit import RecordingBridge  # noqa: E402


def _write_part(
    root: Path, name: str, topic: str, *, start_ns: int, duration_ns: int,
    messages: int,
) -> Path:
    from rosbags.rosbag2 import Writer, StoragePlugin
    from rosbags.typesys import Stores, get_typestore
    part = root / name
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    with Writer(part, version=9, storage_plugin=StoragePlugin.MCAP) as writer:
        connection = writer.add_connection(topic, 'std_msgs/msg/String', typestore=typestore)
        message = typestore.types['std_msgs/msg/String']('sample')
        for i in range(messages):
            stamp = start_ns + i * duration_ns // max(1, messages - 1)
            writer.write(connection, stamp, typestore.serialize_cdr(message, connection.msgtype))
    return part


class McapRecordingTest(unittest.TestCase):
    def test_live_audit_republishes_latched_tf_after_recorder_resume(self) -> None:
        owner = mock.Mock()
        owner._recording_writer_lock = threading.Lock()
        owner._recording_writer_by_topic = {}
        owner._recording_header_audit = {}

        RecordingBridge(owner).start_image_recording({"/camera": "/bag"})

        owner.republish_tf_static.assert_called_once_with()
        self.assertIn("/camera", owner._recording_header_audit)

    def test_recorder_output_distinguishes_actual_cache_loss_from_qos_warning(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            manager = RecordingManager({}, 20, Path(directory), 1024, ["/camera"])
            process = mock.Mock(stdout=io.StringIO(
                "Some messages from Reliable publishers could be dropped.\n"
                "Cache buffers lost messages per topic: /camera=3\n"
            ))

            manager._drain_stdout("single", process)

            self.assertEqual(
                manager._recorder_loss_lines,
                ["Cache buffers lost messages per topic: /camera=3"],
            )

    def test_native_recorder_receives_every_topic_on_one_output(self) -> None:
        for rmw, folder, name in (
            ("rmw_fastrtps_cpp", "cup_stacking", "single"),
            ("rmw_cyclonedds_cpp", "堆叠_杯子~0a1b2c3d4e5f6789", "堆叠_杯子_take_0001_0a1b2c3d4e5f6789"),
        ):
            with self.subTest(rmw=rmw):
                with tempfile.TemporaryDirectory() as directory:
                    calls = []

                    def start_writer(topic_paths: dict[str, str]) -> None:
                        calls.append(topic_paths)

                    manager = RecordingManager(
                        {}, 20, Path(directory), 1024, ["/camera", "/imu"],
                        image_topics=["/camera"],
                        start_image_recording=start_writer,
                        stop_image_recording=lambda: {},
                    )
                    process = mock.Mock(stdout=io.StringIO(
                        "Waiting for recording: Press SPACE to start.\n"
                        "Subscribed to topic '/camera'\n"
                        "All requested topics are subscribed. Stopping discovery...\n"
                        "Resuming recording.\n"
                    ))
                    process.poll.return_value = None
                    with mock.patch(
                        "insight_capture.runtime.recording.manager.subprocess.Popen", return_value=process
                    ) as popen, mock.patch("insight_capture.runtime.recording.manager.os.write"), mock.patch.dict(
                        os.environ, {"RMW_IMPLEMENTATION": rmw, "CYCLONEDDS_URI": "file:///custom.xml"}
                    ):
                        result = manager.start(bag_name=name, output_subdirectory=folder)

                    self.assertEqual(set(calls[0]), {"/camera"})
                    self.assertEqual(len(set(calls[0].values())), 1)
                    popen.assert_called_once()
                    command = popen.call_args.args[0]
                    self.assertEqual(command[command.index("--output") + 1], calls[0]["/camera"])
                    self.assertIn("/camera", command)
                    self.assertIn("/imu", command)
                    self.assertIn("--start-paused", command)
                    self.assertEqual(
                        result["output_path"],
                        str(Path(directory) / folder / name),
                    )
                    target = Path(command[command.index("--output") + 1])
                    self.assertEqual(
                        json.loads((target / ".recording_target.json").read_text()),
                        {"output_subdirectory": folder},
                    )
                    self.assertEqual(
                        popen.call_args.kwargs["env"]["RMW_IMPLEMENTATION"],
                        rmw,
                    )
                    self.assertEqual(popen.call_args.kwargs["env"]["CYCLONEDDS_URI"], "file:///custom.xml")
                    timings = result["start_timings"]
                    self.assertGreaterEqual(timings["total_sec"], 0.0)
                    self.assertLessEqual(
                        timings["resume_requested_offset_sec"],
                        timings["resume_confirmed_offset_sec"],
                    )
                    self.assertIn("dds_subscription_settle_sec", timings)

    def test_recording_waits_for_writer_finalization(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            manager = RecordingManager({}, 20, Path(directory), 1024, ["/camera"])
            manager.merge_state = "finalizing"

            with self.assertRaisesRegex(RuntimeError, "still finalizing"):
                manager.start()

    def test_recording_falls_back_when_usb_mount_is_missing(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            project_root = Path(directory)
            primary = project_root / "usb"
            primary.mkdir()
            findmnt = mock.Mock(stdout="/dev/nvme0n1p1[/media/nvidia/INSIGHT_USB/rosbags]\n")
            with mock.patch.dict(
                "os.environ",
                {
                    "INSIGHT_ROSBAG_REQUIRED_SOURCE": "/dev/sda1",
                    "INSIGHT_ROSBAG_FALLBACK_DIR": "nvme_bags",
                },
            ), mock.patch(
                "insight_capture.runtime.recording.storage.subprocess.run", return_value=findmnt
            ):
                active, status = resolve_recording_root(primary, project_root)

            self.assertEqual(active, (project_root / "nvme_bags").resolve())
            self.assertTrue(status["using_fallback"])
            self.assertEqual(status["mounted_source"], findmnt.stdout.strip())

    def test_recording_keeps_usb_when_required_mount_matches(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            project_root = Path(directory)
            primary = project_root / "usb"
            primary.mkdir()
            findmnt = mock.Mock(stdout="/dev/sda1[/rosbags]\n")
            with mock.patch.dict(
                "os.environ", {"INSIGHT_ROSBAG_REQUIRED_SOURCE": "/dev/sda1"}
            ), mock.patch(
                "insight_capture.runtime.recording.storage.subprocess.run", return_value=findmnt
            ):
                active, status = resolve_recording_root(primary, project_root)

            self.assertEqual(active, primary.resolve())
            self.assertFalse(status["using_fallback"])

    def test_recording_falls_back_when_matching_mount_returns_io_error(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            project_root = Path(directory)
            primary = project_root / "usb"
            fallback = project_root / "nvme_bags"
            primary.mkdir()
            findmnt = mock.Mock(stdout="/dev/sda1[/rosbags]\n")

            def probe(path: Path):
                return "OSError: input/output error" if path == primary else None

            with mock.patch.dict(
                "os.environ",
                {
                    "INSIGHT_ROSBAG_REQUIRED_SOURCE": "/dev/sda1",
                    "INSIGHT_ROSBAG_FALLBACK_DIR": str(fallback),
                },
            ), mock.patch(
                "insight_capture.runtime.recording.storage.subprocess.run", return_value=findmnt
            ), mock.patch(
                "insight_capture.runtime.recording.storage.probe_recording_root", side_effect=probe
            ):
                active, status = resolve_recording_root(primary, project_root)

            self.assertEqual(active, fallback.resolve())
            self.assertTrue(status["using_fallback"])
            self.assertIn("input/output error", status["fallback_reason"])

    def test_storage_probe_writes_and_removes_sentinel(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)

            self.assertIsNone(probe_recording_root(root))
            self.assertEqual(list((root / "_staging").iterdir()), [])

    def test_recording_refreshes_storage_before_start(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            project_root = Path(directory)
            primary = project_root / "usb"
            fallback = project_root / "nvme"
            primary.mkdir()
            fallback.mkdir()
            status = {
                "configured_path": str(primary),
                "active_path": str(fallback),
                "required_source": "/dev/sda1",
                "mounted_source": "/dev/sda1[/rosbags]",
                "using_fallback": True,
                "fallback_reason": "primary storage probe failed: EIO",
            }
            changed = []
            manager = RecordingManager(
                {}, 20, primary, 1024, ["/camera"],
                storage_status={"active_path": str(primary), "using_fallback": False},
                storage_resolver=lambda: (fallback, status),
            )
            manager.add_storage_changed_callback(changed.append)
            process = mock.Mock(stdout=io.StringIO(
                "Waiting for recording: Press SPACE to start.\n"
                "Subscribed to topic '/camera'\n"
                "All requested topics are subscribed. Stopping discovery...\n"
                "Resuming recording.\n"
            ))
            process.poll.return_value = None

            with mock.patch(
                "insight_capture.runtime.recording.manager.subprocess.Popen", return_value=process
            ) as popen, mock.patch("insight_capture.runtime.recording.manager.os.write"):
                result = manager.start(bag_name="fallback")

            self.assertEqual(manager.rosbag_root, fallback.resolve())
            self.assertEqual(changed, [fallback.resolve()])
            self.assertTrue(result["storage"]["using_fallback"])
            command = popen.call_args.args[0]
            recorder_output = Path(command[command.index("--output") + 1])
            self.assertTrue(recorder_output.is_relative_to(fallback.resolve()))
            self.assertEqual(
                Path(manager.output_path or "").parent,
                fallback.resolve(),
            )

    def test_publish_single_mcap_is_a_standard_rosbag(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            staging_root = root / "_staging"
            staging_root.mkdir()
            staging = _write_part(
                staging_root,
                "capture",
                "/camera",
                start_ns=1_000,
                duration_ns=500,
                messages=5,
            )
            output = root / "capture"
            manager = object.__new__(RecordingManager)
            manager._recording_manifest = {
                "version": 3, "format": "rosbag2", "selected_topics": ["/camera"]
            }
            manager._image_header_audit = None
            manager._network_audit = None
            manager._lock = threading.Lock()
            manager._staging_dir = staging
            manager.merge_state = "finalizing"
            manager.merge_timings = {}
            manager._output_lines = deque(maxlen=20)
            manager._recording_completed_callbacks = []

            raw_name = single_mcap(staging).name
            manager._publish_single_mcap_session(staging, output)

            self.assertFalse(staging.exists())
            self.assertTrue((output / raw_name).is_file())
            self.assertTrue((output / "metadata.yaml").is_file())
            self.assertEqual(single_mcap(output), output / raw_name)
            manifest = json.loads((output / "recording_manifest.json").read_text())
            self.assertNotIn("parts", manifest)
            self.assertEqual(manager.merge_timings["method"], "single_mcap_publish")


    def test_stop_time_clock_failure_does_not_strand_the_bag_in_staging(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            staging_root = root / "_staging"
            staging_root.mkdir()
            staging = _write_part(
                staging_root, "capture", "/camera", start_ns=1_000, duration_ns=500, messages=5,
            )
            output = root / "capture"
            manager = object.__new__(RecordingManager)
            manager._recording_manifest = {
                "version": 3, "format": "rosbag2", "selected_topics": ["/camera"]
            }
            manager._image_header_audit = None
            manager._network_audit = None
            manager._lock = threading.Lock()
            manager._staging_dir = staging
            manager.merge_state = "finalizing"
            manager.merge_timings = {}
            manager._output_lines = deque(maxlen=20)
            manager._recording_completed_callbacks = []
            manager.clock_monitor = mock.Mock()
            manager.clock_monitor.measure.side_effect = ValueError("USB camera discovery is stale")

            manager._publish_single_mcap_session(staging, output)

            self.assertFalse(staging.exists())
            manifest = json.loads((output / "recording_manifest.json").read_text())
            self.assertFalse(manifest["clock_stop"]["ok"])
            self.assertIn("stale", manifest["clock_stop"]["error"])

    def test_incomplete_or_mismatched_mcap_is_not_published(self) -> None:
        for fault in ('truncated_footer', 'wrong_count'):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                staging = _write_part(root / '_staging', 'capture', '/camera', start_ns=1000, duration_ns=500, messages=5)
                raw = single_mcap(staging)
                if fault == 'truncated_footer':
                    raw.write_bytes(raw.read_bytes()[:-20])
                else:
                    metadata = staging / 'metadata.yaml'
                    value = yaml.safe_load(metadata.read_text())
                    value['rosbag2_bagfile_information']['message_count'] = 100
                    metadata.write_text(yaml.safe_dump(value))
                before = raw.read_bytes()
                manager = RecordingManager({}, 20, root, 1024, ['/camera'])
                with self.assertRaisesRegex(RuntimeError, 'MCAP'):
                    manager._publish_single_mcap_session(staging, root / 'capture')
                self.assertFalse((root / 'capture').exists())
                self.assertEqual(raw.read_bytes(), before)


if __name__ == "__main__":
    unittest.main()
