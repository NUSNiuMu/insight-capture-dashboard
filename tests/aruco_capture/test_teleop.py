import json
import shutil
import socket
import sqlite3
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pyarrow.parquet as pq
from scipy.spatial.transform import Rotation

from insight_capture.aruco_capture import teleop
from insight_capture.aruco_capture.dataset import align, export_to_dataset

CONFIG = Path(__file__).resolve().parents[2] / "config/devices/x86-aruco/capture.json"


def openpi_intrinsic(angles):
    """openpi's transform_from_intrinsic_xyz_deg, written out."""
    x, y, z = np.deg2rad(angles)
    rx = np.array([[1, 0, 0], [0, np.cos(x), -np.sin(x)], [0, np.sin(x), np.cos(x)]])
    ry = np.array([[np.cos(y), 0, np.sin(y)], [0, 1, 0], [-np.sin(y), 0, np.cos(y)]])
    rz = np.array([[np.cos(z), -np.sin(z), 0], [np.sin(z), np.cos(z), 0], [0, 0, 1]])
    return rx @ ry @ rz


def pose(x, yaw_deg=0.0):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_euler("z", yaw_deg, degrees=True).as_matrix()
    m[:3, 3] = [x, 0.4, 0.1]
    return m


def packet(t_ns, x=0.0, yaw=0.0, q=0.0, request=None, joints=None, command=True, seq=0):
    joints = joints if joints is not None else [x * 100] * 7
    arm = {
        "joints_deg": joints,
        "cmd_joints_deg": [j + 1 for j in joints] if command else None,
        "tip_W": pose(x, yaw).tolist(),
        "gripper": {"cmd_pct": 50.0, "q_rad": q, "torque_nm": 0.0, "feedback_age_s": 0.0},
    }
    return {"v": 1, "seq": seq, "t_ns": t_ns, "stage": "RUNNING",
            "arms": {"left": arm, "right": arm}, "record_request": request}


class ConventionTests(unittest.TestCase):
    def test_rotate_to_model_matches_openpi(self):
        for angles in ([90, 90, 0], [-90, -90, 0], [10, -20, 30]):
            np.testing.assert_allclose(teleop.intrinsic_xyz(angles), openpi_intrinsic(angles), atol=1e-12)
        config = teleop.settings({})
        tip = pose(0.1, 30)
        model = teleop.model_pose(tip, "left", config)
        np.testing.assert_allclose(model[:3, :3], tip[:3, :3] @ openpi_intrinsic([90, 90, 0]), atol=1e-12)
        np.testing.assert_allclose(model[:3, 3], tip[:3, 3])

    def test_gripper_width_like_openpi(self):
        gripper = teleop.settings({})["gripper"]
        self.assertAlmostEqual(teleop.gripper_width(0.0, gripper), 0.083)
        self.assertAlmostEqual(teleop.gripper_width(1.286, gripper), 0.0)
        self.assertAlmostEqual(teleop.gripper_width(0.643, gripper), 0.0415)
        self.assertAlmostEqual(teleop.gripper_width(2.0, gripper), 0.0)   # clipped
        self.assertAlmostEqual(teleop.pct_width(100, gripper), 0.083)

    def test_settings_override_merges(self):
        config = teleop.settings({"teleop": {"port": 1, "rotate_to_model_deg": {"left": [0, 0, 0]}}})
        self.assertEqual(config["port"], 1)
        self.assertEqual(config["rotate_to_model_deg"], {"left": [0, 0, 0], "right": [-90.0, -90.0, 0.0]})
        self.assertEqual(config["gripper"]["open_width_m"], 0.083)

    def test_parse_rejects_other_packets(self):
        self.assertIsNone(teleop.parse(b"not json"))
        self.assertIsNone(teleop.parse(json.dumps({"v": 2, "arms": {}, "t_ns": 1}).encode()))
        self.assertIsNone(teleop.parse(json.dumps({"v": 1, "arms": {}}).encode()))
        self.assertEqual(teleop.parse(json.dumps(packet(5)).encode())["t_ns"], 5)


class InterpolationTests(unittest.TestCase):
    def test_host_times_keep_sender_spacing(self):
        stamps = np.array([1_000_000_000, 1_010_000_000, 1_020_000_000])
        receive = np.array([5.003, 5.019, 5.023])   # jittery arrival, 3 ms minimal latency
        times = teleop.host_times(receive, stamps)
        np.testing.assert_allclose(np.diff(times), [0.01, 0.01])
        self.assertAlmostEqual(times[0], 5.003, places=3)

    def test_pose_interpolation_and_gaps(self):
        times = np.array([0.0, 0.01, 0.02, 0.5])
        mats = np.array([pose(0.0, 0), pose(0.01, 10), pose(0.02, 20), pose(0.5, 0)])
        query = np.array([0.005, 0.015, 0.3, 0.505, 0.9, -0.004])
        out, ok = teleop.interpolate_poses(times, mats, np.ones(4, bool), query, 0.1, 0.01)
        np.testing.assert_array_equal(ok, [True, True, False, True, False, True])
        self.assertAlmostEqual(out[0, 0, 3], 0.005)
        yaw = Rotation.from_matrix(out[1, :3, :3]).as_euler("xyz", degrees=True)[2]
        self.assertAlmostEqual(yaw, 15.0, places=6)
        self.assertAlmostEqual(out[3, 0, 3], 0.5)      # just after the last sample
        self.assertAlmostEqual(out[5, 0, 3], 0.0)      # just before the first

    def test_invalid_samples_are_skipped(self):
        times = np.array([0.0, 0.01, 0.02])
        values = np.array([[0.0], [99.0], [2.0]])
        out, ok = teleop.interpolate_linear(times, values, np.array([True, False, True]), np.array([0.01]), 0.1, 0.0)
        self.assertTrue(ok[0])
        self.assertAlmostEqual(out[0, 0], 1.0)

    def test_hold_takes_latest_command(self):
        out, ok = teleop.hold([0.0, 0.1], [[1.0], [2.0]], [True, True], np.array([0.05, 0.1, 0.5, -1]), 0.2)
        np.testing.assert_array_equal(ok, [True, True, False, False])
        self.assertEqual(out[0, 0], 1.0)
        self.assertEqual(out[1, 0], 2.0)


class FakeCapture:
    def __init__(self, mode="teleop", port=0):
        self.config = {"arms": {"left": "gripper_left", "right": "gripper_right"},
                       "capture_mode": mode, "teleop": {"port": port, "listen_host": "127.0.0.1"}}
        self.active = None
        self.started = time.monotonic()
        self.submitted = []

    def submit(self, kind, name, stamp, value, received=None):
        self.submitted.append((kind, name, stamp))


class LinkTests(unittest.TestCase):
    def test_requests_run_once_per_id_and_ids_reset(self):
        calls = []
        link = teleop.Link(FakeCapture(), lambda *a: calls.append(a) or {"recording": True})
        address = ("127.0.0.1", 9)
        for _ in range(5):   # the teleop side repeats a press for ~1 s
            link.ingest(json.dumps(packet(1, request={"id": 1, "action": "toggle"})).encode(), address)
        self.assertEqual([r[:3] for r in link.requests], [(1, "toggle", "controller")])
        link.ingest(json.dumps(packet(2)).encode(), address)
        link.ingest(json.dumps(packet(3, request={"id": 1, "action": "toggle"})).encode(), address)
        self.assertEqual(len(link.requests), 2)   # a restarted teleop program reusing id 1
        self.assertEqual(len(link.capture.submitted), 7)

    def test_umi_mode_keeps_robot_rows_out_of_the_recording(self):
        link = teleop.Link(FakeCapture(mode="umi"))
        link.ingest(json.dumps(packet(1)).encode(), ("127.0.0.1", 9))
        self.assertEqual(link.capture.submitted, [])
        self.assertTrue(link.fresh())

    def test_live_observation_and_grippers(self):
        link = teleop.Link(FakeCapture())
        observation = link.observation()
        self.assertFalse(observation["gripper_left"]["valid"])
        link.ingest(json.dumps(packet(1, x=0.2, q=0.0)).encode(), ("127.0.0.1", 9))
        observation = link.observation()
        self.assertTrue(observation["gripper_right"]["valid"])
        self.assertAlmostEqual(observation["gripper_left"]["matrix"][0][3], 0.2)
        self.assertAlmostEqual(link.grippers()["left"]["width_m"], 0.083)
        self.assertTrue(link.grippers()["left"]["measured"])

    def test_udp_request_is_answered(self):
        capture = FakeCapture()
        done = threading.Event()

        def on_record(action, source, reason):
            capture.active = "Teleop_1"
            done.set()
            return {"recording": True, "session": "Teleop_1", "error": None}

        link = teleop.Link(capture, on_record).start()
        try:
            port = link.socket.getsockname()[1]
            client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            client.settimeout(2)
            client.sendto(json.dumps(packet(time.time_ns(), request={"id": 4, "action": "toggle"})).encode(),
                          ("127.0.0.1", port))
            self.assertTrue(done.wait(2))
            reply = json.loads(client.recv(65536))
            while reply["ack"] is None:   # a periodic status may come first
                reply = json.loads(client.recv(65536))
            self.assertEqual((reply["ack"], reply["recording"], reply["session"], reply["error"]),
                             (4, True, "Teleop_1", None))
            self.assertEqual(link.status()["last_request"]["result"]["session"], "Teleop_1")
            client.close()
        finally:
            link.close()

    def test_recording_state_is_reported_when_idle_and_on_change(self):
        capture = FakeCapture()
        link = teleop.Link(capture).start()
        try:
            client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            client.settimeout(2)
            port = link.socket.getsockname()[1]

            def send():
                client.sendto(json.dumps(packet(time.time_ns())).encode(), ("127.0.0.1", port))

            send()
            idle = json.loads(client.recv(65536))   # not recording: still told so
            self.assertEqual((idle["ack"], idle["recording"]), (None, False))
            capture.active = "Teleop_1"             # started from the page
            send()
            started = json.loads(client.recv(65536))
            self.assertEqual((started["recording"], started["session"]), (True, "Teleop_1"))
            capture.active = None                   # stopped from the page: at once, not after 1 s
            t0 = time.monotonic()
            send()
            stopped = json.loads(client.recv(65536))
            self.assertFalse(stopped["recording"])
            self.assertLess(time.monotonic() - t0, 0.5)
            client.close()
        finally:
            link.close()

    def test_watchdog_stops_a_recording_without_stream(self):
        capture = FakeCapture()
        link = teleop.Link(capture)
        link.ingest(json.dumps(packet(1)).encode(), ("127.0.0.1", 9))
        capture.active, capture.started = "Teleop_1", time.monotonic() - 10
        link.received = time.monotonic() - 3
        link._watchdog()
        link._watchdog()   # once per recording
        self.assertEqual([(r[1], r[2]) for r in link.requests], [("stop", "watchdog")])


def jpeg(value):
    image = np.full((48, 64, 3), value % 255, np.uint8)
    return cv2.imencode(".jpg", image)[1].tobytes()


def write_session(root, fps=10, seconds=2.0, robot_rate=100):
    """A stopped teleop recording: head frames at fps, robot packets at robot_rate."""
    path = root / "Teleop_20261130_120000"
    path.mkdir()
    config = json.loads(CONFIG.read_text())
    config.update(fps=fps, rgb=[], capture_mode="teleop")
    meta = {
        "config": config, "status": "stopped", "duration_s": seconds,
        "capture_mode": "teleop", "teleop": teleop.settings(config),
        "reference_frame": teleop.settings(config)["frame"],
    }
    (path / "session.json").write_text(json.dumps(meta))
    (path / "segments.json").write_text(json.dumps(
        [{"start_s": 0.0, "end_s": seconds, "task": "move", "hands": "both"}]
    ))
    db = sqlite3.connect(path / "capture.sqlite3")
    db.execute("CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)")
    base_ns = 1_700_000_000_000_000_000
    for k in range(int(seconds * fps)):
        t = k / fps
        db.execute("INSERT INTO samples VALUES('image','head',?,?,?)", (t + 0.004, base_ns + int(t * 1e9), jpeg(k)))
    for k in range(int(seconds * robot_rate) + 5):
        t = k / robot_rate
        # x moves 0.1 m/s, gripper closes over the recording; receive latency 2 ms.
        value = packet(base_ns + int(t * 1e9), x=0.1 * t, q=1.286 * t / seconds, seq=k,
                       command=t > 0.5)
        db.execute("INSERT INTO samples VALUES('robot','arms',?,?,?)",
                   (t + 0.002, value["t_ns"], json.dumps(value).encode()))
    db.commit()
    db.close()
    return path


class TeleopDatasetTests(unittest.TestCase):
    def test_align_interpolates_robot_state_onto_head_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp))
            extras = {}
            meta, grid, state, video, good, report, reasons = align(path, extras)
            self.assertEqual(report["capture_mode"], "teleop")
            self.assertEqual(report["pose_trajectory"]["source"], "teleop")
            self.assertTrue(good[1:].all())
            rotation = openpi_intrinsic([90, 90, 0])
            for i in (3, 10, 17):
                # Head frame i at 0.1 i s (+4 ms receive): robot packets were
                # received 2 ms after their stamps, so the frame's robot time
                # is 0.1 i s + 2 ms ahead of the stamp spacing.
                expected_x = 0.1 * (grid[i] + 0.002)
                self.assertAlmostEqual(float(state[i, 0]), expected_x, places=4)
                np.testing.assert_allclose(state[i, 3:9], rotation[:2].reshape(-1), atol=1e-6)
                self.assertAlmostEqual(float(state[i, 10]), expected_x, places=4)
            self.assertAlmostEqual(float(state[0, 9]), 0.083, places=3)
            self.assertLess(float(state[-1, 9]), 0.01)
            self.assertAlmostEqual(float(extras["joints"][10, 0]), 100 * 0.1 * (grid[10] + 0.002), places=2)
            # Commands start at 0.5 s; before that the measured joints stand in.
            self.assertAlmostEqual(float(extras["joint_commands"][2, 0]), float(extras["joints"][2, 0]), places=4)
            self.assertGreater(float(extras["joint_commands"][10, 0]), float(extras["joints"][10, 0]) + 0.5)
            self.assertTrue(extras["joints_ok"][1:].all())
            self.assertGreater(report["teleop"]["robot_rate_hz"], 90)
            self.assertEqual(report["teleop"]["gripper_measured_ratio"], 1.0)

    def test_robot_gap_invalidates_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp))
            db = sqlite3.connect(path / "capture.sqlite3")
            db.execute("DELETE FROM samples WHERE kind='robot' AND t > 0.8 AND t < 1.2")
            db.commit()
            db.close()
            _, grid, _, _, good, report, reasons = align(path)
            gap = (grid > 0.81) & (grid < 1.19)
            self.assertFalse(good[gap].any())
            self.assertEqual(reasons["left"][int(np.flatnonzero(gap)[0])], "teleop_stream_missing")
            self.assertTrue(good[(grid > 0.2) & (grid < 0.7)].all())

    @unittest.skipUnless(shutil.which("ffmpeg"), "ffmpeg needed")
    def test_export_writes_joints_and_teleop_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp))
            out = Path(tmp) / "datasets" / "teleop"
            result = export_to_dataset(path, out, [{"id": "head_raw", "key": "head"}])
            self.assertGreater(result["frames_added"], 10)
            info = json.loads((out / "meta/info.json").read_text())
            self.assertEqual(info["robot_type"], "tj_marvin_teleop")
            self.assertEqual(info["features"]["observation.joints"]["shape"], [14])
            self.assertIn("teleop robot frame", info["coordinate_frame"])
            manifest = json.loads((out / "meta/manifest.json").read_text())
            self.assertEqual(manifest["capture_mode"], "teleop")
            self.assertIn("max_robot_sample_gap_s", manifest["pose_quality_gate"])
            modality = json.loads((out / "meta/modality.json").read_text())
            self.assertEqual(modality["state"]["right_arm_joints"]["indices"], list(range(7, 14)))
            table = pq.read_table(next((out / "data").glob("chunk-*/file-*.parquet")))
            joints = np.array(table["observation.joints"].to_pylist())
            actions = np.array(table["action.joints"].to_pylist())
            self.assertEqual(joints.shape[1], 14)
            # action.joints = the next frame's command (measured + 1 deg once commands start).
            self.assertAlmostEqual(actions[-1, 0] - joints[-1, 0], 1 + 100 * 0.1 * 0.1, places=1)
            self.assertFalse(any(table["valid.head_pose"].to_pylist()))
            with self.assertRaises(ValueError):
                export_to_dataset(path, out, [{"id": "head_raw", "key": "head"}])   # already in it
            with self.assertRaises(ValueError):
                export_to_dataset(path, Path(tmp) / "other", [{"id": "hand_crop_left", "key": "crop"}])


if __name__ == "__main__":
    unittest.main()
