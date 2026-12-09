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


def packet(t_ns, x=0.0, yaw=0.0, q=0.0, request=None, joints=None, command=True, seq=0, gimbal=None):
    joints = joints if joints is not None else [x * 100] * 7
    arm = {
        "joints_deg": joints,
        "cmd_joints_deg": [j + 1 for j in joints] if command else None,
        "tip_W": pose(x, yaw).tolist(),
        "gripper": {"cmd_pct": 50.0, "q_rad": q, "torque_nm": 0.0, "feedback_age_s": 0.0},
    }
    value = {"v": 1, "seq": seq, "t_ns": t_ns, "stage": "RUNNING",
             "arms": {"left": arm, "right": arm}, "record_request": request}
    if gimbal is not None:   # (pan_deg, tilt_deg)
        value["gimbal"] = {"pan_deg": gimbal[0], "tilt_deg": gimbal[1], "target_pan_deg": gimbal[0],
                           "target_tilt_deg": gimbal[1], "age_s": 0.02, "error": None}
    return value


class ConventionTests(unittest.TestCase):
    def test_rotate_to_model_matches_openpi(self):
        for angles in ([90, 90, 0], [-90, -90, 0], [10, -20, 30]):
            np.testing.assert_allclose(teleop.intrinsic_xyz(angles), openpi_intrinsic(angles), atol=1e-12)
        config = teleop.settings({})
        tip = pose(0.1, 30)
        model = teleop.model_pose(tip, "left", config)
        np.testing.assert_allclose(model[:3, :3], tip[:3, :3] @ openpi_intrinsic([90, -90, 0]), atol=1e-12)
        np.testing.assert_allclose(model[:3, 3], tip[:3, 3])

    def test_gripper_width_like_openpi(self):
        # A recording's snapshot of the old 0.083 default reads with 0.092 too.
        self.assertEqual(teleop.settings({"teleop": {"gripper": {"open_width_m": 0.083}}})["gripper"]["open_width_m"], 0.092)
        gripper = teleop.settings({})["gripper"]
        self.assertAlmostEqual(teleop.gripper_width(0.0, gripper), 0.092)
        self.assertAlmostEqual(teleop.gripper_width(1.286, gripper), 0.0)
        self.assertAlmostEqual(teleop.gripper_width(0.643, gripper), 0.046)
        self.assertAlmostEqual(teleop.gripper_width(2.0, gripper), 0.0)   # clipped
        self.assertAlmostEqual(teleop.pct_width(100, gripper), 0.092)

    def test_settings_override_merges(self):
        config = teleop.settings({"teleop": {"port": 1, "rotate_to_model_deg": {"left": [0, 0, 0]}}})
        self.assertEqual(config["port"], 1)
        self.assertEqual(config["rotate_to_model_deg"], {"left": [0, 0, 0], "right": [90.0, -90.0, 0.0]})
        self.assertEqual(config["gripper"]["open_width_m"], 0.092)

    def test_both_hands_and_umi_share_the_gripper_axes(self):
        # Fingers pointing forward (measured on the a03 recordings of
        # 2026-12-03): with the old rotate_to_model the left gripper's axes
        # read x->-x, y->+y, z->-z in W, the right one's x->-x, y->-y, z->+z;
        # the hand-held gripper's (cube axes, identity tcp) x right, y down,
        # z forward. Now all of them read x right, y forward, z up.
        config = teleop.settings(json.loads(CONFIG.read_text()))
        old = {"left": [90, 90, 0], "right": [-90, -90, 0]}
        for side, axes in (("left", np.diag([-1.0, 1, -1])), ("right", np.diag([-1.0, -1, 1]))):
            tip = np.eye(4)
            tip[:3, :3] = axes @ openpi_intrinsic(old[side]).T
            np.testing.assert_allclose(teleop.model_pose(tip, side, config)[:3, :3], np.eye(3), atol=1e-12)
        umi_old = np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]])
        for name in ("gripper_left", "gripper_right"):
            tcp = Rotation.from_quat(json.loads(CONFIG.read_text())["tcp"][name]["rotation_xyzw"]).as_matrix()
            np.testing.assert_allclose(umi_old @ tcp, np.eye(3), atol=1e-12)

    def test_parse_rejects_other_packets(self):
        self.assertIsNone(teleop.parse(b"not json"))
        self.assertIsNone(teleop.parse(json.dumps({"v": 2, "arms": {}, "t_ns": 1}).encode()))
        self.assertIsNone(teleop.parse(json.dumps({"v": 1, "arms": {}}).encode()))
        self.assertEqual(teleop.parse(json.dumps(packet(5)).encode())["t_ns"], 5)


def imu_mm(theta, alpha, turns=True):
    """The user's geometry (2026-12-04 / 12-08): origin -> pivot (0, 69.75,
    117.25) + link 75 (sin t sin a, -sin t cos a, cos t) + camera -> IMU
    (-12.46, 8.60, 9.87), the last turned by the gimbal (tilt about x, then
    pan about z) unless ``turns`` is false."""
    st, ct, sa, ca = np.sin(theta), np.cos(theta), np.sin(alpha), np.cos(alpha)
    offset = np.array([-12.46, 8.60, 9.87])
    if turns:
        tilt = np.array([[1, 0, 0], [0, ct, -st], [0, st, ct]])
        pan = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
        offset = pan @ tilt @ offset
    return np.array([0, 69.75, 117.25]) + 75 * np.array([st * sa, -st * ca, ct]) + offset


class HeadFrameTests(unittest.TestCase):
    def test_configured_geometry_matches_the_supplied_formula(self):
        for config in (teleop.settings({}), teleop.settings(json.loads(CONFIG.read_text()))):
            head = config["head_frame"]
            self.assertEqual(head["pivot_W_mm"], [0.0, 69.75, 117.25])
            self.assertEqual(head["camera_to_imu_W_mm"], [-12.46, 8.60, 9.87])
            self.assertTrue(head["camera_to_imu_turns"])
            for tilt in (-90, -40, 0, 30, 90):
                for pan in (-90, -20, 0, 45, 90):
                    theta, alpha = np.deg2rad([tilt, pan])
                    np.testing.assert_allclose(teleop.head_imu_W(config, theta, alpha) * 1000,
                                               imu_mm(theta, alpha), atol=1e-10)

    def test_the_camera_to_imu_offset_turns_with_the_gimbal(self):
        config = teleop.settings({})
        # Level and facing forward both ways agree: (-12.46, 78.35, 202.12).
        np.testing.assert_allclose(teleop.head_imu_W(config) * 1000, [-12.46, 78.35, 202.12], atol=1e-10)
        # Looking 40 deg down the IMU drops and moves forward with the camera.
        np.testing.assert_allclose(teleop.head_imu_W(config, np.deg2rad(-40)) * 1000,
                                   [-12.46, 130.9, 176.7], atol=0.05)
        # Level, turned 60 deg left: the IMU swings round the pan axis.
        np.testing.assert_allclose(teleop.head_imu_W(config, 0.0, np.deg2rad(60)) * 1000,
                                   [-13.68, 63.30, 202.12], atol=0.05)
        # camera_to_imu_turns false: the offset added unturned, as first written.
        fixed = teleop.settings({"teleop": {"head_frame": {**config["head_frame"], "camera_to_imu_turns": False}}})
        for theta, alpha in ((-0.7, 0.3), (0.5, -0.4)):
            np.testing.assert_allclose(teleop.head_imu_W(fixed, theta, alpha) * 1000,
                                       imu_mm(theta, alpha, turns=False), atol=1e-10)

    def test_the_gimbal_gives_the_vio_pose_frame(self):
        config = teleop.settings({})
        theta, alpha = np.deg2rad(-40), np.deg2rad(25)
        pose_from_imu = np.eye(4)
        pose_from_imu[:3, 3] = [0.01, -0.02, 0.03]
        head = teleop.W_from_pose_frame(config, theta, alpha, pose_from_imu)
        # The optical axis (z) points along the camera's heading, 40 deg down;
        # image x down the vertically mounted image, y horizontal.
        np.testing.assert_allclose(head[:3, 2], [-np.cos(theta) * np.sin(alpha), np.cos(theta) * np.cos(alpha),
                                                 np.sin(theta)], atol=1e-12)
        self.assertAlmostEqual(head[2, 1], 0.0, places=12)
        self.assertLess(head[2, 0], 0)
        self.assertAlmostEqual(np.degrees(teleop.head_elevation(head)), -40.0, places=9)
        # The physical IMU (pose_from_imu's origin) lands on the gimbal geometry's IMU.
        np.testing.assert_allclose((head @ np.r_[pose_from_imu[:3, 3], 1])[:3],
                                   teleop.head_imu_W(config, theta, alpha), atol=1e-12)

    def test_recorded_geometry_without_separate_offset_is_preserved(self):
        head = {"enabled": True, "pivot_W_mm": [-12.46, 78.35, 127.12],
                "imu_forward_mm": 0.0, "imu_up_mm": 75.0}
        loaded = teleop.settings({"teleop": {"head_frame": head}})
        for tilt, pan in ((0, 0), (-0.7, 0.3), (0.5, -0.4)):
            np.testing.assert_allclose(teleop.head_imu_W(loaded, tilt, pan),
                                       teleop.head_imu_W({"head_frame": head}, tilt, pan), atol=1e-12)

    def test_imu_position_follows_the_gimbal(self):
        config = teleop.settings({})
        level = teleop.head_from_W(config, 0.0)
        np.testing.assert_allclose(level[:3, :3], np.eye(3))
        np.testing.assert_allclose(-level[:3, 3], [-0.01246, 0.07835, 0.12712 + 0.075], atol=1e-12)
        theta, alpha = np.deg2rad(-40), np.deg2rad(20)
        expected = imu_mm(theta, alpha) / 1000
        np.testing.assert_allclose(teleop.head_imu_W(config, theta, alpha), expected, atol=1e-12)
        turned = teleop.head_from_W(config, theta, alpha)
        np.testing.assert_allclose(turned @ np.r_[expected, 1], [0, 0, 0, 1], atol=1e-12)
        # y follows the camera's heading: a point straight ahead of it lies on +y.
        ahead = expected + 0.5 * np.array([-np.sin(alpha), np.cos(alpha), 0])
        np.testing.assert_allclose((turned @ np.r_[ahead, 1])[:3], [0, 0.5, 0], atol=1e-12)

    def test_elevation_from_the_vio_orientation(self):
        # Optical axis (IMU z) 40 deg below the horizontal, image x down.
        x_down = np.array([0, -np.sin(np.deg2rad(40)), -np.cos(np.deg2rad(40))])
        z_fwd = np.array([0, np.cos(np.deg2rad(40)), -np.sin(np.deg2rad(40))])
        world_from_imu = np.stack([x_down, np.cross(z_fwd, x_down), z_fwd], 1)
        self.assertAlmostEqual(np.degrees(teleop.head_elevation(world_from_imu)), -40.0, places=9)

    def test_poses_are_stated_in_the_head_frame(self):
        config = teleop.settings({})
        self.assertEqual(config["frame"], teleop.HEAD_FRAME)
        config["head_from_W"] = teleop.head_from_W(config, 0.0)
        tip = pose(0.3, 45)
        expected = config["head_from_W"] @ tip
        expected[:3, :3] = expected[:3, :3] @ teleop.intrinsic_xyz(config["rotate_to_model_deg"]["left"])
        np.testing.assert_allclose(teleop.model_pose(tip, "left", config), expected, atol=1e-12)
        rows = [(1.0, 1_000_000_000, json.dumps(packet(1_000_000_000, x=0.3, yaw=45)))]
        np.testing.assert_allclose(teleop.series(rows, config)["left"]["tip"][0], expected, atol=1e-12)

    def test_recordings_without_it_stay_in_W(self):
        config = teleop.settings({"teleop": {"head_frame": {"enabled": False}}})
        self.assertTrue(config["frame"].startswith("W:"))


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
        self.values = []

    def submit(self, kind, name, stamp, value, received=None):
        self.submitted.append((kind, name, stamp))
        self.values.append((kind, name, stamp, value, received))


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
        # In the head frame (no head VIO here: gimbal level, pan 0).
        imu = teleop.head_imu_W(link.config, 0.0)
        self.assertAlmostEqual(observation["gripper_left"]["matrix"][0][3], 0.2 - imu[0])
        self.assertAlmostEqual(link.grippers()["left"]["width_m"], 0.092)
        self.assertTrue(link.grippers()["left"]["measured"])

    def test_live_view_takes_the_gimbal_angles_from_the_stream(self):
        link = teleop.Link(FakeCapture())
        link.ingest(json.dumps(packet(1, x=0.2, gimbal=(-20.0, -30.0))).encode(), ("127.0.0.1", 9))
        matrix = np.array(link.observation()["gripper_left"]["matrix"])
        transform = teleop.head_from_W(link.config, np.deg2rad(-30), np.deg2rad(-20))
        np.testing.assert_allclose(matrix[:3, 3], (transform @ np.r_[pose(0.2)[:3, 3], 1])[:3], atol=1e-9)

    def test_each_gimbal_reading_is_recorded_once_with_its_head_pose(self):
        link = teleop.Link(FakeCapture())
        address = ("127.0.0.1", 9)
        for k in range(5):   # 100 Hz packets, the same 20 Hz servo reading in each
            value = packet(1_000_000_000 + k * 10_000_000, gimbal=(15.0, -30.0))
            value["gimbal"]["age_s"] = 0.01 + k * 0.01
            link.ingest(json.dumps(value).encode(), address, now=10.0 + k * 0.01)
        value = packet(1_050_000_000, gimbal=(16.0, -31.0))
        link.ingest(json.dumps(value).encode(), address, now=10.05)
        heads = [v for v in link.capture.values if v[1] == "head"]
        self.assertEqual(len(heads), 2)
        kind, _, stamp, sample, read = heads[0]
        self.assertEqual(kind, "robot")
        self.assertAlmostEqual(read, 9.99)   # taken when the servos were read
        self.assertEqual(stamp, 1_000_000_000 - 10_000_000)
        self.assertEqual((sample["pan_deg"], sample["tilt_deg"]), (15.0, -30.0))
        self.assertEqual(sample["target_pan_deg"], 15.0)
        theta, alpha = np.deg2rad(-30), np.deg2rad(15)
        np.testing.assert_allclose(sample["imu_W_m"], teleop.head_imu_W(link.config, theta, alpha), atol=1e-6)
        np.testing.assert_allclose(sample["W_from_pose_rotation"],
                                   teleop.W_from_pose_frame(link.config, theta, alpha)[:3, :3], atol=1e-6)
        self.assertIsNone(sample["W_from_pose_m"])   # no physical IMU extrinsic on this capture
        # Packets without the gimbal (older pico) record no head rows.
        link.ingest(json.dumps(packet(2)).encode(), address)
        self.assertEqual(len([v for v in link.capture.values if v[1] == "head"]), 2)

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


def write_session(root, fps=10, seconds=2.0, robot_rate=100, head_quaternion=None, teleop_config=None, gimbal=None,
                  head_rows=None, extrinsic=False):
    """A stopped teleop recording: head frames at fps, robot packets at robot_rate;
    head_rows(t) -> (pan_deg, tilt_deg) adds 'robot/head' rows at 20 Hz."""
    path = root / "Teleop_20261130_120000"
    path.mkdir()
    config = json.loads(CONFIG.read_text())
    config.update(fps=fps, rgb=[], capture_mode="teleop")
    meta = {
        "config": config, "status": "stopped", "duration_s": seconds,
        "capture_mode": "teleop", "teleop": teleop_config or teleop.settings(config),
        "reference_frame": teleop.settings(config)["frame"],
    }
    if extrinsic:   # RGB at the VIO pose frame, physical IMU 1 cm along its x
        from insight_capture.aruco_capture.camera_frames import recording_extrinsics
        imu = np.eye(4)
        imu[0, 3] = 0.01
        meta.update(recording_extrinsics({**config["head"], "physical_imu_frame": "imu"}, np.eye(4), imu))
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
        if head_quaternion is not None:
            db.execute("INSERT INTO samples VALUES('vio','head',?,?,?)", (t + 0.004, base_ns + int(t * 1e9), json.dumps(
                {"position": [0, 0, 0], "quaternion_xyzw": list(head_quaternion)}).encode()))
    for k in range(int(seconds * robot_rate) + 5):
        t = k / robot_rate
        # x moves 0.1 m/s, gripper closes over the recording; receive latency 2 ms.
        value = packet(base_ns + int(t * 1e9), x=0.1 * t, q=1.286 * t / seconds, seq=k,
                       command=t > 0.5, gimbal=gimbal)
        db.execute("INSERT INTO samples VALUES('robot','arms',?,?,?)",
                   (t + 0.002, value["t_ns"], json.dumps(value).encode()))
    if head_rows is not None:
        settings = teleop.settings(config)
        for k in range(int(seconds * 20) + 2):
            t = k / 20
            pan, tilt = head_rows(t)
            sample = teleop.head_sample(packet(0, gimbal=(pan, tilt)), settings)
            db.execute("INSERT INTO samples VALUES('robot','head',?,?,?)",
                       (t, base_ns + int(t * 1e9), json.dumps(sample).encode()))
    db.commit()
    db.close()
    return path


class TeleopDatasetTests(unittest.TestCase):
    def test_poses_are_in_the_head_frame_of_the_first_frame(self):
        # Head looking 40 deg down (IMU x down, z forward-down).
        e = np.deg2rad(40)
        x_down = [0, -np.sin(e), -np.cos(e)]
        z_fwd = [0, np.cos(e), -np.sin(e)]
        world_from_imu = np.stack([x_down, np.cross(z_fwd, x_down), z_fwd], 1)
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp), head_quaternion=Rotation.from_matrix(world_from_imu).as_quat())
            _, grid, state, _, good, report, _ = align(path, {})
            head = report["pose_trajectory"]["head_frame"]
            self.assertAlmostEqual(head["elevation_deg"], -40.0, places=2)
            self.assertTrue(head["from_vio"])
            imu = -teleop.head_from_W(teleop.settings({}), -e)[:3, 3]
            np.testing.assert_allclose(head["imu_in_W_m"], imu.round(4))
            # packet(): fingertips at y 0.4, z 0.1 in W.
            np.testing.assert_allclose(state[good, 1], 0.4 - imu[1], atol=1e-5)
            np.testing.assert_allclose(state[good, 2], 0.1 - imu[2], atol=1e-5)
            self.assertEqual(report["pose_trajectory"]["frame"], teleop.HEAD_FRAME)

    def test_the_gimbal_angles_win_over_the_vio_tilt(self):
        e = np.deg2rad(40)
        x_down = [0, -np.sin(e), -np.cos(e)]
        z_fwd = [0, np.cos(e), -np.sin(e)]
        world_from_imu = np.stack([x_down, np.cross(z_fwd, x_down), z_fwd], 1)
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp), head_quaternion=Rotation.from_matrix(world_from_imu).as_quat(),
                                 gimbal=(10.0, -35.0))
            _, grid, state, _, good, report, _ = align(path, {})
            head = report["pose_trajectory"]["head_frame"]
            self.assertEqual(head["source"], "gimbal")
            self.assertAlmostEqual(head["elevation_deg"], -35.0, places=6)
            self.assertAlmostEqual(head["pan_deg"], 10.0, places=6)
            config = teleop.settings({})
            transform = teleop.head_from_W(config, np.deg2rad(-35), np.deg2rad(10))
            # The first good frame's left fingertip (packet(): x = 0.1 t, y 0.4, z 0.1 in W).
            i = int(np.flatnonzero(good)[0])
            tip = np.array([0.1 * (grid[i] + 0.002), 0.4, 0.1, 1.0])
            np.testing.assert_allclose(state[i, 0:3], (transform @ tip)[:3], atol=1e-4)

    def test_the_head_pose_follows_the_recorded_gimbal(self):
        from insight_capture.aruco_capture.dataset import HeadPose, connect

        def angles(t):   # turning left and looking further down over the recording
            return 10.0 * t, -30.0 - 5.0 * t

        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp), gimbal=(99.0, 99.0), head_rows=angles, extrinsic=True)
            meta, grid, state, video, good, report, _ = align(path, {})
            head = report["pose_trajectory"]["head_frame"]
            # 'robot/head' rows win over the stream's own gimbal field.
            self.assertEqual(head["source"], "gimbal")
            self.assertAlmostEqual(head["pan_deg"], angles(0.004)[0], places=4)
            with connect(path) as db:
                pose, gravity, valid = HeadPose(meta, db, video, report).columns(np.arange(len(grid)))
            self.assertTrue(valid.all())
            config = teleop.settings(meta["config"])
            frame = np.array(head["head_from_W"])
            # The recorded 1 cm extrinsic is not used: the VIO pose origin is the IMU.
            for i in (0, 7, 15):
                t = grid[i] + 0.004   # the head frame's time
                pan, tilt = angles(t)
                camera = frame @ teleop.W_from_pose_frame(config, np.radians(tilt), np.radians(pan))
                np.testing.assert_allclose(pose[i, :3], camera[:3, 3], atol=1e-5)
                np.testing.assert_allclose(pose[i, 3:], camera[:2, :3].reshape(-1), atol=1e-5)
                np.testing.assert_allclose(gravity[i], camera[:3, :3].T @ [0, 0, -9.81], atol=1e-4)
            # The first frame's IMU (= the VIO pose origin) is the head frame's origin.
            pan, tilt = angles(grid[0] + 0.004)
            first = frame @ teleop.W_from_pose_frame(config, np.radians(tilt), np.radians(pan))
            np.testing.assert_allclose(first[:3, 3], 0, atol=1e-4)

    def test_recordings_made_before_the_head_frame_stay_in_W(self):
        config = dict(teleop.settings(json.loads(CONFIG.read_text())))
        config.pop("head_frame")
        config["frame"] = teleop.DEFAULTS["frame"]
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp), teleop_config=config)
            _, grid, state, _, good, report, _ = align(path, {})
            np.testing.assert_allclose(state[good, 1], 0.4, atol=1e-5)
            self.assertNotIn("head_frame", report["pose_trajectory"])

    def test_align_interpolates_robot_state_onto_head_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp))
            extras = {}
            meta, grid, state, video, good, report, reasons = align(path, extras)
            self.assertEqual(report["capture_mode"], "teleop")
            self.assertEqual(report["pose_trajectory"]["source"], "teleop")
            self.assertTrue(good[1:].all())
            rotation = openpi_intrinsic([90, -90, 0])
            for i in (3, 10, 17):
                # Head frame i at 0.1 i s (+4 ms receive): robot packets were
                # received 2 ms after their stamps, so the frame's robot time
                # is 0.1 i s + 2 ms ahead of the stamp spacing.
                # In the head frame (no head VIO in this session: gimbal level).
                expected_x = 0.1 * (grid[i] + 0.002) - teleop.head_imu_W(teleop.settings({}), 0.0)[0]
                self.assertAlmostEqual(float(state[i, 0]), expected_x, places=4)
                np.testing.assert_allclose(state[i, 3:9], rotation[:2].reshape(-1), atol=1e-6)
                self.assertAlmostEqual(float(state[i, 10]), expected_x, places=4)
            self.assertAlmostEqual(float(state[0, 9]), 0.092, places=3)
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
            self.assertEqual((info["frame"]["name"], info["frame"]["origin"]), ("head_gravity", "head_imu_first_frame"))
            self.assertEqual(info["frame"]["tool_convention"], "umi_v1")
            manifest = json.loads((out / "meta/manifest.json").read_text())
            source = manifest["source_datasets"][0]
            head_from_W = np.array(source["pose_trajectory"]["head_frame"]["head_from_W"])
            np.testing.assert_allclose(np.array(source["frame"]["W_from_frame"]) @ head_from_W, np.eye(4), atol=1e-5)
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


class ToolAxesTests(unittest.TestCase):
    def test_export_frame_tells_the_gripper_axes_apart(self):
        from insight_capture.aruco_capture.dataset import _tool_axes
        identity = {"config": {"tcp": {"gripper_left": {"translation_m": [0, 0, 0], "rotation_xyzw": [0, 0, 0, 1]}}}}
        self.assertEqual(_tool_axes(identity), "")
        self.assertEqual(_tool_axes({}), "")
        turned = {"config": json.loads(CONFIG.read_text())}
        self.assertIn("gripper axes tcp rotation_xyzw", _tool_axes(turned))
        self.assertIn("0.7071", _tool_axes(turned))


class RobotBaseFrameTests(unittest.TestCase):
    def test_teleop_export_in_the_robot_base_frame_keeps_W(self):
        from insight_capture.aruco_capture.dataset import ROBOT_BASE_FRAME
        with tempfile.TemporaryDirectory() as tmp:
            path = write_session(Path(tmp))
            out = Path(tmp) / "datasets" / "base"
            result = export_to_dataset(path, out, [{"id": "head_raw", "key": "head"}], frame="robot_base")
            self.assertEqual(result["frame"], "robot_base")
            info = json.loads((out / "meta/info.json").read_text())
            self.assertTrue(info["coordinate_frame"].startswith(ROBOT_BASE_FRAME))
            self.assertEqual(info["frame"]["name"], "robot_base")
            self.assertEqual(info["frame"]["W_R_frame"], [[1, 0, 0], [0, 1, 0], [0, 0, 1]])
            from insight_capture.aruco_capture.dataset import dataset_detail
            self.assertEqual(dataset_detail(out)["frame_choice"], "robot_base")
            table = pq.read_table(next((out / "data").glob("chunk-*/file-*.parquet")))
            state = np.array(table["observation.state"].to_pylist())
            np.testing.assert_allclose(state[:, 1], 0.4, atol=1e-5)   # packet(): y 0.4, z 0.1 in W
            np.testing.assert_allclose(state[:, 12], 0.1, atol=1e-5)
            # A head-frame dataset does not take it.
            head = Path(tmp) / "datasets" / "head"
            export_to_dataset(path, head, [{"id": "head_raw", "key": "head"}])
            self.assertEqual(dataset_detail(head)["frame_choice"], "head")
            with self.assertRaises(ValueError):
                export_to_dataset(path, Path(tmp) / "x", [{"id": "head_raw", "key": "head"}], frame="table")

    def test_hand_held_sessions_move_by_the_head_imu_position(self):
        from insight_capture.aruco_capture.dataset import umi_robot_base_offset
        from insight_capture.aruco_capture.pose import GRAVITY_FRAME
        e = np.deg2rad(55)
        x_down = [0, -np.sin(e), -np.cos(e)]
        z_fwd = [0, np.cos(e), -np.sin(e)]
        world_from_imu = np.stack([x_down, np.cross(z_fwd, x_down), z_fwd], 1)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "umi"
            path.mkdir()
            meta = {"config": json.loads(CONFIG.read_text()), "reference_frame": GRAVITY_FRAME}
            from insight_capture.aruco_capture.camera_frames import recording_extrinsics
            # This fixture explicitly puts the physical IMU at the pose origin.
            meta.update(recording_extrinsics(meta["config"]["head"], np.eye(4), np.eye(4)))
            db = sqlite3.connect(path / "capture.sqlite3")
            db.execute("CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)")
            db.execute("INSERT INTO samples VALUES('image','head',0.5,1,x'00')")
            db.execute("INSERT INTO samples VALUES('vio','head',0.5,1,?)", (json.dumps(
                {"position": [1, 2, 3], "quaternion_xyzw": Rotation.from_matrix(world_from_imu).as_quat().tolist()}),))
            db.commit()
            db.close()
            offset, info = umi_robot_base_offset(path, meta)
            self.assertAlmostEqual(info["elevation_deg"], -55.0, places=6)
            # theta = -55 deg, pan 0 (offset turned with the camera)
            np.testing.assert_allclose(offset * 1000, imu_mm(-e, 0.0), atol=1e-9)
            with self.assertRaises(ValueError):   # a table-marker frame is not the head frame
                umi_robot_base_offset(path, {**meta, "reference_frame": "table marker frame ..."})

    def test_written_positions_take_the_offset(self):
        from insight_capture.aruco_capture.dataset import _episode_frames
        state = np.zeros((4, 20), np.float32)
        state[:, 3] = 1.0
        offset = np.array([0.1, 0.2, 0.3])
        spans = [{"text": "t", "index": 0, "start_s": 0.0, "end_s": 0.4}] * 3
        _, values, _ = _episode_frames(state, np.ones(4, bool), np.arange(4) / 10, 10, np.arange(4),
                                       {"subtasks": [], "task": "t", "hands": "both", "subtask": None, "task_id": None,
                                        "subtask_id": None}, spans, 0, 0, {"t": 0}, "s",
                                       extra={"teleop": False, "position_offset": offset})
        np.testing.assert_allclose(values["observation.state"][:, 0:3], np.tile(offset, (3, 1)), atol=1e-7)
        np.testing.assert_allclose(values["action"][:, 10:13], np.tile(offset, (3, 1)), atol=1e-7)
        np.testing.assert_allclose(values["observation.state"][:, 3], 1.0)   # rotations untouched
        self.assertEqual(state[0, 0], 0.0)   # the caller's array is not changed
