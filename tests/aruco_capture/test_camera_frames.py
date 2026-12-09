import json
import sqlite3
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from insight_capture.aruco_capture import camera_frames as frames, teleop
from insight_capture.aruco_capture.capture import Capture
from insight_capture.aruco_capture.dataset import HeadPose, umi_robot_base_offset
from insight_capture.aruco_capture.edge import EdgeSources
from insight_capture.aruco_capture.edge_agent import HeadState
from insight_capture.aruco_capture.export_views import Renderer
from insight_capture.aruco_capture.pose import DirectPose, GRAVITY_FRAME, gravity_frame
from insight_capture.runtime.mapping.geometry import PoseSample


CONFIG = Path(__file__).resolve().parents[2] / "config/devices/x86-aruco/capture.json"
HEAD = {"imu_frame": "cam_imu_optical", "physical_imu_frame": "cam_imu", "rgb_frame": "cam_rgb"}


def transform(angles, translation):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
    result[:3, 3] = translation
    return result


class CameraFramesTests(unittest.TestCase):
    def setUp(self):
        self.pose_from_rgb = transform([3, -7, 12], [.05, -.003, .002])
        self.pose_from_imu = transform([-9, 2, 5], [.04, .012, -.019])
        self.meta = frames.recording_extrinsics(HEAD, self.pose_from_rgb, self.pose_from_imu)

    def test_imu_to_rgb_maps_physical_imu_points_into_rgb(self):
        point_imu = np.array([.1, -.2, .7, 1])
        expected = np.linalg.solve(self.pose_from_rgb, self.pose_from_imu @ point_imu)
        np.testing.assert_allclose(np.array(self.meta["imu_to_rgb"]) @ point_imu, expected, atol=1e-12)
        np.testing.assert_allclose(frames.pose_from_rgb(self.meta), self.pose_from_rgb, atol=1e-12)
        # The old alias cannot override the versioned frame contract.
        self.meta["imu_from_rgb"] = np.eye(4).tolist()
        np.testing.assert_allclose(frames.pose_from_rgb(self.meta), self.pose_from_rgb, atol=1e-12)

    def test_inverted_or_inconsistent_canonical_extrinsic_is_rejected(self):
        self.meta["imu_to_rgb"] = frames.inverse(self.meta["imu_to_rgb"])
        with self.assertRaisesRegex(ValueError, "取逆方向"):
            frames.pose_from_rgb(self.meta)

    def test_saved_live_tf_fixture_distinguishes_two_imu_origins(self):
        # Read from 169.254.10.1 on 2026-12-04; no holder/CAD geometry.
        rgb = np.eye(4)
        rgb[:3, :3] = Rotation.from_quat([-.003072754485, .000037491509, -.006876463590, .999971635109]).as_matrix()
        rgb[:3, 3] = [.050002977822, -.000555913067, -.001867378718]
        physical = np.eye(4)
        physical[:3, 3] = [.039717921907, .012311209734, -.019300412965]
        meta = frames.recording_extrinsics(HEAD, rgb, physical)
        np.testing.assert_allclose(np.array(meta["imu_to_rgb"])[:3, 3] * 1000,
                                   [-10.460471325, 12.831360535, -17.354844680], atol=1e-6)

    def test_old_recordings_keep_pose_frame_extrinsic_and_unknown_origin(self):
        legacy = {"imu_from_rgb": self.pose_from_rgb.tolist(), "config": {"head": HEAD}}
        np.testing.assert_allclose(frames.pose_from_rgb(legacy), self.pose_from_rgb)
        with self.assertRaisesRegex(ValueError, "不能换算"):
            frames.pose_from_physical_imu(legacy)
        meta = frames.recording_extrinsics(HEAD, self.pose_from_rgb)
        self.assertNotIn("imu_to_rgb", meta)
        with self.assertRaises(ValueError):
            frames.pose_from_physical_imu(meta)

    def test_shared_pose_and_physical_imu_frame_uses_identity(self):
        meta = frames.recording_extrinsics({**HEAD, "physical_imu_frame": HEAD["imu_frame"]}, self.pose_from_rgb)
        np.testing.assert_allclose(meta["imu_to_rgb"], np.linalg.inv(self.pose_from_rgb), atol=1e-12)

    def test_invalid_rotations_and_units_contract_are_rejected(self):
        for bad in (np.full((4, 4), np.nan), np.diag([-1., 1, 1, 1]), np.diag([2., 1, 1, 1]), [[1, 0]]):
            with self.subTest(matrix=str(bad)), self.assertRaises(ValueError):
                frames.rigid(bad)

    def test_local_and_board_tf_paths_save_identical_directions(self):
        board = HeadState()
        board.configure(HEAD)
        capture = SimpleNamespace(config={"head": HEAD}, imu_from_rgb=None, pose_from_imu=None)
        host = EdgeSources.__new__(EdgeSources)
        host.capture, host.transforms = capture, {}
        for source, matrix in [(HEAD["rgb_frame"], self.pose_from_rgb), (HEAD["physical_imu_frame"], self.pose_from_imu)]:
            translation = matrix[:3, 3].tolist()
            quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
            board.on_tf(HEAD["imu_frame"], source, translation, quaternion)
            host._tf({"target": HEAD["imu_frame"], "source": source, "translation": translation, "rotation": quaternion})
        expected = frames.recording_extrinsics(HEAD, capture.imu_from_rgb, capture.pose_from_imu)
        actual = frames.recording_extrinsics(HEAD, board.imu_from_rgb, board.pose_from_imu)
        np.testing.assert_allclose(expected["imu_to_rgb"], actual["imu_to_rgb"], atol=1e-12)
        np.testing.assert_allclose(expected["camera_frames"]["pose_from_imu"],
                                   actual["camera_frames"]["pose_from_imu"], atol=1e-12)
        board.configure({**HEAD, "physical_imu_frame": "another_imu"})
        self.assertIsNone(board.pose_from_imu)

    def test_live_pose_and_export_crop_share_the_same_rgb_transform(self):
        config = json.loads(CONFIG.read_text())
        pose = DirectPose(config)
        world_from_pose = transform([20, -35, 80], [.2, -.3, .5])
        head = PoseSample(1, world_from_pose[:3, 3], Rotation.from_matrix(world_from_pose[:3, :3]).as_quat())
        extrinsic = np.array(frames.pose_from_rgb(self.meta))
        pose.observe(None, np.eye(3), head, extrinsic, 0., {})
        expected = pose.reference @ world_from_pose @ self.pose_from_rgb
        np.testing.assert_allclose(pose.reference_camera, expected, atol=1e-12)

        meta = {**self.meta, "config": {**config, "vio_enabled": False},
                "reference_from_vio_world": np.eye(4).tolist(),
                "calibration": {"intrinsic": [[500, 0, 320], [0, 500, 240], [0, 0, 1]], "width": 640, "height": 480}}
        state = np.zeros((1, 20), np.float32)
        renderer = Renderer(Path('.'), meta, None, {}, [0.], state)
        # Pick a crop centre 0.8 m along RGB z; expected pixel is principal point.
        tcp = self.pose_from_rgb @ transform([0, 0, 0], [0, 0, .8]) @ np.linalg.inv(renderer.tcp_from_cube["left"])
        state[0, :9] = np.r_[tcp[:3, 3], tcp[:2, :3].reshape(-1)]
        np.testing.assert_allclose(renderer.project("left", 0, 0)[:2], [320, 240], atol=1e-4)

    def test_robot_W_places_physical_imu_at_installation_formula(self):
        config = json.loads(CONFIG.read_text())
        world_from_pose = transform([20, -35, 80], [.2, -.3, .5])
        rotation = world_from_pose[:3, :3]
        reference = gravity_frame(rotation.T @ [0, 0, 1], self.pose_from_rgb[:3, 2]) @ np.linalg.inv(world_from_pose)
        meta = {**self.meta, "config": config, "reference_frame": GRAVITY_FRAME,
                "reference_from_vio_world": reference.tolist(),
                "reference_from_rgb": (reference @ world_from_pose @ self.pose_from_rgb).tolist()}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            with sqlite3.connect(path / 'capture.sqlite3') as db:
                db.execute('CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)')
                db.execute("INSERT INTO samples VALUES('image','head',.5,1,'')")
                db.execute("INSERT INTO samples VALUES('vio','head',.5,1,?)", (json.dumps({
                    "position": world_from_pose[:3, 3].tolist(),
                    "quaternion_xyzw": Rotation.from_matrix(rotation).as_quat().tolist()}),))
            offset, info = umi_robot_base_offset(path, meta)
            # The recorded extrinsic is not used: the VIO pose origin is the IMU.
            imu_in_G = (reference @ world_from_pose)[:3, 3]
            elevation = teleop.head_elevation(world_from_pose @ self.pose_from_rgb)
            expected_imu_in_W = teleop.head_imu_W(teleop.settings(config), elevation)
            np.testing.assert_allclose(offset + imu_in_G, expected_imu_in_W, atol=1e-12)
            self.assertEqual(info["reference_origin_in_W_m"], offset.round(6).tolist())
            # Recordings without the extrinsic are placed the same way.
            old = {"config": config, "reference_frame": GRAVITY_FRAME, "imu_from_rgb": self.pose_from_rgb.tolist(),
                   "reference_from_rgb": meta["reference_from_rgb"]}
            np.testing.assert_allclose(umi_robot_base_offset(path, old)[0], offset, atol=1e-12)

    def test_head_pose_export_uses_versioned_rgb_transform(self):
        config = json.loads(CONFIG.read_text())
        world_from_pose = transform([15, -30, 60], [.4, -.2, .1])
        reference = transform([0, 0, -20], [.1, .2, -.1])
        meta = {**self.meta, "config": config, "imu_from_rgb": np.eye(4).tolist(),
                "reference_from_vio_world": reference.tolist()}
        with sqlite3.connect(':memory:') as db:
            db.execute('CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)')
            db.execute("INSERT INTO samples VALUES('image','head',0.,10,'')")
            db.execute("INSERT INTO samples VALUES('vio','head',0.,10,?)", (json.dumps({
                "position": world_from_pose[:3, 3].tolist(),
                "quaternion_xyzw": Rotation.from_matrix(world_from_pose[:3, :3]).as_quat().tolist()}),))
            output = HeadPose(meta, db, {"head": (np.array([1]), np.array([True]))})
            poses, _gravity, valid = output.columns([0])
            expected = reference @ world_from_pose @ self.pose_from_rgb
            self.assertTrue(valid[0])
            np.testing.assert_allclose(poses[0, :3], expected[:3, 3], atol=1e-7)
            np.testing.assert_allclose(poses[0, 3:], expected[:2, :3].reshape(-1), atol=1e-7)

    def test_stereo_relative_transform_is_independent_of_pose_origin(self):
        capture = Capture.__new__(Capture)
        left_from_rgb = transform([2, 3, -1], [.05, -.001, -.002])
        pose_from_left = transform([5, -2, 8], [-.03, .01, .02])
        capture.imu_from_left = pose_from_left
        capture.imu_from_rgb = pose_from_left @ left_from_rgb
        np.testing.assert_allclose(capture._left_from_rgb(), left_from_rgb, atol=1e-12)


if __name__ == '__main__':
    unittest.main()
