import json
import sqlite3
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from insight_capture.aruco_capture import frame_info
from insight_capture.aruco_capture.camera_frames import recording_extrinsics
from insight_capture.aruco_capture.dataset import export_frame, umi_robot_base_offset
from insight_capture.aruco_capture.pose import GRAVITY_FRAME
from insight_capture.aruco_capture.table_marker import frame_text

CONFIG = Path(__file__).resolve().parents[2] / "config/devices/x86-aruco/capture.json"
QUARTER_TURN = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]   # the frame's y along W's -x, its x along W's +y


def hand_held(root, lever=(0.01, -0.02, 0.03), reference_frame=GRAVITY_FRAME, extra=None):
    """A hand-held session: one head frame, its VIO tilted 55 deg down
    (camera_imu_optical: x down the image, z the optical axis), the
    physical IMU ``lever`` from the VIO origin (None: extrinsic unknown)."""
    path = Path(root) / "umi"
    path.mkdir()
    config = json.loads(CONFIG.read_text())
    meta = {"config": config, "reference_frame": reference_frame, **(extra or {})}
    imu = None
    if lever is not None:
        imu = np.eye(4)
        imu[:3, 3] = lever
    meta.update(recording_extrinsics({**config["head"], "physical_imu_frame": "imu"}, np.eye(4), imu))
    e = np.deg2rad(55)
    x_down, z_fwd = [0, -np.sin(e), -np.cos(e)], [0, np.cos(e), -np.sin(e)]
    world_from_pose = np.stack([x_down, np.cross(z_fwd, x_down), z_fwd], 1)
    db = sqlite3.connect(path / "capture.sqlite3")
    db.execute("CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)")
    db.execute("INSERT INTO samples VALUES('image','head',0.5,1,x'00')")
    db.execute("INSERT INTO samples VALUES('vio','head',0.5,1,?)", (json.dumps(
        {"position": [1, 2, 3], "quaternion_xyzw": Rotation.from_matrix(world_from_pose).as_quat().tolist()}),))
    db.commit()
    db.close()
    return path, meta


def report():
    return {"pose_trajectory": {}}


class SnapAxesTests(unittest.TestCase):
    def test_axes_snap_to_the_nearest_w_axes(self):
        quarter = Rotation.from_euler("z", 90, degrees=True).as_matrix()
        self.assertEqual(frame_info.snap_axes(quarter), QUARTER_TURN)
        self.assertEqual(frame_info.snap_axes(Rotation.from_euler("z", 3, degrees=True).as_matrix()),
                         [[1, 0, 0], [0, 1, 0], [0, 0, 1]])
        self.assertEqual(frame_info.snap_axes(Rotation.from_euler("z", -150, degrees=True).as_matrix()),
                         [[-1, 0, 0], [0, -1, 0], [0, 0, 1]])
        # Two axes on one W axis (not a rotation): the matrix itself is kept, rounded.
        self.assertEqual(frame_info.snap_axes([[0.9, 0.8, 0], [0.1, 0.2, 0], [0, 0, 1]]),
                         [[0.9, 0.8, 0.0], [0.1, 0.2, 0.0], [0.0, 0.0, 1.0]])


class ToolAxesTests(unittest.TestCase):
    def test_current_configs_follow_umi_v1(self):
        config = json.loads(CONFIG.read_text())
        hand = frame_info.tool_rotations({"config": config}, False)
        teleop = frame_info.tool_rotations({"teleop": {"rotate_to_model_deg": {
            "left": [90.0, -90.0, 0.0], "right": [90.0, -90.0, 0.0]}}}, True)
        for rotations in (hand, teleop):
            for side in ("left", "right"):
                np.testing.assert_allclose(rotations[side], np.eye(3), atol=1e-6)
        described = frame_info.describe("robot_base", "robot_base", "arm_bases_midpoint", np.eye(3), "fixed", True, hand)
        self.assertEqual(described["tool_convention"], "umi_v1")
        self.assertIn("finger roots", described["gripper_width"])

    def test_older_axes_are_legacy_and_keep_their_rotation(self):
        old_hand = frame_info.tool_rotations({"config": {"tcp": {}}}, False)
        np.testing.assert_allclose(old_hand["left"], Rotation.from_euler("x", -90, degrees=True).as_matrix(), atol=1e-4)
        old_teleop = frame_info.tool_rotations({"teleop": {"rotate_to_model_deg": {
            "left": [90.0, 90.0, 0.0], "right": [-90.0, -90.0, 0.0]}}}, True)
        self.assertFalse(np.allclose(old_teleop["left"], old_teleop["right"]))   # the two hands 180 deg apart
        described = frame_info.describe("head_gravity", "head", "head_imu_first_frame", np.eye(3),
                                        "per_session", False, old_teleop)
        self.assertEqual(described["tool_convention"], "legacy")


class ExportFrameTests(unittest.TestCase):
    def test_hand_held_head_frame_moves_its_origin_to_the_imu(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, meta = hand_held(tmp)
            sentence, described, session, offset = export_frame(path, meta, report(), "head", False)
            self.assertEqual((described["name"], described["origin"]), ("head_gravity", "head_imu_first_frame"))
            self.assertEqual(described["W_R_frame"], [[1, 0, 0], [0, 1, 0], [0, 0, 1]])
            # The recorded lever is ignored: the VIO pose origin (here the reference's) is the IMU,
            # so nothing moves and older head-frame datasets still take the session.
            self.assertIsNone(offset)
            self.assertTrue(sentence.startswith(f"each session's own {GRAVITY_FRAME} (not shared"))
            # W_from_frame applied to a head-frame position gives the robot_base export's position.
            base_offset, _ = umi_robot_base_offset(path, meta)
            point = np.array([0.2, 0.5, -0.3])
            W_from_frame = np.array(session["W_from_frame"])
            np.testing.assert_allclose((W_from_frame @ np.r_[point, 1])[:3], point + base_offset, atol=1e-5)

    def test_a_reference_away_from_the_vio_pose_moves_to_the_imu(self):
        # As with a stereo reference at the left infrared camera: the first VIO pose 5 cm off.
        reference_from_rgb = np.eye(4)
        reference_from_rgb[:3, :3] = Rotation.from_euler("x", -55, degrees=True).as_matrix()
        reference_from_rgb[:3, 3] = [0.05, 0.0, 0.01]
        with tempfile.TemporaryDirectory() as tmp:
            path, meta = hand_held(tmp, extra={"reference_from_rgb": reference_from_rgb.tolist()})
            sentence, _, session, offset = export_frame(path, meta, report(), "head", False)
            np.testing.assert_allclose(offset, [-0.05, 0.0, -0.01], atol=1e-9)
            self.assertIn("physical IMU", sentence)
            base_offset, _ = umi_robot_base_offset(path, meta)
            point = np.array([0.2, 0.5, -0.3])
            np.testing.assert_allclose((np.array(session["W_from_frame"]) @ np.r_[point + offset, 1])[:3],
                                       point + base_offset, atol=1e-5)

    def test_hand_held_without_imu_extrinsic_exports_like_with_it(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, meta = hand_held(tmp, lever=None)
            _, described, session, offset = export_frame(path, meta, report(), "head", False)
            self.assertEqual(described["origin"], "head_imu_first_frame")
            self.assertIsNone(offset)
            self.assertIsNotNone(session["W_from_frame"])
            export_frame(path, meta, report(), "robot_base", False)   # and into W

    def test_table_marker_frame_is_placed_in_w_from_the_head_view(self):
        # The head looks along the marker's +x (30 deg down): the marker's x is
        # W's forward, its y W's left.
        s, c = np.sin(np.deg2rad(-30)), np.cos(np.deg2rad(-30))
        x, z = np.array([0, 1, 0]), np.array([c, 0, s])
        table_from_rgb = np.eye(4)
        table_from_rgb[:3, :3] = np.stack([x, np.cross(z, x), z], 1)
        table_from_rgb[:3, 3] = [0.3, -0.2, 0.5]
        table = {"id": 0, "size_m": 0.15}
        with tempfile.TemporaryDirectory() as tmp:
            path, meta = hand_held(tmp, reference_frame=frame_text(table),
                                   extra={"reference_from_rgb": table_from_rgb.tolist()})
            _, described, session, offset = export_frame(path, meta, report(), "head", False)
            self.assertEqual((described["name"], described["yaw"]), ("table_marker", "fixed"))
            self.assertTrue(described["shared_across_sessions"])
            self.assertEqual(described["W_R_frame"], QUARTER_TURN)
            self.assertIsNone(offset)
            # The head IMU lands where the gimbal puts it.
            from insight_capture.aruco_capture.dataset import head_imu_placement
            place = head_imu_placement(path, meta)
            W_from_table = np.array(session["W_from_frame"])
            np.testing.assert_allclose((W_from_table @ np.r_[place["imu_in_reference"], 1])[:3], place["imu_in_W"],
                                       atol=1e-5)

    def test_recordings_before_gravity_alignment_are_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            path, meta = hand_held(tmp, reference_frame=None)
            meta.pop("reference_frame")
            with self.assertRaisesRegex(ValueError, "旧录制"):
                export_frame(path, meta, report(), "head", False)

    def test_export_choice_of_older_datasets_comes_from_the_sentence(self):
        self.assertEqual(frame_info.export_choice_of({"coordinate_frame": "robot base frame W (x right ..."}), "robot_base")
        self.assertEqual(frame_info.export_choice_of({"coordinate_frame": "each session's own ..."}), "head")
        self.assertEqual(frame_info.export_choice_of({"frame": {"export_choice": "robot_base"}}), "robot_base")

if __name__ == "__main__":
    unittest.main()
