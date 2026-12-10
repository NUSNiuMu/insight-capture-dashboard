import unittest

import numpy as np

from insight_capture.aruco_capture import marvin, reachability
from insight_capture.aruco_capture.reachability import SIDES, Checker, body_params, summarize, translated


MIRROR = np.array([-1, 1, -1, 1, -1, 1, -1])   # left joints = right joints mirrored (TJ start poses)


def joint_path(side, frames=60, swing=12.0):
    """A smooth joint trajectory from the TJ start pose (deg), both arms
    mirrored, staying above the table."""
    start = np.array(body_params()["start_joints_deg"]["right"], float)
    phase = np.linspace(0, np.pi, frames)[:, None]
    path = start + np.sin(phase * np.array([1, 2, 1, 1, 2, 1, 2])) * swing
    return path if side == "right" else path * MIRROR


class BodyParamsTest(unittest.TestCase):
    def test_defaults_are_tj_values(self):
        params = body_params()
        self.assertEqual(params["base_spacing_mm"], 93.0)
        self.assertEqual(params["tip_kine_params"]["left"][2], 168.0)
        self.assertEqual(params["gripper_range_m"], [0.0, 0.092])
        self.assertEqual(params["jump_deg_s"], 300.0)   # 10 deg per 30 Hz control tick
        self.assertEqual(params["table"]["height_mm"], -410.3)

    def test_overrides_merge_and_unknown_keys_fail(self):
        params = body_params({"table": {"height_mm": -500.0}, "base_spacing_mm": 100.0})
        self.assertEqual(params["table"]["height_mm"], -500.0)
        self.assertEqual(params["table"]["link_clearance_mm"], 60.0)   # the rest kept
        self.assertEqual(params["base_spacing_mm"], 100.0)
        with self.assertRaises(ValueError):
            body_params({"no_such_key": 1})


class CheckerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.checker = Checker()

    def frames(self, frames=60):
        joints = {side: joint_path(side, frames) for side in SIDES}
        tips = {side: np.array([self.checker.tip_in_W(side, q) for q in joints[side]]) for side in SIDES}
        widths = {side: np.full(frames, 0.05) for side in SIDES}
        valid = {side: np.ones(frames, bool) for side in SIDES}
        return joints, tips, widths, valid

    def test_fingertip_matches_the_capture_side_kinematics(self):
        # The copied TJ model and marvin.py (what teleop exports use) agree.
        q = joint_path("right", 5)
        ours = np.array([self.checker.tip_in_W("right", row) for row in q])
        np.testing.assert_allclose(ours, marvin.tip_poses("right", q, marvin.settings({})), atol=1e-6)

    def test_a_robot_trajectory_is_reachable(self):
        joints, tips, widths, valid = self.frames()
        result = self.checker.check(tips, widths, valid, fps=30)
        for side in SIDES:
            self.assertEqual([r for r in result["reasons"][side] if r], [], side)
            # The solutions reach the same fingertips.
            reached = np.array([self.checker.tip_in_W(side, q) for q in result["joints"][side]])
            np.testing.assert_allclose(reached[:, :3, 3], tips[side][:, :3, 3], atol=1e-4)
            np.testing.assert_allclose(reached[:, :3, :3], tips[side][:, :3, :3], atol=1e-4)
            steps = np.abs(np.diff(result["joints"][side], axis=0)).max()
            self.assertLess(steps, 10.0)

    def test_failures_are_named(self):
        _joints, tips, widths, valid = self.frames(10)
        widths["left"][3] = 0.12
        valid["right"][4] = False
        far = translated(tips, (0.0, 2.0, 0.0))
        result = self.checker.check(tips, widths, valid, fps=30)
        self.assertEqual(result["reasons"]["left"][3], ["gripper"])
        self.assertEqual(result["reasons"]["right"][4], ["pose_invalid"])
        result = self.checker.check(far, widths, {s: np.ones(10, bool) for s in SIDES}, fps=30)
        self.assertTrue(all(r and r[-1] == "reach" for r in result["reasons"]["right"]))

    def test_table_below_the_hands_fails(self):
        _joints, tips, widths, valid = self.frames(5)
        high_table = Checker(body_params({"table": {"height_mm": 0.0}}))   # level with the shoulders
        result = high_table.check(tips, widths, valid, fps=30)
        self.assertTrue(all("table" in r for r in result["reasons"]["left"]))

    def test_summary_and_translation(self):
        _joints, tips, widths, valid = self.frames(10)
        moved = translated(tips, (0.01, -0.02, 0.03))
        np.testing.assert_allclose(moved["left"][:, :3, 3] - tips["left"][:, :3, 3], [[0.01, -0.02, 0.03]] * 10)
        widths["right"][:2] = 0.2
        result = self.checker.check(tips, widths, valid, fps=30)
        targets = {"grid": np.arange(10) / 30, "valid": valid, "labels": ["a"] * 5 + [None] * 5}
        summary = summarize(result, targets)
        self.assertEqual(summary["reachable_both"], 0.8)
        self.assertEqual(summary["reasons"], {"right.gripper": 2})
        self.assertEqual(summary["by_label"], {"a": {"frames": 5, "reachable": 0.6}})

    def test_search_finds_a_translation_back_into_reach(self):
        _joints, tips, widths, valid = self.frames(30)
        targets = {"tips": translated(tips, (0.0, 0.3, 0.1)), "widths": widths, "valid": valid, "fps": 30}
        found = reachability.search_translation(self.checker, targets, 0.4, 0.05, stride=2)
        self.assertEqual(found["unshifted_reachable"], 0.0)
        self.assertEqual(found["best_reachable"], 1.0)
        self.assertTrue(np.all(np.abs(found["best_translation_m"]) <= 0.4))

    def test_table_alignment_puts_the_lowest_fingertips_on_the_robot_table(self):
        _joints, tips, widths, valid = self.frames(100)
        targets = {"tips": tips, "valid": valid}
        z = np.concatenate([tips[side][:, 2, 3] for side in SIDES])
        alignment = reachability.table_alignment(self.checker, targets)
        self.assertAlmostEqual(alignment["recording_table_z_m"], np.percentile(z, 2.0), places=4)
        self.assertAlmostEqual(alignment["robot_table_z_m"], -0.4103 + 0.030)   # gripper clearance
        moved = reachability.table_alignment(self.checker, {"tips": translated(tips, (0.1, 0.2, 0.3)), "valid": valid})
        self.assertAlmostEqual(moved["dz_m"], alignment["dz_m"] - 0.3, places=4)   # x, y play no part
        self.assertIsNone(reachability.table_alignment(Checker(body_params({"table": {"enabled": False}})), targets))

    def test_search_with_dz_fixed_moves_only_x_and_y(self):
        _joints, tips, widths, valid = self.frames(30)
        targets = {"tips": translated(tips, (0.0, 0.3, 0.0)), "widths": widths, "valid": valid, "fps": 30}
        found = reachability.search_translation(self.checker, targets, 0.4, 0.05, stride=2, z=0.0)
        self.assertEqual(found["axes"], "xy")
        self.assertEqual(found["best_translation_m"][2], 0.0)
        self.assertEqual(found["best_reachable"], 1.0)
        self.assertEqual(found["dz_only_reachable"], 0.0)


if __name__ == "__main__":
    unittest.main()
