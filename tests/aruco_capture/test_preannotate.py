import unittest

import numpy as np

import tempfile
from pathlib import Path

from insight_capture.aruco_capture.preannotate import (
    load_url,
    motion_edges,
    normalize_url,
    pose_check,
    probe,
    sample_times,
    save_url,
    segment_hands,
    snap,
    view_label,
    view_tokens,
    windows,
)
from insight_capture.vlm_service.prompt import (
    build_segment_prompt,
    build_task_prompt,
    parse_segments_answer,
    parse_task_answer,
)

TABLE = {
    "version": "v1",
    "tasks": [
        {
            "id": "a01_move_gripper_left",
            "text": "Close and open the left gripper, then move it around",
            "zh": "左手开合并移动",
            "description": "每个运动间停顿",
            "subtasks": [
                {"id": "close_gripper", "text": "Close the left gripper", "zh": "闭合"},
                {"id": "move_left", "text": "Move the left gripper to the left", "zh": "向左"},
            ],
        },
        {"id": "a16_flatten_towel", "text": "Spread the towel flat on the table", "zh": "平铺毛巾", "subtasks": []},
    ],
}
TASK = TABLE["tasks"][0]


class TaskAnswerTests(unittest.TestCase):
    def test_valid_id_keeps_free_text(self):
        label = parse_task_answer(
            '{"task_id": "a01_move_gripper_left", "task": "Work the left gripper", "description": "左手开合"}', TABLE
        )
        self.assertEqual((label["task_id"], label["task"], label["flags"]), ("a01_move_gripper_left", "Work the left gripper", []))

    def test_id_recovered_from_canonical_text_and_fallback(self):
        label = parse_task_answer('{"task": "spread the towel flat on the table."}', TABLE)
        self.assertEqual(label["task_id"], "a16_flatten_towel")
        label = parse_task_answer('{"task_id": "a16_flatten_towel", "task": "铺毛巾"}', TABLE)
        self.assertEqual(label["task"], "Spread the towel flat on the table")  # Chinese dropped, canonical used
        self.assertEqual(len(label["flags"]), 1)

    def test_unknown_and_unparsable(self):
        self.assertEqual(parse_task_answer('{"task_id": "fold", "task": "Fold"}', TABLE)["task_id"], "")
        self.assertEqual(parse_task_answer("no idea", TABLE)["flags"], ["模型输出无法解析"])
        self.assertEqual(parse_task_answer('{"task_id": "x", "task": "Stack the cups"}')["task_id"], "")

    def test_prompts(self):
        self.assertIn("`a16_flatten_towel`", build_task_prompt(30, TABLE))
        prompt = build_segment_prompt(12.0, TASK)
        self.assertIn("`close_gripper`", prompt)
        self.assertIn("每个运动间停顿", prompt)
        self.assertNotIn("subtask_id", build_segment_prompt(12.0, None, "Fold the towel"))
        views = build_segment_prompt(80.0, TASK, "", ["头部相机", "左夹爪腕部相机（上）"])
        self.assertIn("2 路视频", views)
        self.assertIn("腕部相机为准", views)


class SegmentsAnswerTests(unittest.TestCase):
    def test_clamped_sorted_and_without_overlap(self):
        answer = (
            '```json {"segments": ['
            '{"start": 4, "end": 7, "subtask_id": "move_left", "subtask": "Swing the gripper left"},'
            '{"start": -1, "end": 5, "subtask_id": "close_gripper", "subtask": ""},'
            '{"start": 9, "end": 30, "subtask_id": "fold", "subtask": "Fold it"},'
            '{"start": 8, "end": 8.1, "subtask_id": "move_left"}]} ```'
        )
        result = parse_segments_answer(answer, 12.0, TASK)["segments"]
        self.assertEqual([(s["start"], s["end"], s["subtask_id"]) for s in result],
                         [(0.0, 4.5, "close_gripper"), (4.5, 7.0, "move_left"), (9.0, 12.0, "")])
        self.assertEqual(result[0]["subtask"], "Close the left gripper")  # canonical fallback
        self.assertEqual(len(result[2]["flags"]), 1)  # id outside the task

    def test_unparsable(self):
        self.assertEqual(parse_segments_answer("sorry", 5.0, TASK), {"segments": [], "flags": ["模型输出无法解析"]})


class PlanningTests(unittest.TestCase):
    def test_sample_times_even_and_inside(self):
        times = sample_times(2.0, 5.0, 2.5)
        self.assertEqual(len(times), 6)
        self.assertTrue(((times > 2.0) & (times < 5.0)).all())

    def test_windows_overlap_for_long_stretches(self):
        self.assertEqual(windows(0, 30), [(0, 30)])
        self.assertEqual(windows(0, 100), [(0, 40), (35, 75), (70, 100)])

    def test_view_labels_and_tokens(self):
        self.assertEqual(view_label("head"), "头部相机")
        self.assertEqual(view_label("rgb_left_up"), "左夹爪腕部相机（上）")
        self.assertEqual(view_label("rgb_right_down"), "右夹爪腕部相机（下）")
        self.assertEqual(view_tokens((448, 252)), 14 * 8 / 2)
        self.assertEqual(view_tokens((256, 256)), 32)

    def test_snap_to_nearby_motion_edge(self):
        grid = np.arange(100) / 10
        active = np.zeros(99, dtype=bool)
        active[20:40] = True  # moving from 2.0 s to 4.0 s
        onsets, offsets = motion_edges(grid, active)
        self.assertEqual((list(onsets), list(offsets)), ([2.0], [4.0]))
        self.assertEqual(snap(2.5, onsets, 0, 10), 2.0)
        self.assertEqual(snap(3.0, onsets, 0, 10), 3.0)  # nothing within 0.75 s
        self.assertEqual(snap(2.5, onsets, 2.2, 10), 2.5)  # edge outside the stretch


class PoseCheckTests(unittest.TestCase):
    def setUp(self):
        self.state = np.zeros((20, 20), dtype=np.float32)
        self.state[:, 9] = self.state[:, 19] = 0.09
        self.good = np.ones(20, dtype=bool)

    def test_direction(self):
        self.state[:, 0] = np.linspace(0, -0.1, 20)  # left arm moves 10 cm to -x (left)
        self.assertEqual(pose_check("move_left", self.state, self.good, 0, 19, "left", True), [])
        self.assertIn("向左", pose_check("move_forward", self.state, self.good, 0, 19, "left", True)[0])
        self.assertEqual(pose_check("move_forward", self.state, self.good, 0, 19, "left", False), [])  # no gravity frame
        self.assertEqual(len(pose_check("move_up", self.state, self.good, 0, 19, "right", True)), 1)  # right arm still

    def test_single_frame_jump_is_ignored(self):
        self.state[:, 0] = np.linspace(0, -0.1, 20)
        self.state[12, 2] = 0.38  # one-frame pose jump upward
        self.assertEqual(pose_check("move_left", self.state, self.good, 0, 19, "left", True), [])
        self.good[5:15] = False  # invalid frames are not used at all
        self.state[5:15, 2] = 0.5
        self.assertEqual(pose_check("move_left", self.state, self.good, 0, 19, "left", True), [])

    def test_gripper(self):
        self.state[10:, 9] = 0.012  # left gripper closes
        self.assertEqual(pose_check("close_gripper", self.state, self.good, 0, 19, "left", True), [])
        self.assertEqual(len(pose_check("open_gripper", self.state, self.good, 0, 19, "left", True)), 1)
        self.assertEqual(pose_check("close_gripper", self.state, self.good, 0, 19, "both", True), [])


class HandsTests(unittest.TestCase):
    def test_hands_from_moving_share(self):
        n = 100
        idle, busy, some = np.zeros(n, bool), np.ones(n, bool), np.arange(n) % 2 == 0
        self.assertEqual(segment_hands({"left": busy, "right": idle}, 0, n), "left")
        self.assertEqual(segment_hands({"left": idle, "right": some}, 0, n), "right")
        self.assertEqual(segment_hands({"left": busy, "right": some}, 0, n), "both")
        self.assertEqual(segment_hands({"left": idle, "right": idle}, 0, n), "both")

    def test_probe_without_service(self):
        self.assertIsNone(probe(""))
        self.assertIsNone(probe("http://127.0.0.1:9", timeout=0.5))


class ServiceUrlTests(unittest.TestCase):
    def test_normalize(self):
        self.assertEqual(normalize_url(" 10.198.1.220:8780/ "), "http://10.198.1.220:8780")
        self.assertEqual(normalize_url("https://gpu.local"), "https://gpu.local")
        self.assertEqual(normalize_url(""), "")
        for bad in ("ftp://x:1", "http://:8780", "http://x:99999", "http://x:80?a=1"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                normalize_url(bad)

    def test_saved_url_overrides_default(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            self.assertEqual(load_url(root, "127.0.0.1:8780"), "http://127.0.0.1:8780")
            save_url(root, "10.0.0.5:9000")
            self.assertEqual(load_url(root, "127.0.0.1:8780"), "http://10.0.0.5:9000")
            save_url(root, "")  # cleared on the page: disabled, not back to the default
            self.assertEqual(load_url(root, "127.0.0.1:8780"), "")


if __name__ == "__main__":
    unittest.main()


class CoverTests(unittest.TestCase):
    def test_tiles_whole_stretch(self):
        from insight_capture.aruco_capture.preannotate import cover
        items = [{"start": 1.0, "end": 3.0}, {"start": 3.1, "end": 5.0}, {"start": 7.0, "end": 7.2}]
        out = cover(0.0, 10.0, items, 0.5)
        self.assertEqual(out[0][:2], (0.0, 1.0)); self.assertIsNone(out[0][2])        # leading gap -> other
        self.assertEqual(out[1][:2], (1.0, 3.1))                                        # tiny gap absorbed
        self.assertEqual(out[2][:2], (3.1, 5.0))
        self.assertEqual(out[-1][:2], (5.0, 10.0)); self.assertIsNone(out[-1][2])       # short item dropped, tail other
        for (a, b, _), (c, d, _) in zip(out, out[1:]):
            self.assertEqual(b, c)

    def test_empty_and_tiny_tail(self):
        from insight_capture.aruco_capture.preannotate import cover
        self.assertEqual(cover(0, 4, [], 0.5), [(0, 4, None)])
        out = cover(0, 4, [{"start": 0.2, "end": 3.8}], 0.5)
        self.assertEqual([(a, b) for a, b, _ in out], [(0, 4)])


def test_unlabelled_time_joins_previous_subtask_and_leading_is_dropped():
    from insight_capture.aruco_capture.preannotate import MERGED_FLAG, OTHER, fold_unsure

    def seg(a, b, subtask):
        return {"start_s": a, "end_s": b, "subtask": subtask, "flags": []}

    out = fold_unsure([
        seg(0, 1, OTHER),          # leading: dropped
        seg(1, 3, "pick"),
        seg(3, 4, OTHER),          # joins "pick"
        seg(4, 6, "place"),
        seg(6, 7, OTHER),          # trailing: joins "place"
    ])
    assert [(s["start_s"], s["end_s"], s["subtask"]) for s in out] == [
        (1, 4, "pick"), (4, 7, "place"),
    ]
    assert out[0]["flags"] == [MERGED_FLAG] and out[1]["flags"] == [MERGED_FLAG]
    assert fold_unsure([seg(0, 5, OTHER)]) == []


def test_undecodable_frames_are_replaced_not_dropped():
    from insight_capture.aruco_capture.preannotate import CameraFrames

    frames = CameraFrames.__new__(CameraFrames)
    frames.stamps = np.arange(6) / 10
    colours = {0.0: None, 0.1: 10, 0.2: None, 0.3: 30, 0.4: 40, 0.5: None}
    frames.image = lambda t: None if colours[round(t, 1)] is None else np.full((4, 4, 3), colours[round(t, 1)], np.uint8)
    encoded = frames.encoded(frames.stamps)
    assert len(encoded) == 6   # one per requested time: later frames keep their place
    assert encoded[0] == encoded[1] and encoded[2] == encoded[1] and encoded[5] == encoded[4]
    assert encoded[3] != encoded[1]



def test_label_prompt_and_answer():
    from insight_capture.vlm_service.prompt import build_label_prompt, parse_label_answer

    prompt = build_label_prompt([(0.0, 3.0), (3.0, 7.5)], TASK, previous="Close the left gripper")
    assert "片段 2：3.0–7.5 秒" in prompt and "close_gripper" in prompt and "不要改动" in prompt
    labels = parse_label_answer(
        '{"segments": [{"index": 2, "subtask_id": "move_left", "subtask": "Move left", "confidence": 0.9}, '
        '{"index": 1, "subtask": "Close the left gripper"}]}', 2, TASK)
    assert [l["subtask_id"] for l in labels] == ["close_gripper", "move_left"]   # matched by index, then text
    assert labels[1]["confidence"] == 0.9
    skipped = parse_label_answer('{"segments": [{"index": 1, "subtask_id": "fly", "subtask": "Fly"}]}', 2, TASK)
    assert skipped[0]["subtask_id"] == "" and skipped[0]["flags"] and skipped[1]["flags"] == ["模型没有标注这一段"]
    assert parse_label_answer("not json", 1, TASK)[0]["flags"] == ["模型输出无法解析"]


def test_label_groups_follow_time_and_window():
    from insight_capture.aruco_capture.preannotate import label_groups

    spans = [(20, 30), (0, 5), (5, 12), (12, 20), (30, 60), (90, 95)]
    assert label_groups(spans) == [[1, 2, 3, 0], [4], [5]]   # 0–30 s; 30–60 alone (would pass 45 s); 30 s gap


def test_translate_answer_keeps_order_ids_and_untranslated_text():
    from insight_capture.vlm_service.prompt import build_translate_prompt, parse_translate_answer

    items = [{"task": "左手开合", "subtask": "闭合夹爪"}, {"task": "平铺毛巾", "subtask": ""}]
    assert "a16_flatten_towel" in build_translate_prompt(items, TABLE)
    answer = (
        '{"items": [{"task": "Open and close the left gripper", "subtask": "Close the gripper", '
        '"task_id": "a01_move_gripper_left", "subtask_id": "close_gripper"}, '
        '{"task": "铺平毛巾", "subtask": "Extra", "task_id": "a16_flatten_towel", "subtask_id": "close_gripper"}]}'
    )
    first, second = parse_translate_answer(answer, items, TABLE)["items"]
    assert (first["task"], first["task_id"], first["subtask_id"]) == ("Open and close the left gripper", "a01_move_gripper_left", "close_gripper")
    assert second["task"] == "平铺毛巾" and second["flags"]        # still Chinese: kept, flagged
    assert second["subtask"] == ""                                # empty source stays empty
    assert second["subtask_id"] == ""                             # not a subtask of that task
    assert parse_translate_answer('{"items": []}', items, TABLE)["items"] == []


def test_translate_skips_items_without_chinese():
    from insight_capture.aruco_capture.preannotate import translate

    out = translate("http://unused", [{"task": "Pick the cup", "subtask": ""}])
    assert out == [{"task": "Pick the cup", "subtask": "", "task_id": "", "subtask_id": "", "flags": []}]


def test_translate_uses_the_segments_chosen_task_for_subtask_ids():
    from insight_capture.vlm_service.prompt import build_translate_prompt, parse_translate_answer

    items = [{"task": "", "subtask": "向左移动", "task_id": "a01_move_gripper_left"}]
    assert "已选定动作表 task `a01_move_gripper_left`" in build_translate_prompt(items, TABLE)
    answer = '{"items": [{"task": "", "subtask": "Move the left gripper to the left", "task_id": "", "subtask_id": "move_left"}]}'
    row = parse_translate_answer(answer, items, TABLE)["items"][0]
    assert (row["task_id"], row["subtask_id"], row["task"]) == ("a01_move_gripper_left", "move_left", "")
