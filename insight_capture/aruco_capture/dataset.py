"""Uniform-grid QC and strict contiguous LeRobot v3 export."""

import fcntl
import json
import math
import shutil
import sqlite3
import tempfile
from pathlib import Path

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.compute as pc
import pyarrow.parquet as pq

from insight_capture.postprocess.datasets.lerobot import (
    ARM_STATE_NAMES,
    FfmpegVideoWriter,
    _directory_size,
    _feature_stats,
    _video_feature,
    _write_tasks,
)
from insight_capture.runtime.mapping.geometry import rotation_distance_deg
from .capture import write_json
from . import export_views, teleop
from .pose_track import OFFLINE_DB, pose_settings, smooth_arm

# Ported from the auto_pause episode splitter in
# insight_capture/legacy/umi_zarr.py: a hand is "idle" once its linear,
# angular and gripper speed all sit below these thresholds. Pauses of at
# least DEFAULT_IDLE_DURATION_S separate tasks (the operator resetting the
# scene); shorter ones stay inside a segment, where the VLM splits subtasks.
DEFAULT_IDLE_DURATION_S = 2.0
DEFAULT_IDLE_LINEAR_SPEED_M_S = 0.02
DEFAULT_IDLE_ANGULAR_SPEED_DEG_S = 10.0
DEFAULT_IDLE_GRIPPER_SPEED_M_S = 0.005
DEFAULT_IDLE_GAP_TOLERANCE_S = 0.15
DEFAULT_MINIMUM_SEGMENT_DURATION_S = 1.0


def connect(path):
    return sqlite3.connect(f"file:{path / 'capture.sqlite3'}?mode=ro", uri=True)


def nearest(times, grid, tolerance, unique=False):
    if not len(times):
        return np.zeros(len(grid), dtype=int), np.zeros(len(grid), dtype=bool)
    right = np.clip(np.searchsorted(times, grid), 0, len(times) - 1)
    left = np.maximum(right - 1, 0)
    indices = np.where(abs(times[left] - grid) <= abs(times[right] - grid), left, right)
    valid = abs(times[indices] - grid) <= tolerance
    if unique:
        candidates = np.flatnonzero(valid)
        ordered = candidates[
            np.argsort(abs(times[indices[candidates]] - grid[candidates]))
        ]
        _, first = np.unique(indices[ordered], return_index=True)
        valid[:] = False
        valid[ordered[first]] = True
    return indices, valid


def _head_clock(rows):
    """Head frame times on the host timeline, plus the measured frame period.

    Insight9 header stamps are evenly spaced, while host receive times jitter
    by ~10 ms; shifting the stamps by the minimal observed receive latency
    keeps the stamps' spacing on the same timeline as the other host-stamped
    streams. Falls back to receive time if stamps are missing."""
    if not rows:
        return np.zeros(0), np.zeros(0, int), np.zeros(0, int), None
    rowid = np.array([r[0] for r in rows])
    receive = np.array([r[1] for r in rows], float)
    stamp = np.array([r[2] or 0 for r in rows], np.int64)
    if (stamp > 0).all():
        order = np.argsort(stamp, kind="stable")
        seconds = stamp[order] / 1e9
        times = seconds + np.percentile(receive[order] - seconds, 1)
    else:
        order = np.argsort(receive, kind="stable")
        times = receive[order]
    steps = np.diff(times)
    period = float(np.median(steps[steps > 0])) if (steps > 0).any() else None
    return times, rowid[order], stamp[order], period


def _offsets(times, indices, valid, reference):
    if not valid.any():
        return None
    gap = np.abs(times[indices[valid]] - reference[valid]) * 1000
    return {
        "p50": round(float(np.percentile(gap, 50)), 2),
        "p95": round(float(np.percentile(gap, 95)), 2),
        "max": round(float(gap.max()), 2),
    }


JOINT_NAMES = [f"{s}.joint{i}_deg" for s in ("left", "right") for i in range(1, teleop.JOINTS + 1)]
JOINT_FEATURES = {
    key: {"dtype": "float32", "shape": [2 * teleop.JOINTS], "names": JOINT_NAMES}
    for key in ("observation.joints", "action.joints")
}


def is_teleop(meta):
    return meta.get("capture_mode") == "teleop"


def align(path, extras=None):
    """Session rows on the uniform grid. ``extras`` (a dict), when given,
    receives the teleop joint columns: "joints" (measured, n x 14 deg),
    "joint_commands" (commanded, falling back to measured while the teleop
    program sends none) and their validity."""
    meta = json.loads((path / "session.json").read_text())
    if meta["status"] != "stopped":
        raise ValueError("请先停止录制；中断录制保留原始 SQLite，暂不导出")
    config = meta["config"]
    fps = int(config.get("fps", 20))
    if fps <= 0 or fps > 120:
        raise ValueError("fps 必须在 1–120 范围内")
    grid = np.arange(int(np.ceil(meta["duration_s"] * fps))) / fps
    tolerance = config.get("sync_tolerance_ms", 40) / 1000
    state, valid = (
        np.zeros((len(grid), 20), np.float32),
        np.zeros((len(grid), 20), bool),
    )
    video, ratios, masks, offsets = {}, {}, {}, {}
    teleop_mode = is_teleop(meta)
    track = pose_settings(path, meta)
    if teleop_mode:
        # Robot poses: exact, nothing to recompute or smooth.
        track = {"source": "teleop", "filter_hz": 0.0, "offline": None}
        pose_db, correction = None, np.eye(4)
    elif track["source"] == "offline":
        if not (path / OFFLINE_DB).is_file():
            raise ValueError("离线重算结果不存在，请重新离线重算或切回实时轨迹")
        pose_db = sqlite3.connect(f"file:{path / OFFLINE_DB}?mode=ro", uri=True)
        correction = np.eye(4)
    else:
        pose_db = None
        # Sessions migrated to the gravity frame keep their raw live poses;
        # rotate them on read (an offline recompute already uses the new frame).
        correction = np.array(meta.get("live_pose_correction", np.eye(4)), float)
    with connect(path) as db:
        # Insight9 is the master clock: each grid row is bound to the head
        # frame nearest to it (within half a frame period, so an fps that
        # equals or divides the camera rate never aliases), and every other
        # stream is then matched against that frame's own time — not the
        # nominal grid tick — so `sync_tolerance_ms` is the true
        # inter-device offset.
        head_times, head_rowids, head_stamps, period = _head_clock(
            db.execute(
                "SELECT rowid,t,stamp_ns FROM samples WHERE kind='image' AND name='head' ORDER BY t"
            ).fetchall()
        )
        head_window = (period or 1 / fps) / 2 + 0.002
        hi, hf = nearest(head_times, grid, head_window, unique=True)
        reference = np.where(hf, head_times[hi], grid) if len(head_times) else grid
        video["head"] = (
            head_rowids[hi] if len(head_times) else np.zeros(len(grid), int),
            hf,
        )
        masks["video.head"] = hf
        ratios["video.head"] = float(hf.mean()) if len(grid) else 0

        # Pose rows are written with the same source stamp as the head
        # image they were computed from, so they pair with it exactly.
        rows = (pose_db or db).execute(
            "SELECT t,stamp_ns,payload FROM samples WHERE kind='pose' ORDER BY t"
        ).fetchall()
        if pose_db:
            pose_db.close()
        by_stamp = {r[1]: k for k, r in enumerate(rows) if r[1]}
        indices = np.zeros(len(grid), int)
        fresh = np.zeros(len(grid), bool)
        for i in np.flatnonzero(hf):
            k = by_stamp.get(int(head_stamps[hi[i]]))
            if k is not None:
                indices[i], fresh[i] = k, True
        if not by_stamp:
            indices, fresh = nearest(
                np.array([r[0] for r in rows]), reference, head_window, unique=True
            )
            fresh &= hf
        poses = [json.loads(r[2]) for r in rows]
        reasons = {"left": [None] * len(grid), "right": [None] * len(grid)}
        robot = None
        if teleop_mode:
            settings = teleop.settings({"teleop": meta.get("teleop") or (config.get("teleop") or {})})
            rows_of = lambda name: db.execute(  # noqa: E731
                "SELECT t,stamp_ns,payload FROM samples WHERE kind='robot' AND name=? ORDER BY t", (name,)
            ).fetchall()
            stream = teleop.series(rows_of("arms"), settings)
            direct_rows = rows_of("marvin")
            # The controller's own state when the session has it (read off the
            # controller link); recordings made before that use the stream.
            robot = teleop.series_direct(direct_rows, rows_of("gripper"), settings) if direct_rows else stream
            if direct_rows:
                robot["stage"] = stream["stage"]
                for side in ("left", "right"):
                    if not robot[side]["width_ok"].any():
                        # No motor replies recorded: the stream's openings.
                        for key in ("width", "width_ok", "width_t", "measured"):
                            robot[side][key] = stream[side][key]
            joints = np.zeros((len(grid), 2 * teleop.JOINTS), np.float32)
            joints_ok = np.zeros((len(grid), 2), bool)
            commands = np.zeros((len(grid), 2 * teleop.JOINTS), np.float32)
            commands_ok = np.zeros((len(grid), 2), bool)
            measured = []
        for side, offset in [("left", 0), ("right", 10)]:
            target = config["arms"][side]
            if robot is not None:
                arm, times = robot[side], robot["times"]
                gap = settings["max_sample_gap_s"]
                matrices, ok = teleop.interpolate_poses(times, arm["tip"], arm["tip_ok"], reference, gap, tolerance)
                ok &= hf
                for i in range(len(grid)):
                    reasons[side][i] = None if ok[i] else ("teleop_stream_missing" if hf[i] else "missing_head_frame")
                state[ok, offset : offset + 3] = matrices[ok, :3, 3]
                state[ok, offset + 3 : offset + 9] = matrices[ok, :2, :3].reshape(-1, 6)
                valid[ok, offset : offset + 9] = True
                gripper_t, gripper_w = teleop.gripper_series(arm)
                width, gok = teleop.interpolate_linear(
                    gripper_t, gripper_w, np.ones(len(gripper_t), bool), reference,
                    settings["max_gripper_gap_s"], tolerance,
                )
                gok &= hf
                state[gok, offset + 9] = width[gok, 0]
                valid[gok, offset + 9] = True
                if arm["width_ok"].any():
                    measured.append(float(arm["measured"][arm["width_ok"]].mean()))
                k = 0 if side == "left" else 1
                columns = slice(k * teleop.JOINTS, (k + 1) * teleop.JOINTS)
                value, jok = teleop.interpolate_linear(times, arm["joints"], arm["joints_ok"], reference, gap, tolerance)
                joints[:, columns], joints_ok[:, k] = value, jok & hf
                value, cok = teleop.hold(times, arm["command"], arm["command_ok"], reference, gap)
                commands[:, columns] = np.where(cok[:, None], value, joints[:, columns])
                commands_ok[:, k] = (cok | jok) & hf
            for i in np.flatnonzero(fresh) if robot is None else []:
                pose = poses[indices[i]].get(target, {})
                reasons[side][i] = pose.get("reason")
                if pose.get("valid"):
                    matrix = np.array(pose["matrix"])
                    if matrix.shape == (4, 4) and np.isfinite(matrix).all():
                        matrix = correction @ matrix
                        state[i, offset : offset + 9] = np.r_[
                            matrix[:3, 3], matrix[:2, :3].reshape(-1)
                        ]
                        valid[i, offset : offset + 9] = True
            if robot is None:
                smooth_arm(
                    state[:, offset : offset + 9],
                    valid[:, offset : offset + 9].all(1),
                    fps,
                    track["filter_hz"],
                )
            # Teleop openings come from the robot above, not the hand encoders.
            rows_g = [] if robot is not None else db.execute(
                "SELECT t,payload FROM samples WHERE kind='gripper' AND name=? ORDER BY t",
                (side,),
            ).fetchall()
            gripper_times = np.array([r[0] for r in rows_g])
            gi, gf = nearest(gripper_times, reference, tolerance)
            if robot is None:
                offsets["gripper." + side] = _offsets(gripper_times, gi, gf, reference)
            for i in np.flatnonzero(gf):
                value = json.loads(rows_g[gi[i]][1])
                if value.get("valid") and np.isfinite(value["width_m"]):
                    state[i, offset + 9], valid[i, offset + 9] = value["width_m"], True
            for key, mask in [
                ("position", valid[:, offset : offset + 3].all(1)),
                ("rotation", valid[:, offset + 3 : offset + 9].all(1)),
                ("gripper", valid[:, offset + 9]),
            ]:
                masks[side + "." + key] = mask
                ratios[side + "." + key] = float(mask.mean()) if len(grid) else 0
        for name in [x["name"] for x in config.get("rgb", [])]:
            rows_v = db.execute(
                "SELECT rowid,t FROM samples WHERE kind='image' AND name=? ORDER BY t",
                (name,),
            ).fetchall()
            image_times = np.array([r[1] for r in rows_v])
            vi, vf = nearest(image_times, reference, tolerance, unique=True)
            offsets["video." + name] = _offsets(image_times, vi, vf, reference)
            video[name] = (
                np.array([rows_v[i][0] for i in vi])
                if rows_v
                else np.zeros(len(grid), int),
                vf,
            )
            masks["video." + name] = vf
            ratios["video." + name] = float(vf.mean()) if len(grid) else 0
    all_valid = valid.all(1)
    for _, mask in video.values():
        all_valid &= mask
    ratios["all_required"] = float(all_valid.mean()) if len(grid) else 0
    masks["all_required"] = all_valid
    refinement = (
        None
        if teleop_mode
        else (track["offline"] or {}).get("corner_refinement")
        if track["source"] == "offline"
        else config["cube_marker_relative_localization"].get("corner_refinement", "none")
    )
    report = {
        "missing_intervals": {
            name: intervals(~mask, fps) for name, mask in masks.items()
        },
        "expected_frames": len(grid),
        "fps": fps,
        "duration_s": meta["duration_s"],
        "valid_ratios": ratios,
        "state_dimension_valid_ratios": dict(
            zip(
                [f"{s}.{n}" for s in ("left", "right") for n in ARM_STATE_NAMES],
                valid.mean(0).tolist() if len(grid) else [0] * 20,
            )
        ),
        "queue_drops": meta.get("queue_drops", {}),
        "error": meta.get("error"),
        "sync_policy": "rows anchored on Insight9 frames (source stamp); other streams nearest host receive time to that frame; head VIO interpolated at image source stamp",
        "sync_tolerance_ms": tolerance * 1000,
        "head_period_ms": round(period * 1000, 3) if period else None,
        "sync_offsets_ms": offsets,
        "pose_trajectory": {
            "source": track["source"],
            "corner_refinement": refinement,
            "filter": (
                f"hampel(7, 3 sigma) + zero-phase butterworth(2) {track['filter_hz']:g} Hz"
                if track["filter_hz"]
                else "none"
            ),
        },
        "capture_mode": "teleop" if teleop_mode else "umi",
    }
    if robot is not None:
        times = robot["times"]
        steps = np.diff(times)
        direct = robot.get("source") == "direct"
        report["sync_policy"] = (
            "rows anchored on Insight9 frames (source stamp); robot state ("
            + ("read off the Marvin controller link, kernel receive stamp" if direct
               else "sender stamp shifted by the minimal receive latency")
            + ") interpolated at each frame: position linear, rotation slerp, gripper linear at "
            "the motor feedback time; commanded joints held"
        )
        report["pose_trajectory"].update(
            tool=settings["tool"], frame=settings["frame"], rotate_to_model_deg=settings["rotate_to_model_deg"],
        )
        report["teleop"] = {
            "robot_source": "controller" if direct else "teleop_stream",
            "robot_samples": int(len(times)),
            "robot_rate_hz": round(1 / float(np.median(steps)), 1) if len(steps) and np.median(steps) > 0 else 0,
            "max_robot_gap_ms": round(float(steps.max()) * 1000, 1) if len(steps) else None,
            "gripper_measured_ratio": round(float(np.mean(measured)), 3) if measured else 0,
            "stages": {k: robot["stage"].count(k) for k in dict.fromkeys(robot["stage"]) if k},
            "joints_valid_ratio": float(joints_ok.all(1).mean()) if len(grid) else 0,
        }
        if extras is not None:
            extras.update(
                joints=joints, joints_ok=joints_ok.all(1),
                joint_commands=commands, joint_commands_ok=commands_ok.all(1),
            )
    return meta, grid, state, video, all_valid, report, reasons


def intervals(mask, fps):
    edges = np.diff(np.r_[False, mask, False].astype(int))
    return [
        [float(a / fps), float(b / fps)]
        for a, b in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1))
    ]


def export_runs(grid, good, segments):
    runs = []
    for segment in segments:
        selected = np.flatnonzero(
            good & (grid >= segment["start_s"]) & (grid < segment["end_s"])
        )
        for run in np.split(selected, np.flatnonzero(np.diff(selected) != 1) + 1):
            if len(run) >= 3:
                runs.append((run, segment_label(segment)))
    return runs


def segment_label(segment):
    """Episode labels of a segment: free-form text plus optional action-table ids."""
    return {
        "task": segment["task"].strip(),
        "hands": segment.get("hands", "both"),
        "subtask": segment.get("subtask", "").strip(),
        "task_id": segment.get("task_id", "").strip(),
        "subtask_id": segment.get("subtask_id", "").strip(),
        "start_s": float(segment["start_s"]),
        "end_s": float(segment["end_s"]),
    }


def validate_segments(segments, duration):
    if not isinstance(segments, list):
        raise ValueError("片段必须为列表")
    previous = 0.0
    for item in segments:
        start, end, task = float(item["start_s"]), float(item["end_s"]), item["task"]
        if not (
            np.isfinite([start, end]).all()
            and previous <= start < end <= duration + 1e-6
        ):
            raise ValueError("片段须按时间排序、不重叠，且位于录制范围内")
        if not isinstance(task, str) or not task.strip():
            raise ValueError("任务文本不能为空")
        if item.get("hands", "both") not in ("left", "right", "both"):
            raise ValueError("参与手臂须为 left、right 或 both")
        if not isinstance(item.get("subtask", ""), str):
            raise ValueError("子任务须为文本，可留空")
        if not all(isinstance(item.get(k, ""), str) for k in ("task_id", "subtask_id")):
            raise ValueError("task_id / subtask_id 须为文本，可留空")
        previous = end


def _coordinate_frame(meta):
    # Sessions recorded before gravity alignment carry no reference_frame.
    return meta.get("reference_frame", "first synchronized head IMU pose")


def _rotation_matrix_from_6d(row01):
    row0, row1 = row01[:3], row01[3:6]
    return np.array([row0, row1, np.cross(row0, row1)])


def arm_stationary(
    state,
    fps,
    offset,
    linear_m_s=DEFAULT_IDLE_LINEAR_SPEED_M_S,
    angular_deg_s=DEFAULT_IDLE_ANGULAR_SPEED_DEG_S,
    gripper_m_s=DEFAULT_IDLE_GRIPPER_SPEED_M_S,
):
    """Per frame interval, whether the arm whose state starts at `offset` is still."""
    position = state[:, offset : offset + 3].astype(np.float64)
    rotation = np.stack(
        [_rotation_matrix_from_6d(row) for row in state[:, offset + 3 : offset + 9]]
    )
    opening = state[:, offset + 9].astype(np.float64)
    linear_speed = np.linalg.norm(np.diff(position, axis=0), axis=1) * fps
    angular_speed = (
        np.array(
            [
                rotation_distance_deg(rotation[i], rotation[i + 1])
                for i in range(len(state) - 1)
            ]
        )
        * fps
    )
    gripper_speed = np.abs(np.diff(opening)) * fps
    return (
        (linear_speed <= linear_m_s)
        & (angular_speed <= angular_deg_s)
        & (gripper_speed <= gripper_m_s)
    )


def suggest_pause_segments(
    grid,
    state,
    good,
    fps,
    *,
    idle_duration_s=DEFAULT_IDLE_DURATION_S,
    idle_linear_speed_m_s=DEFAULT_IDLE_LINEAR_SPEED_M_S,
    idle_angular_speed_deg_s=DEFAULT_IDLE_ANGULAR_SPEED_DEG_S,
    idle_gripper_speed_m_s=DEFAULT_IDLE_GRIPPER_SPEED_M_S,
    idle_gap_tolerance_s=DEFAULT_IDLE_GAP_TOLERANCE_S,
    minimum_duration_s=DEFAULT_MINIMUM_SEGMENT_DURATION_S,
    duration_s=None,
):
    """静止分段：以双臂同时静止的长停顿为界，给出 task 级的片段草稿。

    静止检测移植自 main 分支 `insight_capture/legacy/umi_zarr.py` 的
    `auto_pause`：双臂线速度、角速度、开合速度同时低于阈值视为静止，
    短于 `idle_gap_tolerance_s` 的运动当作抖动并入静止。静止持续
    `idle_duration_s`（默认 2 秒）以上视为 task 之间的停顿（操作者在复位
    现场），停顿不论多长都整段丢弃——片段从动作开始的那一帧起、到动作
    结束的那一帧止，录制首尾的长停顿同样去掉；更短的停顿留在片段内，
    由预标注模型切分 subtask。短于 `minimum_duration_s` 的零碎动作丢弃。
    只在 `good`（双臂位姿、开合度与全部视频同时有效）的相邻帧之间判断
    静止，缺失或跳变数据不会被误判为停顿。返回的片段 `task` 留空，
    必须由人工填写后才能通过 `validate_segments` 保存。
    """
    frame_count = len(grid)
    if frame_count < 2:
        return []
    stationary = good[:-1] & good[1:]
    for offset in (0, 10):
        stationary &= arm_stationary(
            state,
            fps,
            offset,
            idle_linear_speed_m_s,
            idle_angular_speed_deg_s,
            idle_gripper_speed_m_s,
        )

    maximum_gap_intervals = int(math.floor(idle_gap_tolerance_s * fps))
    moving_padded = np.concatenate(([False], ~stationary, [False])).astype(np.int8)
    moving_changes = np.flatnonzero(np.diff(moving_padded)).reshape(-1, 2)
    for start, end in moving_changes:
        if end - start <= maximum_gap_intervals and start > 0 and end < len(stationary):
            stationary[start:end] = True

    # Interval i lies between frames i and i + 1, so an idle run of
    # intervals [start, end) holds frames start..end still: frame start ends
    # the previous motion and frame end begins the next one. Everything in
    # between is dropped (at the recording's edges, up to the edge itself).
    minimum_idle_intervals = max(1, int(math.ceil(idle_duration_s * fps)))
    resting = np.zeros(frame_count, dtype=bool)
    padded = np.concatenate(([False], stationary, [False])).astype(np.int8)
    for start, end in np.flatnonzero(np.diff(padded)).reshape(-1, 2):
        if end - start >= minimum_idle_intervals:
            resting[(start + 1 if start > 0 else 0) : (end if end < len(stationary) else frame_count)] = True

    minimum_frames = max(1, int(math.ceil(minimum_duration_s * fps)))
    limit = float(duration_s) if duration_s is not None else float(grid[-1]) + 1.0 / fps
    segments = []
    active = np.concatenate(([False], ~resting, [False])).astype(np.int8)
    for start_index, end_index in np.flatnonzero(np.diff(active)).reshape(-1, 2):
        # Trim each draft to the frames that actually have video and both
        # arms, so it never starts before the first usable frame or runs
        # past the last one (or past the end of the recording).
        usable = np.flatnonzero(good[start_index:end_index])
        if not len(usable):
            continue
        first, last = start_index + usable[0], start_index + usable[-1]
        if last + 1 - first < minimum_frames:
            continue
        segments.append(
            {
                "start_s": round(float(grid[first]), 3),
                # Floor, not round: rounding up could land a fraction of a
                # millisecond past the recording and fail validate_segments.
                "end_s": math.floor(min(float(grid[last]) + 1.0 / fps, limit) * 1000)
                / 1000,
                "task": "",
                "subtask": "",
                "task_id": "",
                "subtask_id": "",
                "hands": "both",
            }
        )
    return segments


def _capture_role(name):
    if name == "head":
        return "head"
    if name.startswith("rgb_left"):
        return "left_hand"
    if name.startswith("rgb_right"):
        return "right_hand"
    return name


def _modality(video_names, views=None, joints=False):
    """meta/modality.json for a fixed left+right session (offsets 0/10 into
    the 20-dim state, matching ARM_STATE_NAMES). Adapted from the merged
    UMI pipeline's ``_modality()`` in postprocess/datasets/lerobot.py, which
    targets a dynamic 1-or-2-hand ``CameraSpec`` model that doesn't apply
    here — this build only claims keys that exist in this module's own
    parquet output (e.g. ``action``, not ``actions``; no per-video
    timestamp/validity columns, since export() doesn't write any)."""
    state, action = {}, {}
    for side, offset in (("left", 0), ("right", 10)):
        blocks = {
            f"{side}_end_effector_position": (offset, offset + 3, "m"),
            f"{side}_end_effector_rotation_6d": (offset + 3, offset + 9, "rotation_6d"),
            f"{side}_gripper_width": (offset + 9, offset + 10, "m"),
        }
        for name, (start, end, unit) in blocks.items():
            state[name] = {
                "original_key": "observation.state",
                "indices": list(range(start, end)),
                "unit": unit,
            }
            action[name] = {**state[name], "original_key": "action"}
    if joints:
        for side, offset in (("left", 0), ("right", teleop.JOINTS)):
            indices = list(range(offset, offset + teleop.JOINTS))
            state[f"{side}_arm_joints"] = {"original_key": "observation.joints", "indices": indices, "unit": "deg"}
            action[f"{side}_arm_joints"] = {"original_key": "action.joints", "indices": indices, "unit": "deg"}
    return {
        "state": state,
        "action": action,
        "video": {
            name: {
                "original_key": "observation.images." + name,
                "source_camera": (views or {}).get(name, {}).get("source", name),
                "capture_role": _capture_role((views or {}).get(name, {}).get("source", name)),
                **({"view": views[name]["id"]} if views and name in views else {}),
            }
            for name in video_names
        },
        "annotation": {
            "task": {"original_key": "task_index", "metadata": "meta/tasks.parquet"}
        },
    }


HEAD_POSE_NAMES = ["x", "y", "z", "r00", "r01", "r02", "r10", "r11", "r12"]
GRAVITY_REFERENCE = np.array([0.0, 0.0, -9.81])


class HeadPose:
    """Per-frame head RGB camera pose and gravity in that camera, for exported grid indices.

    pose = reference_from_vio_world @ world_from_imu(head image stamp) @ imu_from_rgb (the chain
    export_views.Renderer.project uses). The reference frame is z up, so gravity there is (0, 0, -9.81).
    Sessions without VIO or the IMU extrinsic give NaN with valid=False.
    """

    def __init__(self, meta, db, video):
        from insight_capture.runtime.mapping.geometry import matrix_from_pose

        from .pose_track import _vio_lookup

        self.matrix_from_pose = matrix_from_pose
        self.db = db
        self.rowids, self.found = video.get("head", (None, None))
        self.reference = np.array(meta.get("reference_from_vio_world", np.eye(4)), float)
        self.imu_from_rgb = np.array(meta["imu_from_rgb"], float) if meta.get("imu_from_rgb") else None
        # Teleop states are in the robot frame W, not the head VIO frame: no head pose to pair them with.
        usable = (
            self.imu_from_rgb is not None and self.rowids is not None
            and meta["config"].get("vio_enabled", True) and not is_teleop(meta)
        )
        self.vio = _vio_lookup(db) if usable else None

    def columns(self, indices):
        pose = np.full((len(indices), 9), np.nan, np.float32)
        gravity = np.full((len(indices), 3), np.nan, np.float32)
        valid = np.zeros(len(indices), bool)
        if self.vio is None:
            return pose, gravity, valid
        for k, i in enumerate(indices):
            if not self.found[i]:
                continue
            stamp = self.db.execute("SELECT stamp_ns FROM samples WHERE rowid=?", (int(self.rowids[i]),)).fetchone()
            head = self.vio(int(stamp[0])) if stamp and stamp[0] else None
            if head is None:
                continue
            camera = self.reference @ self.matrix_from_pose(head) @ self.imu_from_rgb
            pose[k] = np.r_[camera[:3, 3], camera[:2, :3].reshape(-1)]
            gravity[k] = camera[:3, :3].T @ GRAVITY_REFERENCE
            valid[k] = True
        return pose, gravity, valid


HEAD_FEATURES = {
    "observation.head_pose": {"dtype": "float32", "shape": [9], "names": HEAD_POSE_NAMES},
    "observation.gravity": {"dtype": "float32", "shape": [3], "names": ["gx", "gy", "gz"]},
    "valid.head_pose": {"dtype": "bool", "shape": [1], "names": None},
}


def _head_stats(columns):
    stats = {}
    for key in ("observation.head_pose", "observation.gravity"):
        values = np.array(columns[key], dtype=np.float64)
        values = values[np.isfinite(values).all(1)] if len(values) else values
        if len(values):
            stats[key] = _feature_stats(values)
    return stats


def _arrow_type(key):
    if key in ("observation.state", "action"):
        return pa.list_(pa.float32(), 20)
    if key == "observation.head_pose":
        return pa.list_(pa.float32(), 9)
    if key == "observation.gravity":
        return pa.list_(pa.float32(), 3)
    if key in JOINT_FEATURES:
        return pa.list_(pa.float32(), 2 * teleop.JOINTS)
    if key in ("timestamp", "source_time_s"):
        return pa.float32()
    if key in ("valid.frame", "valid.head_pose"):
        return pa.bool_()
    return pa.int64()


def export(path):
    meta, grid, state, video, good, report, _reasons = align(path)
    if is_teleop(meta):
        raise ValueError("遥操作录制请在“处理与导出”页导出到数据集文件夹")
    segments = json.loads((path / "segments.json").read_text())
    validate_segments(segments, meta["duration_s"])
    fps = report["fps"]
    runs = export_runs(grid, good, segments)
    if not runs:
        raise ValueError(
            "没有可导出片段：先标注任务，且每段至少连续 3 帧的视频、双臂位姿与开合度均有效"
        )
    destination = path / "lerobot"
    if destination.exists():
        raise ValueError("lerobot 已存在；请先移走旧导出目录后重试")
    tasks = list(dict.fromkeys(label["task"] for _, label in runs))
    features = {
        key: {
            "dtype": "float32",
            "shape": [20],
            "names": [f"{s}.{n}" for s in ("left", "right") for n in ARM_STATE_NAMES],
        }
        for key in ("observation.state", "action")
    }
    for key in ("timestamp", "source_time_s"):
        features[key] = {"dtype": "float32", "shape": [1], "names": None}
    for key in ("frame_index", "episode_index", "index", "task_index"):
        features[key] = {"dtype": "int64", "shape": [1], "names": None}
    features["valid.frame"] = {"dtype": "bool", "shape": [1], "names": None}
    features.update(HEAD_FEATURES)
    with (
        tempfile.TemporaryDirectory(prefix=".export-", dir=path) as temporary,
        connect(path) as db,
    ):
        root = Path(temporary) / "lerobot"
        head_pose = HeadPose(meta, db, video)
        writers, columns, episodes, offset = {}, {key: [] for key in features}, [], 0
        try:
            for episode, (run, label) in enumerate(runs):
                indices, following = run[:-1], run[1:]
                length = len(indices)
                values = {
                    "observation.state": state[indices],
                    "action": state[following],
                    "timestamp": np.arange(length, dtype=np.float32) / fps,
                    "source_time_s": grid[indices].astype(np.float32),
                    "frame_index": np.arange(length),
                    "episode_index": np.full(length, episode),
                    "index": np.arange(offset, offset + length),
                    "task_index": np.full(length, tasks.index(label["task"])),
                    "valid.frame": np.ones(length, dtype=bool),
                }
                (
                    values["observation.head_pose"],
                    values["observation.gravity"],
                    values["valid.head_pose"],
                ) = head_pose.columns(indices)
                for key, value in values.items():
                    columns[key].extend(value.tolist())
                row = {
                    "episode_index": episode,
                    "length": length,
                    "tasks": [label["task"]],
                    "participating_hands": label["hands"],
                    "subtask": label["subtask"],
                    "task_id": label["task_id"],
                    "subtask_id": label["subtask_id"],
                    "dataset_from_index": offset,
                    "dataset_to_index": offset + length,
                    "data/chunk_index": 0,
                    "data/file_index": 0,
                    "meta/episodes/chunk_index": 0,
                    "meta/episodes/file_index": 0,
                    "source_start_s": float(grid[run[0]]),
                    "source_end_s": float(grid[run[-1]]),
                }
                for key in ("observation.state", "action"):
                    for stat, value in _feature_stats(values[key]).items():
                        row["stats/" + key + "/" + stat] = value
                for name, (rowids, _) in video.items():
                    key = "observation.images." + name
                    for i in indices:
                        payload = db.execute(
                            "SELECT payload FROM samples WHERE rowid=?",
                            (int(rowids[i]),),
                        ).fetchone()[0]
                        bgr = cv2.imdecode(
                            np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR
                        )
                        if bgr is None:
                            raise ValueError("无法解码已录制图像: " + name)
                        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                        if name not in writers:
                            writers[name] = FfmpegVideoWriter(
                                root / "videos" / key / "chunk-000/file-000.mp4",
                                rgb.shape[:2],
                                fps,
                            )
                            features[key] = _video_feature(rgb.shape[:2], fps)
                        writers[name].write(rgb)
                    row.update(
                        {
                            f"videos/{key}/chunk_index": 0,
                            f"videos/{key}/file_index": 0,
                            f"videos/{key}/from_timestamp": offset / fps,
                            f"videos/{key}/to_timestamp": (offset + length) / fps,
                        }
                    )
                episodes.append(row)
                offset += length
            for writer in writers.values():
                writer.close()
        except BaseException:
            for writer in writers.values():
                writer.abort()
            raise
        data = root / "data/chunk-000/file-000.parquet"
        data.parent.mkdir(parents=True)
        arrays = {key: pa.array(values, type=_arrow_type(key)) for key, values in columns.items()}
        pq.write_table(pa.table(arrays), data)
        episode_path = root / "meta/episodes/chunk-000/file-000.parquet"
        episode_path.parent.mkdir(parents=True)
        pq.write_table(pa.Table.from_pylist(episodes), episode_path)
        _write_tasks(root / "meta/tasks.parquet", tasks)
        write_json(
            root / "meta/info.json",
            {
                "codebase_version": "v3.0",
                "robot_type": "insight_aruco",
                "fps": fps,
                "total_episodes": len(episodes),
                "total_frames": offset,
                "total_tasks": len(tasks),
                "chunks_size": 1000,
                "data_files_size_in_mb": 100,
                "video_files_size_in_mb": 500,
                "splits": {"train": f"0:{len(episodes)}"},
                "data_path": "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
                "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
                "features": features,
                "action_semantics": "next absolute TCP state; final observation omitted; no action crosses a gap or annotation boundary",
                "coordinate_frame": "recording " + _coordinate_frame(meta),
                "rotation_6d": "first two rotation matrix rows",
                "gravity": {"frame": "head RGB camera", "units": "m/s^2", "reference_frame_gravity": GRAVITY_REFERENCE.tolist()},
            },
        )
        write_json(
            root / "meta/stats.json",
            {
                **{
                    key: _feature_stats(np.array(columns[key]))
                    for key in ("observation.state", "action", "timestamp")
                },
                **_head_stats(columns),
            },
        )
        write_json(
            root / "meta/source.json",
            {
                "session": path.name,
                "session_metadata": meta,
                "segments": segments,
                "qc": report,
            },
        )
        write_json(root / "meta/modality.json", _modality(video))
        marker_config = meta["config"]["cube_marker_relative_localization"]
        write_json(
            root / "meta/manifest.json",
            {
                "format": "lerobot_v3_aruco_absolute_ee",
                "dataset_id": f"aruco/{path.name}",
                "output_path": str(destination),
                "episode_count": len(episodes),
                "total_frames": offset,
                "duration_s": round(offset / fps, 3),
                "fps": float(fps),
                "camera_order": list(video),
                "video_keys": [f"observation.images.{name}" for name in video],
                "state_dimension": 20,
                "action_semantics": "absolute_next_state",
                "openpi_action_key": "action",
                "lerobot_action_compatibility_key": "action",
                "missing_value_policy": "strict_contiguous_valid_only",
                "final_action_policy": "final_frame_of_each_run_is_action_target_only_not_emitted_as_observation",
                "gripper_semantics": "physical_jaw_width_m",
                "pose_quality_gate": {
                    "min_inlier_ratio": marker_config["min_inlier_ratio"],
                    "max_reprojection_error_px": marker_config["max_reprojection_error_px"],
                    "min_depth_m": marker_config["min_depth_m"],
                    "max_depth_m": marker_config["max_depth_m"],
                    "sync_tolerance_ms": report["sync_tolerance_ms"],
                },
                "pose_trajectory": report["pose_trajectory"],
                "source": {
                    "format_profile": "x86_aruco_single_session",
                    "session": path.name,
                    "arm_bindings": meta["config"]["arms"],
                },
                "size_bytes": _directory_size(root),
            },
        )
        root.rename(destination)
    return {"path": str(destination), "episodes": len(episodes), "frames": offset}


def _dataset_lock(output_root):
    """Serialize concurrent export_to_dataset() calls targeting the same
    accumulating dataset folder. Caller must close() the returned handle
    (releases the flock) once done."""
    output_root.mkdir(parents=True, exist_ok=True)
    handle = open(output_root / ".export.lock", "w")
    fcntl.flock(handle, fcntl.LOCK_EX)
    return handle


def _chunk_dir_size_mb(directory):
    if not directory.exists():
        return 0.0
    return sum(f.stat().st_size for f in directory.iterdir() if f.is_file()) / (
        1024 * 1024
    )


def _place_built_file(base_dir, extension, size_cap_mb, built_path):
    """`built_path` already holds a fully-written file for this export
    call. Find the next chunk-XXX/file-YYY.<extension> slot under
    base_dir, rolling to a new chunk directory once the current one would
    exceed size_cap_mb, then move the file into place. Returns
    (chunk_index, file_index)."""
    new_size_mb = built_path.stat().st_size / (1024 * 1024)
    chunk_dirs = (
        sorted(
            (d for d in base_dir.glob("chunk-*") if d.is_dir()),
            key=lambda d: int(d.name.split("-")[1]),
        )
        if base_dir.exists()
        else []
    )
    chunk_index = int(chunk_dirs[-1].name.split("-")[1]) if chunk_dirs else 0
    if chunk_dirs and _chunk_dir_size_mb(chunk_dirs[-1]) + new_size_mb > size_cap_mb:
        chunk_index += 1
    chunk_dir = base_dir / f"chunk-{chunk_index:03d}"
    chunk_dir.mkdir(parents=True, exist_ok=True)
    existing = sorted(chunk_dir.glob(f"file-*.{extension}"))
    file_index = int(existing[-1].stem.split("-")[1]) + 1 if existing else 0
    shutil.move(str(built_path), str(chunk_dir / f"file-{file_index:03d}.{extension}"))
    return chunk_index, file_index


def _merge_stats(base, addition):
    """Combine two _feature_stats()-shaped dicts (parallel Welford merge:
    exact, doesn't need the original samples)."""
    if base is None:
        return addition
    merged = {}
    for key, add_value in addition.items():
        if key not in base:
            merged[key] = add_value
            continue
        old_value = base[key]
        n_a, n_b = np.array(old_value["count"], np.float64), np.array(
            add_value["count"], np.float64
        )
        n = n_a + n_b
        mean_a, mean_b = np.array(old_value["mean"]), np.array(add_value["mean"])
        delta = mean_b - mean_a
        mean = mean_a + delta * n_b / n
        m2 = (
            np.array(old_value["std"]) ** 2 * n_a
            + np.array(add_value["std"]) ** 2 * n_b
            + delta**2 * n_a * n_b / n
        )
        merged[key] = {
            "min": np.minimum(old_value["min"], add_value["min"]).tolist(),
            "max": np.maximum(old_value["max"], add_value["max"]).tolist(),
            "mean": mean.tolist(),
            "std": np.sqrt(m2 / n).tolist(),
            "count": n.astype(int).tolist(),
        }
    return merged


def list_datasets(root):
    """List accumulating LeRobot v3 dataset folders under ``root`` (each one
    a directory that export_to_dataset() has written a meta/manifest.json
    into)."""
    root = Path(root)
    if not root.is_dir():
        return []
    result = []
    for folder in root.iterdir():
        manifest_path = folder / "meta/manifest.json"
        if not manifest_path.is_file():
            continue
        manifest = json.loads(manifest_path.read_text())
        # Creation time: the first session written into it (meta/sessions/*).
        exports = list((folder / "meta/sessions").glob("*.json"))
        created = min((f.stat().st_mtime for f in exports), default=folder.stat().st_mtime)
        result.append(
            {
                "name": folder.name,
                "created_unix": created,
                "episode_count": manifest["episode_count"],
                "total_frames": manifest["total_frames"],
                "duration_s": manifest["duration_s"],
                "session_count": len(manifest["source_datasets"]),
                "size_bytes": manifest.get("size_bytes", 0),
            }
        )
    result.sort(key=lambda r: r["created_unix"], reverse=True)
    return result


def dataset_export_index(root):
    """Map every session name that has been merged into any dataset folder
    under ``root`` to the list of folder names it was merged into, in one
    pass (used to annotate the recordings list without re-scanning every
    dataset folder per recording)."""
    root = Path(root)
    index = {}
    if not root.is_dir():
        return index
    for folder in sorted(root.iterdir()):
        manifest_path = folder / "meta/manifest.json"
        if not manifest_path.is_file():
            continue
        manifest = json.loads(manifest_path.read_text())
        for entry in manifest["source_datasets"]:
            index.setdefault(entry["source_session"], []).append(folder.name)
    return index


def dataset_detail(output_root):
    output_root = Path(output_root)
    manifest_path = output_root / "meta/manifest.json"
    if not manifest_path.is_file():
        raise ValueError("数据集文件夹不存在")
    manifest = json.loads(manifest_path.read_text())
    return {
        "name": output_root.name,
        "episode_count": manifest["episode_count"],
        "total_frames": manifest["total_frames"],
        "duration_s": manifest["duration_s"],
        "size_bytes": manifest.get("size_bytes", 0),
        # Newest export first, like every other list on the page.
        "sessions": list(reversed(manifest["source_datasets"])),
        "video_keys": [k.removeprefix("observation.images.") for k in manifest.get("video_keys", [])],
        "video_views": manifest.get("video_views", {}),
    }


def delete_dataset(output_root):
    output_root = Path(output_root)
    if not (output_root / "meta/manifest.json").is_file():
        raise ValueError("数据集文件夹不存在")
    lock = _dataset_lock(output_root)
    try:
        shutil.rmtree(output_root)
    finally:
        try:
            lock.close()
        except OSError:
            pass


def _episode_files(output_root):
    return sorted(
        (output_root / "meta/episodes").glob("chunk-*/file-*.parquet"),
        key=lambda p: (int(p.parent.name.split("-")[1]), int(p.stem.split("-")[1])),
    )


def delete_session_from_dataset(output_root, session_name):
    """Remove one previously-merged session's episodes, frames and private
    data/video files from an accumulating dataset folder, and renumber every
    later session's episode_index/frame index down so the dataset stays
    contiguous (required for LeRobot v3 readers that assume no gaps).

    Each export_to_dataset() call writes its own private data.parquet and
    per-camera mp4 files (never shared with another session), so those are
    simply deleted outright. Only meta/episodes (a table shared across
    sessions) and each later session's own data.parquet need their
    episode_index/index columns shifted down by this session's counts."""
    output_root = Path(output_root)
    lock = _dataset_lock(output_root)
    try:
        manifest_path = output_root / "meta/manifest.json"
        if not manifest_path.is_file():
            raise ValueError("数据集文件夹不存在")
        manifest = json.loads(manifest_path.read_text())
        source_datasets = manifest["source_datasets"]
        index = next(
            (i for i, e in enumerate(source_datasets) if e["source_session"] == session_name),
            None,
        )
        if index is None:
            raise ValueError(f"{session_name} 不在这个数据集文件夹里")
        entry = source_datasets[index]
        frame_offset = sum(e["frames"] for e in source_datasets[:index])
        deleted_frames, deleted_episodes = entry["frames"], entry["episodes"]
        boundary = frame_offset + deleted_frames

        info_path = output_root / "meta/info.json"
        info = json.loads(info_path.read_text())
        fps = info["fps"]

        own_data_files, own_video_files, shifted_data_files = set(), set(), set()
        for path in _episode_files(output_root):
            table = pq.read_table(path)
            rows = table.to_pylist()
            kept = []
            changed = False
            for row in rows:
                if row["source_session"] == session_name:
                    own_data_files.add((row["data/chunk_index"], row["data/file_index"]))
                    for field in row:
                        if field.startswith("videos/") and field.endswith("/chunk_index"):
                            key = field.split("/")[1]
                            own_video_files.add(
                                (key, row[field], row[f"videos/{key}/file_index"])
                            )
                    changed = True
                    continue
                if row["dataset_from_index"] >= boundary:
                    row["episode_index"] -= deleted_episodes
                    row["dataset_from_index"] -= deleted_frames
                    row["dataset_to_index"] -= deleted_frames
                    for field in row:
                        if field.startswith("videos/") and (
                            field.endswith("/from_timestamp")
                            or field.endswith("/to_timestamp")
                        ):
                            row[field] -= deleted_frames / fps
                    shifted_data_files.add(
                        (row["data/chunk_index"], row["data/file_index"])
                    )
                    changed = True
                kept.append(row)
            if not changed:
                continue
            if kept:
                pq.write_table(pa.Table.from_pylist(kept), path)
            else:
                path.unlink()

        for chunk, file in shifted_data_files:
            data_path = (
                output_root / "data" / f"chunk-{chunk:03d}" / f"file-{file:03d}.parquet"
            )
            table = pq.read_table(data_path)
            table = table.set_column(
                table.schema.get_field_index("episode_index"),
                "episode_index",
                pc.subtract(table.column("episode_index"), deleted_episodes),
            )
            table = table.set_column(
                table.schema.get_field_index("index"),
                "index",
                pc.subtract(table.column("index"), deleted_frames),
            )
            pq.write_table(table, data_path)

        for chunk, file in own_data_files:
            _remove_placed_file(
                output_root / "data" / f"chunk-{chunk:03d}" / f"file-{file:03d}.parquet"
            )
        for key, chunk, file in own_video_files:
            _remove_placed_file(
                output_root
                / "videos"
                / key
                / f"chunk-{chunk:03d}"
                / f"file-{file:03d}.mp4"
            )

        info["total_episodes"] -= deleted_episodes
        info["total_frames"] -= deleted_frames
        info["splits"] = {"train": f"0:{info['total_episodes']}"}
        write_json(info_path, info)

        remaining = sorted((output_root / "data").glob("chunk-*/file-*.parquet"))
        if remaining:
            combined = pa.concat_tables(
                [
                    pq.read_table(
                        p, columns=["observation.state", "action", "timestamp"]
                    )
                    for p in remaining
                ]
            )
            write_json(
                output_root / "meta/stats.json",
                {
                    key: _feature_stats(np.array(combined.column(key).to_pylist()))
                    for key in ("observation.state", "action", "timestamp")
                },
            )
        else:
            write_json(output_root / "meta/stats.json", {})

        del source_datasets[index]
        manifest["source_datasets"] = source_datasets
        manifest["episode_count"] = info["total_episodes"]
        manifest["total_frames"] = info["total_frames"]
        manifest["duration_s"] = round(info["total_frames"] / fps, 3)
        manifest["size_bytes"] = _directory_size(output_root)
        write_json(manifest_path, manifest)

        (output_root / f"meta/sessions/{session_name}.json").unlink(missing_ok=True)
    finally:
        lock.close()
    return {
        "deleted_session": session_name,
        "remaining_episodes": info["total_episodes"],
        "remaining_frames": info["total_frames"],
    }


def _remove_placed_file(path):
    path.unlink(missing_ok=True)
    if path.parent.exists() and not any(path.parent.iterdir()):
        path.parent.rmdir()


def export_to_dataset(path, output_root, views=None, hand_crop_m=None):
    """Append this session's episodes into a persistent, growing LeRobot v3
    dataset at ``output_root`` (created on first use). Unlike export(),
    which always makes a fresh throwaway ``<session>/lerobot/`` dir, this
    can be called for many different sessions against the same
    output_root over time — each call adds more data/video files and
    episode rows, rolling to a new chunk-XXX directory once the previous
    one exceeds the dataset's declared size caps. Raises if an existing
    dataset at output_root has a different fps or state layout (can't be
    accumulated together)."""
    extras = {}
    meta, grid, state, video, good, report, _reasons = align(path, extras)
    teleop_mode = is_teleop(meta)
    if teleop_mode:
        # Joints are required too: the exported rows carry them.
        good = good & extras["joints_ok"] & extras["joint_commands_ok"]
    segments = json.loads((path / "segments.json").read_text())
    validate_segments(segments, meta["duration_s"])
    fps = report["fps"]
    runs = export_runs(grid, good, segments)
    if not runs:
        raise ValueError(
            "没有可导出片段：先标注任务，且每段至少连续 3 帧的视频、双臂位姿与开合度均有效"
        )
    selection = (
        export_views.validate_selection(views, list(video))
        if views
        else export_views.default_selection(list(video))
    )
    for item in selection:
        if teleop_mode and item["id"].startswith("hand_crop_"):
            raise ValueError(f"{path.name} 是遥操作录制，位姿在机械臂坐标系，不能按头部相机裁剪手部（{item['key']}）")
        source = item["id"].split(":", 1)[1] if ":" in item["id"] else "head"
        if source not in video:
            raise ValueError(f"{path.name} 没有录制 {source}，不能导出 {item['key']}")
        item["source"] = source
    keys = [item["key"] for item in selection]
    output_root = Path(output_root)
    lock = _dataset_lock(output_root)
    try:
        (output_root / "meta").mkdir(parents=True, exist_ok=True)
        info_path = output_root / "meta/info.json"
        existing_info = (
            json.loads(info_path.read_text()) if info_path.is_file() else None
        )
        if existing_info is not None and ("observation.joints" in existing_info["features"]) != teleop_mode:
            raise ValueError(
                "目标数据集与本次录制的采集方式不一致（遥操作 / 手持 UMI），不能累加到同一目录；请导出到新文件夹"
            )
        if existing_info is not None:
            existing_keys = sorted(
                k.removeprefix("observation.images.")
                for k, v in existing_info["features"].items()
                if v.get("dtype") == "video"
            )
            if existing_keys != sorted(keys):
                raise ValueError(
                    f"目标数据集已有的视频 {', '.join(existing_keys)} 与本次选择的 "
                    f"{', '.join(sorted(keys))} 不一致，不能累加到同一目录；请选择相同的图像与名称，或导出到新文件夹"
                )
            state_dim = existing_info["features"]["observation.state"]["shape"][0]
            if state_dim != 20 or existing_info["fps"] != fps:
                raise ValueError(
                    f"目标数据集 fps/状态维度与本次不一致（已有 {existing_info['fps']}Hz/"
                    f"{state_dim} 维，本次 {fps}Hz/20 维），不能累加到同一目录"
                )
        coordinate_frame = (
            f"teleop robot frame {meta['teleop']['frame']}; tool {meta['teleop']['tool']}; "
            f"gripper axes rotate_to_model {meta['teleop']['rotate_to_model_deg']}"
            if teleop_mode
            else f"each session's own {_coordinate_frame(meta)} (not shared across sessions)"
        )
        if (
            existing_info is not None
            and existing_info.get("coordinate_frame") != coordinate_frame
        ):
            raise ValueError(
                "目标数据集与本次录制的位姿坐标系不一致（遥操作参数、重力对齐坐标系或旧的相机 IMU 坐标系不同），"
                "不能累加到同一目录"
            )
        chunks_size = existing_info["chunks_size"] if existing_info else 1000
        data_cap_mb = existing_info["data_files_size_in_mb"] if existing_info else 100
        video_cap_mb = (
            existing_info["video_files_size_in_mb"] if existing_info else 500
        )

        manifest_path = output_root / "meta/manifest.json"
        existing_manifest = (
            json.loads(manifest_path.read_text()) if manifest_path.is_file() else None
        )
        source_datasets = (
            list(existing_manifest["source_datasets"]) if existing_manifest else []
        )
        if any(entry["source_session"] == path.name for entry in source_datasets):
            raise ValueError(
                f"{path.name} 已经导出到这个数据集文件夹过一次，不能重复累加（会导致数据重复计数）"
            )

        tasks_path = output_root / "meta/tasks.parquet"
        existing_tasks = (
            pq.read_table(tasks_path).sort_by("task_index").column("task").to_pylist()
            if tasks_path.is_file()
            else []
        )
        session_tasks = list(dict.fromkeys(label["task"] for _, label in runs))
        all_tasks = existing_tasks + [
            task for task in session_tasks if task not in existing_tasks
        ]
        task_index_of = {task: index for index, task in enumerate(all_tasks)}

        episode_offset = existing_info["total_episodes"] if existing_info else 0
        frame_offset = existing_info["total_frames"] if existing_info else 0

        columns = {
            key: []
            for key in (
                "observation.state",
                "action",
                "timestamp",
                "source_time_s",
                "frame_index",
                "episode_index",
                "index",
                "task_index",
                "valid.frame",
            )
        }
        # Head pose / gravity columns: always for a new dataset; for an existing one only if it already has them,
        # so every data file of a dataset keeps the same columns.
        with_head = existing_info is None or "observation.head_pose" in existing_info.get("features", {})
        if with_head:
            columns.update({key: [] for key in HEAD_FEATURES})
        if teleop_mode:
            columns.update({key: [] for key in JOINT_FEATURES})
        episodes, writers, video_shapes, offset = [], {}, {}, 0
        with (
            tempfile.TemporaryDirectory(prefix=".export-", dir=output_root) as temporary,
            connect(path) as db,
        ):
            build_root = Path(temporary)
            renderer = export_views.Renderer(
                path, meta, db, video, grid, state,
                **({"hand_crop_m": hand_crop_m} if hand_crop_m else {}),
            )
            head_pose = HeadPose(meta, db, video) if with_head else None
            try:
                for local_episode, (run, label) in enumerate(runs):
                    indices, following = run[:-1], run[1:]
                    length = len(indices)
                    episode = episode_offset + local_episode
                    values = {
                        "observation.state": state[indices],
                        "action": state[following],
                        "timestamp": np.arange(length, dtype=np.float32) / fps,
                        "source_time_s": grid[indices].astype(np.float32),
                        "frame_index": np.arange(length),
                        "episode_index": np.full(length, episode),
                        "index": np.arange(
                            frame_offset + offset, frame_offset + offset + length
                        ),
                        "task_index": np.full(length, task_index_of[label["task"]]),
                        "valid.frame": np.ones(length, dtype=bool),
                    }
                    if head_pose is not None:
                        (
                            values["observation.head_pose"],
                            values["observation.gravity"],
                            values["valid.head_pose"],
                        ) = head_pose.columns(indices)
                    if teleop_mode:
                        # Measured joints at this frame; the joints commanded
                        # at the next one, like action = next state.
                        values["observation.joints"] = extras["joints"][indices]
                        values["action.joints"] = extras["joint_commands"][following]
                    for key, value in values.items():
                        columns[key].extend(value.tolist())
                    row = {
                        "episode_index": episode,
                        "length": length,
                        "tasks": [label["task"]],
                        "participating_hands": label["hands"],
                        "subtask": label["subtask"],
                        "task_id": label["task_id"],
                        "subtask_id": label["subtask_id"],
                        "dataset_from_index": frame_offset + offset,
                        "dataset_to_index": frame_offset + offset + length,
                        "source_start_s": float(grid[run[0]]),
                        "source_end_s": float(grid[run[-1]]),
                        "source_session": path.name,
                    }
                    for key in ("observation.state", "action", *(JOINT_FEATURES if teleop_mode else ())):
                        for stat, value in _feature_stats(values[key]).items():
                            row["stats/" + key + "/" + stat] = value
                    for item in selection:
                        name = item["key"]
                        key = "observation.images." + name
                        for i in indices:
                            rgb = renderer.frame(item["id"], i, label)
                            if name not in writers:
                                writers[name] = FfmpegVideoWriter(
                                    build_root / f"{name}.mp4", rgb.shape[:2], fps
                                )
                                video_shapes[name] = rgb.shape[:2]
                            writers[name].write(rgb)
                        row[f"videos/{key}/from_timestamp"] = (
                            frame_offset + offset
                        ) / fps
                        row[f"videos/{key}/to_timestamp"] = (
                            frame_offset + offset + length
                        ) / fps
                    episodes.append(row)
                    offset += length
                for writer in writers.values():
                    writer.close()
            except BaseException:
                for writer in writers.values():
                    writer.abort()
                raise

            data_built = build_root / "data.parquet"
            arrays = {key: pa.array(values, type=_arrow_type(key)) for key, values in columns.items()}
            pq.write_table(pa.table(arrays), data_built)
            data_chunk, data_file = _place_built_file(
                output_root / "data", "parquet", data_cap_mb, data_built
            )
            for row in episodes:
                row["data/chunk_index"] = data_chunk
                row["data/file_index"] = data_file

            for name in keys:
                built = build_root / f"{name}.mp4"
                if not built.is_file():
                    continue
                key = "observation.images." + name
                video_chunk, video_file = _place_built_file(
                    output_root / "videos" / key, "mp4", video_cap_mb, built
                )
                for row in episodes:
                    row[f"videos/{key}/chunk_index"] = video_chunk
                    row[f"videos/{key}/file_index"] = video_file

        # meta/episodes stays one growing table under chunk-000, splitting
        # into a new file only once row count would exceed chunks_size.
        episodes_dir = output_root / "meta/episodes/chunk-000"
        existing_files = (
            sorted(episodes_dir.glob("file-*.parquet")) if episodes_dir.exists() else []
        )
        previous_episodes, episodes_file = [], 0
        if existing_files:
            episodes_file = int(existing_files[-1].stem.split("-")[1])
            previous_table = pq.read_table(existing_files[-1])
            if previous_table.num_rows + len(episodes) > chunks_size:
                episodes_file += 1
            else:
                previous_episodes = previous_table.to_pylist()
        # from_pylist takes its columns from the first row, so episodes
        # appended before subtask / action-table ids existed need them too.
        for row in previous_episodes:
            for key in ("subtask", "task_id", "subtask_id"):
                row.setdefault(key, "")
        for row in episodes:
            row["meta/episodes/chunk_index"] = 0
            row["meta/episodes/file_index"] = episodes_file
        episodes_dir.mkdir(parents=True, exist_ok=True)
        pq.write_table(
            pa.Table.from_pylist(previous_episodes + episodes),
            episodes_dir / f"file-{episodes_file:03d}.parquet",
        )

        _write_tasks(tasks_path, all_tasks)

        total_episodes = episode_offset + len(episodes)
        total_frames = frame_offset + offset
        features = dict(existing_info["features"]) if existing_info else {}
        features.update(
            {
                key: {
                    "dtype": "float32",
                    "shape": [20],
                    "names": [
                        f"{s}.{n}" for s in ("left", "right") for n in ARM_STATE_NAMES
                    ],
                }
                for key in ("observation.state", "action")
            }
        )
        for key in ("timestamp", "source_time_s"):
            features[key] = {"dtype": "float32", "shape": [1], "names": None}
        for key in ("frame_index", "episode_index", "index", "task_index"):
            features[key] = {"dtype": "int64", "shape": [1], "names": None}
        features["valid.frame"] = {"dtype": "bool", "shape": [1], "names": None}
        if with_head:
            features.update(HEAD_FEATURES)
        if teleop_mode:
            features.update(JOINT_FEATURES)
        for name, shape in video_shapes.items():
            features["observation.images." + name] = _video_feature(shape, fps)

        write_json(
            info_path,
            {
                "codebase_version": "v3.0",
                "robot_type": "tj_marvin_teleop" if teleop_mode else "insight_aruco",
                "fps": fps,
                "total_episodes": total_episodes,
                "total_frames": total_frames,
                "total_tasks": len(all_tasks),
                "chunks_size": chunks_size,
                "data_files_size_in_mb": data_cap_mb,
                "video_files_size_in_mb": video_cap_mb,
                "splits": {"train": f"0:{total_episodes}"},
                "data_path": "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
                "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
                "features": features,
                "action_semantics": "next absolute TCP state; final observation omitted; no action crosses a gap or annotation boundary",
                "coordinate_frame": coordinate_frame,
                "rotation_6d": "first two rotation matrix rows",
            },
        )
        stats_path = output_root / "meta/stats.json"
        existing_stats = (
            json.loads(stats_path.read_text()) if stats_path.is_file() else None
        )
        write_json(
            stats_path,
            _merge_stats(
                existing_stats,
                {
                    **{
                        key: _feature_stats(np.array(columns[key]))
                        for key in ("observation.state", "action", "timestamp")
                    },
                    **(_head_stats(columns) if with_head else {}),
                    **({key: _feature_stats(np.array(columns[key])) for key in JOINT_FEATURES} if teleop_mode else {}),
                },
            ),
        )
        write_json(
            output_root / "meta/modality.json",
            _modality(keys, {item["key"]: item for item in selection}, joints=teleop_mode),
        )
        source_datasets.append(
            {
                "source_session": path.name,
                "episodes": len(episodes),
                "pose_trajectory": report["pose_trajectory"],
                "frames": offset,
                "tasks": session_tasks,
            }
        )
        marker_config = meta["config"]["cube_marker_relative_localization"]
        quality_gate = (
            {
                "max_robot_sample_gap_s": meta["teleop"]["max_sample_gap_s"],
                "max_gripper_sample_gap_s": meta["teleop"]["max_gripper_gap_s"],
                "sync_tolerance_ms": report["sync_tolerance_ms"],
            }
            if teleop_mode
            else {
                "min_inlier_ratio": marker_config["min_inlier_ratio"],
                "max_reprojection_error_px": marker_config["max_reprojection_error_px"],
                "min_depth_m": marker_config["min_depth_m"],
                "max_depth_m": marker_config["max_depth_m"],
                "sync_tolerance_ms": report["sync_tolerance_ms"],
            }
        )
        write_json(
            manifest_path,
            {
                "format": "lerobot_v3_tj_teleop_absolute_ee_merged" if teleop_mode else "lerobot_v3_aruco_absolute_ee_merged",
                "capture_mode": "teleop" if teleop_mode else "umi",
                "dataset_id": f"aruco/{output_root.name}",
                "output_path": str(output_root),
                "episode_count": total_episodes,
                "total_frames": total_frames,
                "duration_s": round(total_frames / fps, 3),
                "fps": float(fps),
                "camera_order": keys,
                "video_keys": [f"observation.images.{name}" for name in keys],
                "video_views": {item["key"]: {"view": item["id"], "source": item["source"]} for item in selection},
                "state_dimension": 20,
                "action_semantics": "absolute_next_state",
                "openpi_action_key": "action",
                "lerobot_action_compatibility_key": "action",
                "missing_value_policy": "strict_contiguous_valid_only",
                "final_action_policy": "final_frame_of_each_run_is_action_target_only_not_emitted_as_observation",
                "gripper_semantics": (
                    "jaw_width_m from the gripper motor angle (openpi: open ratio x 0.083 m)"
                    if teleop_mode else "physical_jaw_width_m"
                ),
                **({"joints": {"keys": list(JOINT_FEATURES), "unit": "deg",
                               "action_joints": "joints commanded at the next frame (measured while none is sent)"}}
                   if teleop_mode else {}),
                "pose_quality_gate": quality_gate,
                "pose_trajectory": report["pose_trajectory"],
                "tasks": all_tasks,
                "source_datasets": source_datasets,
                "size_bytes": _directory_size(output_root),
            },
        )
        (output_root / "meta/sessions").mkdir(parents=True, exist_ok=True)
        write_json(
            output_root / f"meta/sessions/{path.name}.json",
            {"segments": segments, "qc": report},
        )
    finally:
        lock.close()
    return {
        "path": str(output_root),
        "episodes_added": len(episodes),
        "frames_added": offset,
        "total_episodes": episode_offset + len(episodes),
        "total_frames": frame_offset + offset,
    }
