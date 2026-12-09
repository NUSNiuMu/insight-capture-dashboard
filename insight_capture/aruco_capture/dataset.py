"""Uniform-grid QC and strict contiguous LeRobot export (v3.0, or v2.1 per dataset folder).

segments.json lists what was labelled; only frames inside a segment are ever
exported. The review page's subtask keys (子任务标注: space at an episode's
start, a digit at each next node) save one segment per episode, several per
recording when it holds several takes, each also carrying its nodes,

    {"start_s": 7.05, "end_s": 18.0, "task": "fold the towel", "hands": "both",
     "subtasks": [{"end_s": 12.3, "index": 1, "text": "flatten it"},
                  {"end_s": 18.0, "index": 2, "text": "fold the left side in"}]}

and is exported as one episode (invalid frames inside it interpolated, see
fill_invalid), each frame prompted with the text of the subtask it falls in: [previous node, its
node), a node's own frame opening the next subtask (frame_spans). The
segment's task goes to the episode's parent_task, its subtasks to
subtask_spans. A segment without subtasks prompts every frame with its task.
"""

import fcntl
import json
import math
import shutil
import sqlite3
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.compute as pc
import pyarrow.parquet as pq
from scipy.spatial.transform import Rotation, Slerp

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
from . import camera_frames, export_views, frame_info, teleop
from .pose_track import OFFLINE_DB, pose_settings, smooth_arm

# LeRobot dataset formats export_to_dataset() writes; a dataset folder keeps
# the one it was created with (meta/info.json codebase_version).
LEROBOT_VERSIONS = ("v3.0", "v2.1")
# LeRobot v2.1 file layout: one parquet and one mp4 per camera per episode.
V21_CHUNKS_SIZE = 1000
V21_DATA_PATH = "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet"
V21_VIDEO_PATH = "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4"
# How exports treat invalid frames (export_runs, fill_invalid), as recorded
# in meta/info.json and meta/manifest.json.
ACTION_SEMANTICS = (
    "next absolute TCP state; final observation omitted; invalid frames inside an "
    "annotation are interpolated (valid.frame false); no action crosses an annotation boundary"
)
MISSING_VALUE_POLICY = "interpolate_inside_annotation_trim_invalid_edges"
NOTHING_TO_EXPORT = (
    "没有可导出片段：先标注任务，且每段标注范围内至少要有两帧视频、双臂位姿与开合度全部有效（相隔至少 2 帧），"
    "中间的无效帧导出时会插值补上"
)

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
        # The option this session was recorded with (switchable on the page).
        tracking = meta.get("tracking") or config.get("head", {}).get("tracking", "rgb")
        stereo_live = (
            track["source"] != "offline"
            and tracking == "stereo"
            and len(head_times) > 0
        )
        if stereo_live and by_stamp:
            # Live stereo poses carry the infrared pair's stamp, not an RGB
            # frame's (an offline recompute runs on the RGB frames and still
            # pairs exactly). Both stamps come from the Insight9 clock, so each
            # row's RGB frame takes the nearest pose by source stamp within the
            # sync tolerance, and a pose is used for one row at most.
            stamped = sorted(by_stamp.items())
            pose_seconds = np.array([s for s, _ in stamped], float) / 1e9
            pose_rows = np.array([k for _, k in stamped])
            frame_seconds = head_stamps[hi].astype(float) / 1e9
            frame_seconds[~hf] = np.nan
            pi, pf = nearest(pose_seconds, frame_seconds, tolerance, unique=True)
            pf &= hf
            indices[pf] = pose_rows[pi[pf]]
            fresh = pf
        else:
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
            head_info = None
            given = dict(meta.get("teleop") or (config.get("teleop") or {}))
            # Recorded before the head frame: their poses stay in W.
            given.setdefault("head_frame", {"enabled": False})
            if extras is not None and extras.get("robot_base"):
                given["head_frame"] = {**given["head_frame"], "enabled": False}  # W is the robot base frame
            settings = teleop.settings({"teleop": given})
            rows_of = lambda name: db.execute(  # noqa: E731
                "SELECT t,stamp_ns,payload FROM samples WHERE kind='robot' AND name=? ORDER BY t", (name,)
            ).fetchall()
            stream = teleop.series(rows_of("arms"), settings)
            if settings["head_frame"].get("enabled"):
                # Like the hand-held reference: the head pose at the first
                # synchronized head frame, from the gimbal's own pan / tilt
                # when the stream carries them, else its VIO tilt and pan 0.
                first = reference[hf][0] if hf.any() else grid[0]
                head_rows = rows_of("head")
                angles = teleop.gimbal_at(
                    teleop.head_rows(head_rows) if head_rows else stream["gimbal"], float(first)
                )
                vio = db.execute(
                    "SELECT payload FROM samples WHERE kind='vio' AND name='head' ORDER BY abs(t - ?) LIMIT 1", (float(first),)
                ).fetchone()
                elevation, pan, source = 0.0, 0.0, "level"
                if angles is not None:
                    pan, elevation = angles
                    source = "gimbal"
                elif vio is not None:
                    value = json.loads(vio[0])
                    elevation = teleop.head_elevation(
                        Rotation.from_quat(value["quaternion_xyzw"]).as_matrix()
                    )
                    source = "vio"
                settings["head_from_W"] = teleop.head_from_W(settings, elevation, pan)
                head_info = {"elevation_deg": round(float(np.degrees(elevation)), 2),
                             "pan_deg": round(float(np.degrees(pan)), 2),
                             "source": source,
                             "from_vio": source == "vio",
                             "imu_in_W_m": teleop.head_imu_W(settings, elevation, pan).round(4).tolist(),
                             "head_from_W": np.round(settings["head_from_W"], 6).tolist()}
            if settings.get("head_from_W") is not None:
                stream = teleop.series(rows_of("arms"), settings)  # again: now in the head frame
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
                    else:
                        # Replies this host missed but the teleop program got.
                        merged, _added = teleop.merge_gripper(robot[side], stream[side])
                        robot[side].update(merged)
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
        if head_info is not None:
            report["pose_trajectory"]["head_frame"] = head_info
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
    """One run of grid indices per labelled segment, never split: from its
    first to its last frame where every stream is valid. Invalid frames in
    between stay in the run and are interpolated on export (fill_invalid);
    invalid frames at either edge have nothing on one side to interpolate
    from, so the run starts / ends at the nearest valid frame. A run needs
    at least 3 frames (2 training rows)."""
    runs = []
    for segment in segments:
        selected = np.flatnonzero(
            good & (grid >= segment["start_s"]) & (grid < segment["end_s"])
        )
        if len(selected) and selected[-1] - selected[0] >= 2:
            runs.append((np.arange(selected[0], selected[-1] + 1), segment_label(segment)))
    return runs


def _invalid_masks(report, frames):
    """Per-frame invalid masks of align()'s quality report (its missing
    intervals are whole grid frames: [first / fps, end / fps])."""
    fps = report["fps"]
    masks = {}
    for key, spans in report["missing_intervals"].items():
        mask = np.zeros(frames, bool)
        for a, b in spans:
            mask[int(round(a * fps)) : int(round(b * fps))] = True
        masks[key] = mask
    return masks


def _interpolate_arm(state, run, bad, offset):
    """Fill one arm's pose (xyz + rotation rows 0-1) at run[bad] from its
    valid frames: position linearly, rotation by slerp."""
    ok, missing = run[~bad], run[bad]
    for column in range(offset, offset + 3):
        state[missing, column] = np.interp(missing, ok, state[ok, column])
    rows = state[ok, offset + 3 : offset + 9].astype(np.float64).reshape(-1, 2, 3)
    matrices = np.concatenate([rows, np.cross(rows[:, 0], rows[:, 1])[:, None]], 1)
    rotation = Slerp(ok, Rotation.from_matrix(matrices))(missing).as_matrix()
    state[missing, offset + 3 : offset + 9] = rotation[:, :2].reshape(-1, 6)


def fill_invalid(grid, state, video, good, report, runs):
    """Fill every invalid frame inside the export runs, so a labelled episode
    is exported whole: each arm's position and gripper width are
    interpolated linearly and its rotation by slerp, between that arm's
    nearest valid frames before and after; a camera frame missing there
    takes the nearest recorded frame of that camera (its `found` mask stays
    as recorded, so goal frames are real ones). Both ends of a run are fully
    valid (export_runs), so there is always something on each side.
    Returns (state, video) copies with the frames filled; the frames that
    were filled are ~good (exported as valid.frame false)."""
    invalid = _invalid_masks(report, len(grid))
    none = np.zeros(len(grid), bool)
    state = state.copy()
    video = {name: (rowids.copy(), found) for name, (rowids, found) in video.items()}
    for run, _label in runs:
        if good[run].all():
            continue
        for side, offset in (("left", 0), ("right", 10)):
            pose = invalid.get(side + ".position", none)[run] | invalid.get(side + ".rotation", none)[run]
            if pose.any():
                _interpolate_arm(state, run, pose, offset)
            gripper = invalid.get(side + ".gripper", none)[run]
            if gripper.any():
                state[run[gripper], offset + 9] = np.interp(
                    run[gripper], run[~gripper], state[run[~gripper], offset + 9]
                )
        for rowids, found in video.values():
            missing, have = run[~found[run]], run[found[run]]
            if not len(missing):
                continue
            at = np.searchsorted(have, missing)
            before, after = have[at - 1], have[np.minimum(at, len(have) - 1)]
            rowids[missing] = rowids[np.where(missing - before <= after - missing, before, after)]
    return state, video


def segment_label(segment):
    """Episode labels of a segment: free-form text plus optional action-table
    ids, and the subtask spans [{index, text, start_s, end_s}] of a segment
    labelled with the subtask keys (empty otherwise)."""
    start = float(segment["start_s"])
    spans, previous = [], start
    for mark in segment.get("subtasks") or []:
        end = float(mark["end_s"])
        spans.append(
            {"index": int(mark.get("index", 0)), "text": str(mark["text"]).strip(), "start_s": previous, "end_s": end}
        )
        previous = end
    return {
        "task": segment["task"].strip(),
        "hands": segment.get("hands", "both"),
        "subtask": segment.get("subtask", "").strip(),
        "task_id": segment.get("task_id", "").strip(),
        "subtask_id": segment.get("subtask_id", "").strip(),
        "start_s": start,
        "end_s": float(segment["end_s"]),
        "subtasks": spans,
    }


def frame_spans(label, times):
    """The span each exported frame (its time in the recording) belongs to:
    {index, text, start_s, end_s}. With subtasks, the one whose [start_s,
    end_s) holds the frame (the frame on a node opens the next subtask);
    otherwise the whole segment, prompted with its task."""
    if not label["subtasks"]:
        whole = {"index": 0, "text": label["task"], "start_s": label["start_s"], "end_s": label["end_s"]}
        return [whole] * len(times)
    ends = np.array([span["end_s"] for span in label["subtasks"]])
    which = np.searchsorted(ends, np.asarray(times, float) + 1e-6, side="right")
    return [label["subtasks"][k] for k in np.minimum(which, len(ends) - 1)]


def _episode_labels(label, spans):
    """(prompt per frame, episode row fields) of one exported run."""
    texts = [span["text"] for span in spans]
    used = list({id(span): span for span in spans}.values()) if label["subtasks"] else []
    return texts, {
        "tasks": list(dict.fromkeys(texts)),
        "parent_task": label["task"],
        "subtask_spans": json.dumps(
            [{key: span[key] for key in ("index", "text", "start_s", "end_s")} for span in used],
            ensure_ascii=False,
        ),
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
        marks = item.get("subtasks")
        if marks is not None:
            if not isinstance(marks, list) or not marks:
                raise ValueError("subtasks 须为非空列表")
            last = start
            for mark in marks:
                if not isinstance(mark, dict) or not isinstance(mark.get("text"), str) or not mark["text"].strip():
                    raise ValueError("每个子任务须有文本")
                index = mark.get("index", 0)
                if not isinstance(index, int) or isinstance(index, bool) or index < 0:
                    raise ValueError("子任务编号须为非负整数")
                mark_end = float(mark.get("end_s", float("nan")))
                if not (np.isfinite(mark_end) and last < mark_end <= end + 1e-6):
                    raise ValueError("子任务节点须在片段内、按时间递增")
                last = mark_end
            if abs(last - end) > 1e-6:
                raise ValueError("最后一个子任务节点须是片段终点")
        previous = end


def _coordinate_frame(meta):
    # Sessions recorded before gravity alignment carry no reference_frame.
    return meta.get("reference_frame", "first synchronized head IMU pose")


def _tool_axes(meta):
    """The UMI gripper axes when capture.json's tcp turns them (since
    2026-12-03: +90 deg about x, x right / y forward / z up with the fingers
    forward); "" for the old identity, so older datasets still compare equal."""
    tcp = (meta.get("config") or {}).get("tcp") or {}
    turned = {
        name: [round(float(v), 4) for v in value.get("rotation_xyzw", (0, 0, 0, 1))]
        for name, value in sorted(tcp.items())
        if isinstance(value, dict)
    }
    if all(np.allclose(q, (0, 0, 0, 1)) or np.allclose(q, (0, 0, 0, -1)) for q in turned.values()):
        return ""
    return f"; gripper axes tcp rotation_xyzw {turned}"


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


def _modality(video_names, views=None, tasks_file="meta/tasks.parquet", joints=False):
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
            "task": {"original_key": "task_index", "metadata": tasks_file}
        },
    }


HEAD_POSE_NAMES = ["x", "y", "z", "r00", "r01", "r02", "r10", "r11", "r12"]
GRAVITY_REFERENCE = np.array([0.0, 0.0, -9.81])


class HeadPose:
    """Per-frame head RGB camera pose and gravity in that camera, for exported grid indices.

    pose = reference_from_vio_world @ world_from_imu(head image stamp) @ imu_from_rgb (the chain
    export_views.Renderer.project uses). The reference frame is z up, so gravity there is (0, 0, -9.81).
    Sessions without VIO or the IMU extrinsic give NaN with valid=False.
    Teleop sessions: from the recorded gimbal angles instead (see _teleop).
    """

    def __init__(self, meta, db, video, report=None):
        from insight_capture.runtime.mapping.geometry import matrix_from_pose

        from .pose_track import _vio_lookup

        self.matrix_from_pose = matrix_from_pose
        self.db = db
        self.rowids, self.found = video.get("head", (None, None))
        self.gimbal = None
        if is_teleop(meta):
            self._teleop(meta, report)
        self.reference = np.array(meta.get("reference_from_vio_world", np.eye(4)), float)
        extrinsic = camera_frames.pose_from_rgb(meta)
        self.imu_from_rgb = None if extrinsic is None else np.array(extrinsic, float)
        # Teleop states are in W / its head frame, not the head VIO frame: the head
        # pose comes from the gimbal's angles instead (_teleop), not from VIO.
        usable = (
            self.imu_from_rgb is not None and self.rowids is not None
            and meta["config"].get("vio_enabled", True) and not is_teleop(meta)
        )
        self.vio = _vio_lookup(db) if usable else None

    def _teleop(self, meta, report):
        """Teleop: the head camera's pose from the gimbal's own angles at each
        head frame ('robot/head' rows, else the stream's "gimbal"), in the
        export's frame (the head frame of the first frame, or W)."""
        given = dict(meta.get("teleop") or (meta["config"].get("teleop") or {}))
        self.settings = teleop.settings({"teleop": given})
        head = ((report or {}).get("pose_trajectory") or {}).get("head_frame") or {}
        self.frame = np.array(head["head_from_W"], float) if head.get("head_from_W") else np.eye(4)
        rgb = camera_frames.pose_from_rgb(meta)
        if rgb is None or self.rowids is None:
            return
        self.pose_from_rgb = np.array(rgb, float)
        self.pose_from_imu = None  # the pose frame's origin taken to be the IMU's
        if camera_frames.USE_PHYSICAL_IMU_EXTRINSIC:
            try:
                self.pose_from_imu = np.array(camera_frames.pose_from_physical_imu(meta), float)
            except ValueError:
                pass
        rows = self.db.execute(
            "SELECT t,stamp_ns,payload FROM samples WHERE kind='robot' AND name='head' ORDER BY t"
        ).fetchall()
        if rows:
            gimbal = teleop.head_rows(rows)
        else:
            arms = self.db.execute(
                "SELECT t,payload FROM samples WHERE kind='robot' AND name='arms' ORDER BY t"
            ).fetchall()
            gimbal = teleop.gimbal_series([json.loads(r[1]) for r in arms], [r[0] for r in arms])
        self.gimbal = gimbal if len(gimbal["t"]) else None

    def _teleop_columns(self, indices, pose, gravity, valid):
        for k, i in enumerate(indices):
            if not self.found[i]:
                continue
            t = self.db.execute("SELECT t FROM samples WHERE rowid=?", (int(self.rowids[i]),)).fetchone()[0]
            angles = teleop.gimbal_at(self.gimbal, t, max_gap=0.05)
            if angles is None:
                continue
            pan, tilt = angles
            camera = self.frame @ teleop.W_from_pose_frame(self.settings, tilt, pan, self.pose_from_imu) @ self.pose_from_rgb
            pose[k] = np.r_[camera[:3, 3], camera[:2, :3].reshape(-1)]
            gravity[k] = camera[:3, :3].T @ GRAVITY_REFERENCE
            valid[k] = True
        return pose, gravity, valid

    def columns(self, indices):
        pose = np.full((len(indices), 9), np.nan, np.float32)
        gravity = np.full((len(indices), 3), np.nan, np.float32)
        valid = np.zeros(len(indices), bool)
        if self.gimbal is not None:
            return self._teleop_columns(indices, pose, gravity, valid)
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
        raise ValueError(NOTHING_TO_EXPORT)
    state, video = fill_invalid(grid, state, video, good, report, runs)
    destination = path / "lerobot"
    if destination.exists():
        raise ValueError("lerobot 已存在；请先移走旧导出目录后重试")
    run_spans = [frame_spans(label, grid[run[:-1]]) for run, label in runs]
    tasks = list(dict.fromkeys(span["text"] for spans in run_spans for span in spans))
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
                texts, labels = _episode_labels(label, run_spans[episode])
                values = {
                    "observation.state": state[indices],
                    "action": state[following],
                    "timestamp": np.arange(length, dtype=np.float32) / fps,
                    "source_time_s": grid[indices].astype(np.float32),
                    "frame_index": np.arange(length),
                    "episode_index": np.full(length, episode),
                    "index": np.arange(offset, offset + length),
                    "task_index": np.array([tasks.index(text) for text in texts]),
                    "valid.frame": good[indices],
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
                    **labels,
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
                        _progress_tick()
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
                "action_semantics": ACTION_SEMANTICS,
                "coordinate_frame": "recording " + _coordinate_frame(meta) + _tool_axes(meta),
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
                "missing_value_policy": MISSING_VALUE_POLICY,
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


def _info_version(folder):
    """LeRobot format of a dataset folder (meta/info.json codebase_version)."""
    try:
        return json.loads((Path(folder) / "meta/info.json").read_text()).get("codebase_version", "v3.0")
    except (OSError, ValueError):
        return "v3.0"


def _info_frame(folder):
    """(export choice, info.json "frame" or None) of a dataset folder, for
    the export page: appending keeps the dataset's frame."""
    try:
        info = json.loads((Path(folder) / "meta/info.json").read_text())
    except (OSError, ValueError):
        info = {}
    return frame_info.export_choice_of(info), info.get("frame"), info.get("coordinate_frame")


def list_datasets(root):
    """List accumulating LeRobot dataset folders under ``root`` (each one a
    directory that export_to_dataset() has written a meta/manifest.json
    into), v3.0 and v2.1 alike."""
    root = Path(root)
    if not root.is_dir():
        return []
    result = []
    for folder in root.iterdir():
        if folder.name.startswith("."):  # an export or a NAS download in progress
            continue
        manifest_path = folder / "meta/manifest.json"
        if not manifest_path.is_file():
            continue
        manifest = json.loads(manifest_path.read_text())
        # Creation time: the first session written into it (meta/sessions/*).
        exports = list((folder / "meta/sessions").glob("*.json"))
        created = min((f.stat().st_mtime for f in exports), default=folder.stat().st_mtime)
        choice, described, _sentence = _info_frame(folder)
        result.append(
            {
                "name": folder.name,
                "version": _info_version(folder),
                "frame_choice": choice,
                "frame": described,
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
    choice, described, sentence = _info_frame(output_root)
    return {
        "name": output_root.name,
        "version": _info_version(output_root),
        "frame_choice": choice,
        "frame": described,
        "coordinate_frame": sentence,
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


def rebase_video_timestamps(output_root):
    """LeRobot v3.0: make every episode's videos/<key>/from_timestamp and
    to_timestamp a time inside its own video file, i.e. subtract from the
    episodes sharing a file the start of the first of them. Exports before
    the fix wrote times that ran on across files (an episode "at 4803 s" of a
    76.7 s file: no picture, and LeRobot's loader seeks past the end). A
    correct dataset already starts each file at 0, so nothing changes there.
    Returns the number of video files whose episodes were moved."""
    output_root = Path(output_root)
    files = _episode_files(output_root)
    tables = {f: pq.read_table(f).to_pylist() for f in files}
    starts = {}
    for rows in tables.values():
        for row in rows:
            for field in row:
                if field.startswith("videos/") and field.endswith("/from_timestamp"):
                    key = field.split("/")[1]
                    group = (key, row[f"videos/{key}/chunk_index"], row[f"videos/{key}/file_index"])
                    starts[group] = min(starts.get(group, float("inf")), float(row[field]))
    shift = {g: v for g, v in starts.items() if v > 1e-6}
    if not shift:
        return 0
    for f, rows in tables.items():
        changed = False
        for row in rows:
            for key in {field.split("/")[1] for field in row if field.startswith("videos/") and field.endswith("/from_timestamp")}:
                by = shift.get((key, row[f"videos/{key}/chunk_index"], row[f"videos/{key}/file_index"]))
                if by:
                    row[f"videos/{key}/from_timestamp"] -= by
                    row[f"videos/{key}/to_timestamp"] -= by
                    changed = True
        if changed:
            pq.write_table(pa.Table.from_pylist(rows), f)
    return len(shift)


def _episode_files(output_root):
    return sorted(
        (output_root / "meta/episodes").glob("chunk-*/file-*.parquet"),
        key=lambda p: (int(p.parent.name.split("-")[1]), int(p.stem.split("-")[1])),
    )


def delete_session_from_dataset(output_root, session_name):
    """Remove one previously-merged session's episodes, frames and private
    data/video files from an accumulating dataset folder, and renumber every
    later session's episode_index/frame index down so the dataset stays
    contiguous (required for LeRobot readers that assume no gaps).

    v3.0: each export_to_dataset() call writes its own private data.parquet
    and per-camera mp4 files (never shared with another session), so those
    are simply deleted outright. Only meta/episodes (a table shared across
    sessions) and each later session's own data.parquet need their
    episode_index/index columns shifted down by this session's counts.
    v2.1: every episode has its own files, named by episode index, so the
    later episodes' files are also renamed (see _delete_session_v21)."""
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

        if info.get("codebase_version") == "v2.1":
            _delete_session_v21(output_root, info, session_name)
        else:
            rebase_video_timestamps(output_root)  # datasets exported before the fix
            _delete_session_v30(
                output_root, info, session_name, deleted_episodes, deleted_frames, boundary
            )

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


def _delete_session_v30(output_root, info, session_name, deleted_episodes, deleted_frames, boundary):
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
                # Video timestamps stay: they are times inside each episode's
                # own video file, which this removal does not touch.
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
    write_json(output_root / "meta/info.json", info)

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


def _v21_file(output_root, info, episode, video_key=None):
    """Path of a v2.1 episode's data parquet, or of its mp4 for video_key."""
    chunk = episode // info.get("chunks_size", V21_CHUNKS_SIZE)
    if video_key is None:
        return output_root / V21_DATA_PATH.format(episode_chunk=chunk, episode_index=episode)
    return output_root / V21_VIDEO_PATH.format(
        episode_chunk=chunk, video_key=video_key, episode_index=episode
    )


def _delete_session_v21(output_root, info, session_name):
    """v2.1: delete the session's episode files, then move every later
    episode down to its new index (files renamed, possibly into the previous
    chunk-XXX; episode_index / index columns rewritten), lowest first so a
    file only ever moves into a slot that is already free; episodes.jsonl
    and episodes_stats.jsonl follow, stats.json is re-aggregated."""
    meta_dir = output_root / "meta"
    video_keys = [k for k, f in info["features"].items() if f.get("dtype") == "video"]
    rows = sorted(_read_jsonl(meta_dir / "episodes.jsonl"), key=lambda r: r["episode_index"])
    stats_of = {row["episode_index"]: row for row in _read_jsonl(meta_dir / "episodes_stats.jsonl")}
    removed_episodes = removed_frames = 0
    kept, kept_stats = [], []
    for row in rows:
        episode = row["episode_index"]
        stats_row = stats_of.get(episode)
        if row.get("source_session") == session_name:
            _remove_placed_file(_v21_file(output_root, info, episode))
            for key in video_keys:
                _remove_placed_file(_v21_file(output_root, info, episode, key))
            removed_episodes += 1
            removed_frames += row["length"]
            continue
        if removed_episodes:
            new = episode - removed_episodes
            source = _v21_file(output_root, info, episode)
            table = pq.read_table(source)
            for column, shift in (("episode_index", removed_episodes), ("index", removed_frames)):
                table = table.set_column(
                    table.schema.get_field_index(column), column, pc.subtract(table.column(column), shift)
                )
            target = _v21_file(output_root, info, new)
            target.parent.mkdir(parents=True, exist_ok=True)
            pq.write_table(table, target)
            _remove_placed_file(source)
            for key in video_keys:
                source = _v21_file(output_root, info, episode, key)
                target = _v21_file(output_root, info, new, key)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(str(source), str(target))
                _remove_empty_parents(source.parent, output_root)
            row["episode_index"] = new
            for field in ("dataset_from_index", "dataset_to_index"):
                if field in row:
                    row[field] -= removed_frames
            if stats_row is not None:
                stats_row["episode_index"] = new
                for column, shift in (("episode_index", removed_episodes), ("index", removed_frames)):
                    stat = stats_row["stats"].get(column)
                    if stat:
                        for name in ("min", "max", "mean"):
                            stat[name] = (np.array(stat[name], np.float64) - shift).tolist()
        kept.append(row)
        if stats_row is not None:
            kept_stats.append(stats_row)
    if not removed_episodes:
        raise ValueError(f"meta/episodes.jsonl 里找不到 {session_name} 的 episode")
    # chunk-XXX (and per-camera) folders left empty
    for base in (output_root / "data", output_root / "videos"):
        folders = sorted((d for d in base.rglob("*") if d.is_dir()), key=lambda d: len(d.parts), reverse=True)
        for folder in folders:
            if not any(folder.iterdir()):
                folder.rmdir()
    _write_jsonl(meta_dir / "episodes.jsonl", kept)
    _write_jsonl(meta_dir / "episodes_stats.jsonl", kept_stats)
    chunks_size = info.get("chunks_size", V21_CHUNKS_SIZE)
    info["total_episodes"] -= removed_episodes
    info["total_frames"] -= removed_frames
    info["total_videos"] = info["total_episodes"] * len(video_keys)
    info["total_chunks"] = -(-info["total_episodes"] // chunks_size)
    info["splits"] = {"train": f"0:{info['total_episodes']}"}
    write_json(meta_dir / "info.json", info)
    write_json(meta_dir / "stats.json", _aggregate_stats([row["stats"] for row in kept_stats]))


def _remove_placed_file(path):
    path.unlink(missing_ok=True)
    if path.parent.exists() and not any(path.parent.iterdir()):
        path.parent.rmdir()


def _remove_empty_parents(directory, stop):
    """Remove directory and then its parents while they are empty, up to stop."""
    directory, stop = Path(directory), Path(stop)
    while directory != stop and stop in directory.parents and directory.is_dir() and not any(directory.iterdir()):
        directory.rmdir()
        directory = directory.parent


def _read_jsonl(path):
    if not path.is_file():
        return []
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def _write_jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        "".join(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n" for row in rows),
        encoding="utf-8",
    )
    temporary.replace(path)


# Frame columns of the data parquet, in order (both formats).
FRAME_COLUMNS = (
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


def _data_table(columns):
    """Frame columns (lists of values: FRAME_COLUMNS, then any head pose /
    joint columns) as the parquet table."""
    return pa.table({key: pa.array(values, type=_arrow_type(key)) for key, values in columns.items()})


def _extra_columns(extra):
    """The optional frame columns this export writes, in order."""
    return [*(HEAD_FEATURES if extra["with_head"] else ()), *(JOINT_FEATURES if extra["teleop"] else ())]


def _episode_frames(state, good, grid, fps, run, label, spans, episode, first_index, task_index_of, session,
                    extra=None, head_pose=None):
    """One exported run: its grid indices, its frame columns and its episode
    row (the fields both formats share). valid.frame is false where the
    frame was filled in (fill_invalid). ``extra`` (export_to_dataset) adds
    the head RGB camera pose / gravity (``head_pose``: a HeadPose) and, for
    遥操作, the measured joints and the ones commanded at the next frame."""
    indices, following = run[:-1], run[1:]
    length = len(indices)
    texts, labels = _episode_labels(label, spans)
    values = {
        "observation.state": state[indices],
        "action": state[following],
        "timestamp": np.arange(length, dtype=np.float32) / fps,
        "source_time_s": grid[indices].astype(np.float32),
        "frame_index": np.arange(length),
        "episode_index": np.full(length, episode),
        "index": np.arange(first_index, first_index + length),
        "task_index": np.array([task_index_of[text] for text in texts]),
        "valid.frame": good[indices],
    }
    if head_pose is not None:
        (
            values["observation.head_pose"],
            values["observation.gravity"],
            values["valid.head_pose"],
        ) = head_pose.columns(indices)
    offset = None if extra is None else extra.get("position_offset")
    if offset is not None:
        offset = np.asarray(offset, np.float32)
        for key in ("observation.state", "action"):
            shifted = values[key].copy()
            shifted[:, 0:3] += offset
            shifted[:, 10:13] += offset
            values[key] = shifted
        if "observation.head_pose" in values:
            values["observation.head_pose"] = values["observation.head_pose"].copy()
            values["observation.head_pose"][:, 0:3] += offset
    if extra is not None and extra["teleop"]:
        # Measured joints at this frame; the joints commanded at the next
        # one, like action = next state.
        values["observation.joints"] = extra["joints"][indices]
        values["action.joints"] = extra["joint_commands"][following]
    row = {
        "episode_index": episode,
        "length": length,
        **labels,
        "participating_hands": label["hands"],
        "subtask": label["subtask"],
        "task_id": label["task_id"],
        "subtask_id": label["subtask_id"],
        "dataset_from_index": first_index,
        "dataset_to_index": first_index + length,
        "source_start_s": float(grid[run[0]]),
        "source_end_s": float(grid[run[-1]]),
        "source_session": session,
    }
    return indices, values, row


def _dataset_features(existing_info, video_shapes, fps, extra=None):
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
    if extra is not None and extra["with_head"]:
        features.update(HEAD_FEATURES)
    if extra is not None and extra["teleop"]:
        features.update(JOINT_FEATURES)
    for name, shape in video_shapes.items():
        features["observation.images." + name] = _video_feature(shape, fps)
    return features


def _dataset_manifest(
    format_name, output_root, total_episodes, total_frames, fps, keys, selection,
    meta, report, all_tasks, source_datasets, teleop_mode=False,
):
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
    if teleop_mode:
        format_name = format_name.replace("_aruco_", "_tj_teleop_")
    return {
        "format": format_name,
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
        "missing_value_policy": MISSING_VALUE_POLICY,
        "final_action_policy": "final_frame_of_each_run_is_action_target_only_not_emitted_as_observation",
        "gripper_semantics": (
            "jaw_width_m from the gripper motor angle (openpi: open ratio x 0.092 m)"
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
    }


class _ImageStats:
    """Per-channel min / max / mean / std of one episode's frames of a video,
    as LeRobot v2.1 keeps them in episodes_stats.jsonl: values in [0, 1],
    shaped (3, 1, 1), count = frames. Frames over 300 px are subsampled to
    about 150 px first, as LeRobot does."""

    def __init__(self):
        self.frames = self.pixels = 0
        self.total = np.zeros(3)
        self.squares = np.zeros(3)
        self.low = np.full(3, 255.0)
        self.high = np.zeros(3)

    def add(self, rgb):
        h, w = rgb.shape[:2]
        step = 1 if max(h, w) < 300 else max(1, int(max(h, w) / 150))
        x = rgb[::step, ::step].reshape(-1, 3).astype(np.float64)
        self.total += x.sum(axis=0)
        self.squares += (x * x).sum(axis=0)
        self.low = np.minimum(self.low, x.min(axis=0))
        self.high = np.maximum(self.high, x.max(axis=0))
        self.pixels += len(x)
        self.frames += 1

    def result(self):
        mean = self.total / self.pixels
        std = np.sqrt(np.maximum(self.squares / self.pixels - mean**2, 0.0))
        shaped = lambda v: (np.asarray(v) / 255.0).reshape(3, 1, 1).tolist()  # noqa: E731
        return {
            "min": shaped(self.low),
            "max": shaped(self.high),
            "mean": shaped(mean),
            "std": shaped(std),
            "count": [self.frames],
        }


def _aggregate_stats(stats_list):
    """Combine per-episode statistics as LeRobot v2.1's aggregate_stats does
    (count-weighted mean, pooled variance), for meta/stats.json."""
    result = {}
    for key in dict.fromkeys(key for stats in stats_list for key in stats):
        items = [stats[key] for stats in stats_list if key in stats]
        means = np.array([item["mean"] for item in items], np.float64)
        variances = np.array([item["std"] for item in items], np.float64) ** 2
        counts = np.array([item["count"] for item in items], np.float64)
        total = counts.sum(axis=0)
        while counts.ndim < means.ndim:
            counts = counts[..., None]
        mean = (means * counts).sum(axis=0) / total
        variance = ((variances + (means - mean) ** 2) * counts).sum(axis=0) / total
        result[key] = {
            "min": np.min(np.array([item["min"] for item in items], np.float64), axis=0).tolist(),
            "max": np.max(np.array([item["max"] for item in items], np.float64), axis=0).tolist(),
            "mean": mean.tolist(),
            "std": np.sqrt(variance).tolist(),
            "count": total.astype(int).tolist(),
        }
    return result


# Export progress for the page's progress bar: export_to_dataset(progress=fn)
# calls fn(fraction) as video frames are rendered (at most 5 times a second).
# Thread-local: each export runs in its own worker thread.
_export_progress = threading.local()


def _progress_start(callback, total):
    _export_progress.state = (
        {"callback": callback, "done": 0, "total": max(1, int(total)), "last": 0.0} if callback else None
    )


def _progress_tick():
    state = getattr(_export_progress, "state", None)
    if not state:
        return
    state["done"] += 1
    now = time.monotonic()
    if now - state["last"] >= 0.2:
        state["last"] = now
        state["callback"](min(0.99, state["done"] / state["total"]))


FRAMES = ("head", "robot_base")
ROBOT_BASE_FRAME = (
    "robot base frame W (x right, y forward, z up; origin midway between the two arm bases, at their height)"
)


def head_imu_placement(path, meta):
    """The head's physical IMU at a hand-held session's first synchronized
    head frame: where it is in the session's reference frame, and where the
    configured gimbal puts it in the robot base frame W at that frame's tilt
    (pan 0: hand-held recordings have no gimbal readback). The VIO pose
    origin is taken as the physical IMU (camera_frames.USE_PHYSICAL_IMU_EXTRINSIC).
    Raises ValueError without head VIO."""
    from .pose import gravity_frame

    with connect(path) as db:
        first = db.execute("SELECT min(t) FROM samples WHERE kind='image' AND name='head'").fetchone()[0]
        row = db.execute(
            "SELECT payload FROM samples WHERE kind='vio' AND name='head' ORDER BY abs(t - ?) LIMIT 1",
            (float(first or 0.0),),
        ).fetchone()
    if row is None:
        raise ValueError(f"{path.name} 没有头部 VIO，不能换算到机器人基座坐标系")
    pose_from_imu = (
        np.array(camera_frames.pose_from_physical_imu(meta), float)
        if camera_frames.USE_PHYSICAL_IMU_EXTRINSIC
        else np.eye(4)
    )
    rgb = camera_frames.pose_from_rgb(meta)
    pose_from_rgb = np.eye(4) if rgb is None else np.array(rgb, float)
    value = json.loads(row[0])
    world_from_pose = np.eye(4)
    world_from_pose[:3, :3] = Rotation.from_quat(value["quaternion_xyzw"]).as_matrix()
    world_from_pose[:3, 3] = value["position"]
    if meta.get("reference_from_rgb") is not None and rgb is not None:
        reference_from_pose = np.array(meta["reference_from_rgb"], float) @ np.linalg.inv(pose_from_rgb)
    elif meta.get("reference_from_vio_world") is not None:
        reference_from_pose = np.array(meta["reference_from_vio_world"], float) @ world_from_pose
    else:
        reference_from_pose = gravity_frame(world_from_pose[:3, :3].T @ [0, 0, 1], pose_from_rgb[:3, 2])
    settings = teleop.settings(meta["config"])
    # Use the exact saved first camera orientation when available, rather
    # than a nearby VIO sample's slightly different tilt.
    elevation = teleop.head_elevation(reference_from_pose @ pose_from_rgb)
    return {
        "imu_in_reference": (reference_from_pose @ pose_from_imu)[:3, 3],
        "imu_in_W": teleop.head_imu_W(settings, elevation, 0.0),
        "elevation": elevation,
        "head_frame": settings["head_frame"],
    }


def umi_robot_base_offset(path, meta):
    """Where a hand-held session's reference frame sits in the robot base
    frame W: place the physical IMU at the configured gimbal position,
    subtracting its offset from the recording's actual reference origin
    (often camera_imu_optical / left camera). Axes are W's (pan 0, z up,
    y the head's horizontal
    forward). Returns (offset_m, info); raises ValueError if the session's
    frame is not that gravity frame or has no head VIO."""
    from .pose import GRAVITY_FRAME

    if meta.get("reference_frame") != GRAVITY_FRAME:
        raise ValueError(
            f"{path.name} 的位姿不在头部重力参考系（{_coordinate_frame(meta)[:40]}…），不能换算到机器人基座坐标系"
        )
    place = head_imu_placement(path, meta)
    offset = place["imu_in_W"] - place["imu_in_reference"]
    return offset, {
        "elevation_deg": round(float(np.degrees(place["elevation"])), 2),
        "head_imu_in_W_m": place["imu_in_W"].round(4).tolist(),
        "physical_imu_in_reference_m": place["imu_in_reference"].round(6).tolist(),
        "reference_origin_in_W_m": offset.round(6).tolist(),
        "head_frame": place["head_frame"],
    }


def _table_in_W(meta, place):
    """W <- table marker frame (4x4; translation None-filled when the IMU
    placement is unknown) from the head camera's first-frame view of the
    marker: the head_gravity frame in the table frame, put in W by the
    gimbal (pan 0). None without the first camera pose."""
    if meta.get("reference_from_rgb") is None:
        return None
    axis = np.array(meta["reference_from_rgb"], float)[:3, 2]   # optical axis in the table frame (z up)
    forward = np.array([axis[0], axis[1], 0.0])
    if np.linalg.norm(forward) < 0.1:
        return None
    forward /= np.linalg.norm(forward)
    table_from_head = np.eye(4)
    table_from_head[:3, :3] = np.stack([np.cross(forward, [0, 0, 1]), forward, [0, 0, 1]], 1)
    W_from_head = np.eye(4)
    if place is not None:
        table_from_head[:3, 3] = place["imu_in_reference"]
        W_from_head[:3, 3] = place["imu_in_W"]
    result = W_from_head @ np.linalg.inv(table_from_head)
    if place is None:
        result[:3, 3] = np.nan
    return result


def export_frame(path, meta, report, frame, teleop_mode):
    """The pose frame of this session's export: (coordinate_frame sentence,
    info.json "frame", manifest per-session "frame", position offset added
    to every written position or None). ``frame`` picks the origin: head =
    the head's physical IMU at the first synchronized head frame (head_gravity
    axes), robot_base = the robot base frame W. The sentence is what
    appending compares."""
    from .pose import GRAVITY_FRAME

    tool_R = frame_info.tool_rotations(meta, teleop_mode)
    identity = np.eye(4)

    def placed(W_from_frame, **extra):
        if W_from_frame is None:
            return {"W_from_frame": None, **extra}
        if np.isnan(W_from_frame).any():
            return {"W_from_frame": None, "W_R_frame": frame_info.clean(W_from_frame[:3, :3]), **extra}
        return {"W_from_frame": frame_info.clean(W_from_frame), **extra}

    def head_gravity():
        return frame_info.describe(
            "head_gravity", "head", "head_imu_first_frame", np.eye(3), "per_session", False, tool_R
        )

    def no_imu(why):
        return ValueError(f"{path.name} 无法确定头部 IMU 原点（{why}），不能导出")

    if frame == "robot_base":
        describe = frame_info.describe(
            "robot_base", "robot_base", "arm_bases_midpoint", np.eye(3), "fixed", True, tool_R
        )
        if teleop_mode:
            sentence = (
                f"{ROBOT_BASE_FRAME}; teleop: the robot's own fingertip poses; tool {meta['teleop']['tool']}; "
                f"gripper axes rotate_to_model {meta['teleop']['rotate_to_model_deg']}"
            )
            return sentence, describe, placed(identity, source="robot fingertip poses in W"), None
        offset, base_info = umi_robot_base_offset(path, meta)
        report["pose_trajectory"]["robot_base"] = base_info
        head = base_info["head_frame"]
        sentence = (
            f"{ROBOT_BASE_FRAME}; hand-held: physical IMU placement with pose-origin compensation v1; "
            f"each session's {_coordinate_frame(meta)} placed using the robot head IMU "
            f"(pivot {head['pivot_W_mm']} mm + {head.get('imu_forward_mm', 0.0)} mm along "
            f"the optical axis + {head.get('imu_up_mm', 0.0)} mm along the camera's up "
            f"+ camera connection to IMU {head.get('camera_to_imu_W_mm', [0.0, 0.0, 0.0])} mm in W, at the first frame's VIO "
            f"tilt, pan 0){_tool_axes(meta)}"
        )
        return sentence, describe, placed(identity, source="hand-held, head IMU placed at the gimbal (pan 0)"), offset
    if teleop_mode:
        sentence = (
            f"teleop robot frame {meta['teleop']['frame']}; tool {meta['teleop']['tool']}; "
            f"gripper axes rotate_to_model {meta['teleop']['rotate_to_model_deg']}"
        )
        head = report["pose_trajectory"].get("head_frame")
        if head is None:   # recorded before the head frame: the poses stay in W
            describe = frame_info.describe(
                "robot_base", "head", "arm_bases_midpoint", np.eye(3), "fixed", True, tool_R
            )
            return sentence, describe, placed(identity, source="recorded in W, before the head frame"), None
        return sentence, head_gravity(), placed(
            np.linalg.inv(np.array(head["head_from_W"], float)),
            yaw_source=head["source"], pan_deg=head["pan_deg"], elevation_deg=head["elevation_deg"],
        ), None
    reference = meta.get("reference_frame")
    if reference is None:
        raise no_imu("重力对齐之前的旧录制，可先用 frame_migration 转换到重力坐标系")
    try:
        place, missing = head_imu_placement(path, meta), None
    except ValueError as exc:
        place, missing = None, str(exc)
    if reference == GRAVITY_FRAME:
        if place is None:
            raise no_imu(missing)
        W_from_frame = np.eye(4)
        W_from_frame[:3, 3] = place["imu_in_W"]
        offset = -place["imu_in_reference"]
        if np.linalg.norm(offset) < 1e-4:
            # The reference already sits at the first VIO pose (the IMU): the
            # data are what older head-frame datasets hold, so they still take it.
            offset = None
            sentence = f"each session's own {GRAVITY_FRAME} (not shared across sessions){_tool_axes(meta)}"
        else:   # e.g. a stereo reference at the left infrared camera
            sentence = (
                f"each session's own {GRAVITY_FRAME}, origin moved to the head's physical IMU "
                f"(not shared across sessions){_tool_axes(meta)}"
            )
        return sentence, head_gravity(), placed(
            W_from_frame, yaw_source="pan 0 assumed (hand-held: no gimbal readback)",
            elevation_deg=round(float(np.degrees(place["elevation"])), 2),
        ), offset
    sentence = f"each session's own {_coordinate_frame(meta)} (not shared across sessions){_tool_axes(meta)}"
    W_from_table = _table_in_W(meta, place)
    describe = frame_info.describe(
        "table_marker", "head", "marker_center",
        None if W_from_table is None else W_from_table[:3, :3], "fixed", True, tool_R,
    )
    return sentence, describe, placed(
        W_from_table, yaw_source="pan 0 assumed (hand-held: no gimbal readback)",
        **({"note": missing} if missing else {}),
    ), None


def export_to_dataset(path, output_root, views=None, hand_crop_m=None, version=None, progress=None, frame=None):
    """Append this session's episodes into a persistent, growing LeRobot
    dataset at ``output_root``. A new folder is created in ``version``
    (LEROBOT_VERSIONS: v3.0 by default, or v2.1); an existing one keeps the
    format it was created with. Unlike export(), which always makes a fresh
    throwaway ``<session>/lerobot/`` dir, this can be called for many
    different sessions against the same output_root over time. Raises if an
    existing dataset at output_root has a different format, videos, fps or
    state layout (can't be accumulated together)."""
    if version is not None and version not in LEROBOT_VERSIONS:
        raise ValueError("LeRobot 格式只能是 v3.0 或 v2.1")
    frame = frame or "head"
    if frame not in FRAMES:
        raise ValueError("坐标系只能是 head（头部坐标系）或 robot_base（机器人基座坐标系）")
    extras = {"robot_base": frame == "robot_base"}
    meta, grid, state, video, good, report, _reasons = align(path, extras)
    teleop_mode = is_teleop(meta)
    coordinate_frame, frame_described, session_frame, position_offset = export_frame(
        path, meta, report, frame, teleop_mode
    )
    if teleop_mode:
        # Joints are required too: the exported rows carry them.
        good = good & extras["joints_ok"] & extras["joint_commands_ok"]
    segments = json.loads((path / "segments.json").read_text())
    validate_segments(segments, meta["duration_s"])
    fps = report["fps"]
    runs = export_runs(grid, good, segments)
    if not runs:
        raise ValueError(NOTHING_TO_EXPORT)
    state, video = fill_invalid(grid, state, video, good, report, runs)
    selection = (
        export_views.validate_selection(views, list(video))
        if views
        else export_views.default_selection(list(video))
    )
    _progress_start(progress, sum(max(0, len(run) - 1) for run, _ in runs) * len(selection))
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
        lerobot_version = (
            existing_info.get("codebase_version", "v3.0") if existing_info else version or "v3.0"
        )
        if lerobot_version not in LEROBOT_VERSIONS:
            raise ValueError(f"目标文件夹是 LeRobot {lerobot_version} 格式，只能追加到 v3.0 或 v2.1 的数据集")
        if existing_info is not None and version is not None and version != lerobot_version:
            raise ValueError(
                f"数据集文件夹 {output_root.name} 是 LeRobot {lerobot_version} 格式，不能按 {version} 追加；"
                "请选同样的格式，或导出到新文件夹"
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
        if (
            existing_info is not None
            and existing_info.get("coordinate_frame") != coordinate_frame
        ):
            raise ValueError(
                "目标数据集与本次录制的位姿坐标系不一致（头部 / 机器人基座坐标系、遥操作参数、夹爪轴约定、重力对齐/桌面坐标系或旧的相机 IMU 坐标系不同），"
                "不能累加到同一目录"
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
        extra = {
            "teleop": teleop_mode,
            "joints": extras.get("joints"),
            "joint_commands": extras.get("joint_commands"),
            # Head pose / gravity columns: always for a new dataset; for an
            # existing one only if it already has them, so every data file
            # of a dataset keeps the same columns.
            "with_head": existing_info is None
            or "observation.head_pose" in existing_info.get("features", {}),
            # Hand-held: the head IMU as origin, or the robot base frame; added
            # to every position written.
            "position_offset": position_offset,
            # info.json "frame" (an existing dataset keeps its own) and this
            # session's placement in W for manifest.json.
            "frame": (existing_info or {}).get("frame") or frame_described,
            "session_frame": session_frame,
        }
        append = _append_v21 if lerobot_version == "v2.1" else _append_v30
        if existing_info is not None and lerobot_version != "v2.1":
            rebase_video_timestamps(output_root)  # earlier exports ran their times on across files
        result = append(
            path, output_root, meta, grid, state, video, good, report, segments, fps, runs,
            selection, existing_info, coordinate_frame, source_datasets, hand_crop_m, extra,
        )
        result["interpolated_frames"] = int(sum((~good[run[:-1]]).sum() for run, _ in runs))
        result["frame"] = frame
        result["origin"] = frame_described["origin"]
        if "robot_base" in report["pose_trajectory"]:
            result["robot_base"] = report["pose_trajectory"]["robot_base"]
        return result
    finally:
        _export_progress.state = None
        lock.close()


def _append_v30(
    path, output_root, meta, grid, state, video, good, report, segments, fps, runs,
    selection, existing_info, coordinate_frame, source_datasets, hand_crop_m, extra,
):
    """LeRobot v3.0: each export call adds one data parquet and one mp4 per
    camera under chunk-XXX/file-YYY (rolled to a new chunk once the declared
    size cap would be exceeded), and its rows to meta/episodes."""
    keys = [item["key"] for item in selection]
    info_path = output_root / "meta/info.json"
    manifest_path = output_root / "meta/manifest.json"
    chunks_size = existing_info["chunks_size"] if existing_info else 1000
    data_cap_mb = existing_info["data_files_size_in_mb"] if existing_info else 100
    video_cap_mb = (
        existing_info["video_files_size_in_mb"] if existing_info else 500
    )

    tasks_path = output_root / "meta/tasks.parquet"
    existing_tasks = (
        pq.read_table(tasks_path).sort_by("task_index").column("task").to_pylist()
        if tasks_path.is_file()
        else []
    )
    run_spans = [frame_spans(label, grid[run[:-1]]) for run, label in runs]
    session_tasks = list(dict.fromkeys(span["text"] for spans in run_spans for span in spans))
    all_tasks = existing_tasks + [
        task for task in session_tasks if task not in existing_tasks
    ]
    task_index_of = {task: index for index, task in enumerate(all_tasks)}

    episode_offset = existing_info["total_episodes"] if existing_info else 0
    frame_offset = existing_info["total_frames"] if existing_info else 0

    columns = {key: [] for key in (*FRAME_COLUMNS, *_extra_columns(extra))}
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
        head_pose = HeadPose(meta, db, video, report) if extra["with_head"] else None
        try:
            for local_episode, (run, label) in enumerate(runs):
                episode = episode_offset + local_episode
                spans = run_spans[local_episode]
                indices, values, row = _episode_frames(
                    state, good, grid, fps, run, label, spans, episode,
                    frame_offset + offset, task_index_of, path.name, extra, head_pose,
                )
                length = len(indices)
                for key, value in values.items():
                    columns[key].extend(value.tolist())
                for key in ("observation.state", "action", *(JOINT_FEATURES if extra["teleop"] else ())):
                    for stat, value in _feature_stats(values[key]).items():
                        row["stats/" + key + "/" + stat] = value
                for item in selection:
                    name = item["key"]
                    key = "observation.images." + name
                    for i, span in zip(indices, spans):
                        # the subtask's own start / end (the goal-image view)
                        rgb = renderer.frame(item["id"], i, {**label, **span})
                        if name not in writers:
                            writers[name] = FfmpegVideoWriter(
                                build_root / f"{name}.mp4", rgb.shape[:2], fps
                            )
                            video_shapes[name] = rgb.shape[:2]
                        writers[name].write(rgb)
                        _progress_tick()
                    # Time inside this export's own video file (it starts at
                    # 0: each export writes new files), as LeRobot v3.0 reads
                    # it. It used to run on from the dataset's earlier frames,
                    # past the end of the file (rebase_video_timestamps).
                    row[f"videos/{key}/from_timestamp"] = offset / fps
                    row[f"videos/{key}/to_timestamp"] = (offset + length) / fps
                episodes.append(row)
                offset += length
            for writer in writers.values():
                writer.close()
        except BaseException:
            for writer in writers.values():
                writer.abort()
            raise

        data_built = build_root / "data.parquet"
        pq.write_table(_data_table(columns), data_built)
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
        for key in ("subtask", "task_id", "subtask_id", "parent_task"):
            row.setdefault(key, "")
        row.setdefault("subtask_spans", "[]")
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
    write_json(
        info_path,
        {
            "codebase_version": "v3.0",
            "robot_type": "tj_marvin_teleop" if extra["teleop"] else "insight_aruco",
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
            "features": _dataset_features(existing_info, video_shapes, fps, extra),
            "action_semantics": ACTION_SEMANTICS,
            "coordinate_frame": coordinate_frame,
            "frame": extra["frame"],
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
                **(_head_stats(columns) if extra["with_head"] else {}),
                **({key: _feature_stats(np.array(columns[key])) for key in JOINT_FEATURES} if extra["teleop"] else {}),
            },
        ),
    )
    write_json(
        output_root / "meta/modality.json",
        _modality(keys, {item["key"]: item for item in selection}, joints=extra["teleop"]),
    )
    source_datasets.append(
        {
            "source_session": path.name,
            "episodes": len(episodes),
            "frame": extra["session_frame"],
            "pose_trajectory": report["pose_trajectory"],
            "frames": offset,
            "tasks": session_tasks,
        }
    )
    write_json(
        manifest_path,
        _dataset_manifest(
            "lerobot_v3_aruco_absolute_ee_merged", output_root, total_episodes, total_frames,
            fps, keys, selection, meta, report, all_tasks, source_datasets, extra["teleop"],
        ),
    )
    (output_root / "meta/sessions").mkdir(parents=True, exist_ok=True)
    write_json(
        output_root / f"meta/sessions/{path.name}.json",
        {"segments": segments, "qc": report},
    )
    return {
        "path": str(output_root),
        "episodes_added": len(episodes),
        "frames_added": offset,
        "total_episodes": total_episodes,
        "total_frames": total_frames,
    }


def _append_v21(
    path, output_root, meta, grid, state, video, good, report, segments, fps, runs,
    selection, existing_info, coordinate_frame, source_datasets, hand_crop_m, extra,
):
    """LeRobot v2.1: every episode gets its own data parquet and one mp4 per
    camera, named by episode index, 1000 episodes per chunk-XXX
    (V21_DATA_PATH / V21_VIDEO_PATH); meta/episodes.jsonl, tasks.jsonl and
    episodes_stats.jsonl (per-episode statistics, images included, which
    LeRobot v2.1 aggregates itself) grow by one line per episode / new task;
    stats.json holds the aggregate for older readers."""
    keys = [item["key"] for item in selection]
    meta_dir = output_root / "meta"
    tasks_path = meta_dir / "tasks.jsonl"
    existing_tasks = [
        row["task"] for row in sorted(_read_jsonl(tasks_path), key=lambda r: r["task_index"])
    ]
    run_spans = [frame_spans(label, grid[run[:-1]]) for run, label in runs]
    session_tasks = list(dict.fromkeys(span["text"] for spans in run_spans for span in spans))
    all_tasks = existing_tasks + [task for task in session_tasks if task not in existing_tasks]
    task_index_of = {task: index for index, task in enumerate(all_tasks)}
    info = {"chunks_size": existing_info.get("chunks_size", V21_CHUNKS_SIZE) if existing_info else V21_CHUNKS_SIZE}
    episode_offset = existing_info["total_episodes"] if existing_info else 0
    frame_offset = existing_info["total_frames"] if existing_info else 0

    episodes, episode_stats, video_shapes, offset = [], [], {}, 0
    with (
        tempfile.TemporaryDirectory(prefix=".export-", dir=output_root) as temporary,
        connect(path) as db,
    ):
        build_root = Path(temporary)
        renderer = export_views.Renderer(
            path, meta, db, video, grid, state,
            **({"hand_crop_m": hand_crop_m} if hand_crop_m else {}),
        )
        head_pose = HeadPose(meta, db, video, report) if extra["with_head"] else None
        for local_episode, (run, label) in enumerate(runs):
            episode = episode_offset + local_episode
            spans = run_spans[local_episode]
            indices, values, row = _episode_frames(
                state, good, grid, fps, run, label, spans, episode,
                frame_offset + offset, task_index_of, path.name, extra, head_pose,
            )
            # jsonl holds the spans as a list (v3.0's parquet as JSON text)
            row["subtask_spans"] = json.loads(row["subtask_spans"])
            # Head pose / gravity are NaN on frames without a head pose: their
            # statistics are over the valid frames only.
            stats = {key: _feature_stats(value) for key, value in values.items() if key not in HEAD_FEATURES}
            if head_pose is not None:
                stats.update(_head_stats(values))
            built = _v21_file(build_root, info, episode)
            built.parent.mkdir(parents=True, exist_ok=True)
            pq.write_table(_data_table({key: value.tolist() for key, value in values.items()}), built)
            for item in selection:
                key = "observation.images." + item["key"]
                image_stats, writer = _ImageStats(), None
                try:
                    for i, span in zip(indices, spans):
                        # the subtask's own start / end (the goal-image view)
                        rgb = renderer.frame(item["id"], i, {**label, **span})
                        if writer is None:
                            writer = FfmpegVideoWriter(
                                _v21_file(build_root, info, episode, key), rgb.shape[:2], fps
                            )
                            video_shapes[item["key"]] = rgb.shape[:2]
                        writer.write(rgb)
                        _progress_tick()
                        image_stats.add(rgb)
                    writer.close()
                except BaseException:
                    if writer is not None:
                        writer.abort()
                    raise
                stats[key] = image_stats.result()
            episodes.append(row)
            episode_stats.append({"episode_index": episode, "stats": stats})
            offset += len(indices)

        for row in episodes:
            built = [_v21_file(build_root, info, row["episode_index"])] + [
                _v21_file(build_root, info, row["episode_index"], "observation.images." + name)
                for name in keys
            ]
            for source in built:
                target = output_root / source.relative_to(build_root)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(str(source), str(target))

    _write_jsonl(meta_dir / "episodes.jsonl", _read_jsonl(meta_dir / "episodes.jsonl") + episodes)
    all_stats = _read_jsonl(meta_dir / "episodes_stats.jsonl") + episode_stats
    _write_jsonl(meta_dir / "episodes_stats.jsonl", all_stats)
    _write_jsonl(tasks_path, [{"task_index": i, "task": task} for i, task in enumerate(all_tasks)])

    total_episodes = episode_offset + len(episodes)
    total_frames = frame_offset + offset
    chunks_size = info["chunks_size"]
    write_json(
        meta_dir / "info.json",
        {
            "codebase_version": "v2.1",
            "robot_type": "tj_marvin_teleop" if extra["teleop"] else "insight_aruco",
            "total_episodes": total_episodes,
            "total_frames": total_frames,
            "total_tasks": len(all_tasks),
            "total_videos": total_episodes * len(keys),
            "total_chunks": -(-total_episodes // chunks_size),
            "chunks_size": chunks_size,
            "fps": fps,
            "splits": {"train": f"0:{total_episodes}"},
            "data_path": V21_DATA_PATH,
            "video_path": V21_VIDEO_PATH,
            "features": _dataset_features(existing_info, video_shapes, fps, extra),
            "action_semantics": ACTION_SEMANTICS,
            "coordinate_frame": coordinate_frame,
            "frame": extra["frame"],
            "rotation_6d": "first two rotation matrix rows",
        },
    )
    write_json(meta_dir / "stats.json", _aggregate_stats([row["stats"] for row in all_stats]))
    write_json(
        meta_dir / "modality.json",
        _modality(keys, {item["key"]: item for item in selection}, "meta/tasks.jsonl", joints=extra["teleop"]),
    )
    source_datasets.append(
        {
            "source_session": path.name,
            "episodes": len(episodes),
            "frame": extra["session_frame"],
            "pose_trajectory": report["pose_trajectory"],
            "frames": offset,
            "tasks": session_tasks,
        }
    )
    write_json(
        output_root / "meta/manifest.json",
        _dataset_manifest(
            "lerobot_v2.1_aruco_absolute_ee_merged", output_root, total_episodes, total_frames,
            fps, keys, selection, meta, report, all_tasks, source_datasets, extra["teleop"],
        ),
    )
    (meta_dir / "sessions").mkdir(parents=True, exist_ok=True)
    write_json(
        meta_dir / f"sessions/{path.name}.json",
        {"segments": segments, "qc": report},
    )
    return {
        "path": str(output_root),
        "episodes_added": len(episodes),
        "frames_added": offset,
        "total_episodes": total_episodes,
        "total_frames": total_frames,
    }
