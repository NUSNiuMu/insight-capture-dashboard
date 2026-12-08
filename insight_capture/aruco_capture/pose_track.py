"""Which TCP trajectory a session uses (live or offline recompute), and its smoothing.

Review, auto-segmentation and export all read poses through ``align()``,
which applies the per-session choice stored in ``pose.json``, so what the
review page draws is exactly what gets exported.

* live: the pose rows computed while recording (``capture.sqlite3``).
* offline: every recorded head frame re-detected with full-frame AprilTag
  corner refinement (too slow for the live loop), written to
  ``pose_offline.sqlite3``; the raw recording is never modified.

A session recorded on the RDK X5 (session.json "recorder": "edge") has no
live poses and no reference frame yet: the first recompute sets the reference
the way the live loop does (capture.py: reset, then the first frame with a
head pose) from the gravity direction the board stored, and writes it to
session.json as the live loop would have. Recorded with stereo tracking
(session.json "tracking": "stereo"; the board then also records the infrared
pair as kind "infrared" rows "left" / "right", both CameraInfos and
imu_from_left), it is solved on the pair as the live view does
(stereo_pose.solve, then observe() on the left image's corners) instead of
on the RGB frame, and the result is then moved onto the RGB head frames
(_at_head_frames), one row per head frame as the RGB recompute writes it.

With the table marker on (capture.json "table_marker", table_marker.py) and
seen in the recording, every frame that sees it gives a sample of its pose
in the VIO world (_find_table), and the reference becomes the table frame:
origin at the marker's centre, z up, x along its edge. It replaces the
gravity frame of a board session, and the live reference of a local one
(kept as live_reference_from_vio_world; live poses used as fallback are
moved into the table frame). Not seen: the reference stays as it was.

Smoothing runs on whichever source is selected: a Hampel filter removes
isolated single-face pose flips, then a zero-phase (forward-backward)
Butterworth low-pass removes high-frequency jitter without adding lag.
"""

import json
import multiprocessing
import os
import sqlite3
import threading
import time
from bisect import bisect_left
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait

import cv2
import numpy as np
from scipy.signal import butter, filtfilt
from scipy.spatial.transform import Rotation

from insight_capture.runtime.mapping.geometry import PoseSample, interpolate_pose, matrix_from_pose
from . import camera_frames, stereo_pose, table_marker
from .capture import write_json
from .pose import GRAVITY_FRAME, DirectPose, marker_detector

SETTINGS = "pose.json"
OFFLINE_DB = "pose_offline.sqlite3"
OFFLINE_REFINEMENT = "apriltag"
# Opt-in fast mode: AprilTag refinement only around markers a coarse pass
# found. ~2-4x faster, but on atom_action_set_1-1 it missed ~14% of the
# markers the full-frame pass found, so it is never the default.
FAST_REFINEMENT = "roi_apriltag"
DEFAULT_FILTER_HZ = 6.0
# Same bracket limit as the live PoseBuffer: never interpolate VIO across a gap.
MAX_VIO_GAP_NS = 50_000_000
CHUNK = 48
# Left and right infrared of one exposure share Insight9's stamp; the live
# view pairs them within this much too (edge.py / sources.py).
PAIR_TOLERANCE_NS = 2_000_000

settings_lock = threading.Lock()


def _read(path):
    file = path / SETTINGS
    return json.loads(file.read_text()) if file.is_file() else {}


def pose_settings(path, meta=None):
    meta = meta or json.loads((path / "session.json").read_text())
    stored = _read(path)
    return {
        "source": stored.get("source", "live"),
        "filter_hz": float(
            stored.get("filter_hz", meta["config"].get("pose_filter_hz", DEFAULT_FILTER_HZ))
        ),
        "offline": stored.get("offline"),
    }


def update_pose_settings(path, values):
    meta = json.loads((path / "session.json").read_text())
    nyquist = int(meta["config"].get("fps", 20)) / 2
    with settings_lock:
        stored = _read(path)
        if "source" in values:
            if values["source"] not in ("live", "offline"):
                raise ValueError("轨迹来源只能是 live 或 offline")
            if values["source"] == "offline" and not (path / OFFLINE_DB).is_file():
                raise ValueError("这条录制还没有离线重算结果，请先点击“离线重算”")
            stored["source"] = values["source"]
        if "filter_hz" in values:
            hz = float(values["filter_hz"])
            if not (hz == 0 or 0.5 <= hz < nyquist):
                raise ValueError(
                    f"低通截止频率须为 0（关闭）或 0.5–{nyquist:g} Hz 之间（采样 {nyquist * 2:g} Hz）"
                )
            stored["filter_hz"] = hz
        write_json(path / SETTINGS, stored)
    return pose_settings(path, meta)


def _hampel(values, half=3, sigmas=3.0, floor=0.0):
    """Replace samples further than ``sigmas`` robust SDs from their window median."""
    padded = np.pad(values, ((half, half), (0, 0)), mode="edge")
    windows = np.lib.stride_tricks.sliding_window_view(padded, 2 * half + 1, axis=0)
    median = np.median(windows, axis=-1)
    mad = 1.4826 * np.median(np.abs(windows - median[..., None]), axis=-1)
    outlier = np.abs(values - median) > sigmas * np.maximum(mad, floor)
    return np.where(outlier, median, values)


def smooth_arm(block, mask, fps, cutoff_hz):
    """Smooth one arm's [xyz, rotation rows 0-1] state columns in place.

    Each contiguous valid run is filtered on its own so nothing is
    interpolated across a gap. Rotations are filtered as sign-continuous
    quaternions and re-normalised, which is accurate for the small
    frame-to-frame changes involved."""
    if not cutoff_hz:
        return
    b, a = butter(2, cutoff_hz / (fps / 2)) if cutoff_hz < fps / 2 else (None, None)
    edges = np.diff(np.r_[False, mask, False].astype(int))
    for start, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        if end - start < 3:
            continue
        run = block[start:end].astype(np.float64)
        rows = run[:, 3:9].reshape(-1, 2, 3)
        matrices = np.concatenate([rows, np.cross(rows[:, 0], rows[:, 1])[:, None]], 1)
        quaternion = Rotation.from_matrix(matrices).as_quat()
        flips = np.r_[False, np.sum(quaternion[1:] * quaternion[:-1], 1) < 0]
        quaternion[np.cumsum(flips) % 2 == 1] *= -1
        position = _hampel(run[:, :3], floor=0.001)
        quaternion = _hampel(quaternion, floor=0.002)
        # filtfilt's default padding needs more than 3 * max(len(a), len(b)) samples.
        if b is not None and end - start > 9:
            position = filtfilt(b, a, position, axis=0)
            quaternion = filtfilt(b, a, quaternion, axis=0)
        rotation = Rotation.from_quat(quaternion).as_matrix()
        block[start:end, :3] = position
        block[start:end, 3:9] = rotation[:, :2].reshape(-1, 6)


def _worker_init():
    # Parallelism comes from the process pool; keep each worker single
    # threaded and at the lowest scheduling priority, so recording running
    # at the same time always gets the CPU first.
    cv2.setNumThreads(1)
    try:
        os.nice(19)
    except OSError:
        pass


_pool, _pool_size = None, 0
_pool_lock = threading.Lock()


def max_workers():
    """Three quarters of the logical CPUs (ARUCO_RECOMPUTE_WORKERS overrides): detection
    is the whole cost and scales with cores; workers run at nice 19."""
    configured = os.environ.get("ARUCO_RECOMPUTE_WORKERS")
    if configured:
        return max(1, int(configured))
    return max(1, (os.cpu_count() or 4) * 3 // 4)


def shared_pool():
    """One worker pool kept for the service's lifetime: spawning a dozen
    workers (each importing OpenCV) took ~10 s per recompute, as long as
    detecting a short recording."""
    global _pool, _pool_size
    with _pool_lock:
        if _pool is None:
            _pool_size = max_workers()
            # spawn: the service process runs ROS and aiohttp threads, which
            # a fork would copy mid-flight.
            _pool = ProcessPoolExecutor(
                _pool_size, mp_context=multiprocessing.get_context("spawn"), initializer=_worker_init
            )
        return _pool, _pool_size


def shutdown_pool():
    global _pool
    with _pool_lock:
        if _pool is not None:
            _pool.shutdown(cancel_futures=True)
            _pool = None


def _detect_chunk(job):
    database, rowids, size, dictionary, refinement = job
    detector = marker_detector(
        cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), refinement
    )
    result = []
    with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as db:
        for rowid in rowids:
            (payload,) = db.execute(
                "SELECT payload FROM samples WHERE rowid=?", (rowid,)
            ).fetchone()
            gray = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is not None and gray.shape == size and size[0] != size[1]:
                # Recorded copy is rotated 90° clockwise for display; the
                # intrinsics belong to the camera's own orientation.
                gray = cv2.rotate(gray, cv2.ROTATE_90_COUNTERCLOCKWISE)
            if gray is None or gray.shape[::-1] != size:
                result.append(None)
                continue
            corners, ids, _ = detector.detectMarkers(gray)
            result.append(
                {}
                if ids is None
                else {
                    int(i): np.asarray(c, np.float64).reshape(4, 2)
                    for c, i in zip(corners, ids.reshape(-1))
                }
            )
    return result


def _detect_pairs(job):
    """Markers in both images of each recorded infrared pair, for the stereo solve."""
    database, pairs, dictionary, refinement = job
    detector = marker_detector(
        cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), refinement
    )
    result = []
    with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as db:
        for rowids in pairs:
            seen = []
            for rowid in rowids:
                (payload,) = db.execute(
                    "SELECT payload FROM samples WHERE rowid=?", (rowid,)
                ).fetchone()
                gray = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_GRAYSCALE)
                seen.append(None if gray is None else stereo_pose.detections(detector.detectMarkers(gray)))
            result.append(None if None in seen else tuple(seen))
    return result


def _infrared_pairs(db):
    """[(rowid pair, t, stamp)] of the recorded infrared pairs, in time order."""
    rows = {
        side: db.execute(
            "SELECT rowid,t,stamp_ns FROM samples WHERE kind='infrared' AND name=? ORDER BY stamp_ns",
            (side,),
        ).fetchall()
        for side in ("left", "right")
    }
    right, pairs, j = rows["right"], [], 0
    for rowid, t, stamp in rows["left"]:
        while j < len(right) and right[j][2] < stamp - PAIR_TOLERANCE_NS:
            j += 1
        if j < len(right) and abs(right[j][2] - stamp) <= PAIR_TOLERANCE_NS:
            pairs.append(((rowid, right[j][0]), t, stamp))
            j += 1
    pairs.sort(key=lambda pair: pair[1])
    return pairs


def _stereo_setup(meta):
    """The stereo calibration (stereo_pose.calibration) and IMU -> left
    infrared extrinsic of a session recorded with stereo tracking, or None."""
    infos = meta.get("stereo_infos") or {}
    if meta.get("tracking") != "stereo" or meta.get("imu_from_left") is None or not {"left", "right"} <= set(infos):
        return None
    left, right = infos["left"], infos["right"]
    stereo = stereo_pose.calibration(list(left["p"]), list(right["p"]), left["width"], left["height"])
    if stereo is None:
        raise ValueError("录制里的红外 CameraInfo 不可用（基线不大于 0），无法离线重算")
    return stereo, np.array(meta["imu_from_left"], float)


# A head frame between two infrared pairs at most PAIR_SPAN_NS apart gets each
# hand interpolated between them; otherwise a valid pair at most HEAD_SNAP_NS
# from it stands for it.
PAIR_SPAN_NS = 80_000_000
HEAD_SNAP_NS = 10_000_000


def _blend(a, b, weight):
    """The 4x4 pose `weight` of the way from a to b: translation linearly,
    rotation along the shortest arc (slerp)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    first = Rotation.from_matrix(a[:3, :3])
    turn = (first.inv() * Rotation.from_matrix(b[:3, :3])).as_rotvec()
    result = np.eye(4)
    result[:3, :3] = (first * Rotation.from_rotvec(weight * turn)).as_matrix()
    result[:3, 3] = (1 - weight) * a[:3, 3] + weight * b[:3, 3]
    return result


def _at_head_frames(observed, head_frames, targets):
    """A stereo result moved onto the RGB head frames: [(t, stamp, observation)].

    The infrared pair and the RGB frame are separate exposures on Insight9's
    one clock. Review and export were built on the RGB recompute's rows, one
    per head frame (its t and stamp): a board session's rows at the infrared
    stamps, all of them valid, showed no valid pose at all on the review
    page. So the result is written per head frame too: each hand
    interpolated between the two pairs around the frame when both are valid,
    else the valid pair within HEAD_SNAP_NS of it, else invalid with the
    nearer pair's reason."""
    stamps = [stamp for _, stamp, _ in observed]
    result = []
    for seconds, stamp in head_frames:
        k = bisect_left(stamps, stamp)
        before = observed[k - 1] if k > 0 else None
        after = observed[k] if k < len(observed) else None
        around = [p for p in (before, after) if p is not None]
        observation = {}
        for x in targets:
            if not around:
                observation[x] = {"valid": False, "reason": "no_infrared_pair"}
                continue
            near = min(around, key=lambda p: abs(p[1] - stamp))
            if (
                before is not None
                and after is not None
                and before[2][x].get("valid")
                and after[2][x].get("valid")
                and 0 < after[1] - before[1] <= PAIR_SPAN_NS
            ):
                weight = (stamp - before[1]) / (after[1] - before[1])
                observation[x] = {
                    **near[2][x],
                    "matrix": _blend(before[2][x]["matrix"], after[2][x]["matrix"], weight).tolist(),
                }
            elif near[2][x].get("valid") and abs(near[1] - stamp) <= HEAD_SNAP_NS:
                observation[x] = near[2][x]
            else:
                reason = "infrared_pair_too_far" if near[2][x].get("valid") else near[2][x].get("reason")
                observation[x] = {"valid": False, "reason": reason or "no_infrared_pair"}
        result.append((seconds, int(stamp), observation))
    return result


def _find_table(frames, detections, table, stereo, intrinsic, imu_from_rgb, lookup, gravity_up):
    """(world_from_table or None, info) from every localisation frame that
    sees the table marker: on the infrared pair triangulated, on an RGB frame
    by PnP (table_marker.py), each put in the VIO world by the head pose at
    the frame's stamp (the IMU frame itself when VIO is off)."""
    samples, distances = [], []
    for (_, _, stamp), markers in zip(frames, detections):
        if markers is None:
            continue
        head = lookup(int(stamp)) if lookup and stamp else None
        if lookup is not None and head is None:
            continue
        if stereo is not None:
            calibration_stereo, extrinsic = stereo
            sample = table_marker.sample_from_pair(
                markers[0], markers[1], calibration_stereo, table["id"], table["size_m"]
            )
        else:
            extrinsic = imu_from_rgb
            corners = markers.get(table["id"])
            sample = None if corners is None else table_marker.sample_from_image(corners, intrinsic, table["size_m"])
        if sample is None:
            continue
        world_from_imu = np.eye(4) if head is None else matrix_from_pose(head)
        samples.append(table_marker.to_world(sample, world_from_imu @ extrinsic))
        if sample[4] is None:  # a view with a problem is counted, not used
            distances.append(float(np.linalg.norm(sample[0])))
    info = {"id": table["id"], "size_m": table["size_m"]}
    # Insight9's VIO world is gravity aligned with z up; without VIO the
    # world is the IMU frame and "up" is the accelerometer's.
    up = [0.0, 0.0, 1.0] if lookup is not None else gravity_up
    if up is None:
        return None, {**info, "found": False, "reason": "没有重力方向"}
    frame, stats = table_marker.table_frame(samples, up)
    if frame is None:
        return None, {**info, "found": False, "reason": stats}
    return frame, {**info, "found": True, **stats, "distance_m": round(float(np.median(distances)), 3)}


def _vio_lookup(db):
    samples = sorted(
        (
            PoseSample(
                int(stamp),
                np.array(value["position"], float),
                np.array(value["quaternion_xyzw"], float),
            )
            for stamp, value in (
                (row[0], json.loads(row[1]))
                for row in db.execute(
                    "SELECT stamp_ns,payload FROM samples WHERE kind='vio' AND stamp_ns IS NOT NULL"
                )
            )
        ),
        key=lambda x: x.stamp_ns,
    )
    stamps = [x.stamp_ns for x in samples]

    def lookup(stamp):
        index = bisect_left(stamps, stamp)
        if index < len(stamps) and stamps[index] == stamp:
            return samples[index]
        if index == 0 or index == len(stamps):
            return None
        first, second = samples[index - 1], samples[index]
        if stamp - first.stamp_ns > MAX_VIO_GAP_NS or second.stamp_ns - stamp > MAX_VIO_GAP_NS:
            return None
        return interpolate_pose(first, second, stamp)

    return lookup


def recompute(path, progress=lambda done, total: None, limit=None, fast=False):
    """Re-detect every head frame and write ``pose_offline.sqlite3``.

    ``limit()`` gives how many chunks may run at once and is asked again
    as each one finishes, so the caller can shrink it while a recording is
    in progress and widen it again afterwards."""
    started = time.monotonic()
    meta = json.loads((path / "session.json").read_text())
    if meta["status"] != "stopped":
        raise ValueError("请先停止录制，再离线重算")
    config = meta["config"]
    calibration = meta.get("calibration")
    recorded_rgb = camera_frames.pose_from_rgb(meta)
    if not calibration or recorded_rgb is None:
        raise ValueError("录制缺少相机内参或 IMU–RGB 外参，无法离线重算")
    intrinsic = np.array(calibration["intrinsic"], float)
    size = (int(calibration["width"]), int(calibration["height"]))
    imu_from_rgb = np.array(recorded_rgb, float)
    vio_enabled = config.get("vio_enabled", True)
    stereo = _stereo_setup(meta)
    database = path / "capture.sqlite3"
    with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as db:
        head_frames = []
        if stereo is not None:
            frames = _infrared_pairs(db)  # (rowid pair, t, stamp)
            head_frames = db.execute(
                "SELECT t,stamp_ns FROM samples WHERE kind='image' AND name='head' AND stamp_ns > 0 ORDER BY stamp_ns"
            ).fetchall()
        else:
            frames = db.execute(
                "SELECT rowid,t,stamp_ns FROM samples WHERE kind='image' AND name='head' ORDER BY t"
            ).fetchall()
        lookup = _vio_lookup(db) if vio_enabled else None
    if not frames:
        raise ValueError(
            "录制中没有成对的红外双目画面，无法离线重算" if stereo is not None else "录制中没有 Insight9 画面，无法离线重算"
        )
    dictionary = config["cube_marker_relative_localization"].get("dictionary", "DICT_4X4_50")
    # Full-frame AprilTag for the infrared pair too: on a real board session
    # (544x640 infrared, cube markers ~30 px) it found both cubes in every
    # pair as the live view's contour pass did, with a lower stereo
    # reprojection error (0.16-0.24 px against 0.28-0.42 px).
    refinement = FAST_REFINEMENT if fast else OFFLINE_REFINEMENT
    if stereo is not None:
        detect = _detect_pairs
        chunks = [
            (str(database), [f[0] for f in frames[i : i + CHUNK]], dictionary, refinement)
            for i in range(0, len(frames), CHUNK)
        ]
    else:
        detect = _detect_chunk
        chunks = [
            (str(database), [f[0] for f in frames[i : i + CHUNK]], size, dictionary, refinement)
            for i in range(0, len(frames), CHUNK)
        ]
    pool, size = shared_pool()
    limit = limit or (lambda: size)
    results, pending, submitted, done = [None] * len(chunks), {}, 0, 0
    progress(0, len(frames))
    while submitted < len(chunks) or pending:
        allowed = max(1, min(size, int(limit())))
        while submitted < len(chunks) and len(pending) < allowed:
            pending[pool.submit(detect, chunks[submitted])] = submitted
            submitted += 1
        finished, _ = wait(pending, return_when=FIRST_COMPLETED)
        for future in finished:
            index = pending.pop(future)
            results[index] = future.result()
            done += len(results[index])
            progress(done, len(frames))
    detections = [d for chunk in results for d in chunk]

    # Live poses, by head-frame stamp: a target the offline pass could not
    # solve falls back to the live result for the same frame when that one
    # was valid (it may have seen the markers on a less refined detection).
    with sqlite3.connect(f"file:{database}?mode=ro", uri=True) as db:
        live = {
            stamp: json.loads(payload)
            for stamp, payload in db.execute(
                "SELECT stamp_ns,payload FROM samples WHERE kind='pose' AND name='arms' AND stamp_ns IS NOT NULL"
            )
        }

    pose = DirectPose(config, refinement)
    establish = meta.get("recorder") == "edge" and "reference_from_vio_world" not in meta
    # The reference the live poses were computed in (local recordings): what
    # the live loop wrote, kept aside once a table frame replaced it.
    live_reference = meta.get("live_reference_from_vio_world") or (
        None if meta.get("recorder") == "edge" else meta.get("reference_from_vio_world")
    )
    table = table_marker.settings(config)
    table_info = table_reference = None
    if table is not None:
        table_world, table_info = _find_table(
            frames, detections, table, stereo, intrinsic, imu_from_rgb, lookup, meta.get("gravity_up")
        )
        if table_world is not None:
            table_reference = np.linalg.inv(table_world)
    if table_reference is not None:
        establish = False
        pose.reference = table_reference
    elif establish:
        if meta.get("gravity_up") is not None:
            pose.gravity_up = np.array(meta["gravity_up"], float)
    else:
        pose.reference = np.array(meta.get("reference_from_vio_world", np.eye(4)), float)
    # Live poses (fallback) into the table frame.
    from_live = (
        table_reference @ np.linalg.inv(np.array(live_reference, float))
        if table_reference is not None and live_reference is not None and live
        else None
    )
    reference = None
    targets = list(pose.config.targets)
    filled = dict.fromkeys(targets, 0)
    observed = []  # (t, stamp, observation) per localisation frame
    if stereo is not None:
        # As the live view (capture.py _prepare_stereo + writer): solve each
        # cube on the pair, then observe() its corners in the left image.
        calibration_stereo, extrinsic = stereo
        intrinsic = stereo_pose.left_intrinsic(calibration_stereo)
        geometry = stereo_pose.marker_geometry(config)
        limits = {
            "max_reprojection_error_px": float(
                config["cube_marker_relative_localization"].get("max_reprojection_error_px", 2.5)
            )
        }
        solved = {}  # stereo_pose.solve's per-cube memory across pairs
    else:
        extrinsic = imu_from_rgb
    for (_, seconds, stamp), markers in zip(frames, detections):
        head = lookup(int(stamp)) if lookup and stamp else None
        if stereo is not None and markers is not None:
            markers, _ = stereo_pose.solve(
                markers[0], markers[1], calibration_stereo, geometry, limits, solved, int(stamp)
            )
        if markers is None:
            observation = {x: {"valid": False, "reason": "image_decode_failed"} for x in targets}
        elif vio_enabled and head is None:
            observation = {
                x: {"valid": False, "reason": "missing_head_pose_or_calibration"} for x in targets
            }
        else:
            if establish and reference is None:
                pose.reset_reference()
            observation = pose.observe(None, intrinsic, head, extrinsic, seconds, markers)
            if establish and reference is None and pose.reference_camera is not None:
                # With stereo the reference camera is the left infrared one;
                # the RGB camera sits at left_from_rgb from it (capture.py).
                camera = pose.reference_camera
                reference_rgb = camera if stereo is None else camera @ np.linalg.inv(extrinsic) @ imu_from_rgb
                reference = {
                    "reference_stamp_ns": int(stamp),
                    "reference_frame": GRAVITY_FRAME,
                    "reference_from_vio_world": pose.reference.tolist(),
                    "reference_from_rgb": reference_rgb.tolist(),
                }
                if stereo is not None:
                    reference.update(reference_from_left=camera.tolist(), stereo=calibration_stereo)
            if table_reference is not None and reference is None:
                world_from_imu = np.eye(4) if head is None else matrix_from_pose(head)
                camera = table_reference @ world_from_imu @ extrinsic
                reference = {
                    "reference_stamp_ns": int(stamp),
                    "reference_frame": table_marker.frame_text(table),
                    "reference_from_vio_world": table_reference.tolist(),
                    "reference_from_rgb": (table_reference @ world_from_imu @ imu_from_rgb).tolist(),
                    "table_marker": table_info,
                }
                if stereo is not None:
                    reference.update(reference_from_left=camera.tolist(), stereo=calibration_stereo)
        fallback = live.get(stamp) or {}
        for x in targets:
            if not observation[x].get("valid") and fallback.get(x, {}).get("valid"):
                observation[x] = {**fallback[x], "source": "live"}
                if from_live is not None and "matrix" in fallback[x]:
                    observation[x]["matrix"] = (from_live @ np.array(fallback[x]["matrix"], float)).tolist()
                filled[x] += 1
        observed.append((seconds, int(stamp), observation))
    pairs = len(observed)
    if stereo is not None and head_frames:
        observed = _at_head_frames(observed, head_frames, targets)
    valid = {x: sum(bool(o[x].get("valid")) for _, _, o in observed) for x in targets}
    rows = [("pose", "arms", seconds, stamp, json.dumps(o)) for seconds, stamp, o in observed]

    temporary = path / (OFFLINE_DB + ".tmp")
    temporary.unlink(missing_ok=True)
    with sqlite3.connect(temporary) as db:
        db.execute("CREATE TABLE samples(kind TEXT, name TEXT, t REAL, stamp_ns INTEGER, payload BLOB)")
        db.executemany("INSERT INTO samples VALUES (?,?,?,?,?)", rows)
        db.execute("CREATE INDEX sample_time ON samples(kind,name,t)")
    temporary.replace(path / OFFLINE_DB)
    if reference is not None:
        meta = json.loads((path / "session.json").read_text())
        if table_reference is not None and live_reference is not None:
            meta.setdefault("live_reference_from_vio_world", live_reference)
        meta.update(reference)
        write_json(path / "session.json", meta)
    info = {
        "created_unix_ns": time.time_ns(),
        "tracking": "stereo" if stereo is not None else "rgb",
        "corner_refinement": refinement,
        "frames": len(observed),
        "valid_ratios": {x: round(valid[x] / max(1, len(observed)), 4) for x in targets},
        "filled_from_live": filled,
        "elapsed_s": round(time.monotonic() - started, 1),
    }
    if table_info is not None:
        info["table_marker"] = table_info
    if stereo is not None:
        # Solved on this many infrared pairs; "frames" are the head frames
        # the result was moved onto (_at_head_frames).
        info["infrared_pairs"] = pairs
    with settings_lock:
        stored = _read(path)
        # Recomputing is how one asks for the offline track, so switch to it;
        # the live track stays one click away.
        stored.update(offline=info, source="offline")
        write_json(path / SETTINGS, stored)
    return info
