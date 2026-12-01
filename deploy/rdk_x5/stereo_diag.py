"""Why a board recording's offline stereo recompute has few or no valid poses.

Runs inside the capture container (it has the code, OpenCV and the
recordings), from the repository root on the capture host:

    docker compose -f deploy/aruco/compose.yml exec -T aruco-capture \
        python3 - [recording name ...] < deploy/rdk_x5/stereo_diag.py 2>&1 | tee stereo_diag.log

Without names: the newest 2 board recordings made with stereo tracking.
Nothing in the recordings is changed. Per recording:

  [1] what session.json gives the stereo solve: both infrared CameraInfos
      (size, fx, cx, cy, baseline), the IMU -> left infrared extrinsic, the
      gravity direction, the corner_refinement the live view detects with,
      and what the page's offline result (pose.json) says;
  [2] the infrared rows: count, rate, left / right pairing;
  [3] VIO at the pair stamps: how many are found, and how far the nearest
      VIO sample is when not;
  [4] ArUco detection on every pair (at most 600, evenly spread), with the
      live view's corner_refinement and with "apriltag" (what the offline
      recompute used before this version): pairs with each cube's markers in
      the left / right / both images, the markers' side in pixels, every
      marker id seen, and the disparity of markers seen by both cameras
      (left x - right x: positive for a correctly ordered rectified pair);
      The same for 100 of the recorded RGB head frames (evenly spread), to
      compare how big the cube markers look there;
  [5] the whole offline chain with each detector (stereo_pose.solve, then
      DirectPose.observe, as pose_track.recompute runs it): valid share per
      cube and why the other frames were rejected;
  [6] what the page's current pose_offline.sqlite3 holds;
  [7] three pairs (the one with the most cube markers, the first, the
      middle) drawn left | right with every detection outlined, as PNG in
      outputs/stereo_diag/ on the host, and their brightness.
"""

import collections
import json
import os
import sqlite3
import sys
from pathlib import Path

CODE = os.environ.get("CODE", "/app")
ROOT = Path(os.environ.get("ROOT", "/app/outputs/aruco-capture"))
OUT = Path(os.environ.get("OUT", "/app/outputs/stereo_diag"))
MAX_PAIRS = 600
sys.path.insert(0, CODE)

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from insight_capture.aruco_capture import pose_track, stereo_pose  # noqa: E402
from insight_capture.aruco_capture.pose import DirectPose, marker_detector  # noqa: E402
from insight_capture.runtime.mapping.geometry import matrix_from_pose  # noqa: E402


def spread(values, digits=1):
    """median [p10 .. p90] of a list, or "-"."""
    if not values:
        return "-"
    v = np.asarray(values, float)
    return "%s [%s .. %s]" % tuple(
        str(round(float(x), digits)) for x in (np.median(v), np.percentile(v, 10), np.percentile(v, 90))
    )


def share(count, total):
    return "%d/%d (%.0f%%)" % (count, total, 100.0 * count / total if total else 0.0)


def angle_deg(matrix):
    return float(np.degrees(np.arccos(np.clip((np.trace(np.asarray(matrix)[:3, :3]) - 1) / 2, -1, 1))))


def pick_sessions(names):
    if names:
        return [ROOT / name for name in names]
    found = []
    for meta_path in ROOT.glob("*/session.json"):
        try:
            meta = json.loads(meta_path.read_text())
        except (OSError, ValueError):
            continue
        if meta.get("recorder") == "edge" and meta.get("tracking") == "stereo":
            found.append((meta.get("started_unix_ns") or 0, meta_path.parent))
    return [path for _, path in sorted(found, reverse=True)[:2]]


def describe(path, meta):
    print("[1] session.json")
    config = meta["config"]
    section = config["cube_marker_relative_localization"]
    print("    录制：%s，%.1f 秒，tracking=%s，recorder=%s，started_by=%s" % (
        path.name, meta.get("duration_s") or 0, meta.get("tracking"), meta.get("recorder"), meta.get("started_by")))
    for side, info in sorted((meta.get("stereo_infos") or {}).items()):
        p = info["p"]
        print("    红外 %-5s %sx%s  fx %.1f fy %.1f cx %.1f cy %.1f  P[3] %.3f  畸变 %s  frame %s" % (
            side, info["width"], info["height"], p[0], p[5], p[2], p[6], p[3],
            info.get("distortion_model"), info.get("frame_id")))
    setup = pose_track._stereo_setup(meta)
    if setup is not None:
        stereo, imu_from_left = setup
        print("    双目标定：基线 B = %.4f m，fx %.1f" % (stereo["B"], stereo["fx"]))
        print("    IMU→左红外：平移 %s mm，转角 %.1f°" % (
            np.round(imu_from_left[:3, 3] * 1000, 1).tolist(), angle_deg(imu_from_left)))
        if meta.get("gravity_up") is not None:
            print("    板子记下的重力 up（IMU 系）：%s" % np.round(meta["gravity_up"], 3).tolist())
    print("    实时检测用的 corner_refinement：%s；cube 标记边长 %.1f mm；最大重投影误差 %.1f px" % (
        section.get("corner_refinement", "none"),
        1000 * float(np.linalg.norm(np.subtract(
            section["targets"][0]["markers"][0]["corners_cube_m"][1],
            section["targets"][0]["markers"][0]["corners_cube_m"][0]))),
        float(section.get("max_reprojection_error_px", 2.5))))
    try:
        offline = json.loads((path / pose_track.SETTINGS).read_text()).get("offline") or {}
    except (OSError, ValueError):
        offline = {}
    print("    页面上的离线结果（pose.json）：%s" % (json.dumps({
        k: offline.get(k) for k in ("tracking", "corner_refinement", "frames", "valid_ratios", "elapsed_s")
    }, ensure_ascii=False) if offline else "无"))
    return setup


def infrared(path):
    print("[2] 红外行")
    with sqlite3.connect("file:%s?mode=ro" % (path / "capture.sqlite3"), uri=True) as db:
        rows = {
            side: db.execute(
                "SELECT stamp_ns, t FROM samples WHERE kind='infrared' AND name=? ORDER BY stamp_ns", (side,)
            ).fetchall()
            for side in ("left", "right")
        }
        pairs = pose_track._infrared_pairs(db)
    for side, values in rows.items():
        stamps = [s for s, _ in values]
        rate = (len(stamps) - 1) / ((stamps[-1] - stamps[0]) / 1e9) if len(stamps) > 1 and stamps[-1] > stamps[0] else 0
        print("    %-5s %d 行，%.1f Hz" % (side, len(stamps), rate))
    left = [s for s, _ in rows["left"]]
    right = [s for s, _ in rows["right"]]
    nearest = []
    for stamp in left[:2000]:
        k = np.searchsorted(right, stamp)
        candidates = [right[i] for i in (k - 1, k) if 0 <= i < len(right)]
        if candidates:
            nearest.append(min(abs(c - stamp) for c in candidates) / 1e6)
    print("    成对（时间戳差 ≤ 2 ms）：%d 对；左图到最近右图的时间戳差 ms：%s" % (len(pairs), spread(nearest, 3)))
    return pairs


def vio(path, pairs, meta, setup):
    print("[3] 红外时间戳处的 VIO")
    with sqlite3.connect("file:%s?mode=ro" % (path / "capture.sqlite3"), uri=True) as db:
        stamps = [s for (s,) in db.execute("SELECT stamp_ns FROM samples WHERE kind='vio' ORDER BY stamp_ns")]
        lookup = pose_track._vio_lookup(db)
    if not meta["config"].get("vio_enabled", True):
        print("    VIO 关闭（vio_enabled=false）")
        return None
    rate = (len(stamps) - 1) / ((stamps[-1] - stamps[0]) / 1e9) if len(stamps) > 1 else 0
    hits, misses = 0, []
    for _, _, stamp in pairs:
        if lookup(int(stamp)) is not None:
            hits += 1
        elif stamps:
            k = int(np.searchsorted(stamps, stamp))
            misses.append(min(abs(stamps[i] - stamp) for i in (k - 1, k) if 0 <= i < len(stamps)) / 1e6)
    print("    VIO %d 行，%.1f Hz；找到 %s；找不到的离最近 VIO 样本 ms：%s" % (
        len(stamps), rate, share(hits, len(pairs)), spread(misses)))
    head = next((h for h in (lookup(int(stamp)) for _, _, stamp in pairs) if h is not None), None)
    if head is not None:
        # observe() builds the reference frame from VIO's up and this camera's
        # optical axis, and refuses an axis within ~6° of vertical.
        up = matrix_from_pose(head)[:3, :3].T @ np.array([0.0, 0.0, 1.0])
        axis = setup[1][:3, 2]
        tilt = float(np.degrees(np.arccos(np.clip(np.dot(axis, up), -1, 1))))
        print("    左红外光轴与竖直向上的夹角 %.1f°（90° 为水平，越大越朝下，174° 以上算竖直朝下）" % tilt)
    return lookup


def detect(path, pairs, dictionary, refinement):
    """[(left markers, right markers) or None] for the given pairs."""
    database = str(path / "capture.sqlite3")
    result = []
    for i in range(0, len(pairs), pose_track.CHUNK):
        chunk = [rowids for rowids, _, _ in pairs[i: i + pose_track.CHUNK]]
        result.extend(pose_track._detect_pairs((database, chunk, dictionary, refinement)))
    return result


def detection_report(name, detections, geometry):
    cubes = {target: set(markers) for target, markers in geometry.items()}
    counts = {target: collections.Counter() for target in cubes}
    sides, ids, disparity, failed = [], collections.Counter(), [], 0
    for item in detections:
        if item is None:
            failed += 1
            continue
        left, right = item
        for image in (left, right):
            for marker_id, corners in image.items():
                ids[marker_id] += 1
                if any(marker_id in m for m in cubes.values()):
                    sides.append(float(np.linalg.norm(np.roll(corners, -1, axis=0) - corners, axis=1).mean()))
        for marker_id in set(left) & set(right):
            if any(marker_id in m for m in cubes.values()):
                disparity.append(float(left[marker_id][:, 0].mean() - right[marker_id][:, 0].mean()))
        for target, markers in cubes.items():
            in_left, in_right = bool(markers & set(left)), bool(markers & set(right))
            counts[target]["left"] += in_left
            counts[target]["right"] += in_right
            counts[target]["both"] += in_left and in_right
            counts[target]["any"] += in_left or in_right
    total = len(detections)
    print("    %-9s" % name + "；".join(
        "%s 左图 %s 右图 %s 两图都有 %s" % (target, share(c["left"], total), share(c["right"], total), share(c["both"], total))
        for target, c in counts.items()) + ("；解码失败 %d 对" % failed if failed else ""))
    print("              cube 标记边长 px：%s；两图都看到的标记视差（左 x − 右 x）px：%s" % (spread(sides), spread(disparity)))
    print("              看到的标记 id（次数）：%s" % (dict(sorted(ids.items())) or "无"))
    return counts


def rgb_report(path, meta, dictionary, refinements, geometry):
    """Cube markers in 100 recorded RGB head frames, per detector."""
    with sqlite3.connect("file:%s?mode=ro" % (path / "capture.sqlite3"), uri=True) as db:
        rowids = [r for (r,) in db.execute("SELECT rowid FROM samples WHERE kind='image' AND name='head' ORDER BY t")]
        if not rowids:
            print("    RGB：没有头部画面")
            return
        step = max(1, len(rowids) // 100)
        payloads = [db.execute("SELECT payload FROM samples WHERE rowid=?", (r,)).fetchone()[0] for r in rowids[::step][:100]]
    cubes = {target: set(markers) for target, markers in geometry.items()}
    for refinement in refinements:
        detector = marker_detector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), refinement)
        seen = collections.Counter()
        sides, shape = [], None
        for payload in payloads:
            gray = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_GRAYSCALE)
            shape = gray.shape
            found = stereo_pose.detections(detector.detectMarkers(gray))
            for target, markers in cubes.items():
                seen[target] += bool(markers & set(found))
            sides.extend(
                float(np.linalg.norm(np.roll(c, -1, axis=0) - c, axis=1).mean())
                for i, c in found.items() if any(i in m for m in cubes.values())
            )
        print("    RGB %-8s（%d 帧，%dx%d）：" % (refinement, len(payloads), shape[1], shape[0]) + "；".join(
            "%s 看到 %s" % (target, share(seen[target], len(payloads))) for target in cubes)
            + "；cube 标记边长 px：%s" % spread(sides))


def chain(path, meta, pairs, detections, refinement, lookup):
    """pose_track.recompute's loop for these pairs, with these detections."""
    config = meta["config"]
    stereo, extrinsic = pose_track._stereo_setup(meta)
    intrinsic = stereo_pose.left_intrinsic(stereo)
    geometry = stereo_pose.marker_geometry(config)
    limits = {
        "max_reprojection_error_px": float(
            config["cube_marker_relative_localization"].get("max_reprojection_error_px", 2.5)
        )
    }
    pose = DirectPose(config, refinement)
    establish = meta.get("recorder") == "edge" and "reference_from_vio_world" not in meta
    if establish:
        if meta.get("gravity_up") is not None:
            pose.gravity_up = np.array(meta["gravity_up"], float)
    else:
        pose.reference = np.array(meta.get("reference_from_vio_world", np.eye(4)), float)
    targets = list(pose.config.targets)
    vio_enabled = config.get("vio_enabled", True)
    solved, valid = {}, collections.Counter()
    reasons = {target: collections.Counter() for target in targets}
    solve_reasons = {target: collections.Counter() for target in targets}
    stats = {target: collections.defaultdict(list) for target in targets}
    reference_set = not establish
    for (_, seconds, stamp), markers in zip(pairs, detections):
        head = lookup(int(stamp)) if lookup and stamp else None
        if markers is not None:
            markers, info = stereo_pose.solve(markers[0], markers[1], stereo, geometry, limits, solved, int(stamp))
            for target, entry in info.items():
                solve_reasons[target][entry.get("reason", "solved")] += 1
                for key in ("views", "size_px", "stereo_reprojection_px", "dy_px", "edge_bias_px"):
                    if entry.get(key) is not None:
                        stats[target][key].append(entry[key])
        if markers is None:
            observation = {x: {"valid": False, "reason": "image_decode_failed"} for x in targets}
        elif vio_enabled and head is None:
            observation = {x: {"valid": False, "reason": "missing_head_pose_or_calibration"} for x in targets}
        else:
            if establish and not reference_set:
                pose.reset_reference()
            try:
                observation = pose.observe(None, intrinsic, head, extrinsic, seconds, markers)
            except ValueError as exc:
                observation = {x: {"valid": False, "reason": "observe: %s" % exc} for x in targets}
            if establish and pose.reference_camera is not None:
                reference_set = True
        for target in targets:
            valid[target] += bool(observation[target].get("valid"))
            if not observation[target].get("valid"):
                reasons[target][observation[target].get("reason")] += 1
    total = len(pairs)
    for target in targets:
        s = stats[target]
        views = collections.Counter(s["views"])
        print("    %-9s %s 有效 %s；无效原因 %s" % (
            refinement, target, share(valid[target], total), dict(reasons[target].most_common(4)) or "无"))
        print("              双目求解：%s；两相机看到 %d 帧、一个相机 %d 帧；标记边长 px %s；双目重投影 px %s；上下视差 dy px %s；边缘偏置 px %s" % (
            dict(solve_reasons[target]) or "没看到", views.get(2, 0), views.get(1, 0), spread(s["size_px"]),
            spread(s["stereo_reprojection_px"], 2), spread(s["dy_px"], 2), spread(s["edge_bias_px"], 2)))
    return valid


def current_result(path):
    print("[6] 页面现在的离线结果（pose_offline.sqlite3）")
    database = path / pose_track.OFFLINE_DB
    if not database.is_file():
        print("    没有")
        return
    valid, reasons, total = collections.Counter(), collections.defaultdict(collections.Counter), 0
    with sqlite3.connect("file:%s?mode=ro" % database, uri=True) as db:
        for (payload,) in db.execute("SELECT payload FROM samples WHERE kind='pose'"):
            total += 1
            for target, value in json.loads(payload).items():
                valid[target] += bool(value.get("valid"))
                if not value.get("valid"):
                    reasons[target][value.get("reason")] += 1
    for target in sorted(reasons.keys() | valid.keys()):
        print("    %s 有效 %s；无效原因 %s" % (target, share(valid[target], total), dict(reasons[target].most_common(4))))


def draw(path, pairs, detections, geometry, indices):
    OUT.mkdir(parents=True, exist_ok=True)
    cube_ids = {i for markers in geometry.values() for i in markers}
    written = []
    with sqlite3.connect("file:%s?mode=ro" % (path / "capture.sqlite3"), uri=True) as db:
        for index in indices:
            (rowids, seconds, _), found = pairs[index], detections[index]
            images = []
            for side, rowid in zip((0, 1), rowids):
                (payload,) = db.execute("SELECT payload FROM samples WHERE rowid=?", (rowid,)).fetchone()
                gray = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_GRAYSCALE)
                image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                for marker_id, corners in ((found or ({}, {}))[side]).items():
                    colour = (60, 220, 60) if marker_id in cube_ids else (0, 165, 255)
                    cv2.polylines(image, [np.round(corners).astype(np.int32)], True, colour, 1, cv2.LINE_AA)
                    cv2.putText(image, str(marker_id), tuple(int(v) for v in corners[0]), cv2.FONT_HERSHEY_SIMPLEX,
                                0.4, colour, 1, cv2.LINE_AA)
                cv2.putText(image, "%s %.2fs" % ("left" if side == 0 else "right", seconds), (8, 18),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
                images.append(image)
                levels = np.percentile(gray, (1, 50, 99))
                print("    第 %d 对 %s 图亮度：p1 %d，中位 %d，p99 %d" % (
                    index, "左" if side == 0 else "右", levels[0], levels[1], levels[2]))
            target = OUT / ("%s_%05d.png" % (path.name, index))
            cv2.imwrite(str(target), np.hstack(images))
            written.append(target.name)
    print("[7] 已画出 %d 对（绿框 cube 标记，橙框其他标记）：outputs/stereo_diag/ 里 %s" % (len(written), "、".join(written)))


def main():
    sessions = pick_sessions(sys.argv[1:])
    if not sessions:
        print("没找到用双目录的板子录制（%s）；可以在命令末尾写录制名" % ROOT)
        return
    for path in sessions:
        print("=" * 100)
        meta = json.loads((path / "session.json").read_text())
        setup = describe(path, meta)
        if setup is None:
            print("    这条不是双目录制（没有红外 CameraInfo / IMU→左红外外参），跳过")
            continue
        pairs = infrared(path)
        if not pairs:
            print("    没有成对的红外图，跳过")
            continue
        lookup = vio(path, pairs, meta, setup)
        if len(pairs) > MAX_PAIRS:
            step = len(pairs) / MAX_PAIRS
            pairs = [pairs[int(i * step)] for i in range(MAX_PAIRS)]
            print("    （下面只用均匀抽取的 %d 对）" % len(pairs))
        config = meta["config"]
        section = config["cube_marker_relative_localization"]
        dictionary = section.get("dictionary", "DICT_4X4_50")
        live = section.get("corner_refinement", "none")
        geometry = stereo_pose.marker_geometry(config)
        print("[4] 标记检测（%d 对）" % len(pairs))
        found = {}
        for refinement in dict.fromkeys((live, "apriltag")):
            found[refinement] = detect(path, pairs, dictionary, refinement)
            detection_report(refinement, found[refinement], geometry)
        rgb_report(path, meta, dictionary, list(dict.fromkeys((live, "apriltag"))), geometry)
        print("[5] 整条离线链路（双目求解 → observe），每种检测各跑一遍")
        for refinement, detections in found.items():
            chain(path, meta, pairs, detections, refinement, lookup)
        current_result(path)
        cube_ids = {i for markers in geometry.values() for i in markers}
        counts = [
            0 if d is None else sum(1 for image in d for i in image if i in cube_ids) for d in found[live]
        ]
        best = int(np.argmax(counts))
        draw(path, pairs, found[live], geometry, list(dict.fromkeys((best, 0, len(pairs) // 2))))


if __name__ == "__main__":
    main()
