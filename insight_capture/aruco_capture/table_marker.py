"""Table frame from an ArUco marker lying on the table (桌面码).

capture.json::

    "table_marker": {"enabled": true, "id": 0, "size_m": 0.15}

The marker comes from the cubes' dictionary (cube_marker_relative_localization
"dictionary"), so the detections made for the cubes already contain it; its
id must not be one of the cubes'. size_m is the black square's side.

TABLE_FRAME: origin at the marker's centre, z up (against gravity), x = the
marker's own +x edge (corner 0 -> corner 1, top-left -> top-right as ArUco
orders them) projected onto the horizontal plane, y = z x x. Unlike the
gravity frame set at a recording's first head pose, it is the same physical
frame in every recording while the marker stays put, wherever the head camera
was.

A sample is one frame's marker centre, +x edge and normal in the VIO world:

* infrared pair (sample_from_pair): the centre from the 4 corners
  triangulated on the rectified pair, the directions from IPPE_SQUARE PnP in
  the left image. Depth comes from the disparity, which the inward bias of
  detected corners leaves alone; from one view the marker's apparent size
  sets the depth, and with the corners 0.7 px inward PnP put the centre
  18.5 mm off at 0.9 m where triangulation was 0.2 mm off. The edge
  direction is the other way round: on a rendered session (marker 0.76 m
  away, seen 36° from its plane) the triangulated edge was off by
  -0.66 ± 1.04° in yaw, PnP's by -0.04 ± 0.06°. Neither uses size_m, so on
  the pair a wrong size_m only shows as the measured side (side_mm) not
  matching it;
* RGB frame (sample_from_image): IPPE_SQUARE PnP on the 4 corners; its depth
  scales with size_m.

A view whose 4 corners are not the projection of a square is not used (the
sample carries the reason): the IPPE_SQUARE fit leaves more than
MAX_SHAPE_PX (RMS) in the image, or in either image of the pair, when part
of the marker is hidden or its border was found bent. On a rendered session
a cube edge across one corner of the right image left 0.49-2.3 px and put
the centre 2.4-8.3 mm off; the clean views left 0.01-0.19 px.

table_frame() combines samples: the median centre after dropping the ones
far from it, and the mean of the horizontal +x directions.
"""

import math
import threading
import time

import cv2
import numpy as np

TABLE_FRAME = (
    "table marker frame: origin at the centre of ArUco marker {id} ({size_m} m), "
    "z up (against gravity), x = the marker's +x edge (corner 0 -> 1) projected "
    "onto the horizontal plane, y = z x x"
)
# A sample this far from the median centre is dropped (or 3 robust SDs).
OUTLIER_M = 0.005
# A view whose corners miss the fitted square by more than this (RMS px) is
# not used. Corner noise sigma leaves about 0.7 sigma RMS (8 coordinates,
# 6 pose parameters): 0.14 px at 0.2 px. Simulated views up to 75° from the
# marker's normal passed 0.4 px 99.9 % of the time at sigma 0.2 px, 96 % at
# 0.3 px and 84 % at 0.4 px; only near-grazing views (89-90°) failed by far.
MAX_SHAPE_PX = 0.4
# Live: samples a calibration takes (~1 s at 20 fps).
LIVE_SAMPLES = 20


def settings(config):
    """{"id", "size_m"} when the table marker is on and usable, else None."""
    value = config.get("table_marker") or {}
    if not value.get("enabled") or problem(config):
        return None
    return {"id": int(value.get("id", 0)), "size_m": float(value.get("size_m", 0.15))}


def problem(config):
    """Why capture.json's table_marker cannot be used, or None."""
    value = config.get("table_marker") or {}
    if not value:
        return None
    try:
        marker_id, size = int(value.get("id", 0)), float(value.get("size_m", 0.15))
    except (TypeError, ValueError):
        return "table_marker 的 id / size_m 须为数字"
    if not 0.01 <= size <= 2:
        return "table_marker.size_m 须在 0.01–2 m 之间"
    cubes = {
        int(m["id"])
        for t in config.get("cube_marker_relative_localization", {}).get("targets", [])
        for m in t.get("markers", [])
    }
    if marker_id in cubes:
        return "table_marker.id %d 和 cube 上的标记重复" % marker_id
    return None


def frame_text(table):
    return TABLE_FRAME.format(id=table["id"], size_m=table["size_m"])


def _edges(points):
    """+x (top edge, left -> right) and the normal of 4 corners in ArUco
    order (top-left, top-right, bottom-right, bottom-left)."""
    x = (points[1] - points[0]) + (points[2] - points[3])
    y = (points[0] - points[3]) + (points[1] - points[2])
    x = x / np.linalg.norm(x)
    normal = np.cross(x, y)
    return x, normal / np.linalg.norm(normal)


def _square(corners, intrinsic, size_m):
    """IPPE_SQUARE PnP of the marker: (rotation, centre, rms px), rms being
    how far the 4 corners are from the fitted square's projection; or None.
    The rms does not depend on size_m (it only scales the solution)."""
    half = size_m / 2
    model = np.array(
        [[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], np.float64
    )
    corners = np.asarray(corners, np.float64).reshape(4, 2)
    intrinsic = np.asarray(intrinsic, np.float64)
    ok, rvec, tvec = cv2.solvePnP(model, corners, intrinsic, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    projected = cv2.projectPoints(model, rvec, tvec, intrinsic, None)[0].reshape(4, 2)
    rms = float(np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=1))))
    return cv2.Rodrigues(rvec)[0], tvec.reshape(3), rms


def _shape_problem(*rms):
    worst = max(rms)
    if worst > MAX_SHAPE_PX:
        return "角点偏离正方形 %.2f px > %.2f，可能被挡住一角" % (worst, MAX_SHAPE_PX)
    return None


def sample_from_pair(left, right, stereo, marker_id, size_m):
    """(centre, +x, normal, side, problem) of the marker in the left infrared
    camera frame from the rectified pair, or None if it is not in both
    images. side: the triangulated side (m); problem: why this view should
    not be used, or None."""
    if marker_id not in left or marker_id not in right:
        return None
    l = np.asarray(left[marker_id], float).reshape(4, 2)
    r = np.asarray(right[marker_id], float).reshape(4, 2)
    # A point at X (left frame) projects at fx X/Z + cx on the left and at
    # fx_r (X - B)/Z + cx_r on the right (stereo_pose.solve's model).
    ray = (l[:, 0] - stereo["cx"]) / stereo["fx"]
    disparity = ray - (r[:, 0] - stereo["cx_r"]) / stereo["fx_r"]
    if np.any(disparity <= 1e-6):
        return None
    depth = stereo["B"] / disparity
    points = np.column_stack(
        [ray * depth, (l[:, 1] - stereo["cy"]) / stereo["fy"] * depth, depth]
    )
    side = float(np.mean(np.linalg.norm(np.roll(points, -1, axis=0) - points, axis=1)))
    left_fit = _square(
        l, [[stereo["fx"], 0, stereo["cx"]], [0, stereo["fy"], stereo["cy"]], [0, 0, 1]], size_m
    )
    right_fit = _square(
        r, [[stereo["fx_r"], 0, stereo["cx_r"]], [0, stereo["fy_r"], stereo["cy_r"]], [0, 0, 1]], size_m
    )
    if left_fit is None or right_fit is None:
        x, normal = _edges(points)
        return points.mean(0), x, normal, side, "解不出桌面码的姿态"
    rotation = left_fit[0]
    return (
        points.mean(0),
        rotation[:, 0],
        rotation[:, 2],
        side,
        _shape_problem(left_fit[2], right_fit[2]),
    )


def sample_from_image(corners, intrinsic, size_m):
    """(centre, +x, normal, None, problem) of the marker in the camera frame
    by IPPE_SQUARE PnP on its 4 corners, or None. One view does not measure
    the side: the depth comes from size_m."""
    fit = _square(corners, intrinsic, size_m)
    if fit is None:
        return None
    rotation, centre, rms = fit
    return centre, rotation[:, 0], rotation[:, 2], None, _shape_problem(rms)


def to_world(sample, world_from_camera):
    """A camera-frame sample in the world frame: (centre, +x, normal, side,
    problem)."""
    centre, x, normal, side, why = sample
    rotation = world_from_camera[:3, :3]
    return (
        rotation @ centre + world_from_camera[:3, 3],
        rotation @ x,
        rotation @ normal,
        side,
        why,
    )


def table_frame(samples, up):
    """(world_from_table 4x4, stats) from world-frame samples (to_world), or
    (None, reason). Samples with a problem are counted, not used. up: unit
    "up" in the world frame."""
    up = np.asarray(up, float)
    up = up / np.linalg.norm(up)
    rejected = [s[4] for s in samples if s[4] is not None]
    samples = [s for s in samples if s[4] is None]
    if not samples:
        if rejected:
            return None, "看到 %d 帧，都被跳过：%s" % (
                len(rejected),
                max(set(rejected), key=rejected.count),
            )
        return None, "一帧也没看到"
    centres = np.array([s[0] for s in samples], float)
    centre = np.median(centres, axis=0)
    distance = np.linalg.norm(centres - centre, axis=1)
    keep = distance <= max(OUTLIER_M, 3 * 1.4826 * np.median(distance))
    centres = centres[keep]
    kept = [s for s, k in zip(samples, keep) if k]
    centre = np.median(centres, axis=0)
    horizontal = []
    for s in kept:
        x = np.asarray(s[1], float)
        h = x - np.dot(x, up) * up
        if np.linalg.norm(h) > 0.3:  # the edge points more than ~73° from vertical
            horizontal.append(h / np.linalg.norm(h))
    if not horizontal:
        return None, "码的边接近竖直，定不出水平朝向"
    x = np.mean(horizontal, axis=0)
    x = x / np.linalg.norm(x)
    y = np.cross(up, x)
    world_from_table = np.eye(4)
    world_from_table[:3, :3] = np.column_stack([x, y, up])
    world_from_table[:3, 3] = centre
    spread = np.linalg.norm(centres - centre, axis=1)
    angles = [math.degrees(math.acos(min(1.0, float(np.dot(h, x))))) for h in horizontal]
    tilts = [
        math.degrees(math.acos(min(1.0, abs(float(np.dot(s[2], up)))))) for s in kept
    ]
    stats = {
        "frames": int(len(kept)),
        "seen": int(len(samples) + len(rejected)),
        "rejected": int(len(rejected)),
        "spread_mm": round(float(np.percentile(spread, 90)) * 1000, 1),
        "spread_deg": round(float(np.percentile(angles, 90)), 2),
        "tilt_deg": round(float(np.median(tilts)), 1),
        "centre_world": [round(float(v), 4) for v in centre],
    }
    sides = [s[3] for s in kept if s[3] is not None]
    if sides:
        stats["side_mm"] = round(float(np.median(sides)) * 1000, 1)
    return world_from_table, stats


class TableCalibrator:
    """The live table frame: samples come from the frames the writer
    localises on, LIVE_SAMPLES usable ones make a calibration, which holds
    for the VIO generation it was made in (a VIO reset moves the world under
    it). It calibrates by itself whenever it has none for the current
    generation; request() throws the current one away and starts again."""

    def __init__(self):
        self.lock = threading.Lock()
        self.samples, self.generation = [], None
        self.result = None  # (world_from_table, stats, generation, monotonic time)
        self.last_seen = 0.0
        self.rejected, self.skipped = 0, None  # views not used while collecting, the last reason
        self.note = None  # why the last collection gave no frame

    def request(self):
        with self.lock:
            self.samples, self.result, self.note = [], None, None
            self.rejected, self.skipped = 0, None

    def frame(self, generation):
        with self.lock:
            if self.result is not None and self.result[2] == generation:
                return self.result[0]
            return None

    def collecting(self, generation):
        with self.lock:
            return self.result is None or self.result[2] != generation

    def offer(self, sample, up, generation, distance=None):
        """A world-frame sample (to_world; None: the marker was not seen).
        Returns the new world_from_table when this sample completed a
        calibration."""
        with self.lock:
            if self.result is not None and self.result[2] == generation:
                return None
            if self.generation != generation:
                self.samples, self.generation = [], generation
                self.rejected, self.skipped = 0, None
            if sample is None:
                return None
            self.last_seen = time.monotonic()
            if sample[4] is not None:
                self.rejected += 1
                self.skipped = sample[4]
                return None
            self.samples.append((sample, distance))
            if len(self.samples) < LIVE_SAMPLES:
                return None
            frame, stats = table_frame([s for s, _ in self.samples], up)
            distances = [d for _, d in self.samples if d is not None]
            rejected = self.rejected
            self.samples, self.rejected, self.skipped = [], 0, None
            if frame is None:
                self.note = stats
                return None
            stats["rejected"] = rejected
            stats["seen"] += rejected
            if distances:
                stats["distance_m"] = round(float(np.median(distances)), 3)
            self.result = (frame, stats, generation, time.monotonic())
            self.note = None
            return frame

    def state(self, generation):
        with self.lock:
            now = time.monotonic()
            if self.result is not None and self.result[2] == generation:
                return {"state": "calibrated", **self.result[1], "age_s": round(now - self.result[3], 1)}
            stale = self.result is not None
            if now - self.last_seen < 1.0:
                return {
                    "state": "collecting",
                    "collected": len(self.samples),
                    "needed": LIVE_SAMPLES,
                    "rejected": self.rejected,
                    "skipped": self.skipped,
                    "note": self.note,
                    "vio_reset": stale,
                }
            return {"state": "not_seen", "vio_reset": stale, "note": self.note}
