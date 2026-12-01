"""Cube localisation on Insight9's rectified infrared pair (head.tracking = "stereo").

ArUco markers are detected in both infrared images. For each cube, the poses a
single view allows (both mirrored IPPE solutions when only one face is visible)
are refined by minimising the reprojection error in both views at once: the
stereo baseline pins the depth and rejects the mirrored solution that one view
cannot tell apart. A cube seen by only one camera is still solved from that
view alone.

The refined pose is handed to the regular DirectPose.observe() as left-image
marker corners (the cube's own corners projected with that pose), so pose
filtering, the reference frame, TCP and the depth / jump checks stay exactly as
in the RGB path. Only the reprojection-error check is done here, because
observe() then sees exact points.

The refinement projects with numpy rather than cv2.projectPoints. Every OpenCV
call hands the GIL back and must win it again; with the capture's other
threads busy that costs up to a switch interval each time, and the 50-100
projectPoints calls of one frame made the solve, not the detection, what the
head pool waited on. Only the starting poses (one solvePnPGeneric per cube)
still go through OpenCV.

draw() renders the page's infrared tile: both images rotated like the RGB head
preview, side by side, with every detected marker outlined.
"""

import math
from collections import deque

import cv2
import numpy as np

# Preview overlay colours (BGR): a marker of a cube localised in this frame,
# a marker seen but not localised, and each marker's first corner.
LOCALISED = (60, 220, 60)
REJECTED = (0, 165, 255)
FIRST_CORNER = (40, 40, 230)
FONT = cv2.FONT_HERSHEY_SIMPLEX
# observe() / solve() reasons, in the few words the preview's status line fits.
SHORT_REASONS = {
    "marker_not_detected": "not seen",
    "not_enough_markers_visible": "too few markers",
    "insufficient_face_support": "weak face support",
    "degenerate_geometry": "degenerate geometry",
    "pnp_solve_failed": "solve failed",
    "low_inlier_ratio": "low inlier ratio",
    "depth_out_of_range": "depth out of range",
    "reprojection_too_high": "reprojection too high",
    "pose_jump": "pose jump",
    "head_vio_reset": "VIO reset",
    "missing_head_pose": "no VIO pose",
    "missing_calibration": "no calibration",
    "missing_head_pose_or_calibration": "no VIO / calibration",
}


def detections(raw):
    """ArucoDetector.detectMarkers() output as {marker id: 4x2 corners}."""
    corners, ids, _ = raw
    if ids is None:
        return {}
    return {
        int(i): np.asarray(c, np.float64).reshape(4, 2)
        for c, i in zip(corners, ids.reshape(-1))
    }


def marker_geometry(config):
    """{target: {marker id: 4x3 corners in the cube frame}} from capture.json."""
    return {
        target["camera"]: {
            int(marker["id"]): np.asarray(marker["corners_cube_m"], np.float64).reshape(4, 3)
            for marker in target["markers"]
        }
        for target in config["cube_marker_relative_localization"]["targets"]
    }


def calibration(left_p, right_p, width, height):
    """Rectified stereo calibration from the two CameraInfo P matrices
    (right P[0,3] = -fx * baseline), or None while it is not usable."""
    if left_p[0] <= 0 or right_p[0] <= 0 or -right_p[3] / right_p[0] <= 0:
        return None
    return {
        "fx": float(left_p[0]),
        "fy": float(left_p[5]),
        "cx": float(left_p[2]),
        "cy": float(left_p[6]),
        "fx_r": float(right_p[0]),
        "fy_r": float(right_p[5]),
        "cx_r": float(right_p[2]),
        "cy_r": float(right_p[6]),
        "B": float(-right_p[3] / right_p[0]),
        "width": int(width),
        "height": int(height),
    }


def left_intrinsic(stereo):
    return np.array(
        [[stereo["fx"], 0.0, stereo["cx"]], [0.0, stereo["fy"], stereo["cy"]], [0.0, 0.0, 1.0]]
    )


def _right_intrinsic(stereo):
    return np.array(
        [
            [stereo["fx_r"], 0.0, stereo["cx_r"]],
            [0.0, stereo["fy_r"], stereo["cy_r"]],
            [0.0, 0.0, 1.0],
        ]
    )


def _rotation(vector):
    """Rotation matrix of a rotation vector (Rodrigues), in numpy."""
    x, y, z = float(vector[0]), float(vector[1]), float(vector[2])
    angle = math.sqrt(x * x + y * y + z * z)
    if angle < 1e-12:
        return np.array([[1.0, -z, y], [z, 1.0, -x], [-y, x, 1.0]])
    x, y, z = x / angle, y / angle, z / angle
    s, c = math.sin(angle), math.cos(angle)
    v = 1.0 - c
    return np.array(
        [
            [c + x * x * v, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, c + z * z * v],
        ]
    )


def _initial_poses(object_points, image_points, intrinsic):
    """Candidate cube poses (rotation matrix, translation) from one view.

    One face (4 coplanar corners): IPPE, which returns both mirrored solutions.
    It is run on the face's own z = 0 frame: on the cube's raw coordinates
    OpenCV 4.11's IPPE failed for every view of a face lying in z = +0.025 with
    its corner order giving a -z normal (marker 11 / 5 in capture.json).
    Several faces: SQPnP."""
    try:
        if len(object_points) != 4:
            count, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                object_points, image_points, intrinsic, None, flags=cv2.SOLVEPNP_SQPNP
            )
            return [
                (_rotation(np.asarray(r).ravel()), np.asarray(t, np.float64).reshape(3))
                for r, t in zip(rvecs[:count], tvecs[:count])
            ]
        origin = object_points.mean(0)
        x_axis = object_points[1] - object_points[0]
        y_axis = object_points[3] - object_points[0]
        x_axis /= np.linalg.norm(x_axis)
        y_axis -= x_axis * np.dot(y_axis, x_axis)
        y_axis /= np.linalg.norm(y_axis)
        face = np.column_stack([x_axis, y_axis, np.cross(x_axis, y_axis)])  # face -> cube
        local = (object_points - origin) @ face
        local[:, 2] = 0.0
        count, rvecs, tvecs, _ = cv2.solvePnPGeneric(
            local, image_points, intrinsic, None, flags=cv2.SOLVEPNP_IPPE
        )
    except cv2.error:
        return []
    poses = []
    for r, t in zip(rvecs[:count], tvecs[:count]):
        rotation = _rotation(np.asarray(r).ravel()) @ face.T  # cube -> camera
        translation = np.asarray(t, np.float64).reshape(3) - rotation @ origin
        poses.append((rotation, translation))
    return poses


def _evaluate(rotation, translation, points, pixels, focal, centre, shift):
    """Joint residuals of all views and their Jacobian w.r.t. a small rotation
    w applied on the left (R <- exp([w]x) R) and the translation.

    Each row of points / pixels / focal / centre / shift belongs to one view
    (shift: that camera's offset from the left one), so both views are one
    vectorised evaluation. With q = R p and the camera point (X, Y, Z),
    d(X, Y, Z)/dw = -[q]x, which turns the projection row
    (fx/Z, 0, -fx X/Z^2) into q x (that row), written out below."""
    rotated = points @ rotation.T
    camera = rotated + (translation - shift)
    z = camera[:, 2]
    count = len(points)
    if not (z > 1e-9).all():
        # A point at or behind a camera: no usable projection.
        return np.full(2 * count, np.inf), np.zeros((2 * count, 6))
    inverse_z = 1.0 / z
    x = camera[:, 0] * inverse_z
    y = camera[:, 1] * inverse_z
    fx_z = focal[:, 0] * inverse_z
    fy_z = focal[:, 1] * inverse_z
    qx, qy, qz = rotated[:, 0], rotated[:, 1], rotated[:, 2]
    residuals = np.empty((count, 2))
    residuals[:, 0] = focal[:, 0] * x + centre[:, 0] - pixels[:, 0]
    residuals[:, 1] = focal[:, 1] * y + centre[:, 1] - pixels[:, 1]
    jacobian = np.zeros((count, 2, 6))
    u, v = jacobian[:, 0], jacobian[:, 1]
    u[:, 0] = -fx_z * x * qy
    u[:, 1] = fx_z * (qz + x * qx)
    u[:, 2] = -fx_z * qy
    u[:, 3] = fx_z
    u[:, 5] = -fx_z * x
    v[:, 0] = -fy_z * (y * qy + qz)
    v[:, 1] = fy_z * y * qx
    v[:, 2] = fy_z * qx
    v[:, 4] = fy_z
    v[:, 5] = -fy_z * y
    return residuals.ravel(), jacobian.reshape(-1, 6)


def _outward(quad):
    """For each corner of a detected marker quad, the sum of the outward unit
    normals of its two edges: moving every edge out by e pixels moves each
    corner by e times this vector (about sqrt(2) along the diagonal)."""
    edges = np.roll(quad, -1, axis=0) - quad  # edge k runs from corner k to k + 1
    normals = np.column_stack([edges[:, 1], -edges[:, 0]])
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-9)
    x, y = quad[:, 0], quad[:, 1]
    if np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y) < 0:
        normals = -normals  # (ey, -ex) points outward for ArUco's clockwise order
    return normals + np.roll(normals, 1, axis=0)  # corner k joins edges k - 1 and k


def _refine(rotation, translation, arrays, outward=None, bias=0.0, estimate_bias=False, iterations=12):
    """Levenberg-Marquardt on the joint reprojection error. From an IPPE /
    SQPnP start it converges in a few steps.

    Every detected corner is taken `bias` pixels out along its _outward()
    vector first. estimate_bias fits that bias too; only two cameras can (with
    one camera a smaller marker and a farther one look the same)."""
    points, pixels, focal, centre, shift = arrays
    if outward is None:
        outward = np.zeros_like(pixels)
    column = -outward.reshape(-1, 1)

    def evaluate(rotation, translation, bias):
        residuals, jacobian = _evaluate(
            rotation, translation, points, pixels + bias * outward, focal, centre, shift
        )
        if estimate_bias:
            jacobian = np.hstack([jacobian, column])
        return residuals, jacobian

    residuals, jacobian = evaluate(rotation, translation, bias)
    cost = residuals @ residuals
    damping = 1e-3
    for _ in range(iterations):
        normal = jacobian.T @ jacobian
        damped = normal.copy()
        size = len(normal)
        damped.flat[:: size + 1] += damping * (normal.flat[:: size + 1] + 1e-9)  # the diagonal
        step = np.linalg.solve(damped, -(jacobian.T @ residuals))
        candidate = (
            _rotation(step[:3]) @ rotation,
            translation + step[3:6],
            bias + step[6] if estimate_bias else bias,
        )
        new_residuals, new_jacobian = evaluate(*candidate)
        new_cost = new_residuals @ new_residuals
        if new_cost < cost:
            done = cost - new_cost < 1e-10 * cost or np.abs(step).max() < 1e-10
            rotation, translation, bias = candidate
            residuals, jacobian, cost = new_residuals, new_jacobian, new_cost
            damping = max(damping * 0.3, 1e-9)
            if done:
                break
        else:
            damping *= 10
            if damping > 1e8:
                break
    return rotation, translation, residuals, bias


def _rms(residuals):
    return float(np.sqrt(np.mean(np.sum(residuals.reshape(-1, 2) ** 2, axis=1))))


def _angle(a, b):
    """Angle (radians) between two rotation matrices."""
    return math.acos(max(-1.0, min(1.0, (float(np.trace(a @ b.T)) - 1.0) / 2.0)))


def _usable(rotation, translation, residuals):
    return (
        np.isfinite(rotation).all()
        and np.isfinite(translation).all()
        and np.isfinite(residuals).all()
        and translation[2] > 0
    )


# Accepted bounds for the corner bias fitted from both cameras, in pixels per
# edge (rendered tests with ArUco's contour refinement: ~0.7 px, i.e. corners
# ~1 px inside along the diagonal), and what a fit must reach to be learnt
# from: a low residual (the corners agree with the cube in both views once
# corrected) and markers big enough to measure.
EDGE_BIAS_RANGE = (-0.5, 2.5)
EDGE_BIAS_MAX_RMS_PX = 0.6
EDGE_BIAS_MIN_SIDE_PX = 12.0


def solve(left, right, stereo, geometry, limits, previous=None, stamp=None):
    """left / right: {marker id: 4x2 corners} from the two rectified images.

    Returns ({marker id: 4x2 left-image corners} for every cube that passed,
    {target: info}). info always lists the markers seen and, for a cube that
    was seen but rejected, the reason; otherwise its stereo reprojection error
    and how many views saw it.

    Detected corners sit inside the marker's true edges by a fraction of a
    pixel, which on 20-pixel markers makes them look ~5 % small: one camera
    then puts the cube several centimetres too far, two cameras see the
    disparity and the apparent size disagree and twist the pose to fit both,
    and a cube switching between one and two cameras jumped. Whenever two
    cameras see a cube that edge bias is fitted too (only they can tell it
    from distance), and the median of that cube's recent fits is applied to
    every solve of it; until ten fits are in, a two-camera frame uses its own
    fit.

    previous: optional dict kept by the caller across frames (stamp: this
    pair's stamp). It holds each cube's last accepted (stamp_ns, rotation)
    under its target name and its recent edge-bias fits under
    ("_edge_bias", target). When only one camera sees a cube, its mirrored
    poses can fit that view about equally well; picking by error alone then
    flipped between them, which observe() rejected as pose jumps. Of those
    near-equal candidates the one nearest the cube's pose from at most 0.3 s
    before is kept."""
    intrinsic = left_intrinsic(stereo)
    right_intrinsic = _right_intrinsic(stereo)
    # Rectified pair: the right camera sits B metres along the left camera's +x,
    # so a point at X (left frame) is at X - shift in the right frame.
    shift = np.array([stereo["B"], 0.0, 0.0])
    no_shift = np.zeros(3)
    cameras = (
        (intrinsic, no_shift, (stereo["fx"], stereo["fy"]), (stereo["cx"], stereo["cy"])),
        (right_intrinsic, shift, (stereo["fx_r"], stereo["fy_r"]), (stereo["cx_r"], stereo["cy_r"])),
    )
    corners, info = {}, {}
    for target, markers in geometry.items():
        seen_left = [i for i in markers if i in left]
        seen_right = [i for i in markers if i in right]
        if not seen_left and not seen_right:
            continue
        # Learnt per cube: print, viewing angles and blur differ between them.
        fits, recent, learnt = None, [], 0.0
        if previous is not None:
            fits = previous.setdefault(("_edge_bias", target), deque(maxlen=100))
            recent = list(fits)
            if len(recent) >= 10:
                learnt = float(np.median(recent))
        views = [
            (
                np.concatenate([markers[i] for i in seen]),
                np.concatenate([image[i] for i in seen]),
                camera,
                np.concatenate([_outward(image[i]) for i in seen]),
            )
            for seen, image, camera in ((seen_left, left, cameras[0]), (seen_right, right, cameras[1]))
            if seen
        ]
        seen = sorted(set(seen_left) | set(seen_right))
        # Both views stacked row by row, each row with its camera's parameters.
        arrays = (
            np.concatenate([points for points, _, _, _ in views]),
            np.concatenate([pixels for _, pixels, _, _ in views]),
            np.concatenate([np.tile(camera[2], (len(points), 1)) for points, _, camera, _ in views]),
            np.concatenate([np.tile(camera[3], (len(points), 1)) for points, _, camera, _ in views]),
            np.concatenate([np.tile(camera[1], (len(points), 1)) for points, _, camera, _ in views]),
        )
        outward = np.concatenate([out for _, _, _, out in views])
        corrected = (arrays[0], arrays[1] + learnt * outward) + arrays[2:]
        primary = max(views, key=lambda view: len(view[0]))
        # Score the starting poses by their joint error in both views first: a
        # mirrored IPPE solution is usually far off in the other view and is
        # not worth refining. Candidates a single view cannot tell apart are
        # all refined.
        starts = []
        for rotation, translation in _initial_poses(
            primary[0], primary[1] + learnt * primary[3], primary[2][0]
        ):
            # A pose solved in the right camera, expressed in the left one.
            translation = translation + primary[2][1]
            residuals, _ = _evaluate(rotation, translation, *corrected)
            if np.isfinite(residuals).all():
                starts.append((residuals @ residuals, rotation, translation))
        refined = []
        lowest = min((cost for cost, _, _ in starts), default=0.0)
        for cost, rotation, translation in starts:
            if cost > 10 * lowest + 1e-9 and len(views) > 1:
                # Seen by both cameras, a start far off in the other view is
                # the wrong mirror image. One camera alone cannot tell, so
                # there both are refined.
                continue
            try:
                rotation, translation, residuals, _ = _refine(
                    rotation, translation, arrays, outward, learnt
                )
            except np.linalg.LinAlgError:
                continue
            if _usable(rotation, translation, residuals):
                refined.append((_rms(residuals), rotation, translation))
        if not refined:
            info[target] = {"reason": "pnp_solve_failed", "markers": seen}
            continue
        refined.sort(key=lambda candidate: candidate[0])
        error, rotation, translation = refined[0]
        prior = None if previous is None or stamp is None else previous.get(target)
        if (
            len(views) == 1
            and len(refined) > 1
            and prior is not None
            and abs(stamp - prior[0]) <= 300_000_000
        ):
            near_equal = [c for c in refined if c[0] <= 2.0 * refined[0][0] + 0.3]
            error, rotation, translation = min(
                near_equal, key=lambda candidate: _angle(candidate[1], prior[1])
            )
        # The markers' mean side length in pixels (also for the diagnostics).
        size = float(
            np.mean(
                [
                    np.linalg.norm(np.roll(image[i], -1, axis=0) - image[i], axis=1).mean()
                    for i in seen
                    for image in (left, right)
                    if i in image
                ]
            )
        )
        bias = learnt
        if previous is not None and len(views) > 1:
            # Two-camera frames of this cube, counted to fit the edge bias on
            # every fifth one once twenty fits are in: it changes slowly, and a
            # fit costs about as much as the solve itself.
            count = previous.get(("_edge_bias_frames", target), 0) + 1
            previous[("_edge_bias_frames", target)] = count
        if fits is not None and len(views) > 1 and (len(recent) < 20 or count % 5 == 0):
            # Fit the edge bias from here (a few iterations). Until enough fits
            # have been learnt, this frame's own fit also gives its pose.
            try:
                fit = _refine(rotation, translation, arrays, outward, learnt, estimate_bias=True)
            except np.linalg.LinAlgError:
                fit = None
            if (
                fit is not None
                and _usable(*fit[:3])
                and EDGE_BIAS_RANGE[0] <= fit[3] <= EDGE_BIAS_RANGE[1]
            ):
                fit_error = _rms(fit[2])
                if fit_error <= EDGE_BIAS_MAX_RMS_PX and size >= EDGE_BIAS_MIN_SIDE_PX:
                    fits.append(fit[3])
                if len(recent) < 10:
                    rotation, translation, bias, error = fit[0], fit[1], fit[3], fit_error
        entry = {
            "stereo_reprojection_px": round(error, 3),
            "views": len(views),
            "markers": seen,
            "edge_bias_px": round(float(bias), 2),
            "size_px": round(size, 1),
        }
        # For markers seen by both cameras, their mean vertical disparity,
        # which a perfectly rectified pair keeps at 0 (diagnostics).
        both = [i for i in seen_left if i in right]
        if both:
            scale_y = stereo["fy"] / stereo["fy_r"]
            entry["dy_px"] = round(
                float(
                    np.mean(
                        [
                            (left[i][:, 1] - stereo["cy"]) - (right[i][:, 1] - stereo["cy_r"]) * scale_y
                            for i in both
                        ]
                    )
                ),
                2,
            )
        if error > limits["max_reprojection_error_px"]:
            info[target] = {**entry, "reason": "reprojection_too_high"}
            continue
        for i in seen:
            camera = markers[i] @ rotation.T + translation
            corners[i] = np.column_stack(
                [
                    stereo["fx"] * camera[:, 0] / camera[:, 2] + stereo["cx"],
                    stereo["fy"] * camera[:, 1] / camera[:, 2] + stereo["cy"],
                ]
            )
        info[target] = entry
        if previous is not None and stamp is not None:
            last = previous.get(target)
            if last is None or last[0] < stamp:  # pool threads may finish out of order
                previous[target] = (stamp, rotation)
    return corners, info


def _hand_line(side, target, observation, left, right, geometry):
    """One hand's part of the preview status line, e.g.
    "left hand: OK  markers [3]  1.6px  L+R" (L / R / L+R: the views that saw it)."""
    markers = geometry.get(target, {})
    in_left = [i for i in markers if i in left]
    in_right = [i for i in markers if i in right]
    if not in_left and not in_right:
        return f"{side} hand: not seen"
    value = observation.get(target, {})
    if value.get("valid"):
        state = "OK"
        error = value.get("stereo", {}).get(
            "stereo_reprojection_px", value.get("reprojection_px")
        )
    else:
        state = SHORT_REASONS.get(value.get("reason"), value.get("reason") or "not localised")
        error = value.get("stereo", {}).get("stereo_reprojection_px")
    ids = ", ".join(str(i) for i in sorted(set(in_left) | set(in_right)))
    text = f"{side} hand: {state}  markers [{ids}]"
    if error is not None:
        text += f"  {error:.1f}px"
    views = "L+R" if in_left and in_right else ("L" if in_left else "R")
    return f"{text}  {views}"


def _text(image, text, x, baseline, max_width=0, scale=0.42, thickness=1, outline=False):
    """White text, shrunk to fit max_width if given; outlined to stay legible
    on bright images."""
    if max_width > 0:
        width = cv2.getTextSize(text, FONT, scale, thickness)[0][0]
        if width > max_width:
            scale *= max_width / width
    if outline:
        cv2.putText(image, text, (x, baseline), FONT, scale, (0, 0, 0), thickness + 2, cv2.LINE_AA)
    cv2.putText(image, text, (x, baseline), FONT, scale, (255, 255, 255), thickness, cv2.LINE_AA)


# A small octagon (radius ~3 px) marking each marker's first corner.
_angles = np.arange(8) * np.pi / 4 + np.pi / 8
DOT = np.round(3.2 * np.column_stack([np.cos(_angles), np.sin(_angles)])).astype(np.int32)


def draw(left, right, left_markers, right_markers, observation, arms, geometry,
         note=None, width=320, quality=80):
    """JPEG of the page's infrared tile.

    left / right: the rectified mono8 pair; *_markers: {marker id: 4x2 corners}
    detected in each image; observation: the frame's final per-cube result;
    arms: {"left" / "right": cube}; note: shown instead of the hands' status
    (nothing could be solved). Each image is rotated 90° clockwise like the RGB
    head preview and scaled to `width` pixels: the page only shows previews at
    reduced size, so this is drawn small instead of shrunk afterwards.

    Both images are resized and rotated in one go (stacked right over left,
    which the clockwise rotation turns into left | right), and all outlines of
    one colour are a single polylines call: every OpenCV call gives up the GIL
    and has to win it back, which made the old per-panel, per-marker drawing
    slow to serve while the capture was busy."""
    localised = {
        i
        for target, markers in geometry.items()
        if observation.get(target, {}).get("valid")
        for i in markers
    }
    rows, cols = left.shape[:2]
    if right.shape[:2] != (rows, cols):  # a rectified pair always matches
        right = cv2.resize(right, (cols, rows))
    scale = width / rows  # an image's height becomes its rotated panel's width
    small_cols = max(1, round(cols * scale))
    small = cv2.resize(
        np.vstack([right, left]), (small_cols, 2 * width), interpolation=cv2.INTER_AREA
    )
    rotated = cv2.rotate(small, cv2.ROTATE_90_CLOCKWISE)  # left | right
    gray = np.zeros((small_cols, 2 * width + 2), np.uint8)  # 2-pixel gap between the panels
    gray[:, :width] = rotated[:, :width]
    gray[:, width + 2 :] = rotated[:, width:]
    picture = np.repeat(gray[:, :, None], 3, axis=2)
    outlines = {LOCALISED: [], REJECTED: []}
    dots = []
    for offset, markers in ((0, left_markers), (width + 2, right_markers)):
        for marker_id, corners in markers.items():
            # (x, y) in the original image -> (width - 1 - y, x) once rotated.
            points = np.round(
                np.column_stack(
                    [offset + width - 1 - corners[:, 1] * scale, corners[:, 0] * scale]
                )
            ).astype(np.int32)
            outlines[LOCALISED if marker_id in localised else REJECTED].append(points)
            dots.append(points[0] + DOT)
    for colour, polygons in outlines.items():
        if polygons:
            cv2.polylines(picture, polygons, True, colour, 2, cv2.LINE_AA)
    if dots:
        cv2.fillPoly(picture, dots, FIRST_CORNER, cv2.LINE_AA)
    _text(picture, "L", 6, 20, scale=0.6, outline=True)
    _text(picture, "R", width + 2 + 6, 20, scale=0.6, outline=True)
    strip = np.zeros((22, picture.shape[1], 3), np.uint8)
    total = strip.shape[1]
    if note:
        _text(strip, note, 6, 15, total - 12)
    else:
        half = total // 2
        lines = [
            _hand_line(side, arms[side], observation, left_markers, right_markers, geometry)
            for side in ("left", "right")
        ]
        _text(strip, lines[0], 6, 15, half - 14)
        strip[5:18, half] = 255  # separator between the two hands
        _text(strip, lines[1], half + 8, 15, total - half - 14)
    ok, jpeg = cv2.imencode(".jpg", np.vstack([picture, strip]), [cv2.IMWRITE_JPEG_QUALITY, quality])
    return jpeg.tobytes() if ok else None