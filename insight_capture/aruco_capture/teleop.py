"""Teleop capture: the robot state stream from TJ_teleoperation_pico.

In teleop mode the cameras are recorded exactly as for the handheld UMI, but
the arm poses and gripper openings come from the robot instead of the ArUco
cubes and serial encoders. TJ_teleoperation_pico (the only client the Marvin
controller accepts) publishes its state as UDP JSON at ~100 Hz:

    {"v": 1, "seq": 123, "t_ns": <sender wall clock ns>, "frame_serial": ...,
     "stage": "PAUSED|ARMED|RUNNING|HOMING",
     "arms": {"left": {"joints_deg": [7], "cmd_joints_deg": [7] | null,
                       "tip_W": 4x4 (m),
                       "gripper": {"cmd_pct": .., "q_rad": .., "torque_nm": ..,
                                   "feedback_age_s": ..}},
              "right": {...}},
     "record_request": {"id": 7, "action": "toggle"} | null}

``tip_W`` is the fingertip (168 mm from the flange) in the teleop common frame
W (X right, Y forward, Z up, origin midway between the arm bases). Every
packet is stored raw (kind 'robot'); poses are interpolated onto the head
frames at export time and restated in the head frame (HEAD_FRAME, the
hand-held recordings' convention: origin at the head camera, y horizontal
forward, x right, z up), with each arm's ``rotate_to_model`` applied so the
gripper axes match the handheld UMI convention (fingers forward: x right, y
forward, z up).

The controller's left Y button toggles recording: the request rides in the
state packets (repeated for ~1 s so one lost datagram does not lose the press)
and is answered to the sender with the recording state, which the teleop side
turns into a controller vibration.

Joints, fingertips and gripper openings preferably come straight from the
Marvin controller instead (:mod:`marvin`: its own ~1 kHz feedback, read
passively on this machine, stamped on arrival by the kernel). The stream
above then only carries the record requests and the teleop stage, and stands
in for the direct state when that is unavailable (no CAP_NET_RAW, the
controller streaming to another machine). Both are recorded; export takes the
direct rows when a session has them.
"""

import json
import socket
import threading
import time
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from . import camera_frames, marvin

SIDES = ("left", "right")
JOINTS = 7

# Defaults from the openpi TJ deployment on 229
# (/home/dm/Workspace/openpi_dm/configs/deploy/inference.local.json, marked
# confirmed_for_execution) and TJ_teleoperation_pico's gripper config; any of
# them can be overridden by the "teleop" section of capture.json.
DEFAULTS = {
    "listen_host": "0.0.0.0",
    "port": 63950,
    # Start refuses unless a packet arrived this recently.
    "stream_timeout_s": 0.5,
    # A recording whose stream stops this long is stopped and saved.
    "auto_stop_after_s": 2.0,
    # Interpolation never bridges a larger gap between two state samples.
    "max_sample_gap_s": 0.1,
    "max_gripper_gap_s": 0.2,
    "frame": "W: X right, Y forward, Z up; origin midway between the two arm bases (TJ_teleoperation_pico)",
    "tool": "fingertip, 168 mm from the flange (openpi tool_kine_params)",
    # Intrinsic x-y-z degrees, applied on the right of the tip pose:
    # model_pose = tip_W @ Rx(a) @ Ry(b) @ Rz(c)  (openpi transform_from_intrinsic_xyz_deg).
    # 2026-12-03: the gripper axes of both hands follow the UMI convention
    # (capture.json tcp, cube axes turned +90 deg about x): with the fingers
    # pointing forward, x right, y forward, z up. Was left [90, 90, 0] /
    # right [-90, -90, 0], which left the two hands 180 deg apart about x and
    # ~175 deg off the UMI axes (measured on the a03 recordings of 2026-12-03).
    "rotate_to_model_deg": {"left": [90.0, -90.0, 0.0], "right": [90.0, -90.0, 0.0]},
    # User-supplied geometry, 2026-12-04 (mm): origin -> pivot
    # (0, 69.75, 117.25), link 75 * (sin t sin a, -sin t cos a, cos t),
    # camera connection -> IMU (-12.46, 8.60, 9.87) at gimbal 0 / 0.
    # Pan alpha (+ left), tilt theta (+ up). The IMU is fixed on the camera,
    # so (2026-12-08, user) that last offset turns with the gimbal too:
    #   IMU = pivot + 75 * up(theta, alpha) + Rz(alpha) Rx(theta) (-12.46, 8.60, 9.87)
    # camera_to_imu_turns false adds it unturned, as first written:
    #   (75 sin(theta) sin(alpha) - 12.46, 78.35 - 75 sin(theta) cos(alpha), 127.12 + 75 cos(theta))
    "head_frame": {
        "enabled": True,
        "pivot_W_mm": [0.0, 69.75, 117.25],
        "imu_forward_mm": 0.0,
        "imu_up_mm": 75.0,
        "camera_to_imu_W_mm": [-12.46, 8.60, 9.87],
        "camera_to_imu_turns": True,
    },
    # openpi: pct = (q - q_closed) / (q_open - q_closed); width = closed + pct * (open - closed).
    # 2026-12-09 (user): the TJ MARVIN jaws open 0-0.092 m (finger-root distance),
    # was 0.083; openpi's policy_gripper_open_m on 229 changed with it.
    "gripper": {"q_open_rad": 0.0, "q_closed_rad": 1.286, "open_width_m": 0.092, "closed_width_m": 0.0},
    "source": "openpi_dm configs/deploy/inference.local.json on 229 (tool 168 mm, policy_gripper_open_m 0.092); "
              "rotate_to_model aligned with the UMI gripper axes 2026-12-03; "
              "TJ_teleoperation_pico gripper q_open 0 / q_closed 1.286 rad",
}


OLD_OPEN_WIDTH_M = 0.083


def settings(config):
    """The teleop section of capture.json over the defaults."""
    given = dict(config.get("teleop") or {})
    merged = {**DEFAULTS, **given}
    merged["rotate_to_model_deg"] = {**DEFAULTS["rotate_to_model_deg"], **(given.get("rotate_to_model_deg") or {})}
    merged["gripper"] = {**DEFAULTS["gripper"], **(given.get("gripper") or {})}
    # Recordings saved the old default (0.083) in their settings snapshot: the
    # jaws were the same, so they read with the corrected range too.
    if merged["gripper"].get("open_width_m") == OLD_OPEN_WIDTH_M:
        merged["gripper"]["open_width_m"] = DEFAULTS["gripper"]["open_width_m"]
    merged["head_frame"] = {**DEFAULTS["head_frame"], **(given.get("head_frame") or {})}
    # Older recordings/custom configs already folded this offset into pivot.
    head = given.get("head_frame") or {}
    if "pivot_W_mm" in head and "camera_to_imu_W_mm" not in head:
        merged["head_frame"]["camera_to_imu_W_mm"] = [0.0, 0.0, 0.0]
    merged["frame"] = frame_text(merged)
    merged["marvin"] = marvin.settings(given.get("marvin"))
    return merged


def intrinsic_xyz(angles_deg):
    """Rx(a) @ Ry(b) @ Rz(c): openpi's transform_from_intrinsic_xyz_deg, rotation only."""
    return Rotation.from_euler("XYZ", np.asarray(angles_deg, float), degrees=True).as_matrix()


def gripper_width(q_rad, gripper):
    """Jaw opening (m) from the gripper motor angle, as openpi computes it."""
    span = gripper["q_open_rad"] - gripper["q_closed_rad"]
    ratio = float(np.clip((float(q_rad) - gripper["q_closed_rad"]) / span, 0.0, 1.0))
    return gripper["closed_width_m"] + ratio * (gripper["open_width_m"] - gripper["closed_width_m"])


def pct_width(pct, gripper):
    ratio = float(np.clip(float(pct) / 100.0, 0.0, 1.0))
    return gripper["closed_width_m"] + ratio * (gripper["open_width_m"] - gripper["closed_width_m"])


def parse(data):
    """A state packet, or None when it is not one (wrong version, malformed)."""
    try:
        packet = json.loads(data)
    except (ValueError, UnicodeDecodeError):
        return None
    if not isinstance(packet, dict) or packet.get("v") != 1 or not isinstance(packet.get("arms"), dict):
        return None
    try:
        packet["t_ns"] = int(packet["t_ns"])
    except (KeyError, TypeError, ValueError):
        return None
    return packet


def _matrix(value):
    try:
        matrix = np.asarray(value, float)
    except (TypeError, ValueError):
        return None
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        return None
    return matrix


def _vector(value, size):
    try:
        vector = np.asarray(value, float)
    except (TypeError, ValueError):
        return None
    return vector if vector.shape == (size,) and np.isfinite(vector).all() else None


# The hand-held recordings' frame (pose.GRAVITY_FRAME) for the robot: the
# gimbal's pan angle is not recorded, so y is the robot's forward (pan 0).
HEAD_FRAME = (
    "head frame: origin at the head camera's IMU at the first synchronized "
    "head frame, from the configured gimbal geometry (IMU at pivot + forward * f + up * u + the gimbal-turned camera_to_imu) at its "
    "pan / tilt read back from the servos (recordings without them: VIO tilt, pan 0); z up (against "
    "gravity), y = the camera's horizontal forward, x = y x z (right)"
)


def frame_text(config):
    return HEAD_FRAME if (config.get("head_frame") or {}).get("enabled") else config["frame"]


def head_elevation(world_from_imu):
    """The optical axis's angle above the horizontal (rad) for a VIO head
    orientation (3x3 or 4x4, gravity-aligned world, z up)."""
    rotation = np.asarray(world_from_imu, float)[:3, :3]
    return float(np.arcsin(np.clip(rotation[2, 2], -1.0, 1.0)))


def gimbal_rotation(elevation=0.0, pan=0.0):
    """3x3 W <- the camera at gimbal 0 / 0: tilt ``elevation`` (rad, + up)
    about x, then pan (rad, + left) about z. Its columns at 0 / 0 are W's."""
    ce, se, ca, sa = np.cos(elevation), np.sin(elevation), np.cos(pan), np.sin(pan)
    tilt = np.array([[1, 0, 0], [0, ce, -se], [0, se, ce]])
    turn = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
    return turn @ tilt


# The VIO pose frame's axes (Insight9 camera_imu_optical: x down the
# vertically mounted image, y left, z the optical axis) in W at gimbal 0 / 0,
# camera level and facing forward. Checked on the a03 recordings of
# 2026-12-03: VIO's x and z columns tilt with the camera, y stays horizontal.
POSE_AXES_AT_ZERO = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]])


def head_imu_W(config, elevation=0.0, pan=0.0):
    """The head IMU's position in W (m) for the gimbal at tilt ``elevation``
    (rad, + up) and ``pan`` (rad, + left)."""
    head = config["head_frame"]
    turn = gimbal_rotation(elevation, pan)
    forward, up = turn[:, 1], turn[:, 2]
    offset = np.asarray(head.get("camera_to_imu_W_mm", [0, 0, 0]), float)
    if head.get("camera_to_imu_turns", True):
        offset = turn @ offset
    imu = np.asarray(head["pivot_W_mm"], float) + float(head.get("imu_forward_mm", 0.0)) * forward \
        + float(head.get("imu_up_mm", 0.0)) * up + offset
    return imu / 1000.0


def W_from_pose_frame(config, elevation=0.0, pan=0.0, pose_from_imu=None):
    """4x4 W <- the head's VIO pose frame from the gimbal angles alone:
    orientation from the gimbal, origin from the IMU position (head_imu_W)
    and ``pose_from_imu`` (pose frame <- physical IMU, 4x4; None: the pose
    frame's origin is taken to be the IMU's)."""
    rotation = gimbal_rotation(elevation, pan) @ POSE_AXES_AT_ZERO
    imu = head_imu_W(config, elevation, pan)
    lever = np.zeros(3) if pose_from_imu is None else np.asarray(pose_from_imu, float)[:3, 3]
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = imu - rotation @ lever
    return result


def head_from_W(config, elevation=0.0, pan=0.0):
    """4x4 head frame <- W: origin at the IMU, z up, y the camera's
    horizontal forward (W y turned by ``pan`` about z)."""
    c, s = np.cos(pan), np.sin(pan)
    w_from_head = np.eye(4)
    w_from_head[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    w_from_head[:3, 3] = head_imu_W(config, elevation, pan)
    return np.linalg.inv(w_from_head)


def model_pose(tip, side, config):
    """Tip pose in W restated with the UMI / openpi gripper axes."""
    pose = np.array(tip, float)
    head = config.get("head_from_W")
    if head is not None:
        pose = np.asarray(head, float) @ pose
    pose[:3, :3] = pose[:3, :3] @ intrinsic_xyz(config["rotate_to_model_deg"][side])
    return pose


def arm_observation(packet, side, config):
    """{"valid", "matrix", "reason"} of one arm in a state packet (live view)."""
    arm = (packet.get("arms") or {}).get(side)
    if not isinstance(arm, dict):
        return {"valid": False, "reason": "teleop_arm_missing"}
    tip = _matrix(arm.get("tip_W"))
    if tip is None:
        return {"valid": False, "reason": "teleop_pose_invalid"}
    return {"valid": True, "matrix": model_pose(tip, side, config).tolist(), "reason": None}


def gripper_sample(packet, side, config):
    """(width_m, measured) of one arm, or None: the motor feedback when there
    is one, otherwise the commanded opening."""
    arm = (packet.get("arms") or {}).get(side) or {}
    gripper = arm.get("gripper") or {}
    q = gripper.get("q_rad")
    if isinstance(q, (int, float)) and np.isfinite(q):
        return gripper_width(q, config["gripper"]), True
    pct = gripper.get("cmd_pct")
    if isinstance(pct, (int, float)) and np.isfinite(pct):
        return pct_width(pct, config["gripper"]), False
    return None


def host_times(receive_s, stamp_ns):
    """Sender stamps on the session timeline (host monotonic seconds since
    start): the sender's own spacing, shifted by the smallest observed
    receive latency, as _head_clock does for the head camera. Works whether
    or not the teleop program runs on this machine."""
    receive = np.asarray(receive_s, float)
    stamps = np.asarray(stamp_ns, np.int64)
    if not len(receive):
        return receive
    if not (stamps > 0).all():
        return receive
    seconds = (stamps - stamps.min()) / 1e9
    return seconds + np.percentile(receive - seconds, 1)


def _brackets(times, query, max_gap, tolerance):
    """For each query time: (left index, right index, weight of right, ok)."""
    n = len(times)
    right = np.clip(np.searchsorted(times, query, side="right"), 0, n)
    left = right - 1
    lo, hi = np.clip(left, 0, n - 1), np.clip(right, 0, n - 1)
    inside = (left >= 0) & (right < n)
    gap = times[hi] - times[lo]
    weight = np.where(inside & (gap > 0), (query - times[lo]) / np.where(gap > 0, gap, 1), 0.0)
    ok = inside & (gap <= max_gap)
    # Just outside the samples (first / last frames): the nearest one, if close.
    before = (left < 0) & (np.abs(times[0] - query) <= tolerance)
    after = (right >= n) & (np.abs(query - times[-1]) <= tolerance)
    lo = np.where(before, 0, lo)
    hi = np.where(before, 0, np.where(after, n - 1, hi))
    lo = np.where(after, n - 1, lo)
    weight = np.where(before | after, 0.0, weight)
    return lo, hi, weight, ok | before | after


def interpolate_linear(times, values, valid, query, max_gap, tolerance):
    """values (n, d) at query times; ok where both neighbours are valid."""
    times, values, valid = np.asarray(times, float), np.asarray(values, float), np.asarray(valid, bool)
    keep = valid
    times, values = times[keep], values[keep]
    out = np.zeros((len(query), values.shape[1] if values.ndim > 1 else 1))
    if len(times) == 0:
        return out, np.zeros(len(query), bool)
    values = values.reshape(len(times), -1)
    lo, hi, w, ok = _brackets(times, np.asarray(query, float), max_gap, tolerance)
    out = values[lo] * (1 - w)[:, None] + values[hi] * w[:, None]
    return out, ok


def interpolate_poses(times, matrices, valid, query, max_gap, tolerance):
    """4x4 poses at query times: position linear, rotation slerp."""
    times, matrices, valid = np.asarray(times, float), np.asarray(matrices, float), np.asarray(valid, bool)
    times, matrices = times[valid], matrices[valid]
    out = np.tile(np.eye(4), (len(query), 1, 1))
    if len(times) == 0:
        return out, np.zeros(len(query), bool)
    lo, hi, w, ok = _brackets(times, np.asarray(query, float), max_gap, tolerance)
    position = matrices[lo, :3, 3] * (1 - w)[:, None] + matrices[hi, :3, 3] * w[:, None]
    rotations = Rotation.from_matrix(matrices[:, :3, :3])
    out[:, :3, 3] = position
    quat = np.zeros((len(query), 4))
    for k in range(len(query)):
        a, b = lo[k], hi[k]
        if a == b or w[k] == 0:
            quat[k] = rotations[a].as_quat()
        else:
            quat[k] = Slerp([0.0, 1.0], rotations[[a, b]])(w[k]).as_quat()
    out[:, :3, :3] = Rotation.from_quat(quat).as_matrix()
    return out, ok


def hold(times, values, valid, query, max_age):
    """Latest valid value at or before each query time (commands are steps)."""
    times, values, valid = np.asarray(times, float), np.asarray(values, float), np.asarray(valid, bool)
    times, values = times[valid], values[valid]
    if len(times) == 0:
        return np.zeros((len(query), values.shape[1] if values.ndim > 1 else 1)), np.zeros(len(query), bool)
    index = np.searchsorted(times, query, side="right") - 1
    ok = (index >= 0) & (np.asarray(query) - times[np.clip(index, 0, None)] <= max_age)
    return values.reshape(len(times), -1)[np.clip(index, 0, None)], ok


def series(rows, config):
    """Per-arm arrays from stored 'robot' rows [(t, stamp_ns, payload)], on
    the session timeline, for align()."""
    packets = [json.loads(r[2]) for r in rows]
    times = host_times([r[0] for r in rows], [r[1] or 0 for r in rows])
    order = np.argsort(times, kind="stable")
    times = times[order]
    packets = [packets[i] for i in order]
    result = {"times": times, "stage": [p.get("stage") for p in packets], "gimbal": gimbal_series(packets, times)}
    for side in SIDES:
        n = len(packets)
        tips, tip_ok = np.tile(np.eye(4), (n, 1, 1)), np.zeros(n, bool)
        joints, joints_ok = np.zeros((n, JOINTS)), np.zeros(n, bool)
        command, command_ok = np.zeros((n, JOINTS)), np.zeros(n, bool)
        width, width_ok, width_t, measured = np.zeros(n), np.zeros(n, bool), times.copy(), np.zeros(n, bool)
        for k, packet in enumerate(packets):
            arm = (packet.get("arms") or {}).get(side) or {}
            tip = _matrix(arm.get("tip_W"))
            if tip is not None:
                tips[k], tip_ok[k] = model_pose(tip, side, config), True
            value = _vector(arm.get("joints_deg"), JOINTS)
            if value is not None:
                joints[k], joints_ok[k] = value, True
            value = _vector(arm.get("cmd_joints_deg"), JOINTS)
            if value is not None:
                command[k], command_ok[k] = value, True
            sample = gripper_sample(packet, side, config)
            if sample is not None:
                width[k], width_ok[k], measured[k] = sample[0], True, sample[1]
                age = (arm.get("gripper") or {}).get("feedback_age_s")
                if sample[1] and isinstance(age, (int, float)) and 0 <= age < 1:
                    # When the motor reported it, not when the packet left.
                    width_t[k] = times[k] - age
        result[side] = {
            "tip": tips, "tip_ok": tip_ok, "joints": joints, "joints_ok": joints_ok,
            "command": command, "command_ok": command_ok,
            "width": width, "width_ok": width_ok, "width_t": width_t, "measured": measured,
        }
    return result


def gimbal_angles(packet):
    """(pan_deg, tilt_deg, age_s) the servos read back, from a state packet's
    "gimbal" (TJ_teleoperation_pico since 2026-12-04), or None."""
    gimbal = packet.get("gimbal") if isinstance(packet, dict) else None
    if not isinstance(gimbal, dict):
        return None
    pan, tilt, age = gimbal.get("pan_deg"), gimbal.get("tilt_deg"), gimbal.get("age_s")
    if not all(isinstance(v, (int, float)) and np.isfinite(v) for v in (pan, tilt)):
        return None
    age = float(age) if isinstance(age, (int, float)) and 0 <= age < 1 else 0.0
    return float(pan), float(tilt), age


def gimbal_series(packets, times):
    """{"t", "pan_deg", "tilt_deg"}: the gimbal's angles at the time they were read."""
    rows = [(times[k] - g[2], g[0], g[1]) for k, p in enumerate(packets) if (g := gimbal_angles(p)) is not None]
    rows.sort()
    return {"t": np.array([r[0] for r in rows], float), "pan_deg": np.array([r[1] for r in rows], float),
            "tilt_deg": np.array([r[2] for r in rows], float)}


def head_sample(packet, config, pose_from_imu=None):
    """The 'robot/head' row recorded for a state packet's gimbal reading, or
    None: the servo angles as read back (and commanded), and the head pose
    they give in W, so a recording can always be put back on its gimbal:
      W <- VIO pose frame = [W_from_pose_rotation | imu_W_m - R @ t],
    t the physical IMU's origin in the pose frame (session camera_frames
    pose_from_imu; W_from_pose_m already applies it when it was known)."""
    angles = gimbal_angles(packet)
    if angles is None:
        return None
    pan, tilt, age = angles
    gimbal = packet["gimbal"]
    elevation, turn = np.radians(tilt), np.radians(pan)
    head = W_from_pose_frame(config, elevation, turn, pose_from_imu)
    targets = {key: float(gimbal[key]) for key in ("target_pan_deg", "target_tilt_deg")
               if isinstance(gimbal.get(key), (int, float)) and np.isfinite(gimbal[key])}
    return {
        "pan_deg": pan, "tilt_deg": tilt, **targets, "age_s": age,
        "error": gimbal.get("error") if isinstance(gimbal.get("error"), str) else None,
        "imu_W_m": head_imu_W(config, elevation, turn).round(6).tolist(),
        "W_from_pose_rotation": head[:3, :3].round(6).tolist(),
        "W_from_pose_m": head.round(6).tolist() if pose_from_imu is not None else None,
    }


def head_rows(rows):
    """{"t", "pan_deg", "tilt_deg"} from recorded 'robot/head' rows, like gimbal_series()."""
    values = [(r[0], json.loads(r[2])) for r in rows]
    return {"t": np.array([t for t, _ in values], float),
            "pan_deg": np.array([v["pan_deg"] for _, v in values], float),
            "tilt_deg": np.array([v["tilt_deg"] for _, v in values], float)}


def gimbal_at(gimbal, t, max_gap=0.5, bridge=0.15):
    """(pan, tilt) in rad at time t, from gimbal_series() / head_rows():
    interpolated between two readings at most ``bridge`` s apart (20 Hz
    readback), else the nearest reading within ``max_gap`` s; or None."""
    if gimbal is None or not len(gimbal["t"]):
        return None
    times = gimbal["t"]
    j = int(np.searchsorted(times, t))
    if 0 < j < len(times) and times[j] - times[j - 1] <= bridge:
        w = (t - times[j - 1]) / (times[j] - times[j - 1])
        pan, tilt = ((1 - w) * gimbal[key][j - 1] + w * gimbal[key][j] for key in ("pan_deg", "tilt_deg"))
        return float(np.radians(pan)), float(np.radians(tilt))
    k = int(np.argmin(np.abs(times - t)))
    if abs(times[k] - t) > max_gap:
        return None
    return float(np.radians(gimbal["pan_deg"][k])), float(np.radians(gimbal["tilt_deg"][k]))


def merge_gripper(direct, stream, tolerance_s=0.015):
    """The motor replies read off the controller link (``direct``), plus the
    ones the teleop program got that this host missed: the stream carries the
    teleop program's newest reply with its age, so packet time minus age is
    when the motor answered. Only measured stream samples count, and only
    where no direct reply lies within ``tolerance_s``. Returns the merged
    width / width_ok / width_t / measured arrays and how many were added."""
    d_t = direct["width_t"][direct["width_ok"]]
    pick = stream["width_ok"] & stream["measured"].astype(bool)
    s_t, s_w = stream["width_t"][pick], stream["width"][pick]
    if len(s_t):
        unique = np.r_[True, np.diff(np.sort(s_t)) > 1e-6]
        order = np.argsort(s_t, kind="stable")
        s_t, s_w = s_t[order][unique], s_w[order][unique]
    if len(d_t) and len(s_t):
        sorted_d = np.sort(d_t)
        at = np.clip(np.searchsorted(sorted_d, s_t), 1, len(sorted_d) - 1) if len(sorted_d) > 1 else np.zeros(len(s_t), int)
        nearest = np.minimum(np.abs(sorted_d[at] - s_t), np.abs(sorted_d[np.maximum(at - 1, 0)] - s_t))
        keep = nearest > tolerance_s
    else:
        keep = np.ones(len(s_t), bool)
    added_t, added_w = s_t[keep], s_w[keep]
    width = np.r_[direct["width"][direct["width_ok"]], added_w]
    times = np.r_[d_t, added_t]
    order = np.argsort(times, kind="stable")
    return {
        "width": width[order], "width_ok": np.ones(len(order), bool), "width_t": times[order],
        "measured": np.ones(len(order), bool),
    }, int(keep.sum())


def gripper_series(arm):
    """Gripper samples ordered by when they were measured, one per instant."""
    t, ok = arm["width_t"][arm["width_ok"]], arm["width_ok"]
    width = arm["width"][ok]
    order = np.argsort(t, kind="stable")
    t, width = t[order], width[order]
    if len(t):
        unique = np.r_[True, np.diff(t) > 1e-6]
        t, width = t[unique], width[unique]
    return t, width


def series_direct(state_rows, gripper_rows, config):
    """series() from the controller's own rows: 'robot/marvin' (joints,
    commands) and 'robot/gripper' (motor replies), [(t, stamp_ns, payload)].
    Times are the kernel receive stamps already on the session timeline."""
    direct = marvin.settings(config.get("marvin"))
    states = [json.loads(r[2]) for r in state_rows]
    times = np.asarray([r[0] for r in state_rows], float)
    order = np.argsort(times, kind="stable")
    times, states = times[order], [states[i] for i in order]
    replies = sorted(((r[0], json.loads(r[2])) for r in gripper_rows), key=lambda item: item[0])
    result = {"times": times, "stage": [None] * len(times), "source": "direct"}
    for k, side in enumerate(SIDES):
        joints = np.asarray([s["joints"][k] for s in states], float).reshape(-1, JOINTS)
        command = np.asarray([s["cmd"][k] for s in states], float).reshape(-1, JOINTS)
        joints_ok = np.isfinite(joints).all(1)
        tips = np.tile(np.eye(4), (len(times), 1, 1))
        if joints_ok.any():
            tips[joints_ok] = marvin.tip_poses(side, joints[joints_ok], direct)
            if config.get("head_from_W") is not None:
                tips = np.asarray(config["head_from_W"], float) @ tips
            tips[:, :3, :3] = tips[:, :3, :3] @ intrinsic_xyz(config["rotate_to_model_deg"][side])
        mine = [(t, p) for t, p in replies if p.get("side") == side and np.isfinite(p.get("q_rad", np.nan))]
        width = np.asarray([gripper_width(p["q_rad"], config["gripper"]) for _, p in mine], float)
        result[side] = {
            "tip": tips, "tip_ok": joints_ok, "joints": np.nan_to_num(joints), "joints_ok": joints_ok,
            "command": np.nan_to_num(command), "command_ok": np.isfinite(command).all(1),
            "width": width, "width_ok": np.ones(len(mine), bool),
            "width_t": np.asarray([t for t, _ in mine], float), "measured": np.ones(len(mine), bool),
        }
    return result


class Link:
    """Receives the state stream, keeps the live view and the recording
    requests, and answers the sender. ``on_record(action, source, reason)``
    runs start / stop exactly as the page buttons do and returns
    {"recording", "session", "error"}."""

    def __init__(self, capture, on_record=None):
        self.capture = capture
        self.on_record = on_record
        self.config = settings(capture.config)
        self.head_read = None  # when the last recorded gimbal reading was taken
        self.lock = threading.Lock()
        self.latest = None
        self.received = 0.0
        self.sender = None
        self.arrivals = deque(maxlen=400)
        self.latency = deque(maxlen=400)
        self.request_id = None
        self.last_request = None
        self.last_status_sent = 0.0
        self.last_reported = None   # recording session last told to the sender
        self.auto_stopped = None
        self.error = None
        self.requests = deque()
        self.wake = threading.Event()
        self.stop_event = threading.Event()
        self.socket = None
        self.threads = []
        self.last_recorded = 0.0
        self.reader = marvin.Reader(self.config["marvin"], self._direct_state, self._direct_gripper)
        # Gripper state asked for only while no teleop program runs here.
        self.query = marvin.GripperQuery(self.reader)

    # -- lifecycle ----------------------------------------------------------
    def start(self):
        self.reader.start()
        self.query.start()
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.config["listen_host"], int(self.config["port"])))
            sock.settimeout(0.2)
        except OSError as exc:
            self.error = f"无法监听遥操作状态端口 {self.config['port']}：{exc}"
            return self
        self.socket = sock
        for target, name in ((self._receive, "teleop-rx"), (self._handle, "teleop-req")):
            thread = threading.Thread(target=target, name=name, daemon=True)
            thread.start()
            self.threads.append(thread)
        return self

    def close(self):
        self.query.close()
        self.reader.close()
        self.stop_event.set()
        self.wake.set()
        for thread in self.threads:
            thread.join(1)
        if self.socket is not None:
            self.socket.close()

    # -- state --------------------------------------------------------------
    def stream_fresh(self, within=None):
        within = self.config["stream_timeout_s"] if within is None else within
        return self.latest is not None and time.monotonic() - self.received <= within

    def fresh(self, within=None):
        """Robot state to record: the controller's own, or the teleop stream's."""
        return self.reader.fresh() or self.stream_fresh(within)

    def source(self):
        return "direct" if self.reader.fresh() else "stream" if self.stream_fresh() else None

    # -- direct state ---------------------------------------------------------
    def _recording(self):
        capture = self.capture
        return capture.active and capture.config.get("capture_mode") == "teleop"

    def _direct_state(self, now, stamp_ns, state):
        # ~1 kHz in (1 ms apart, a few frames missing): stored at record_hz
        # while recording; the margin keeps a 4 ms step from becoming 5 ms.
        if self._recording() and now - self.last_recorded >= 1 / float(self.config["marvin"]["record_hz"]) - 6e-4:
            self.last_recorded = now
            self.capture.submit("robot", "marvin", stamp_ns, state, received=now)

    def _direct_gripper(self, now, stamp_ns, side, feedback):
        if self._recording():
            self.capture.submit("robot", "gripper", stamp_ns, {"side": side, **feedback}, received=now)

    def live_config(self):
        """The config with this moment's head frame: the gimbal's own angles
        from the stream, else its tilt from the newest head VIO and pan 0 (a
        recording takes them at its first frame instead)."""
        if not self.config["head_frame"].get("enabled"):
            return self.config
        with self.lock:
            packet, received = self.latest, self.received
        angles = gimbal_angles(packet) if packet is not None and time.monotonic() - received <= 1 else None
        if angles is not None:
            return {**self.config, "head_from_W": head_from_W(self.config, np.radians(angles[1]), np.radians(angles[0]))}
        sample = getattr(getattr(self.capture, "pose", None), "last_vio", None)
        elevation = 0.0
        if sample is not None:
            from insight_capture.runtime.mapping.geometry import matrix_from_pose
            elevation = head_elevation(matrix_from_pose(sample))
        return {**self.config, "head_from_W": head_from_W(self.config, elevation)}

    def observation(self):
        """Live arms keyed like the ArUco observation (by arm binding)."""
        bindings = self.capture.config["arms"]
        config = self.live_config()
        state, _ = self.reader.latest()
        if self.reader.fresh(1.0) and state is not None:
            result = {}
            for k, side in enumerate(SIDES):
                joints = np.asarray(state["joints"][k], float)
                if not np.isfinite(joints).all():
                    result[bindings[side]] = {"valid": False, "reason": "teleop_pose_invalid"}
                    continue
                tip = marvin.tip_poses(side, joints, self.config["marvin"])[0]
                result[bindings[side]] = {"valid": True, "matrix": model_pose(tip, side, config).tolist(),
                                          "reason": None}
            return result
        with self.lock:
            packet, received = self.latest, self.received
        if packet is None or time.monotonic() - received > 1:
            return {bindings[s]: {"valid": False, "reason": "teleop_stream_missing"} for s in SIDES}
        return {bindings[s]: arm_observation(packet, s, config) for s in SIDES}

    def grippers(self):
        """Live openings: the motor's own reply read off the controller link
        when there is one, else what the teleop stream says."""
        with self.lock:
            packet, received = self.latest, self.received
        stream = packet if packet is not None and time.monotonic() - received <= 1 else None
        result = {}
        for side in SIDES:
            feedback = self.reader.gripper_latest(side)
            if feedback is not None:
                result[side] = {"valid": True, "width_m": gripper_width(feedback["q_rad"], self.config["gripper"]),
                                "measured": True, "direct": True, "received": time.monotonic()}
                continue
            sample = gripper_sample(stream, side, self.config) if stream else None
            result[side] = {
                "valid": sample is not None,
                "width_m": sample[0] if sample else None,
                "measured": bool(sample and sample[1]),
                "direct": False,
                "received": received,
            }
        return result

    def status(self):
        now = time.monotonic()
        with self.lock:
            packet = self.latest
            recent = [t for t in self.arrivals if now - t < 2]
            latency = sorted(self.latency)
            age = now - self.received if packet is not None else None
            info = {
                "source": self.source(),
                "direct": self.reader.status(),
                "listening": self.socket is not None,
                "port": int(self.config["port"]),
                "error": self.error,
                "connected": packet is not None and age is not None and age <= self.config["stream_timeout_s"],
                "age_s": None if age is None else round(age, 3),
                "rate_hz": round((len(recent) - 1) / (recent[-1] - recent[0]), 1)
                if len(recent) > 1 and recent[-1] > recent[0] else 0,
                # Receive time minus sender stamp: meaningful when both clocks
                # agree (same machine, or NTP), shown as a hint only.
                "latency_ms": round(latency[len(latency) // 2] * 1000, 1) if latency else None,
                "stage": packet.get("stage") if packet else None,
                "seq": packet.get("seq") if packet else None,
                "sender": f"{self.sender[0]}:{self.sender[1]}" if self.sender else None,
                "last_request": self.last_request,
                "auto_stopped": self.auto_stopped,
            }
            if packet:
                info["arms"] = {
                    side: {
                        "joints_deg": ((packet["arms"].get(side) or {}).get("joints_deg")),
                        "gripper": ((packet["arms"].get(side) or {}).get("gripper")),
                    }
                    for side in SIDES
                }
        return info

    # -- receiving ----------------------------------------------------------
    def _receive(self):
        while not self.stop_event.is_set():
            try:
                data, address = self.socket.recvfrom(65536)
            except socket.timeout:
                self._watchdog()
                continue
            except OSError:
                if self.stop_event.is_set():
                    return
                time.sleep(0.1)
                continue
            self.ingest(data, address)
            self._watchdog()

    def ingest(self, data, address, now=None):
        """One datagram (separate from the socket loop for tests)."""
        now = time.monotonic() if now is None else now
        packet = parse(data)
        if packet is None:
            return None
        with self.lock:
            self.latest, self.received, self.sender = packet, now, address
            self.arrivals.append(now)
            self.latency.append(time.time() - packet["t_ns"] / 1e9)
        capture = self.capture
        if capture.config.get("capture_mode") == "teleop":
            capture.submit("robot", "arms", packet["t_ns"], packet, received=now)
            self._submit_head(packet, now)
        request = packet.get("record_request")
        if isinstance(request, dict) and request.get("id") is not None:
            if request["id"] != self.request_id:
                self.request_id = request["id"]
                action = str(request.get("action") or "toggle")
                with self.lock:
                    self.last_request = {"id": request["id"], "action": action, "at": time.time(), "result": None}
                self.requests.append((request["id"], action, "controller", None))
                self.wake.set()
        else:
            # The request is repeated for ~1 s, then the field goes null: a
            # restarted teleop program may reuse ids, so forget the last one.
            self.request_id = None
        return packet

    def _submit_head(self, packet, now):
        """A 'robot/head' row per new gimbal reading (20 Hz): stamped when the
        servos were read (packet time - age), with the head pose it gives."""
        if not self.config["head_frame"].get("enabled"):
            return
        angles = gimbal_angles(packet)
        if angles is None:
            return
        read = now - angles[2]
        if self.head_read is not None and abs(read - self.head_read) < 0.002:
            return  # the same reading again in a later packet
        self.head_read = read
        lever = getattr(self.capture, "pose_from_imu", None) if camera_frames.USE_PHYSICAL_IMU_EXTRINSIC else None
        sample = head_sample(packet, self.config, lever)
        self.capture.submit("robot", "head", packet["t_ns"] - int(angles[2] * 1e9), sample, received=read)

    def _watchdog(self):
        capture = self.capture
        if (
            capture.active
            and capture.config.get("capture_mode") == "teleop"
            and self.auto_stopped != capture.active
            and time.monotonic() - max(self.received, self.reader.received, capture.started)
            > self.config["auto_stop_after_s"]
        ):
            self.auto_stopped = capture.active
            reason = f"机械臂状态中断超过 {self.config['auto_stop_after_s']:g} 秒，已自动结束并保存"
            self.requests.append((None, "stop", "watchdog", reason))
            self.wake.set()
        # The recording state once a second, and at once when it changes (the
        # page's buttons, the watchdog): the teleop program decides from it
        # whether quitting must stop a recording, so it must never go stale.
        now = time.monotonic()
        if (
            self.sender
            and now - self.received < 5
            and (now - self.last_status_sent >= 1 or capture.active != self.last_reported)
        ):
            self.reply(None, {"recording": bool(capture.active), "session": capture.active, "error": None})

    # -- requests -----------------------------------------------------------
    def _handle(self):
        while not self.stop_event.is_set():
            self.wake.wait(0.5)
            self.wake.clear()
            while self.requests:
                request_id, action, source, reason = self.requests.popleft()
                self.run(request_id, action, source, reason)

    def run(self, request_id, action, source, reason=None):
        if self.on_record is None:
            result = {"recording": bool(self.capture.active), "session": self.capture.active,
                      "error": "采集系统未就绪"}
        else:
            try:
                result = self.on_record(action, source, reason)
            except Exception as exc:  # noqa: BLE001 - answered to the controller
                result = {"recording": bool(self.capture.active), "session": self.capture.active,
                          "error": str(exc) or type(exc).__name__}
        with self.lock:
            if request_id is not None and self.last_request and self.last_request["id"] == request_id:
                self.last_request["result"] = result
        if request_id is not None:
            self.reply(request_id, result)
        return result

    def reply(self, request_id, result):
        """Recording state to the teleop program (the address its packets
        come from). Fire and forget."""
        sender = self.sender
        if sender is None or self.socket is None:
            return
        capture = self.capture
        elapsed = result.get("elapsed_s")
        if elapsed is None:
            elapsed = time.monotonic() - capture.started if capture.active else 0
        body = {
            "v": 1,
            "ack": request_id,
            "recording": bool(result.get("recording")),
            "session": result.get("session"),
            "elapsed_s": round(float(elapsed), 1),
            "error": result.get("error"),
        }
        try:
            self.socket.sendto(json.dumps(body, ensure_ascii=False).encode(), sender)
        except OSError:
            pass
        self.last_status_sent = time.monotonic()
        self.last_reported = capture.active
