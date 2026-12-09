"""Camera extrinsics, with explicit point-transform directions.

``A_from_B`` maps points in B into A. ``imu_to_rgb`` maps physical IMU
points into RGB. The historical ``imu_from_rgb`` field actually uses the
configured VIO pose frame, which may be camera_imu_optical (left camera).
Keep that field readable; never reinterpret old recordings as physical IMU.
This module uses only the standard library so the RDK recorder can share it.
"""

import math


def identity():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def rigid(value):
    """Copy and validate an SE(3) matrix; translation units are metres."""
    try:
        m = [[float(x) for x in row] for row in value]
        if len(m) != 4 or any(len(row) != 4 for row in m):
            raise ValueError
        if not all(math.isfinite(x) for row in m for x in row):
            raise ValueError
        if any(abs(m[3][j] - float(j == 3)) > 1e-6 for j in range(4)):
            raise ValueError
        for i in range(3):
            for j in range(3):
                if abs(sum(m[k][i] * m[k][j] for k in range(3)) - float(i == j)) > 1e-5:
                    raise ValueError
        det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
               - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
               + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        if abs(det - 1) > 1e-5:
            raise ValueError
        return m
    except (TypeError, ValueError, OverflowError):
        raise ValueError("相机外参必须是有限的 4×4 刚体变换（平移单位 m）") from None


def compose(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def inverse(value):
    m = rigid(value)
    result = identity()
    for i in range(3):
        for j in range(3):
            result[i][j] = m[j][i]
        result[i][3] = -sum(m[j][i] * m[j][3] for j in range(3))
    return result


def recording_extrinsics(head, pose_from_camera, pose_from_physical_imu=None):
    """Snapshot TF-derived extrinsics for local and board recordings."""
    camera = rigid(pose_from_camera)
    pose_frame, imu_frame = head.get("imu_frame"), head.get("physical_imu_frame")
    if pose_from_physical_imu is None and imu_frame and imu_frame == pose_frame:
        pose_from_physical_imu = identity()
    imu = None if pose_from_physical_imu is None else rigid(pose_from_physical_imu)
    result = {
        "imu_from_rgb": camera,  # compatibility: pose frame <- RGB
        "camera_frames": {
            "version": 1,
            "pose_frame": pose_frame,
            "physical_imu_frame": imu_frame,
            "rgb_frame": head.get("rgb_frame"),
            "pose_from_rgb": camera,
            "pose_from_imu": imu,
        },
    }
    if imu is not None:
        if not imu_frame:
            raise ValueError("物理 IMU 外参缺少 physical_imu_frame")
        result["imu_to_rgb"] = compose(inverse(camera), imu)
    return result


def pose_from_rgb(meta):
    """Resolve recorded RGB -> VIO-pose-frame, including legacy sessions."""
    frames = meta.get("camera_frames")
    if frames is None:
        value = meta.get("imu_from_rgb")
        return None if value is None else rigid(value)
    if frames.get("version") != 1:
        raise ValueError("不支持的 camera_frames 外参版本")
    if not frames.get("pose_frame") or not frames.get("rgb_frame"):
        raise ValueError("camera_frames 缺少 VIO 跟踪帧或 RGB 参考帧")
    camera = rigid(frames["pose_from_rgb"])
    if meta.get("imu_to_rgb") is not None:
        if not frames.get("physical_imu_frame") or frames.get("pose_from_imu") is None:
            raise ValueError("imu_to_rgb 缺少物理 IMU 参考帧或 pose_from_imu")
        resolved = compose(rigid(frames["pose_from_imu"]), inverse(meta["imu_to_rgb"]))
        if max(abs(resolved[i][j] - camera[i][j]) for i in range(4) for j in range(4)) > 1e-6:
            raise ValueError("imu_to_rgb 与 pose_from_rgb 不一致：请检查源帧、目标帧及取逆方向")
        return resolved
    return camera


# 2026-12-09 (user): the recorded VIO-origin -> physical-IMU extrinsic
# (pose_from_imu, from the device TF) is wrong. The VIO pose frame's origin is
# taken as the physical IMU wherever an IMU position is needed (head IMU
# placement, robot W, teleop head poses); the TF is still saved, not used.
USE_PHYSICAL_IMU_EXTRINSIC = False


def pose_from_physical_imu(meta):
    """Return physical IMU -> pose frame, or fail rather than guess an origin."""
    frames = meta.get("camera_frames")
    if frames is not None:
        pose_from_rgb(meta)  # validate version and transform agreement
        if frames.get("physical_imu_frame") and frames.get("pose_from_imu") is not None:
            return rigid(frames["pose_from_imu"])
    else:
        head = meta.get("config", {}).get("head", {})
        pose_frame = head.get("imu_frame", "")
        physical = head.get("physical_imu_frame")
        if pose_frame and (pose_frame == physical or (not physical and pose_frame.endswith("_camera_imu"))):
            return identity()
    raise ValueError(
        "录制缺少 VIO 跟踪原点到物理 IMU 的外参，不能换算到机器人 W；"
        "camera_imu_optical 与 camera_imu 不能视为同一原点。请补充对应设备的标定外参或重新录制"
    )
